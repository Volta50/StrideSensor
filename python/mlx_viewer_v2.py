#!/usr/bin/env python3
"""
mlx_viewer.py — Visualizador en tiempo real del MLX90393 (firmware MLX90393_Range.ino)

  - Grafica X, Y, Z [mT] y |B| en tiempo real, con líneas de rango de la config
    actual y del inicio de saturación (50 mT).
  - Registra mínimo / máximo / pico absoluto por eje (para definir rango de trabajo).
  - Recomienda la combinación GAIN_SEL / RES con mejor resolución que cubre los picos
    observados con un margen configurable.
  - Permite cambiar GAIN / RES / OSR / DIG_FILT en vivo y grabar a CSV.

  v2 — Pasos por capas:
  - Selector de capas (cada capa = 2 mm) + botón "Iniciar / Terminar paso" (tecla Espacio).
  - También se puede escribir  m,x  (p.ej. m,1  m,2 …) en el campo de comando y pulsar
    Enter: fija x capas e inicia el paso; Enter de nuevo (vacío o m,x) lo termina.
  - "Tiempo del paso": la captura se termina sola tras ese tiempo (medido con el reloj
    del ESP32); 0 = manual. Se puede terminar antes con el botón / Espacio / Enter.
  - Durante el paso se promedia por separado X, Y, Z y |B| (todas las muestras entre
    Iniciar y Terminar); al terminar se escribe una fila en pasos_capas_<fecha>.csv.
    La gráfica "Pasos por capas" muestra el canal elegido (o todos) como promedio o como
    ΔB = promedio − base.

Uso:
    pip install -r requirements.txt
    python mlx_viewer_v2.py                    # autodetecta el puerto
    python mlx_viewer_v2.py --port /dev/ttyUSB0
"""

import argparse
import csv
import math
import queue
import sys
import threading
import time
from collections import deque

import numpy as np
import pyqtgraph as pg
import serial
import serial.tools.list_ports
from pyqtgraph.Qt import QtCore, QtGui, QtWidgets

# ----------------------------- Datos del datasheet ---------------------------
# Tabla 17 (HALLCONF=0xC, 25 °C), uT/LSB con RES=0; para RES=n multiplicar por 2^n
SENS_XY_RES0 = [0.751, 0.601, 0.451, 0.376, 0.300, 0.250, 0.200, 0.150]
SENS_Z_RES0 = [1.210, 0.968, 0.726, 0.605, 0.484, 0.403, 0.323, 0.242]
RES_LIMIT = [32767, 32767, 22000, 11000]  # Tabla 21, TCMP_EN=0
B_SAT_UT = 50_000.0                        # inicio de saturación magnética (BSAT)
LAYER_MM = 2.0                             # espesor de cada capa
BASELINE_S = 0.3                           # ventana previa al paso para la línea base

CH = ["X", "Y", "Z", "B"]                  # canales capturados por paso (B = |B|)
STEP_FIELDS = (["n", "etiqueta", "capas", "espesor_mm", "paso_en_capa", "t_inicio_s",
                "tiempo_paso_s", "duracion_s", "muestras"]
               + [f"{c}_{k}" for c in CH for k in ("base_mT", "prom_mT")]
               + [f"d{c}_mT" for c in CH] + ["gain", "res"])


def osr_filt_allowed(osr, filt):
    """Combinaciones prohibidas con HALLCONF=0xC (sección 16.2.5)."""
    return not ((osr == 0 and filt < 2) or (osr == 1 and filt == 0))


def ranges_for(gain, res):
    sxy = SENS_XY_RES0[gain] * 2 ** res
    sz = SENS_Z_RES0[gain] * 2 ** res
    return sxy, sz, sxy * RES_LIMIT[res], sz * RES_LIMIT[res]


def recommend(peak_xy, peak_z, margin):
    """Combinación (gain, res) con menor uT/LSB cuyo rango cubre pico*margen."""
    best = None
    for gain in range(8):
        for res in range(4):
            sxy, sz, rxy, rz = ranges_for(gain, res)
            if rxy >= peak_xy * margin and rz >= peak_z * margin:
                key = (sxy, sz)
                if best is None or key < best[0]:
                    best = (key, gain, res, rxy, rz)
    return best


# ----------------------------- Hilo de lectura serial ------------------------
class SerialReader(threading.Thread):
    def __init__(self, port, baud):
        super().__init__(daemon=True)
        self.ser = serial.Serial(port, baud, timeout=0.1)
        self.data_q = queue.Queue()
        self.msg_q = queue.Queue()
        self.running = True

    def run(self):
        buf = b""
        while self.running:
            try:
                chunk = self.ser.read(self.ser.in_waiting or 1)
            except serial.SerialException as e:
                self.msg_q.put(("#", f"Error serial: {e}"))
                break
            if not chunk:
                continue
            buf += chunk
            *lines, buf = buf.split(b"\n")
            for raw in lines:
                line = raw.decode(errors="replace").strip()
                if not line:
                    continue
                if line.startswith("D,"):
                    p = line.split(",")
                    if len(p) == 9:
                        try:
                            self.data_q.put((int(p[1]), float(p[2]), float(p[3]), float(p[4]),
                                             float(p[5]), int(p[6]), int(p[7]), int(p[8])))
                        except ValueError:
                            pass
                elif line.startswith("C,"):
                    self.msg_q.put(("C", line.split(",")[1:]))
                else:
                    self.msg_q.put(("#", line.lstrip("#")))

    def send(self, text):
        self.ser.write((text.strip() + "\n").encode())

    def close(self):
        self.running = False
        time.sleep(0.15)
        self.ser.close()


# ----------------------------- GUI -------------------------------------------
AXES = ["X", "Y", "Z", "|B|"]
COLORS = ["#e6194b", "#3cb44b", "#4363d8", "#f58231"]


class Viewer(QtWidgets.QMainWindow):
    def __init__(self, reader, window_s):
        super().__init__()
        self.reader = reader
        self.window_s = window_s
        self.setWindowTitle("MLX90393 — rango de trabajo · pasos por capas (v2)")
        self.resize(1400, 850)

        n = 20000
        self.t = deque(maxlen=n)
        self.v = [deque(maxlen=n) for _ in AXES]
        self.t0_us = None
        self.last_us = None
        self.wrap = 0
        self.rate_count, self.rate_t, self.rate = 0, time.time(), 0.0
        self.temp = float("nan")
        self.paused = False
        self.csv_file = self.csv_writer = None
        self.cfg = None
        self.reset_stats()
        # pasos por capas
        self.step = None          # dict con el paso en curso, None si no hay captura
        self.steps = []           # filas ya guardadas (dicts con STEP_FIELDS)
        self.steps_fn = None

        # ---- plots
        pg.setConfigOptions(antialias=False)
        glw = pg.GraphicsLayoutWidget()
        self.plots, self.curves, self.range_lines = [], [], []
        for i, name in enumerate(AXES):
            p = glw.addPlot(row=i, col=0)
            p.showGrid(x=True, y=True, alpha=0.3)
            p.setLabel("left", f"{name} [mT]")
            if i:
                p.setXLink(self.plots[0])
            self.curves.append(p.plot(pen=pg.mkPen(COLORS[i], width=1.5)))
            lines = []
            for sign in (1, -1):
                if i == 3 and sign == -1:
                    continue
                rl = pg.InfiniteLine(angle=0, pen=pg.mkPen("#888", style=QtCore.Qt.PenStyle.DashLine))
                sl = pg.InfiniteLine(pos=sign * B_SAT_UT / 1000, angle=0,
                                     pen=pg.mkPen("#d00", style=QtCore.Qt.PenStyle.DotLine))
                p.addItem(rl)
                p.addItem(sl)
                lines.append((rl, sign))
            self.range_lines.append(lines)
            self.plots.append(p)
        self.plots[-1].setLabel("bottom", "t [s]")

        # gráfica de pasos: promedio por canal vs número de capas
        self.step_plot = glw.addPlot(row=len(AXES), col=0)
        self.step_plot.showGrid(x=True, y=True, alpha=0.3)
        self.step_plot.setLabel("bottom", f"capas ({LAYER_MM:g} mm c/u)")
        self.step_plot.setTitle("Pasos por capas")
        self.step_plot.addLegend(offset=(-10, 10))
        self.step_items = []      # por canal: (scatter, línea de medias, barras de error)
        for i, name in enumerate(AXES):
            col = pg.mkColor(COLORS[i])
            sc_brush = pg.mkColor(COLORS[i])
            sc_brush.setAlpha(110)
            scat = pg.ScatterPlotItem(size=7, pen=None, brush=sc_brush)
            mean = self.step_plot.plot(pen=pg.mkPen(col, width=2), symbol="o", symbolSize=9,
                                       symbolBrush=col, name=name)
            err = pg.ErrorBarItem(pen=pg.mkPen(col), beam=0.2)
            self.step_plot.addItem(scat)
            self.step_plot.addItem(err)
            self.step_items.append((scat, mean, err))
        glw.ci.layout.setRowStretchFactor(len(AXES), 2)

        # ---- panel derecho
        panel = QtWidgets.QWidget()
        pl = QtWidgets.QVBoxLayout(panel)

        cfg_box = QtWidgets.QGroupBox("Configuración del sensor")
        form = QtWidgets.QFormLayout(cfg_box)
        self.cb_gain = self._combo(range(8))
        self.cb_res = self._combo(range(4))
        self.cb_osr = self._combo(range(4))
        self.cb_filt = self._combo(range(8))
        form.addRow("GAIN_SEL", self.cb_gain)
        form.addRow("RES_XYZ", self.cb_res)
        form.addRow("OSR", self.cb_osr)
        form.addRow("DIG_FILT", self.cb_filt)
        self.lbl_preview = QtWidgets.QLabel()
        self.lbl_preview.setWordWrap(True)
        form.addRow(self.lbl_preview)
        for cb in (self.cb_gain, self.cb_res, self.cb_osr, self.cb_filt):
            cb.currentIndexChanged.connect(self.update_preview)
        btn_apply = QtWidgets.QPushButton("Aplicar al sensor")
        btn_apply.clicked.connect(self.apply_cfg)
        btn_max = QtWidgets.QPushButton("Máximo rango (G0 / R2)")
        btn_max.clicked.connect(lambda: self.set_combo(0, 2) or self.apply_cfg())
        form.addRow(btn_apply)
        form.addRow(btn_max)
        self.lbl_cfg = QtWidgets.QLabel("Esperando configuración del ESP32…")
        self.lbl_cfg.setWordWrap(True)
        form.addRow(self.lbl_cfg)
        pl.addWidget(cfg_box)

        st_box = QtWidgets.QGroupBox("Estadísticas [mT]")
        sl = QtWidgets.QVBoxLayout(st_box)
        self.table = QtWidgets.QTableWidget(4, 4)
        self.table.setHorizontalHeaderLabels(["Actual", "Mín", "Máx", "|Pico|"])
        self.table.setVerticalHeaderLabels(AXES)
        self.table.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.ResizeMode.Stretch)
        self.table.setEditTriggers(QtWidgets.QAbstractItemView.EditTrigger.NoEditTriggers)
        for r in range(4):
            for c in range(4):
                self.table.setItem(r, c, QtWidgets.QTableWidgetItem("—"))
        self.table.setMinimumHeight(150)
        sl.addWidget(self.table)
        self.lbl_info = QtWidgets.QLabel()
        sl.addWidget(self.lbl_info)
        btn_reset = QtWidgets.QPushButton("Reset mín/máx")
        btn_reset.clicked.connect(self.reset_stats)
        sl.addWidget(btn_reset)
        pl.addWidget(st_box)

        rec_box = QtWidgets.QGroupBox("Recomendación de rango")
        rl = QtWidgets.QFormLayout(rec_box)
        self.sp_margin = QtWidgets.QDoubleSpinBox()
        self.sp_margin.setRange(1.0, 5.0)
        self.sp_margin.setSingleStep(0.05)
        self.sp_margin.setValue(1.25)
        rl.addRow("Margen ×", self.sp_margin)
        self.lbl_rec = QtWidgets.QLabel("—")
        self.lbl_rec.setWordWrap(True)
        rl.addRow(self.lbl_rec)
        btn_use = QtWidgets.QPushButton("Usar recomendación")
        btn_use.clicked.connect(self.use_recommendation)
        rl.addRow(btn_use)
        pl.addWidget(rec_box)

        ctl_box = QtWidgets.QGroupBox("Captura")
        cl = QtWidgets.QVBoxLayout(ctl_box)
        self.btn_pause = QtWidgets.QPushButton("Pausar gráfica")
        self.btn_pause.setCheckable(True)
        self.btn_pause.toggled.connect(self.toggle_pause)
        self.btn_rec = QtWidgets.QPushButton("Grabar CSV")
        self.btn_rec.setCheckable(True)
        self.btn_rec.toggled.connect(self.toggle_record)
        cl.addWidget(self.btn_pause)
        cl.addWidget(self.btn_rec)
        pl.addWidget(ctl_box)

        step_box = QtWidgets.QGroupBox("Pasos por capas")
        sf = QtWidgets.QFormLayout(step_box)
        self.sp_layers = QtWidgets.QSpinBox()
        self.sp_layers.setRange(0, 100)
        self.sp_layers.setValue(1)
        self.sp_layers.setSuffix(f"  ({LAYER_MM:g} mm c/u)")
        self.sp_layers.valueChanged.connect(self.update_step_label)
        sf.addRow("Capas", self.sp_layers)
        self.sp_dur = QtWidgets.QDoubleSpinBox()
        self.sp_dur.setRange(0.0, 60.0)
        self.sp_dur.setDecimals(2)
        self.sp_dur.setSingleStep(0.1)
        self.sp_dur.setSuffix(" s")
        self.sp_dur.setSpecialValueText("manual (0)")
        self.sp_dur.setValue(1.0)
        self.sp_dur.setToolTip("La captura se detiene sola al llegar a este tiempo "
                               "(reloj del ESP32). 0 = terminar a mano.")
        sf.addRow("Tiempo del paso", self.sp_dur)
        self.btn_step = QtWidgets.QPushButton("Iniciar paso  [Espacio]")
        self.btn_step.setCheckable(True)
        self.btn_step.toggled.connect(self.toggle_step)
        sf.addRow(self.btn_step)
        self.ed_cmd = QtWidgets.QLineEdit()
        self.ed_cmd.setPlaceholderText("m,x  + Enter  (p.ej. m,2)")
        self.ed_cmd.returnPressed.connect(self.on_step_command)
        sf.addRow("Comando", self.ed_cmd)
        self.lbl_step = QtWidgets.QLabel()
        self.lbl_step.setWordWrap(True)
        sf.addRow(self.lbl_step)
        self.cb_step_ch = QtWidgets.QComboBox()
        self.cb_step_ch.addItems(AXES + ["Todos"])
        self.cb_step_ch.setCurrentIndex(3)
        self.cb_step_val = QtWidgets.QComboBox()
        self.cb_step_val.addItems(["Promedio [mT]", "ΔB = promedio − base [mT]"])
        for cb in (self.cb_step_ch, self.cb_step_val):
            cb.currentIndexChanged.connect(self.refresh_steps_view)
        sf.addRow("Gráfica: canal", self.cb_step_ch)
        sf.addRow("Gráfica: valor", self.cb_step_val)
        self.step_table = QtWidgets.QTableWidget(0, 4)
        self.step_table.verticalHeader().setVisible(False)
        self.step_table.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.ResizeMode.Stretch)
        self.step_table.setEditTriggers(QtWidgets.QAbstractItemView.EditTrigger.NoEditTriggers)
        self.step_table.setMinimumHeight(120)
        sf.addRow(self.step_table)
        btn_undo = QtWidgets.QPushButton("Borrar último paso")
        btn_undo.clicked.connect(self.undo_step)
        sf.addRow(btn_undo)
        pl.insertWidget(0, step_box)
        sc = QtGui.QShortcut(QtGui.QKeySequence(QtCore.Qt.Key.Key_Space), self)
        sc.setContext(QtCore.Qt.ShortcutContext.ApplicationShortcut)
        sc.activated.connect(self.btn_step.toggle)
        self.update_step_label()
        self.refresh_steps_view()

        self.log = QtWidgets.QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(300)
        pl.addWidget(QtWidgets.QLabel("Mensajes del ESP32"))
        pl.addWidget(self.log, 1)

        splitter = QtWidgets.QSplitter()
        scroll = QtWidgets.QScrollArea()
        scroll.setWidget(panel)
        scroll.setWidgetResizable(True)
        scroll.setMinimumWidth(360)
        splitter.addWidget(glw)
        splitter.addWidget(scroll)
        splitter.setStretchFactor(0, 3)
        splitter.setStretchFactor(1, 1)
        self.setCentralWidget(splitter)

        self.set_combo(0, 2, 0, 2)
        self.update_preview()
        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self.tick)
        self.timer.start(33)
        QtCore.QTimer.singleShot(500, lambda: self.reader.send("cfg"))

    # ---------- helpers
    @staticmethod
    def _combo(values):
        cb = QtWidgets.QComboBox()
        cb.addItems([str(v) for v in values])
        return cb

    def set_combo(self, gain=None, res=None, osr=None, filt=None):
        for cb, v in ((self.cb_gain, gain), (self.cb_res, res), (self.cb_osr, osr), (self.cb_filt, filt)):
            if v is not None:
                cb.setCurrentIndex(int(v))

    def update_preview(self):
        g, r = self.cb_gain.currentIndex(), self.cb_res.currentIndex()
        o, f = self.cb_osr.currentIndex(), self.cb_filt.currentIndex()
        sxy, sz, rxy, rz = ranges_for(g, r)
        tm = 67 + 64 * 2 ** o * (2 + 2 ** f)
        t_us = 220 + 360 + 3 * tm + 259 + 100
        txt = (f"XY: {sxy:.3f} µT/LSB, ±{rxy / 1000:.1f} mT<br>"
               f"Z: {sz:.3f} µT/LSB, ±{rz / 1000:.1f} mT<br>"
               f"T conv ≈ {t_us / 1000:.2f} ms (≤ {1e6 / t_us:.0f} Hz)")
        if not osr_filt_allowed(o, f):
            txt += "<br><b style='color:#d00'>OSR/FILT no permitido con HALLCONF=0xC</b>"
        self.lbl_preview.setText(txt)

    def apply_cfg(self):
        g, r = self.cb_gain.currentIndex(), self.cb_res.currentIndex()
        o, f = self.cb_osr.currentIndex(), self.cb_filt.currentIndex()
        if not osr_filt_allowed(o, f):
            self.log.appendPlainText("Combinación OSR/FILT no permitida, no se envía.")
            return
        self.reader.send(f"set {g} {r} {o} {f}")

    def reset_stats(self):
        self.vmin = [math.inf] * 4
        self.vmax = [-math.inf] * 4

    def use_recommendation(self):
        rec = self.current_recommendation()
        if rec:
            self.set_combo(rec[1], rec[2])
            self.apply_cfg()

    def current_recommendation(self):
        if not math.isfinite(self.vmax[0]):
            return None
        pk = [max(abs(self.vmin[i]), abs(self.vmax[i])) * 1000 for i in range(3)]  # uT
        return recommend(max(pk[0], pk[1]), pk[2], self.sp_margin.value())

    def toggle_pause(self, on):
        self.paused = on
        self.btn_pause.setText("Reanudar gráfica" if on else "Pausar gráfica")

    def toggle_record(self, on):
        if on:
            fn = time.strftime("mlx90393_%Y%m%d_%H%M%S.csv")
            self.csv_file = open(fn, "w", newline="")
            self.csv_writer = csv.writer(self.csv_file)
            cfg = self.cfg or ["?"] * 10
            self.csv_file.write(f"# gain={cfg[0]} res={cfg[1]} osr={cfg[2]} filt={cfg[3]} "
                                f"hallconf={cfg[4]} sensXY={cfg[5]} sensZ={cfg[6]}\n")
            self.csv_writer.writerow(["t_s", "x_uT", "y_uT", "z_uT", "b_uT", "temp_C",
                                      "rawX", "rawY", "rawZ"])
            self.btn_rec.setText(f"Detener ({fn})")
        else:
            if self.csv_file:
                self.csv_file.close()
            self.csv_file = self.csv_writer = None
            self.btn_rec.setText("Grabar CSV")

    # ---------- pasos por capas
    def on_step_command(self):
        """'m,x' fija x capas e inicia un paso; si hay un paso en curso, Enter lo termina."""
        txt = self.ed_cmd.text().strip().lower().replace(" ", "")
        self.ed_cmd.clear()
        if self.step is not None:
            self.btn_step.setChecked(False)
            return
        if not txt:
            return
        parts = txt.split(",")
        if len(parts) != 2 or parts[0] != "m" or not parts[1].isdigit():
            self.log.appendPlainText(f"Comando no válido: '{txt}'. Usa m,x (p.ej. m,2)")
            return
        n = int(parts[1])
        if not self.sp_layers.minimum() <= n <= self.sp_layers.maximum():
            self.log.appendPlainText(f"Capas fuera de rango: {n}")
            return
        self.sp_layers.setValue(n)
        self.btn_step.setChecked(True)

    def toggle_step(self, on):
        if on:
            if not self.t:
                self.log.appendPlainText("Sin datos del sensor todavía; no se inicia el paso.")
                self.btn_step.blockSignals(True)
                self.btn_step.setChecked(False)
                self.btn_step.blockSignals(False)
                return
            # línea base por canal: media en los BASELINE_S previos a pulsar
            t = np.fromiter(self.t, float)
            sel = t >= t[-1] - BASELINE_S
            base = [float(np.fromiter(v, float)[sel].mean()) for v in self.v]
            # se acumula la suma por canal para el promedio; maxabs solo para avisar saturación
            self.step = {"t0": t[-1], "t_last": t[-1], "n": 0, "base": base,
                         "sum": [0.0] * 4, "maxabs": 0.0, "capas": self.sp_layers.value(),
                         "dur": self.sp_dur.value()}
            self.sp_layers.setEnabled(False)
            self.sp_dur.setEnabled(False)
            self.btn_step.setText("Terminar paso  [Espacio]")
        else:
            self.sp_layers.setEnabled(True)
            self.sp_dur.setEnabled(True)
            self.btn_step.setText("Iniciar paso  [Espacio]")
            st, self.step = self.step, None
            if st is None:
                return
            if st["n"] == 0:
                self.log.appendPlainText("Paso sin muestras, descartado.")
            else:
                self.save_step(st)
        self.update_step_label()

    def step_sample(self, ts, vals):
        st = self.step
        if st["dur"] > 0 and ts - st["t0"] > st["dur"]:
            self.btn_step.setChecked(False)          # tiempo cumplido: guarda y termina
            return
        st["n"] += 1
        st["t_last"] = ts
        for i, v in enumerate(vals):
            st["sum"][i] += v
        st["maxabs"] = max(st["maxabs"], *(abs(v) for v in vals[:3]))

    @staticmethod
    def step_mean(st):
        return [x / st["n"] for x in st["sum"]] if st["n"] else [float("nan")] * 4

    def save_step(self, st):
        avg = self.step_mean(st)
        capas = st["capas"]
        cfg = self.cfg or ["?"] * 2
        row = {
            "n": len(self.steps) + 1,
            "etiqueta": f"m,{capas}",
            "capas": capas,
            "espesor_mm": f"{capas * LAYER_MM:g}",
            "paso_en_capa": sum(1 for r in self.steps if r["capas"] == capas) + 1,
            "t_inicio_s": f"{st['t0']:.3f}",
            "tiempo_paso_s": f"{st['dur']:g}" if st["dur"] > 0 else "manual",
            "duracion_s": f"{st['t_last'] - st['t0']:.3f}",
            "muestras": st["n"],
            "gain": cfg[0],
            "res": cfg[1],
        }
        for i, c in enumerate(CH):
            row[f"{c}_base_mT"] = f"{st['base'][i]:.4f}"
            row[f"{c}_prom_mT"] = f"{avg[i]:.4f}"
            row[f"d{c}_mT"] = f"{avg[i] - st['base'][i]:.4f}"
        self.steps.append(row)
        self.write_steps()
        self.log.appendPlainText(
            f"Paso {row['n']} ({row['etiqueta']}): promedio " + "  ".join(
                f"{a}={avg[i]:+.3f}" for i, a in enumerate(AXES)) + " mT")
        if st["maxabs"] * 1000 >= B_SAT_UT:
            self.log.appendPlainText(f"  ⚠ algún eje llegó a {st['maxabs']:.1f} mT (≥ 50): "
                                     "posible saturación, el promedio no es fiable")
        self.refresh_steps_view()

    def write_steps(self):
        """Reescribe el CSV completo (permite borrar el último paso)."""
        if self.steps_fn is None:
            self.steps_fn = time.strftime("pasos_capas_%Y%m%d_%H%M%S.csv")
        with open(self.steps_fn, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=STEP_FIELDS)
            w.writeheader()
            w.writerows(self.steps)

    def undo_step(self):
        if self.step is not None or not self.steps:
            return
        r = self.steps.pop()
        self.write_steps()
        self.log.appendPlainText(f"Borrado paso {r['n']} ({r['etiqueta']})")
        self.refresh_steps_view()
        self.update_step_label()

    def refresh_steps_view(self, *_):
        sel = self.cb_step_ch.currentIndex()          # 0..3 = canal, 4 = todos
        delta = self.cb_step_val.currentIndex() == 1
        shown = range(4) if sel == 4 else [sel]
        key = "d{}_mT" if delta else "{}_prom_mT"
        what = "ΔB" if delta else "Prom."
        self.step_plot.setLabel("left", f"{what} {AXES[sel] if sel < 4 else 'X/Y/Z/|B|'} [mT]")

        caps = np.array([r["capas"] for r in self.steps], float)
        groups = sorted(set(caps.tolist()))
        xs = np.array(groups, float)
        stats = []                                    # por canal: (medias, σ)
        for i, c in enumerate(CH):
            y = np.array([float(r[key.format(c)]) for r in self.steps], float)
            means = np.array([y[caps == g].mean() for g in groups])
            stds = np.array([y[caps == g].std(ddof=1) if (caps == g).sum() > 1 else 0.0
                             for g in groups])
            stats.append((means, stds))
            scat, mean, err = self.step_items[i]
            vis = i in shown
            for it in (scat, mean, err):
                it.setVisible(vis)
            if vis:
                scat.setData(caps, y)
                mean.setData(xs, means)
                err.setData(x=xs, y=means, height=2 * stds)
        self.step_plot.legend.setVisible(sel == 4)
        self.step_plot.enableAutoRange()

        if sel == 4:
            heads = ["Capas", "Pasos"] + AXES                 # medias [mT]; σ en la gráfica
        else:
            heads = ["Capas", "Pasos", f"{what} {AXES[sel]} media", "σ [mT]"]
        self.step_table.setColumnCount(len(heads))
        self.step_table.setHorizontalHeaderLabels(heads)
        self.step_table.setRowCount(len(groups))
        for r, g in enumerate(groups):
            vals = [f"{int(g)}", f"{int((caps == g).sum())}"]
            if sel == 4:
                vals += [f"{stats[i][0][r]:+.2f}" for i in range(4)]
            else:
                vals += [f"{stats[sel][0][r]:+.3f}", f"{stats[sel][1][r]:.3f}"]
            for j, v in enumerate(vals):
                self.step_table.setItem(r, j, QtWidgets.QTableWidgetItem(v))

    def update_step_label(self, *_):
        capas = self.step["capas"] if self.step else self.sp_layers.value()
        done = sum(1 for r in self.steps if r["capas"] == capas)
        fn = self.steps_fn or "(se crea al guardar el 1er paso)"
        if self.step:
            st = self.step
            avg = self.step_mean(st)
            pk = "  ".join(f"{a} {avg[i]:+.2f}" for i, a in enumerate(AXES))
            el = st["t_last"] - st["t0"]
            tt = f"{el:.2f} / {st['dur']:g} s" if st["dur"] > 0 else f"{el:.2f} s (manual)"
            txt = (f"<b style='color:#d00'>● Capturando m,{capas}</b> "
                   f"({capas * LAYER_MM:g} mm) — paso {done + 1}<br>"
                   f"{tt} · {st['n']} muestras<br>"
                   f"Promedio [mT]: {pk}")
        else:
            txt = (f"m,{capas} → {capas * LAYER_MM:g} mm · {done} pasos guardados<br>"
                   f"Total: {len(self.steps)} pasos")
        self.lbl_step.setText(f"{txt}<br><small>{fn}</small>")

    # ---------- configuración recibida
    def on_config(self, f):
        if len(f) < 10:
            return
        self.cfg = f
        g, r, o, fl = (int(x) for x in f[:4])
        rxy, rz = float(f[7]), float(f[8])
        self.lbl_cfg.setText(
            f"<b>Activa:</b> GAIN={g} RES={r} OSR={o} FILT={fl} HALL=0x{int(f[4]):X}<br>"
            f"XY {float(f[5]):.3f} µT/LSB (±{rxy / 1000:.1f} mT), "
            f"Z {float(f[6]):.3f} µT/LSB (±{rz / 1000:.1f} mT)")
        rng = [rxy, rxy, rz, math.sqrt(2 * rxy ** 2 + rz ** 2)]
        for i, lines in enumerate(self.range_lines):
            for line, sign in lines:
                line.setValue(sign * rng[i] / 1000)
        self.set_combo(g, r, o, fl)

    # ---------- loop de GUI
    def tick(self):
        while True:
            try:
                kind, payload = self.reader.msg_q.get_nowait()
            except queue.Empty:
                break
            if kind == "C":
                self.on_config(payload)
            else:
                self.log.appendPlainText(payload)

        latest = None
        while True:
            try:
                d = self.reader.data_q.get_nowait()
            except queue.Empty:
                break
            t_us, x, y, z, temp, rx, ry, rz = d
            if self.last_us is not None and t_us < self.last_us:
                self.wrap += 1 << 32
            self.last_us = t_us
            t_abs = t_us + self.wrap
            if self.t0_us is None:
                self.t0_us = t_abs
            ts = (t_abs - self.t0_us) / 1e6
            b = math.sqrt(x * x + y * y + z * z)
            vals = (x / 1000, y / 1000, z / 1000, b / 1000)
            self.t.append(ts)
            for i, v in enumerate(vals):
                self.v[i].append(v)
                self.vmin[i] = min(self.vmin[i], v)
                self.vmax[i] = max(self.vmax[i], v)
            self.temp = temp
            self.rate_count += 1
            latest = vals
            if self.step is not None:
                self.step_sample(ts, vals)
            if self.csv_writer:
                self.csv_writer.writerow([f"{ts:.6f}", x, y, z, f"{b:.1f}", temp, rx, ry, rz])

        now = time.time()
        if now - self.rate_t >= 1.0:
            self.rate = self.rate_count / (now - self.rate_t)
            self.rate_count, self.rate_t = 0, now

        if latest is not None:
            for r in range(4):
                pk = max(abs(self.vmin[r]), abs(self.vmax[r]))
                cells = (latest[r], self.vmin[r], self.vmax[r], pk)
                for c, val in enumerate(cells):
                    item = self.table.item(r, c)
                    item.setText(f"{val:+.3f}" if c < 3 else f"{val:.3f}")
                sat = pk * 1000 >= B_SAT_UT
                self.table.item(r, 3).setForeground(
                    pg.mkColor("#d00") if sat else self.table.palette().text().color())

        self.lbl_info.setText(f"Tasa: {self.rate:.0f} Hz    Temp: {self.temp:.1f} °C")
        if self.step is not None:
            self.update_step_label()

        rec = self.current_recommendation()
        if rec is None and math.isfinite(self.vmax[0]):
            self.lbl_rec.setText("<b style='color:#d00'>Ninguna config cubre el pico × margen."
                                 " Probable saturación (&gt;50 mT): alejar el imán.</b>")
        elif rec:
            _, g, r, rxy, rz = rec
            sxy, sz, _, _ = ranges_for(g, r)
            self.lbl_rec.setText(f"GAIN_SEL={g}, RES={r}<br>XY {sxy:.3f} µT/LSB "
                                 f"(±{rxy / 1000:.1f} mT)<br>Z {sz:.3f} µT/LSB (±{rz / 1000:.1f} mT)")

        if not self.paused and self.t:
            t = np.fromiter(self.t, float)
            i0 = np.searchsorted(t, t[-1] - self.window_s)
            for i, c in enumerate(self.curves):
                c.setData(t[i0:], np.fromiter(self.v[i], float)[i0:])

    def closeEvent(self, ev):
        if self.step is not None:
            self.btn_step.setChecked(False)   # guarda el paso en curso
        self.toggle_record(False)
        self.reader.close()
        ev.accept()


def pick_port():
    ports = list(serial.tools.list_ports.comports())
    usb = [p for p in ports if "USB" in p.device or "ACM" in p.device or "COM" in p.device]
    cands = usb or ports
    if not cands:
        sys.exit("No se encontró ningún puerto serial. Usa --port.")
    if len(cands) > 1:
        print("Varios puertos encontrados, usando el primero:", [p.device for p in cands])
    return cands[0].device


def main():
    ap = argparse.ArgumentParser(description="Visualizador MLX90393")
    ap.add_argument("--port", help="p.ej. /dev/ttyUSB0 o COM3 (auto si se omite)")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--window", type=float, default=10.0, help="ventana visible [s]")
    args = ap.parse_args()

    port = args.port or pick_port()
    print(f"Conectando a {port} @ {args.baud}")
    reader = SerialReader(port, args.baud)
    reader.start()

    app = QtWidgets.QApplication(sys.argv)
    win = Viewer(reader, args.window)
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
