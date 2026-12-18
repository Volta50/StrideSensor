#!/usr/bin/env python3
"""
viewer.py — Visor en tiempo real para firmware/StrideSensor y firmware/StrideSensorC3 (1 a 5 MLX90393).

  - Grafica Bx, By, Bz [mT] de todos los sensores, con líneas del rango de la config.
  - Zoom: "Ventana" fija los segundos visibles; la rueda del ratón hace zoom en Y
    ("Auto Y" lo restablece). Con "Pausa" se congela la gráfica y se puede hacer zoom
    y desplazar libremente en X e Y (rueda / arrastrar; clic derecho para más opciones).
  - Cambia GAIN / RES / OSR / DIG_FILT.
  - Estado por sensor: OK / SAT (saturado) / ERR con el status byte decodificado.
  - "Grabar CSV": guarda cada muestra en capturas/ (formato en el README principal).
  - Registro de mensajes del ESP32 (y de errores de lectura con los datos crudos)
    con botón para copiarlo al portapapeles.

Uso:
    pip install -r requirements.txt
    python viewer.py                 # autodetecta el puerto
    python viewer.py --port COM5
"""

import argparse
import bisect
import json
import math
import queue
import threading
import time
from collections import deque
from pathlib import Path

import pyqtgraph as pg
import serial
import serial.tools.list_ports
from pyqtgraph.Qt import QtCore, QtGui, QtWidgets

from registro import RecordButton, Recording

# ------------------------------ Datasheet ------------------------------------
# Tabla 17 (HALLCONF=0xC, 25 °C): µT/LSB con RES=0; con RES=n se multiplica por 2^n
SENS_XY = [0.751, 0.601, 0.451, 0.376, 0.300, 0.250, 0.200, 0.150]
SENS_Z = [1.210, 0.968, 0.726, 0.605, 0.484, 0.403, 0.323, 0.242]
LIMIT = [32767, 32767, 22000, 11000]       # tabla 21: máximo |LSB| por RES (TCMP_EN=0)
STATUS_BITS = [(0x80, "BURST"), (0x40, "WOC"), (0x20, "SM"), (0x10, "ERROR"),
               (0x08, "SED"), (0x04, "RS")]
COLORS = ["#e6194b", "#3cb44b", "#4363d8", "#f58231", "#911eb4"]   # sensores que no están en el config
CONFIG = Path(__file__).resolve().parent / "pie_config.json"
WINDOW_S = 10.0                            # ventana inicial [s]
WINDOW_MAX_S = 60.0


def allowed(osr, filt):
    """Datasheet 16.2.5: combinaciones prohibidas con HALLCONF=0xC."""
    return not ((osr == 0 and filt < 2) or (osr == 1 and filt == 0))


def signed(raw, res):
    """Palabra cruda de 16 bits -> LSB con signo (tabla 21, TCMP_EN=0)."""
    if res == 2:
        return raw - 32768
    if res == 3:
        return raw - 16384
    return raw - 65536 if raw >= 32768 else raw


def status_text(st):
    if st < 0:
        return "sin respuesta I2C"
    names = [n for bit, n in STATUS_BITS if st & bit]
    return f"0x{st:02X} [{' '.join(names) or '-'}]"


def sensor_id(s):
    """'1:c' / '1:0C' -> '1:0C' (mismo formato que la línea S del firmware)."""
    bus, addr = s.strip().split(":")
    return f"{int(bus)}:{int(addr, 16):02X}"


def sensor_map(path=CONFIG):
    """{'<bus>:<addr>': (nombre, color)} de los puntos de pie_config.json ({} si no existe)."""
    try:
        pts = json.loads(Path(path).read_text(encoding="utf-8"))["puntos"]
        return {sensor_id(p["id"]): (p["nombre"], p.get("color")) for p in pts}
    except (OSError, KeyError, ValueError):
        return {}


def sensor_label(i, sid, smap):
    """Nombre y color del i-ésimo sensor detectado: los del config, o S<i+1> y un color por defecto."""
    name, color = smap.get(sid, (None, None))
    return name or f"S{i + 1}", color or COLORS[i % len(COLORS)]


def tconv_ms(osr, filt):
    axis = 67 + 64 * 2 ** osr * (2 + 2 ** filt)
    return (220 + 360 + 3 * axis + 259 + 100) / 1000   # valores típicos


# ------------------------------ Serial ---------------------------------------
LOG_DIR = Path(__file__).resolve().parent / "logs"


SILENCE_S = 2.5        # el firmware siempre habla al menos cada 2 s: más silencio que esto tras abrir = fallo
VALID_START = (b"D,", b"S,", b"C,", b"W,", b"#")


def open_port(port):
    """Abre a 921600 y fuerza el baud: el driver solo lo manda al adaptador si cambia, y un CP2102
    recién enchufado puede haberse quedado con otro."""
    ser = serial.Serial(port, 921600, timeout=0.1)
    ser.baudrate = 115200
    ser.baudrate = 921600
    ser.reset_input_buffer()
    return ser


class Reader(threading.Thread):
    """Lee el serial y guarda TODO lo recibido/enviado en logs/sesion_<fecha>.log.

    Al abrir fuerza el baud (115200 y vuelta a 921600): si el puerto se abre justo al enchufar el USB,
    el CP2102 puede quedarse con otro baud y entregar basura (o nada) aunque la ESP transmita bien.
    Si aun así tras abrir no llega NINGUNA línea válida (D, S, C, #, W) en SILENCE_S, se recupera solo:
      1) reabre el puerto (vuelve a configurar el CP2102);
      2) si sigue mudo, reinicia la ESP por RTS -> EN (como pulsar EN/RST): arregla la ESP que no
         arranca al darle corriente;
      3) si aun así no llega nada, avisa (cable, alimentación, firmware).
    Si el puerto desaparece (cable, o la C3 al reiniciarse) intenta reabrirlo durante 5 s."""

    def __init__(self, port):
        super().__init__(daemon=True)
        self.port = port
        self.ser = open_port(port)
        self.lines = queue.Queue()
        LOG_DIR.mkdir(exist_ok=True)
        self.log_path = LOG_DIR / f"sesion_{time.strftime('%Y%m%d_%H%M%S')}.log"
        self.log_file = open(self.log_path, "w", encoding="utf-8", buffering=1)
        self.log_lock = threading.Lock()
        self.ser_lock = threading.Lock()      # send() (hilo de la GUI) frente a reabrir el puerto
        self.recording = Recording()          # grabación en CSV (botón "Grabar CSV", registro.py)
        self.write_log("#", f"puerto {port}")

    def write_log(self, prefix, text):
        with self.log_lock:
            self.log_file.write(f"{time.time():.3f} {prefix} {text}\n")

    def note(self, text):
        """Mensaje propio del visor: va al log y a la ventana de mensajes (como una línea # del firmware)."""
        self.write_log("#", text)
        self.lines.put("#" + text)

    def reopen(self):
        """Abre el puerto de nuevo (antes de cerrar el viejo, para no soltar DTR/RTS)."""
        new = open_port(self.port)
        with self.ser_lock:
            old, self.ser = self.ser, new
        try:
            old.close()
        except (OSError, serial.SerialException):
            pass

    def reset_esp(self):
        """Reinicio por hardware como esptool: RTS -> EN bajo con DTR (GPIO0) suelto, luego soltar EN."""
        with self.ser_lock:
            self.ser.dtr = False
            self.ser.rts = True
            time.sleep(0.12)
            self.ser.rts = False

    def recover(self, step):
        try:
            if step == 0:
                self.note(f"ninguna línea válida {SILENCE_S} s tras abrir {self.port} (nada o basura): reabriendo el puerto")
                self.reopen()
            elif step == 1:
                self.note("sigue sin líneas válidas: reiniciando la ESP por RTS -> EN (como pulsar EN)")
                self.reset_esp()
            elif step == 2:
                self.note("ERR la ESP no responde ni tras reiniciarla: revisar cable USB, alimentación "
                          "y que tenga el firmware StrideSensor (o pulsar EN y luego 'cfg')")
        except (OSError, serial.SerialException) as e:
            self.note(f"recuperación: {e}")

    def reconnect(self, err):
        """El puerto falló (cable o reinicio de la C3): reintenta abrirlo durante 5 s."""
        self.note(f"Error serial: {err}; reintentando abrir {self.port}…")
        t = time.time()
        while time.time() - t < 5:
            time.sleep(0.25)
            try:
                self.reopen()
                self.note(f"{self.port} reabierto")
                return True
            except (OSError, serial.SerialException):
                pass
        self.note(f"ERR no se pudo reabrir {self.port}: cerrar el visor y volver a abrirlo")
        return False

    def run(self):
        buf = b""
        got_data, t_wait, step = False, time.time(), 0   # recuperación mientras no llegue nada
        while True:
            try:
                ser = self.ser
                chunk = ser.read(ser.in_waiting or 1)
            except (OSError, serial.SerialException) as e:
                if not self.reconnect(e):
                    return
                t_wait = time.time()
                continue
            if not got_data and any(l.strip().startswith(VALID_START) for l in (buf + chunk).split(b"\n")[:-1]):
                if step:
                    how = {1: "al reabrir el puerto", 2: "tras reiniciar la ESP"}.get(step, "tarde")
                    self.note(f"llegan datos: recuperado {how}")
                got_data = True
            if not got_data and step < 3 and time.time() - t_wait > SILENCE_S + 1.5 * step:
                self.recover(step)
                step += 1
                t_wait = time.time()
                if step == 2:                          # tras reiniciar: pedir sensores y config
                    threading.Timer(1.5, lambda: self.send("cfg")).start()
            buf += chunk
            *done, buf = buf.split(b"\n")
            for raw in done:
                line = raw.decode(errors="replace").strip()
                if line:
                    self.write_log("<", line)
                    self.recording.feed(line)
                    self.lines.put(line)

    def send(self, text):
        self.write_log(">", text.strip())
        try:
            with self.ser_lock:
                self.ser.write((text.strip() + "\n").encode())
        except (OSError, serial.SerialException) as e:
            self.write_log("#", f"no se pudo enviar '{text.strip()}': {e}")


# ------------------------------ GUI ------------------------------------------
class Viewer(QtWidgets.QMainWindow):
    def __init__(self, reader):
        super().__init__()
        self.reader = reader
        self.setWindowTitle("StrideSensor — MLX90393")
        self.resize(1400, 850)

        self.sensors = []                  # ["0:0C", ...]
        self.labels = []                   # (nombre, color) por sensor, de pie_config.json
        self.cfg = (0, 2, 0, 2)            # gain, res, osr, filt
        self.t0 = None
        self.wrap = self.last_us = 0
        self.last = []                     # por sensor: (Bx, By, Bz, estado)
        self.last_err_log = {}
        self.err_count = {}
        self.rate = RateMeter()
        self.rate_t = time.time()

        # ---- gráficas
        glw = pg.GraphicsLayoutWidget()
        self.plots, self.range_lines = [], []
        for k, name in enumerate(["Bx", "By", "Bz"]):
            p = glw.addPlot(row=k, col=0)
            p.setLabel("left", name, "mT")
            p.showGrid(x=True, y=True, alpha=0.3)
            p.setMouseEnabled(x=False, y=True)       # X la controla "Ventana" (salvo en pausa)
            p.setClipToView(True)
            p.setDownsampling(auto=True, mode="peak")
            if k:
                p.setXLink(self.plots[0])
            lines = [p.addLine(y=0, pen=pg.mkPen("#888", style=QtCore.Qt.PenStyle.DashLine))
                     for _ in range(2)]
            self.plots.append(p)
            self.range_lines.append(lines)
        self.plots[2].setLabel("bottom", "t", "s")
        self.curves, self.data = [], []

        # ---- panel
        panel = QtWidgets.QWidget()
        pl = QtWidgets.QVBoxLayout(panel)

        self.table = QtWidgets.QTableWidget(0, 7)
        self.table.setHorizontalHeaderLabels(
            ["Sensor", "Bus:dir", "Bx [mT]", "By [mT]", "Bz [mT]", "|B| [mT]", "Estado"])
        self.table.horizontalHeader().setStretchLastSection(True)
        self.table.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.ResizeMode.ResizeToContents)
        self.table.verticalHeader().hide()
        self.table.setMaximumHeight(150)
        pl.addWidget(self.table)

        zoom = QtWidgets.QGroupBox("Zoom")
        zl = QtWidgets.QHBoxLayout(zoom)
        zl.addWidget(QtWidgets.QLabel("Ventana"))
        self.spin_win = QtWidgets.QDoubleSpinBox(suffix=" s", decimals=1, singleStep=0.5)
        self.spin_win.setRange(0.2, WINDOW_MAX_S)
        self.spin_win.setValue(WINDOW_S)
        zl.addWidget(self.spin_win)
        b_auto = QtWidgets.QPushButton("Auto Y")
        b_auto.setToolTip("Rueda del ratón sobre la gráfica = zoom en Y; esto lo restablece")
        b_auto.clicked.connect(self.auto_y)
        zl.addWidget(b_auto)
        self.chk_pause = QtWidgets.QCheckBox("Pausa")
        self.chk_pause.setToolTip("Congela la gráfica para hacer zoom libre en X e Y (los datos se siguen guardando)")
        self.chk_pause.toggled.connect(self.set_paused)
        zl.addWidget(self.chk_pause)
        pl.addWidget(zoom)
        self.lbl_rate = QtWidgets.QLabel("Fs —")
        self.lbl_rate.setToolTip("Frecuencia de muestreo medida con el reloj de la ESP (t_us de cada línea D), "
                                 "no con la llegada al PC. Hueco = intervalo > 1.5 × la mediana.")
        pl.addWidget(self.lbl_rate)
        pl.addWidget(RecordButton(self.reader, self.note, {k: v[0] for k, v in sensor_map().items()}))

        box = QtWidgets.QGroupBox("Configuración")
        form = QtWidgets.QFormLayout(box)
        self.combos = []
        for name, n in (("GAIN_SEL", 8), ("RES", 4), ("OSR", 4), ("DIG_FILT", 8)):
            cb = QtWidgets.QComboBox()
            cb.addItems([str(i) for i in range(n)])
            cb.currentIndexChanged.connect(self.update_preview)
            form.addRow(name, cb)
            self.combos.append(cb)
        self.lbl_preview = QtWidgets.QLabel()
        form.addRow(self.lbl_preview)
        btn = QtWidgets.QPushButton("Aplicar")
        btn.clicked.connect(self.apply_cfg)
        form.addRow(btn)
        pl.addWidget(box)

        pl.addWidget(QtWidgets.QLabel("Mensajes del ESP32"))
        self.log = QtWidgets.QPlainTextEdit(readOnly=True)
        self.log.setMaximumBlockCount(20000)
        pl.addWidget(self.log, 1)
        row = QtWidgets.QHBoxLayout()
        b_copy = QtWidgets.QPushButton("Copiar")
        b_copy.clicked.connect(self.copy_log)
        b_folder = QtWidgets.QPushButton("Abrir carpeta de logs")
        b_folder.clicked.connect(lambda: QtGui.QDesktopServices.openUrl(
            QtCore.QUrl.fromLocalFile(str(self.reader.log_path.parent))))
        row.addWidget(b_folder)
        b_clear = QtWidgets.QPushButton("Limpiar")
        b_clear.clicked.connect(self.log.clear)
        row.addWidget(b_copy)
        row.addWidget(b_clear)
        pl.addLayout(row)

        self.cmd = QtWidgets.QLineEdit(placeholderText="Comando: set g r o f | cfg | scan | regs")
        self.cmd.returnPressed.connect(self.send_cmd)
        pl.addWidget(self.cmd)

        split = QtWidgets.QSplitter()
        split.addWidget(glw)
        split.addWidget(panel)
        split.setStretchFactor(0, 3)
        split.setStretchFactor(1, 1)
        self.setCentralWidget(split)

        self.set_combos(self.cfg)
        self.timer = QtCore.QTimer(timeout=self.tick)
        self.timer.start(33)
        QtCore.QTimer.singleShot(500, lambda: self.reader.send("cfg"))
        self.note(f"guardando todo el serial en {self.reader.log_path}")

    # ---------- utilidades
    def copy_log(self):
        """Copia todo el registro visible + la ruta del log completo en disco."""
        text = self.log.toPlainText()
        text += f"\n\n[log completo (todas las líneas del serial): {self.reader.log_path}]\n"
        QtWidgets.QApplication.clipboard().setText(text)
        n = self.log.blockCount()
        self.note(f"copiadas {n} líneas al portapapeles")

    def auto_y(self):
        for p in self.plots:
            p.enableAutoRange(axis="y")

    def set_paused(self, paused):
        for p in self.plots:
            p.setMouseEnabled(x=paused, y=True)

    def note(self, text):
        self.log.appendPlainText(f"{time.strftime('%H:%M:%S')}  {text}")

    def set_combos(self, cfg):
        for cb, v in zip(self.combos, cfg):
            cb.blockSignals(True)
            cb.setCurrentIndex(v)
            cb.blockSignals(False)
        self.update_preview()

    def update_preview(self):
        g, r, o, f = (cb.currentIndex() for cb in self.combos)
        sxy, sz = SENS_XY[g] * 2 ** r, SENS_Z[g] * 2 ** r
        txt = (f"XY {sxy:.3f} µT/LSB, ±{sxy * LIMIT[r] / 1000:.1f} mT<br>"
               f"Z {sz:.3f} µT/LSB, ±{sz * LIMIT[r] / 1000:.1f} mT<br>"
               f"conversión ≈ {tconv_ms(o, f):.2f} ms")
        if not allowed(o, f):
            txt += "<br><b style='color:#d00'>OSR/FILT no permitido</b>"
        self.lbl_preview.setText(txt)

    def apply_cfg(self):
        self.reader.send("set " + " ".join(str(cb.currentIndex()) for cb in self.combos))

    def send_cmd(self):
        text = self.cmd.text().strip()
        if text:
            self.note(f"> {text}")
            self.reader.send(text)
        self.cmd.clear()

    # ---------- protocolo
    def on_sensors(self, fields):
        self.sensors = [sensor_id(s) for s in fields[2:]]   # S,<n>,<bus>:<addr>,...
        self.labels = labels = [sensor_label(i, s, sensor_map()) for i, s in enumerate(self.sensors)]
        for p in self.plots:
            for c in p.listDataItems():
                p.removeItem(c)
        self.curves = [[p.plot(pen=pg.mkPen(color, width=1.5), name=name,
                               connect="finite") for p in self.plots]
                       for name, color in labels]
        self.data = [[deque(maxlen=100000) for _ in range(4)] for _ in self.sensors]   # t, x, y, z
        self.last = [(math.nan, math.nan, math.nan, "—") for _ in self.sensors]
        self.table.setRowCount(len(self.sensors))
        for i, addr in enumerate(self.sensors):
            for c in range(2, 7):
                self.table.setItem(i, c, QtWidgets.QTableWidgetItem(""))
            self.table.setItem(i, 0, QtWidgets.QTableWidgetItem(labels[i][0]))
            self.table.item(i, 0).setForeground(pg.mkColor(labels[i][1]))
            bus, a = addr.split(":")
            self.table.setItem(i, 1, QtWidgets.QTableWidgetItem(f"bus{bus} 0x{a}"))
        self.t0 = None
        self.note(f"{len(self.sensors)} sensor(es): "
                  + (", ".join(f"{n}={s}" for (n, _), s in zip(labels, self.sensors)) or "ninguno"))

    def on_config(self, fields):
        g, r, o, f = (int(v) for v in fields[1:5])
        self.cfg = (g, r, o, f)
        self.set_combos(self.cfg)
        sxy, sz = SENS_XY[g] * 2 ** r, SENS_Z[g] * 2 ** r
        for k, rng in enumerate([sxy, sxy, sz]):
            for sign, line in zip((1, -1), self.range_lines[k]):
                line.setValue(sign * rng * LIMIT[r] / 1000)
        self.note(f"config: gain={g} res={r} osr={o} filt={f} tconv={fields[5]} us")

    def on_data(self, fields):
        n = len(self.sensors)
        if len(fields) != 2 + 6 * n:
            return
        g, r, _, _ = self.cfg
        sens = (SENS_XY[g] * 2 ** r / 1000, SENS_XY[g] * 2 ** r / 1000, SENS_Z[g] * 2 ** r / 1000)
        t_us = int(fields[1])
        if self.t0 is None:
            self.t0, self.wrap, self.last_us = t_us, 0, t_us
        if t_us < self.last_us:                       # micros() da la vuelta cada ~71 min
            self.wrap += 1 << 32
        self.last_us = t_us
        t = (t_us + self.wrap - self.t0) / 1e6
        self.rate.add(t_us)

        for i in range(n):
            sm, rm, *raw = (int(v) for v in fields[2 + 6 * i: 8 + 6 * i])
            lsb = [signed(v, r) for v in raw[1:]]
            d = self.data[i]
            d[0].append(t)
            state = "OK"
            if sm < 0 or sm & 0x10:
                state = f"ERR SM {status_text(sm)}"
            elif rm < 0 or rm & 0x10:
                state = f"ERR RM {status_text(rm)}"
            if state != "OK":
                for k in range(3):
                    d[k + 1].append(math.nan)
                self.log_error(i, f"{state}  crudo T={raw[0]} X={raw[1]} Y={raw[2]} Z={raw[3]}")
            else:
                for k in range(3):
                    d[k + 1].append(lsb[k] * sens[k])
                if any(abs(v) >= 0.98 * LIMIT[r] for v in lsb):
                    state = "SAT"
            self.last[i] = (d[1][-1], d[2][-1], d[3][-1], state)

    def log_error(self, i, text):
        """Como mucho una línea por segundo y sensor, con el número de errores acumulados."""
        self.err_count[i] = self.err_count.get(i, 0) + 1
        now = time.time()
        if now - self.last_err_log.get(i, 0) >= 1.0:
            self.note(f"{self.labels[i][0]} {text}  ({self.err_count[i]} errores)")
            self.last_err_log[i] = now
            self.err_count[i] = 0

    # ---------- bucle de la GUI
    def tick(self):
        try:
            while True:
                line = self.reader.lines.get_nowait()
                fields = line.split(",")
                try:
                    if line.startswith("D,"):
                        self.on_data(fields)
                    elif line.startswith("S,"):
                        self.on_sensors(fields)
                    elif line.startswith("C,"):
                        self.on_config(fields)
                    else:
                        self.note(line.lstrip("#"))
                except (ValueError, IndexError):
                    self.note(f"línea no válida: {line}")
        except queue.Empty:
            pass

        paused = self.chk_pause.isChecked()
        win = self.spin_win.value()
        t_end = None
        for i, d in enumerate(self.data):
            if not d[0]:
                continue
            if not paused:
                t = list(d[0])
                start = bisect.bisect_left(t, t[-1] - win)
                for k in range(3):
                    self.curves[i][k].setData(t[start:], list(d[k + 1])[start:])
                t_end = t[-1] if t_end is None else max(t_end, t[-1])
            bx, by, bz, state = self.last[i]
            for c, v in enumerate((bx, by, bz, math.sqrt(bx * bx + by * by + bz * bz)), start=2):
                self.table.item(i, c).setText(f"{v:.2f}")
            item = self.table.item(i, 6)
            item.setText(state)
            item.setForeground(pg.mkColor("#3a3" if state == "OK" else "#d00"))
        if t_end is not None:
            self.plots[0].setXRange(t_end - win, t_end, padding=0)   # las demás están enlazadas

        now = time.time()
        if now - self.rate_t >= 1.0:
            self.rate_t = now
            self.lbl_rate.setText(self.rate.text())


class RateMeter:
    """Frecuencia de muestreo REAL, medida con el t_us que pone la ESP en cada línea D.

    No depende de cuándo llegan las líneas al PC (por WiFi llegan en lotes). Un hueco es un
    intervalo de más de 1.5 veces la mediana: líneas perdidas en el camino o el firmware
    ocupado en otra cosa (recuperar un bus, atender un comando...).
    """

    def __init__(self, span_s=2.0):
        self.span = span_s * 1e6
        self.t = deque()
        self.last = self.wrap = 0

    def add(self, t_us):
        if self.t and t_us < self.last:
            if self.last - t_us > 1 << 31:            # micros() dio la vuelta (~71 min)
                self.wrap += 1 << 32
            else:                                     # la ESP se reinició
                self.t.clear()
                self.wrap = 0
        self.last = t_us
        self.t.append(t_us + self.wrap)
        while self.t[-1] - self.t[0] > self.span:
            self.t.popleft()

    def stats(self):
        """(fs [Hz], periodo mediano [ms], desviación [ms], máx [ms], % huecos) o None."""
        if len(self.t) < 3:
            return None
        ts = list(self.t)
        dt = [b - a for a, b in zip(ts, ts[1:])]
        med = sorted(dt)[len(dt) // 2] or 1
        mean = sum(dt) / len(dt)
        sd = math.sqrt(sum((d - mean) ** 2 for d in dt) / len(dt))
        missing = sum(round(d / med) - 1 for d in dt if d > 1.5 * med)
        fs = 1e6 * len(dt) / (ts[-1] - ts[0])
        return fs, med / 1e3, sd / 1e3, max(dt) / 1e3, 100 * missing / (len(dt) + missing)

    def text(self, short=False):
        s = self.stats()
        if s is None:
            return "Fs —"
        fs, med, sd, mx, gaps = s
        if short:
            return f"Fs {fs:.0f} Hz"
        return f"Fs real {fs:.1f} Hz · Δt {med:.2f} ± {sd:.2f} ms (máx {mx:.1f}) · huecos {gaps:.1f} %"


def find_port(wait_s=5.0):
    """Primer adaptador USB-serie (los que tienen VID: CP210x, CH340, USB nativo de la C3…).
    Nunca elige un puerto serie de la placa base (/dev/ttyS*, COM1), que existe siempre y no
    recibe nada. Si todavía no hay ninguno (se acaba de enchufar), espera hasta wait_s."""
    t = time.time()
    while True:
        usb = [p for p in serial.tools.list_ports.comports() if p.vid is not None]
        pref = [p for p in usb if any(k in (p.description or "") for k in ("CP210", "CH340", "CH910", "UART"))]
        if pref or usb:
            return (pref or usb)[0].device
        if time.time() - t > wait_s:
            return None
        time.sleep(0.25)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port")
    args = ap.parse_args()
    port = args.port or find_port()
    if not port:
        raise SystemExit("No se encontró puerto serial; usar --port")
    reader = Reader(port)
    reader.start()
    app = QtWidgets.QApplication([])
    win = Viewer(reader)
    win.show()
    app.exec()


if __name__ == "__main__":
    main()
