#!/usr/bin/env python3
"""
viewer.py — Visor en tiempo real para firmware/StrideSensor (1 a 4 MLX90393).

  - Grafica Bx, By, Bz [mT] de todos los sensores, con líneas del rango de la config.
  - Cambia GAIN / RES / OSR / DIG_FILT.
  - Estado por sensor: OK / SAT (saturado) / ERR con el status byte decodificado.
  - Registro de mensajes del ESP32 (y de errores de lectura con los datos crudos)
    con botón para copiarlo al portapapeles.

Uso:
    pip install -r requirements.txt
    python viewer.py                 # autodetecta el puerto
    python viewer.py --port COM5
"""

import argparse
import bisect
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

# ------------------------------ Datasheet ------------------------------------
# Tabla 17 (HALLCONF=0xC, 25 °C): µT/LSB con RES=0; con RES=n se multiplica por 2^n
SENS_XY = [0.751, 0.601, 0.451, 0.376, 0.300, 0.250, 0.200, 0.150]
SENS_Z = [1.210, 0.968, 0.726, 0.605, 0.484, 0.403, 0.323, 0.242]
LIMIT = [32767, 32767, 22000, 11000]       # tabla 21: máximo |LSB| por RES (TCMP_EN=0)
STATUS_BITS = [(0x80, "BURST"), (0x40, "WOC"), (0x20, "SM"), (0x10, "ERROR"),
               (0x08, "SED"), (0x04, "RS")]
COLORS = ["#e6194b", "#3cb44b", "#4363d8", "#f58231"]
WINDOW_S = 10.0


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


def tconv_ms(osr, filt):
    axis = 67 + 64 * 2 ** osr * (2 + 2 ** filt)
    return (220 + 360 + 3 * axis + 259 + 100) / 1000   # valores típicos


# ------------------------------ Serial ---------------------------------------
LOG_DIR = Path(__file__).resolve().parent / "logs"


class Reader(threading.Thread):
    """Lee el serial y guarda TODO lo recibido/enviado en logs/sesion_<fecha>.log."""

    def __init__(self, port):
        super().__init__(daemon=True)
        self.ser = serial.Serial(port, 921600, timeout=0.1)
        self.lines = queue.Queue()
        LOG_DIR.mkdir(exist_ok=True)
        self.log_path = LOG_DIR / f"sesion_{time.strftime('%Y%m%d_%H%M%S')}.log"
        self.log_file = open(self.log_path, "w", encoding="utf-8", buffering=1)
        self.log_lock = threading.Lock()

    def write_log(self, prefix, text):
        with self.log_lock:
            self.log_file.write(f"{time.time():.3f} {prefix} {text}\n")

    def run(self):
        buf = b""
        while True:
            try:
                buf += self.ser.read(self.ser.in_waiting or 1)
            except serial.SerialException as e:
                self.lines.put(f"#Error serial: {e}")
                return
            *done, buf = buf.split(b"\n")
            for raw in done:
                line = raw.decode(errors="replace").strip()
                if line:
                    self.write_log("<", line)
                    self.lines.put(line)

    def send(self, text):
        self.write_log(">", text.strip())
        self.ser.write((text.strip() + "\n").encode())


# ------------------------------ GUI ------------------------------------------
class Viewer(QtWidgets.QMainWindow):
    def __init__(self, reader):
        super().__init__()
        self.reader = reader
        self.setWindowTitle("StrideSensor — MLX90393")
        self.resize(1400, 850)

        self.sensors = []                  # ["0:0C", ...]
        self.cfg = (0, 2, 0, 2)            # gain, res, osr, filt
        self.t0 = None
        self.wrap = self.last_us = 0
        self.last = []                     # por sensor: (Bx, By, Bz, estado)
        self.last_err_log = {}
        self.err_count = {}
        self.frames, self.rate_t, self.rate = 0, time.time(), 0.0

        # ---- gráficas
        glw = pg.GraphicsLayoutWidget()
        self.plots, self.range_lines = [], []
        for k, name in enumerate(["Bx", "By", "Bz"]):
            p = glw.addPlot(row=k, col=0)
            p.setLabel("left", name, "mT")
            p.showGrid(x=True, y=True, alpha=0.3)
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

        self.table = QtWidgets.QTableWidget(0, 5)
        self.table.setHorizontalHeaderLabels(["Sensor", "Bus:dir", "Bz [mT]", "|B| [mT]", "Estado"])
        self.table.horizontalHeader().setStretchLastSection(True)
        self.table.setMaximumHeight(150)
        pl.addWidget(self.table)
        self.lbl_rate = QtWidgets.QLabel("—")
        pl.addWidget(self.lbl_rate)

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
        self.sensors = fields[2:]           # S,<n>,<bus>:<addr>,...
        for p in self.plots:
            for c in p.listDataItems():
                p.removeItem(c)
        self.curves = [[p.plot(pen=pg.mkPen(COLORS[i], width=1.5), name=f"S{i + 1}",
                               connect="finite") for p in self.plots]
                       for i in range(len(self.sensors))]
        self.data = [[deque(maxlen=20000) for _ in range(4)] for _ in self.sensors]   # t, x, y, z
        self.last = [(math.nan, math.nan, math.nan, "—") for _ in self.sensors]
        self.table.setRowCount(len(self.sensors))
        for i, addr in enumerate(self.sensors):
            self.table.setItem(i, 0, QtWidgets.QTableWidgetItem(f"S{i + 1}"))
            self.table.item(i, 0).setForeground(pg.mkColor(COLORS[i]))
            bus, a = addr.split(":")
            self.table.setItem(i, 1, QtWidgets.QTableWidgetItem(f"bus{bus} 0x{a}"))
        self.t0 = None
        self.note(f"{len(self.sensors)} sensor(es): {', '.join(self.sensors) or 'ninguno'}")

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
        self.frames += 1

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
            self.note(f"S{i + 1} {text}  ({self.err_count[i]} errores)")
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

        for i, d in enumerate(self.data):
            if not d[0]:
                continue
            t = list(d[0])
            start = bisect.bisect_left(t, t[-1] - WINDOW_S)
            for k in range(3):
                self.curves[i][k].setData(t[start:], list(d[k + 1])[start:])
            bx, by, bz, state = self.last[i]
            self.table.setItem(i, 2, QtWidgets.QTableWidgetItem(f"{bz:.2f}"))
            self.table.setItem(i, 3, QtWidgets.QTableWidgetItem(f"{math.sqrt(bx * bx + by * by + bz * bz):.2f}"))
            item = QtWidgets.QTableWidgetItem(state)
            item.setForeground(pg.mkColor("#3a3" if state == "OK" else "#d00"))
            self.table.setItem(i, 4, item)

        now = time.time()
        if now - self.rate_t >= 1.0:
            self.rate = self.frames / (now - self.rate_t)
            self.frames, self.rate_t = 0, now
            self.lbl_rate.setText(f"{self.rate:.0f} muestras/s por sensor")


def find_port():
    ports = list(serial.tools.list_ports.comports())
    for p in ports:
        if any(k in (p.description or "") for k in ("CP210", "CH340", "CH910", "USB", "UART")):
            return p.device
    return ports[0].device if ports else None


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
