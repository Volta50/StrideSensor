#!/usr/bin/env python3
"""
quad_viewer.py — Visor en tiempo real de 4 MLX90393 (firmware MLX90393_Quad.ino)
con énfasis en el eje Z.

  - Bz de los 4 sensores superpuesto o por separado, eje de tiempo deslizante.
  - Tarjeta por sensor: Bz grande, σ de ruido, temperatura, mín/máx/pico, % de
    lecturas válidas y medidor de saturación (50 mT).
  - Mapa 2x2 de Bz interpolado + centro de presión (con tara) y su estela.
  - Pestaña X/Y (modo XYZ) y espectro de Bz para ver ruido/vibraciones.
  - Tara, pausa, grabación a CSV, cambio de configuración en vivo.
  - --demo genera datos sintéticos (pisadas) para probar sin hardware.

Atajos: Espacio pausa · T tara · Shift+T quitar tara · R grabar · C reiniciar estadísticas
        1..4 cambiar de pestaña

Uso:
    pip install -r requirements.txt
    python quad_viewer.py                    # autodetecta el puerto
    python quad_viewer.py --port COM5
    python quad_viewer.py --demo
    python quad_viewer.py --layout 12/34     # disposición física de los sensores (fila/fila)
"""

import argparse
import csv
import math
import os
import queue
import sys
import threading
import time
import warnings
from collections import deque
from datetime import datetime

import numpy as np
import pyqtgraph as pg
import serial
import serial.tools.list_ports
from pyqtgraph.Qt import QtCore, QtGui, QtWidgets

# ----------------------------- Constantes ------------------------------------
N = 4
NAMES = ["S1", "S2", "S3", "S4"]
COLORS = ["#00e5ff", "#ff4fd8", "#b6ff3b", "#ffb020"]
CX, CY, CZ, CT = range(4)                 # canales por sensor
B_SAT_MT = 50.0                           # inicio de saturación magnética (BSAT)
WARN_MT = 45.0

SENS_XY_RES0 = [0.751, 0.601, 0.451, 0.376, 0.300, 0.250, 0.200, 0.150]
SENS_Z_RES0 = [1.210, 0.968, 0.726, 0.605, 0.484, 0.403, 0.323, 0.242]
RES_LIMIT = [32767, 32767, 22000, 11000]

BG = "#0b0f17"
PANEL = "#121826"
BORDER = "#1f2a3d"
TEXT = "#d6deeb"
MUTED = "#7f8ea8"


def osr_filt_allowed(osr, filt):
    return not ((osr == 0 and filt < 2) or (osr == 1 and filt == 0))


def tconv_us(osr, filt, z_only):
    n_ax = 1 if z_only else 3
    tm = 67 + 64 * (2 ** osr) * (2 + 2 ** filt)
    total = 264 + 432 + n_ax * tm + 259 + 120
    return total * 1.1 + 100


def ranges_for(gain, res):
    sxy = SENS_XY_RES0[gain] * 2 ** res
    sz = SENS_Z_RES0[gain] * 2 ** res
    return sxy, sz, sxy * RES_LIMIT[res], sz * RES_LIMIT[res]


# ----------------------------- Lectura serial --------------------------------
def parse_line(line, data_q, msg_q):
    if line.startswith("Q,"):
        p = line.split(",")
        if len(p) == 3 + 4 * N:
            try:
                data_q.put((int(p[1]), int(p[2]), np.array(p[3:], dtype=float)))
            except ValueError:
                pass
    elif line.startswith("C,"):
        msg_q.put(("C", line.split(",")[1:]))
    elif line.startswith("M,"):
        msg_q.put(("M", line.split(",")[1:]))
    else:
        msg_q.put(("#", line.lstrip("#")))


class SerialReader(threading.Thread):
    def __init__(self, port, baud):
        super().__init__(daemon=True)
        self.label = port
        self.ser = serial.Serial(port, baud, timeout=0.1)
        self.data_q, self.msg_q = queue.Queue(), queue.Queue()
        self.running = True

    def run(self):
        buf = b""
        while self.running:
            try:
                chunk = self.ser.read(self.ser.in_waiting or 1)
            except serial.SerialException as e:
                self.msg_q.put(("#", f"ERR serial: {e}"))
                break
            if not chunk:
                continue
            buf += chunk
            *lines, buf = buf.split(b"\n")
            for raw in lines:
                line = raw.decode(errors="replace").strip()
                if line:
                    parse_line(line, self.data_q, self.msg_q)

    def send(self, text):
        try:
            self.ser.write((text.strip() + "\n").encode())
        except serial.SerialException as e:
            self.msg_q.put(("#", f"ERR serial: {e}"))

    def close(self):
        self.running = False
        time.sleep(0.15)
        self.ser.close()


class DemoReader(threading.Thread):
    """Simula el ESP32: 4 sensores bajo una plantilla, pisadas talón -> punta."""

    def __init__(self):
        super().__init__(daemon=True)
        self.label = "DEMO"
        self.data_q, self.msg_q = queue.Queue(), queue.Queue()
        self.running = True
        self.gain, self.res, self.osr, self.filt = 0, 1, 1, 3
        self.z_only = True
        self.rate = 0
        self.addrs = [0x0C, 0x0D, 0x0C, 0x0D]
        self.base = np.array([[0.4, -0.3, -11.8], [-0.2, 0.5, -9.4],
                              [0.6, 0.1, -14.6], [-0.5, -0.4, -10.9]]) * 1000
        rng = np.random.default_rng()
        self.rng = rng

    def cfg_line(self):
        sxy, sz, rxy, rz = ranges_for(self.gain, self.res)
        tc = tconv_us(self.osr, self.filt, self.z_only)
        return ["C", [str(v) for v in (self.gain, self.res, self.osr, self.filt, 12,
                                       f"{sxy:.3f}", f"{sz:.3f}", f"{rxy:.0f}", f"{rz:.0f}",
                                       int(tc), 0 if self.z_only else 1, self.rate)]]

    def send(self, text):
        p = text.strip().lower().split()
        if not p:
            return
        k, a = p[0], p[1:]
        try:
            if k == "set" and len(a) == 4:
                g, r, o, f = map(int, a)
                if not osr_filt_allowed(o, f):
                    self.msg_q.put(("#", f"ERR OSR={o}/FILT={f} no permitido con HALLCONF=0xC"))
                else:
                    self.gain, self.res, self.osr, self.filt = g, r, o, f
            elif k == "axes" and a:
                self.z_only = a[0] == "z"
            elif k == "rate" and a:
                self.rate = int(a[0])
            elif k == "scan":
                self.msg_q.put(("M", [str(v) for v in self.addrs]))
            elif k in ("gain", "res", "osr", "filt") and a:
                setattr(self, k, int(a[0]))
            elif k == "cfg":
                self.msg_q.put(("M", [str(v) for v in self.addrs]))
            else:
                self.msg_q.put(("#", f"(demo) comando ignorado: {text}"))
                return
        except ValueError:
            self.msg_q.put(("#", f"ERR comando inválido: {text}"))
            return
        self.msg_q.put(tuple(self.cfg_line()))

    def run(self):
        self.msg_q.put(("#", "MLX90393 x4 (2 buses I2C) - DEMO"))
        self.msg_q.put(("M", [str(v) for v in self.addrs]))
        self.msg_q.put(tuple(self.cfg_line()))
        t0 = time.perf_counter()
        t_sim = 0.0
        period, stance = 1.1, 0.68
        # fase de carga de cada sensor dentro del apoyo (talón izq/der, antepié izq/der)
        windows = [(0.00, 0.40), (0.02, 0.42), (0.28, 0.68), (0.32, 0.66)]
        amps = np.array([-22.0, -17.0, -26.0, -14.0]) * 1000
        while self.running:
            time.sleep(0.01)
            now = time.perf_counter() - t0
            fs = self.rate or 1e6 / (tconv_us(self.osr, self.filt, self.z_only) + 900)
            dt = 1.0 / fs
            noise = 0.8 * SENS_Z_RES0[self.gain] * 2 ** self.res * 2.0 ** (-0.5 * self.osr)
            while t_sim < now:
                ph = (t_sim - 4.0) % period if t_sim > 4.0 else period   # 4 s quieto para tarar
                vals = np.full(4 * N, np.nan)
                ok = 0
                for i in range(N):
                    a, b = windows[i]
                    load = 0.0
                    if a <= ph <= b and ph <= stance:
                        load = math.sin(math.pi * (ph - a) / (b - a)) ** 2
                    drift = 40 * math.sin(2 * math.pi * t_sim / 37 + i)
                    z = self.base[i, 2] + amps[i] * load + drift + self.rng.normal(0, noise * 3)
                    x = self.base[i, 0] + 3000 * load * (1 if i % 2 else -1) + self.rng.normal(0, noise * 2)
                    y = self.base[i, 1] + 2000 * load + self.rng.normal(0, noise * 2)
                    if self.rng.random() < 0.0005:          # fallo de lectura ocasional
                        continue
                    ok |= 1 << i
                    vals[4 * i:4 * i + 4] = [np.nan if self.z_only else x,
                                             np.nan if self.z_only else y, z,
                                             27.0 + 0.4 * i + 0.002 * t_sim]
                self.data_q.put((int(t_sim * 1e6) & 0xFFFFFFFF, ok, np.round(vals, 1)))
                t_sim += dt

    def close(self):
        self.running = False


# ----------------------------- Buffer circular -------------------------------
class Ring:
    """Buffer con vistas contiguas: escribe en un array de 2*cap y compacta al llenarse."""

    def __init__(self, cap):
        self.cap = cap
        self.t = np.zeros(2 * cap)
        self.v = np.full((2 * cap, N, 4), np.nan)
        self.ok = np.zeros(2 * cap, np.uint8)
        self.n = 0
        self.count = 0

    def clear(self):
        self.n = self.count = 0

    def extend(self, t, v, ok):
        k = len(t)
        if k > self.cap:
            t, v, ok, k = t[-self.cap:], v[-self.cap:], ok[-self.cap:], self.cap
        if self.n + k > 2 * self.cap:
            keep = min(self.count, self.cap - k)
            s = self.n - keep
            self.t[:keep] = self.t[s:self.n]
            self.v[:keep] = self.v[s:self.n]
            self.ok[:keep] = self.ok[s:self.n]
            self.n, self.count = keep, keep
        self.t[self.n:self.n + k] = t
        self.v[self.n:self.n + k] = v
        self.ok[self.n:self.n + k] = ok
        self.n += k
        self.count = min(self.count + k, self.cap)

    def last(self, seconds):
        s = self.n - self.count
        t = self.t[s:self.n]
        if not len(t):
            return t, self.v[s:self.n], self.ok[s:self.n]
        i0 = s + int(np.searchsorted(t, t[-1] - seconds))
        return self.t[i0:self.n], self.v[i0:self.n], self.ok[i0:self.n]

    def last_n(self, k):
        i0 = max(self.n - self.count, self.n - k)
        return self.t[i0:self.n], self.v[i0:self.n]


# ----------------------------- Widgets ---------------------------------------
QSS = f"""
QWidget {{ background: {BG}; color: {TEXT}; font-family: 'Segoe UI', 'Inter', sans-serif; font-size: 10pt; }}
QFrame#card {{ background: {PANEL}; border: 1px solid {BORDER}; border-radius: 14px; }}
QFrame#card QLabel {{ background: transparent; }}
QFrame#bar {{ background: {PANEL}; border: 1px solid {BORDER}; border-radius: 14px; }}
QFrame#bar QLabel {{ background: transparent; }}
QGroupBox {{ background: {PANEL}; border: 1px solid {BORDER}; border-radius: 14px; margin-top: 14px; padding: 10px 8px 8px 8px; }}
QGroupBox::title {{ subcontrol-origin: margin; left: 14px; padding: 0 6px; color: {MUTED}; font-weight: 600; letter-spacing: 1px; }}
QGroupBox QLabel {{ background: transparent; }}
QPushButton {{ background: #1a2333; border: 1px solid #2a3850; border-radius: 9px; padding: 6px 14px; font-weight: 600; }}
QPushButton:hover {{ background: #22304a; border-color: #3b5378; }}
QPushButton:pressed {{ background: #2a3b5c; }}
QPushButton:checked {{ background: #0e3a4a; border-color: #00e5ff; color: #00e5ff; }}
QPushButton#rec:checked {{ background: #4a0e1c; border-color: #ff3b5c; color: #ff6b81; }}
QPushButton#seg {{ border-radius: 0; padding: 6px 12px; }}
QComboBox, QSpinBox, QDoubleSpinBox, QLineEdit {{ background: #0f1522; border: 1px solid #2a3850; border-radius: 7px; padding: 4px 8px; }}
QComboBox QAbstractItemView {{ background: #0f1522; selection-background-color: #22304a; }}
QTabWidget::pane {{ border: 1px solid {BORDER}; border-radius: 12px; top: -1px; background: {PANEL}; }}
QTabBar::tab {{ background: transparent; color: {MUTED}; padding: 8px 18px; margin-right: 4px; border: none; border-bottom: 2px solid transparent; font-weight: 600; }}
QTabBar::tab:selected {{ color: #00e5ff; border-bottom: 2px solid #00e5ff; }}
QTabBar::tab:hover {{ color: {TEXT}; }}
QPlainTextEdit {{ background: #0a0e15; border: 1px solid {BORDER}; border-radius: 9px; font-family: Consolas, monospace; font-size: 9pt; color: #9fb0c8; }}
QProgressBar {{ background: #0a0e15; border: 1px solid {BORDER}; border-radius: 5px; max-height: 10px; }}
QScrollArea {{ border: none; }}
QSplitter::handle {{ background: {BG}; }}
"""

GAUGE_STYLES = {
    0: "QProgressBar::chunk { border-radius: 4px; background: qlineargradient(x1:0,y1:0,x2:1,y2:0, stop:0 #00c9a7, stop:1 #4ade80); }",
    1: "QProgressBar::chunk { border-radius: 4px; background: qlineargradient(x1:0,y1:0,x2:1,y2:0, stop:0 #4ade80, stop:1 #facc15); }",
    2: "QProgressBar::chunk { border-radius: 4px; background: qlineargradient(x1:0,y1:0,x2:1,y2:0, stop:0 #facc15, stop:1 #ff3b5c); }",
}


def label(text="", size=None, color=None, bold=False, mono=False):
    lb = QtWidgets.QLabel(text)
    st = []
    if size:
        st.append(f"font-size: {size}px")
    if color:
        st.append(f"color: {color}")
    if bold:
        st.append("font-weight: 700")
    if mono:
        st.append("font-family: 'Cascadia Mono', Consolas, monospace")
    if st:
        lb.setStyleSheet("; ".join(st) + "; background: transparent;")
    return lb


class SensorCard(QtWidgets.QFrame):
    def __init__(self, idx):
        super().__init__()
        self.setObjectName("card")
        self.idx = idx
        self.color = COLORS[idx]
        self.gauge_level = -1
        lay = QtWidgets.QVBoxLayout(self)
        lay.setContentsMargins(14, 10, 14, 12)
        lay.setSpacing(4)

        head = QtWidgets.QHBoxLayout()
        dot = label("●", 16, self.color)
        head.addWidget(dot)
        head.addWidget(label(NAMES[idx], 15, TEXT, bold=True))
        self.lbl_addr = label("—", 11, MUTED)
        head.addWidget(self.lbl_addr)
        head.addStretch()
        self.lbl_state = label("…", 10, MUTED, bold=True)
        head.addWidget(self.lbl_state)
        lay.addLayout(head)

        val = QtWidgets.QHBoxLayout()
        val.setSpacing(6)
        self.lbl_z = label("—", 34, self.color, bold=True, mono=True)
        val.addWidget(self.lbl_z)
        unit = QtWidgets.QVBoxLayout()
        unit.addStretch()
        self.lbl_unit = label("mT  Bz", 12, MUTED)
        unit.addWidget(self.lbl_unit)
        val.addLayout(unit)
        val.addStretch()
        lay.addLayout(val)

        self.lbl_sub = label("", 11, MUTED, mono=True)
        lay.addWidget(self.lbl_sub)
        self.lbl_stats = label("", 11, MUTED, mono=True)
        lay.addWidget(self.lbl_stats)

        self.gauge = QtWidgets.QProgressBar()
        self.gauge.setRange(0, 1000)
        self.gauge.setTextVisible(False)
        lay.addWidget(self.gauge)
        self.lbl_gauge = label("", 10, MUTED)
        lay.addWidget(self.lbl_gauge)
        self.set_gauge(0.0)

    def set_present(self, addr, bus):
        if addr:
            self.lbl_addr.setText(f"bus{bus} · 0x{addr:02X}")
            self.setStyleSheet("")
        else:
            self.lbl_addr.setText(f"bus{bus} · no detectado")
            self.lbl_z.setText("—")
            self.lbl_state.setText("SIN SENSOR")
            self.lbl_state.setStyleSheet("color: #ff3b5c; font-weight: 700; background: transparent;")

    def set_state(self, text, color):
        self.lbl_state.setText(text)
        self.lbl_state.setStyleSheet(f"color: {color}; font-size: 10px; font-weight: 700; background: transparent;")

    def set_gauge(self, abs_mt):
        frac = min(abs_mt / B_SAT_MT, 1.0)
        self.gauge.setValue(int(frac * 1000))
        lvl = 0 if abs_mt < 30 else (1 if abs_mt < WARN_MT else 2)
        if lvl != self.gauge_level:
            self.gauge_level = lvl
            self.gauge.setStyleSheet(GAUGE_STYLES[lvl])
        txt = f"|B| {abs_mt:5.1f} / {B_SAT_MT:.0f} mT"
        if lvl == 2:
            txt += "   ⚠ cerca de saturación"
        self.lbl_gauge.setText(txt)


# ----------------------------- Ventana principal -----------------------------
class QuadViewer(QtWidgets.QMainWindow):
    def __init__(self, reader, window_s, layout, outdir):
        super().__init__()
        self.reader = reader
        self.window_s = window_s
        self.outdir = outdir
        self.setWindowTitle("StrideSensor · MLX90393 ×4")
        self.resize(1680, 980)

        self.ring = Ring(80_000)
        self.offsets = np.zeros((N, 4))
        self.tared = False
        self.paused = False
        self.addrs = [None] * N
        self.cfg = None
        self.z_only = True
        self.t0_us = None
        self.last_us = None
        self.wrap = 0
        self.rate = 0.0
        self.rate_n, self.rate_t = 0, time.time()
        self.ok_counts = np.zeros(N)
        self.ok_total = 0
        self.ok_frac = np.ones(N)
        self.csv_file = self.csv_writer = None
        self.rec_rows = 0
        self.frame = 0
        self.map_lvl = 1.0
        self.cop_trail = deque(maxlen=45)
        self.positions = self._parse_layout(layout)
        self.reset_stats()

        pg.setConfigOptions(antialias=True, background=PANEL, foreground=MUTED,
                            imageAxisOrder="row-major")

        root = QtWidgets.QWidget()
        self.setCentralWidget(root)
        vl = QtWidgets.QVBoxLayout(root)
        vl.setContentsMargins(12, 12, 12, 12)
        vl.setSpacing(10)
        vl.addWidget(self._build_topbar())

        split = QtWidgets.QSplitter(QtCore.Qt.Orientation.Horizontal)
        split.addWidget(self._build_tabs())
        split.addWidget(self._build_side())
        split.setStretchFactor(0, 3)
        split.setStretchFactor(1, 2)
        split.setSizes([1000, 640])
        vl.addWidget(split, 1)

        self._shortcuts()
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(33)

    # ------------------------------------------------------------------ layout
    @staticmethod
    def _parse_layout(text):
        rows = [r.strip() for r in text.split("/")]
        pos = {}
        try:
            for r, row in enumerate(rows):
                for c, ch in enumerate(row):
                    pos[int(ch) - 1] = (c, r)
        except ValueError:
            pos = {}
        if sorted(pos) != list(range(N)) or len(rows) != 2 or any(len(r) != 2 for r in rows):
            print(f"--layout '{text}' no válido (ej. 12/34); usando 12/34")
            pos = {0: (0, 0), 1: (1, 0), 2: (0, 1), 3: (1, 1)}
        return pos

    def _build_topbar(self):
        bar = QtWidgets.QFrame()
        bar.setObjectName("bar")
        hl = QtWidgets.QHBoxLayout(bar)
        hl.setContentsMargins(16, 10, 16, 10)
        hl.setSpacing(10)

        title = QtWidgets.QVBoxLayout()
        title.setSpacing(0)
        title.addWidget(label("STRIDE<span style='color:#00e5ff'>SENSOR</span>", 20, TEXT, bold=True))
        title.addWidget(label("MLX90393 ×4 · dos buses I2C · eje Z", 11, MUTED))
        hl.addLayout(title)
        hl.addSpacing(18)

        self.lbl_conn = label(f"● {self.reader.label}", 12, "#4ade80", bold=True)
        hl.addWidget(self.lbl_conn)
        self.lbl_rate = label("— Hz", 12, TEXT, mono=True)
        hl.addWidget(self.lbl_rate)
        self.lbl_rec = label("", 12, "#ff6b81", bold=True)
        hl.addWidget(self.lbl_rec)
        hl.addStretch()

        seg = QtWidgets.QHBoxLayout()
        seg.setSpacing(0)
        self.btn_z = QtWidgets.QPushButton("Solo Z")
        self.btn_xyz = QtWidgets.QPushButton("XYZ")
        grp = QtWidgets.QButtonGroup(self)
        for b in (self.btn_z, self.btn_xyz):
            b.setCheckable(True)
            b.setObjectName("seg")
            grp.addButton(b)
            seg.addWidget(b)
        self.btn_z.setStyleSheet("border-top-left-radius: 9px; border-bottom-left-radius: 9px;")
        self.btn_xyz.setStyleSheet("border-top-right-radius: 9px; border-bottom-right-radius: 9px;")
        self.btn_z.setChecked(True)
        self.btn_z.clicked.connect(lambda: self.reader.send("axes z"))
        self.btn_xyz.clicked.connect(lambda: self.reader.send("axes xyz"))
        hl.addLayout(seg)

        hl.addWidget(label("Ventana", 11, MUTED))
        self.sp_win = QtWidgets.QDoubleSpinBox()
        self.sp_win.setRange(0.5, 60)
        self.sp_win.setValue(self.window_s)
        self.sp_win.setSuffix(" s")
        self.sp_win.valueChanged.connect(lambda v: setattr(self, "window_s", v))
        hl.addWidget(self.sp_win)

        self.btn_pause = QtWidgets.QPushButton("⏸  Pausa")
        self.btn_pause.setCheckable(True)
        self.btn_pause.toggled.connect(self.set_paused)
        self.btn_tare = QtWidgets.QPushButton("⊖  Tara")
        self.btn_tare.setCheckable(True)
        self.btn_tare.clicked.connect(self.toggle_tare)
        btn_reset = QtWidgets.QPushButton("↺  Estadísticas")
        btn_reset.clicked.connect(self.reset_stats)
        self.btn_rec = QtWidgets.QPushButton("●  Grabar")
        self.btn_rec.setObjectName("rec")
        self.btn_rec.setCheckable(True)
        self.btn_rec.toggled.connect(self.toggle_record)
        for b in (self.btn_pause, self.btn_tare, btn_reset, self.btn_rec):
            hl.addWidget(b)
        return bar

    def _plot(self, ylabel, xlabel="t [s]"):
        p = pg.PlotItem()
        p.showGrid(x=True, y=True, alpha=0.15)
        p.setLabel("left", ylabel)
        if xlabel:
            p.setLabel("bottom", xlabel)
        p.setClipToView(True)
        p.getAxis("left").setWidth(56)
        for ax in ("left", "bottom"):
            p.getAxis(ax).setPen(pg.mkPen(BORDER))
            p.getAxis(ax).setTextPen(pg.mkPen(MUTED))
        return p

    def _sat_lines(self, p):
        lines = []
        for s in (1, -1):
            ln = pg.InfiniteLine(pos=s * B_SAT_MT, angle=0,
                                 pen=pg.mkPen("#ff3b5c", width=1, style=QtCore.Qt.PenStyle.DashLine))
            p.addItem(ln)
            lines.append(ln)
        return lines

    def _build_tabs(self):
        self.tabs = QtWidgets.QTabWidget()

        # 1) Bz superpuesto
        w = pg.GraphicsLayoutWidget()
        self.p_all = self._plot("Bz [mT]")
        w.addItem(self.p_all)
        leg = self.p_all.addLegend(offset=(10, 10), labelTextColor=TEXT,
                                   brush=pg.mkBrush(11, 15, 23, 200), pen=pg.mkPen(BORDER))
        self.c_all = [self.p_all.plot(pen=pg.mkPen(COLORS[i], width=2), name=NAMES[i],
                                      connect="finite", autoDownsample=True)
                      for i in range(N)]
        self.sat_all = self._sat_lines(self.p_all)
        self.tabs.addTab(w, "Bz  superpuesto")

        # 2) Bz por sensor (dispuesto como el layout físico)
        w = pg.GraphicsLayoutWidget()
        self.p_each, self.c_each, self.sat_each, self.txt_each = [], [], [], []
        for i in range(N):
            c, r = self.positions[i]
            p = self._plot(f"{NAMES[i]}  Bz [mT]", "t [s]" if r == 1 else None)
            w.addItem(p, row=r, col=c)
            col = QtGui.QColor(COLORS[i])
            col.setAlpha(45)
            cv = p.plot(pen=pg.mkPen(COLORS[i], width=2), fillLevel=0, brush=pg.mkBrush(col),
                        connect="finite", autoDownsample=True)
            txt = pg.TextItem("", color=COLORS[i], anchor=(1, 0))
            txt.setFont(QtGui.QFont("Consolas", 13, QtGui.QFont.Weight.Bold))
            p.addItem(txt, ignoreBounds=True)
            self.p_each.append(p)
            self.c_each.append(cv)
            self.txt_each.append(txt)
            self.sat_each.append(self._sat_lines(p))
        for p in self.p_each[1:]:
            p.setXLink(self.p_each[0])
        self.tabs.addTab(w, "Bz  por sensor")

        # 3) X / Y
        w = pg.GraphicsLayoutWidget()
        self.p_x = self._plot("Bx [mT]", None)
        self.p_y = self._plot("By [mT]")
        w.addItem(self.p_x, row=0, col=0)
        w.addItem(self.p_y, row=1, col=0)
        self.p_y.setXLink(self.p_x)
        self.c_x = [self.p_x.plot(pen=pg.mkPen(COLORS[i], width=1.6), connect="finite",
                                  autoDownsample=True) for i in range(N)]
        self.c_y = [self.p_y.plot(pen=pg.mkPen(COLORS[i], width=1.6), connect="finite",
                                  autoDownsample=True) for i in range(N)]
        self.txt_xy = pg.TextItem("Modo «Solo Z»: pulsa XYZ arriba para ver X e Y",
                                  color=MUTED, anchor=(0.5, 0.5))
        self.txt_xy.setFont(QtGui.QFont("Segoe UI", 14))
        self.p_x.addItem(self.txt_xy, ignoreBounds=True)
        self.tabs.addTab(w, "Bx · By")

        # 4) Espectro
        w = pg.GraphicsLayoutWidget()
        self.p_fft = self._plot("Amplitud Bz [µT]", "f [Hz]")
        self.p_fft.setLogMode(y=True)
        self.p_fft.addLegend(offset=(-10, 10), labelTextColor=TEXT,
                             brush=pg.mkBrush(11, 15, 23, 200), pen=pg.mkPen(BORDER))
        w.addItem(self.p_fft)
        self.c_fft = [self.p_fft.plot(pen=pg.mkPen(COLORS[i], width=1.4), name=NAMES[i])
                      for i in range(N)]
        self.tabs.addTab(w, "Espectro Bz")
        return self.tabs

    def _build_side(self):
        side = QtWidgets.QWidget()
        vl = QtWidgets.QVBoxLayout(side)
        vl.setContentsMargins(0, 0, 0, 0)
        vl.setSpacing(10)

        grid = QtWidgets.QGridLayout()
        grid.setSpacing(10)
        self.cards = []
        for i in range(N):
            card = SensorCard(i)
            c, r = self.positions[i]
            grid.addWidget(card, r, c)
            self.cards.append(card)
        vl.addLayout(grid)

        # mapa 2x2
        box = QtWidgets.QGroupBox("MAPA Bz  ·  CENTRO DE PRESIÓN")
        bl = QtWidgets.QVBoxLayout(box)
        mw = pg.GraphicsLayoutWidget()
        mw.setMinimumHeight(250)
        self.p_map = mw.addPlot()
        self.p_map.hideAxis("left")
        self.p_map.hideAxis("bottom")
        self.p_map.setAspectLocked(True)
        self.p_map.invertY(True)
        self.p_map.setMouseEnabled(False, False)
        self.p_map.hideButtons()
        self.img = pg.ImageItem(np.zeros((72, 72)))
        self.map_rect = QtCore.QRectF(-0.25, -0.25, 1.5, 1.5)
        self.img.setRect(self.map_rect)
        self.p_map.addItem(self.img)
        # divergente con centro oscuro: azul/cian = Bz baja, magenta/ámbar = Bz sube
        self.cmap = pg.ColorMap([0.0, 0.22, 0.5, 0.78, 1.0],
                                [(0, 229, 255), (37, 99, 235), (18, 24, 38),
                                 (219, 39, 119), (255, 176, 32)])
        self.img.setColorMap(self.cmap)
        self.cbar = pg.ColorBarItem(values=(-1, 1), colorMap=self.cmap, interactive=False,
                                    width=14, label="mT")
        self.cbar.setImageItem(self.img, insert_in=self.p_map)
        self.p_map.setRange(xRange=(-0.3, 1.3), yRange=(-0.3, 1.3), padding=0)
        xs = [self.positions[i][0] for i in range(N)]
        ys = [self.positions[i][1] for i in range(N)]
        self.map_pts = pg.ScatterPlotItem(xs, ys, size=16, pen=pg.mkPen("#0b0f17", width=2),
                                          brush=[pg.mkBrush(c) for c in COLORS])
        self.p_map.addItem(self.map_pts)
        self.map_txt = []
        for i in range(N):
            t = pg.TextItem("", color=COLORS[i], anchor=(0.5, -0.45),
                            fill=pg.mkBrush(11, 15, 23, 190))
            t.setFont(QtGui.QFont("Consolas", 10, QtGui.QFont.Weight.Bold))
            t.setPos(xs[i], ys[i])
            self.p_map.addItem(t)
            self.map_txt.append(t)
        self.cop_line = pg.PlotDataItem(pen=pg.mkPen((255, 255, 255, 110), width=2))
        self.cop_pt = pg.ScatterPlotItem(size=22, pen=pg.mkPen("#ffffff", width=2),
                                         brush=pg.mkBrush(255, 255, 255, 60), symbol="o")
        self.p_map.addItem(self.cop_line)
        self.p_map.addItem(self.cop_pt)
        bl.addWidget(mw)
        self.lbl_cop = label("Pulsa Tara (T) sin carga para ver el centro de presión", 11, MUTED)
        self.lbl_cop.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
        bl.addWidget(self.lbl_cop)
        vl.addWidget(box, 1)

        # configuración
        box = QtWidgets.QGroupBox("CONFIGURACIÓN (4 SENSORES)")
        fl = QtWidgets.QGridLayout(box)
        self.cb = {}
        for col, (name, n) in enumerate((("GAIN", 8), ("RES", 4), ("OSR", 4), ("FILT", 8))):
            fl.addWidget(label(name, 10, MUTED), 0, col)
            cb = QtWidgets.QComboBox()
            cb.addItems([str(i) for i in range(n)])
            cb.currentIndexChanged.connect(self.update_preview)
            fl.addWidget(cb, 1, col)
            self.cb[name] = cb
        fl.addWidget(label("Tasa", 10, MUTED), 0, 4)
        self.sp_rate = QtWidgets.QSpinBox()
        self.sp_rate.setRange(0, 1000)
        self.sp_rate.setSpecialValueText("máx")
        self.sp_rate.setSuffix(" Hz")
        fl.addWidget(self.sp_rate, 1, 4)
        btn = QtWidgets.QPushButton("Aplicar")
        btn.clicked.connect(self.apply_cfg)
        fl.addWidget(btn, 1, 5)
        self.lbl_preview = label("", 11, MUTED)
        self.lbl_preview.setWordWrap(True)
        fl.addWidget(self.lbl_preview, 2, 0, 1, 6)
        self.lbl_cfg = label("Esperando configuración del ESP32…", 11, TEXT)
        self.lbl_cfg.setWordWrap(True)
        fl.addWidget(self.lbl_cfg, 3, 0, 1, 6)
        vl.addWidget(box)

        # log + comando
        box = QtWidgets.QGroupBox("CONSOLA")
        cl = QtWidgets.QVBoxLayout(box)
        self.log = QtWidgets.QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(300)
        self.log.setFixedHeight(110)
        cl.addWidget(self.log)
        self.cmd = QtWidgets.QLineEdit()
        self.cmd.setPlaceholderText("comando al ESP32 (scan, regs 1, rate 200, cfg…) + Enter")
        self.cmd.returnPressed.connect(self.send_cmd)
        cl.addWidget(self.cmd)
        vl.addWidget(box)

        scroll = QtWidgets.QScrollArea()
        scroll.setWidget(side)
        scroll.setWidgetResizable(True)
        scroll.setMinimumWidth(560)
        return scroll

    def _shortcuts(self):
        def sc(key, fn):
            s = QtGui.QShortcut(QtGui.QKeySequence(key), self)
            s.setContext(QtCore.Qt.ShortcutContext.WindowShortcut)
            s.activated.connect(lambda: None if self.cmd.hasFocus() else fn())
        sc("Space", lambda: self.btn_pause.toggle())
        sc("T", lambda: self.btn_tare.click() if not self.tared else self.do_tare())
        sc("Shift+T", self.clear_tare)
        sc("R", lambda: self.btn_rec.toggle())
        sc("C", self.reset_stats)
        for i in range(4):
            sc(str(i + 1), lambda i=i: self.tabs.setCurrentIndex(i))

    # ------------------------------------------------------------------ acciones
    def logmsg(self, text):
        color = "#ff6b81" if text.startswith("ERR") else "#9fb0c8"
        stamp = datetime.now().strftime("%H:%M:%S")
        self.log.appendHtml(f"<span style='color:{MUTED}'>{stamp}</span> "
                            f"<span style='color:{color}'>{text}</span>")

    def send_cmd(self):
        text = self.cmd.text().strip()
        if text:
            self.reader.send(text)
            self.logmsg(f"&gt; {text}")
        self.cmd.clear()

    def set_paused(self, on):
        self.paused = on
        self.btn_pause.setText("▶  Seguir" if on else "⏸  Pausa")

    def toggle_tare(self):
        if self.btn_tare.isChecked():
            self.do_tare()
        else:
            self.clear_tare()

    def do_tare(self):
        _, v, _ = self.ring.last(0.5)
        if not len(v):
            self.btn_tare.setChecked(False)
            return
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", RuntimeWarning)
            m = np.nanmean(v, axis=0)
        m[:, CT] = 0
        self.offsets = np.nan_to_num(m)
        self.tared = True
        self.btn_tare.setChecked(True)
        self.btn_tare.setText("⊖  Tara ✓")
        self.cop_trail.clear()
        for ln in self.sat_all + sum(self.sat_each, []):
            ln.setVisible(False)
        self.logmsg("Tara aplicada: " + "  ".join(
            f"{NAMES[i]} {self.offsets[i, CZ] / 1000:+.2f} mT" for i in range(N)))

    def clear_tare(self):
        self.offsets[:] = 0
        self.tared = False
        self.btn_tare.setChecked(False)
        self.btn_tare.setText("⊖  Tara")
        self.cop_trail.clear()
        for ln in self.sat_all + sum(self.sat_each, []):
            ln.setVisible(True)

    def reset_stats(self):
        self.zmin = np.full(N, np.inf)
        self.zmax = np.full(N, -np.inf)

    def update_preview(self):
        g, r, o, f = (self.cb[k].currentIndex() for k in ("GAIN", "RES", "OSR", "FILT"))
        sxy, sz, rxy, rz = ranges_for(g, r)
        tc = tconv_us(o, f, self.z_only)
        ok = osr_filt_allowed(o, f)
        txt = (f"Z: {sz:.3f} µT/LSB · ±{rz / 1000:.0f} mT    XY: ±{rxy / 1000:.0f} mT    "
               f"conversión ≈ {tc / 1000:.1f} ms → ≲ {1e6 / (tc + 900):.0f} Hz")
        if not ok:
            txt = "<span style='color:#ff3b5c'>OSR/FILT no permitido con HALLCONF=0xC</span>"
        self.lbl_preview.setText(txt)

    def apply_cfg(self):
        g, r, o, f = (self.cb[k].currentIndex() for k in ("GAIN", "RES", "OSR", "FILT"))
        if not osr_filt_allowed(o, f):
            self.logmsg("ERR OSR/FILT no permitido")
            return
        self.reader.send(f"set {g} {r} {o} {f}")
        self.reader.send(f"rate {self.sp_rate.value()}")

    def toggle_record(self, on):
        if on:
            os.makedirs(self.outdir, exist_ok=True)
            path = os.path.join(self.outdir, f"quad_{datetime.now():%Y%m%d_%H%M%S}.csv")
            self.csv_file = open(path, "w", newline="")
            self.csv_writer = csv.writer(self.csv_file)
            cfg = ",".join(self.cfg) if self.cfg else "?"
            addrs = ",".join(f"0x{a:02X}" if a else "-" for a in (x or 0 for x in self.addrs))
            self.csv_file.write(f"# MLX90393 x4 {datetime.now().isoformat()} C={cfg} addrs={addrs}\n")
            head = ["t_s", "okmask"]
            for n in NAMES:
                head += [f"{n}_x_uT", f"{n}_y_uT", f"{n}_z_uT", f"{n}_temp_C"]
            self.csv_writer.writerow(head)
            self.rec_rows = 0
            self.rec_path = path
            self.btn_rec.setText("■  Detener")
            self.logmsg(f"Grabando en {path}")
        else:
            if self.csv_file:
                self.csv_file.close()
                self.logmsg(f"Guardado: {self.rec_path} ({self.rec_rows} filas)")
            self.csv_file = self.csv_writer = None
            self.btn_rec.setText("●  Grabar")
            self.lbl_rec.setText("")

    # ------------------------------------------------------------------ datos
    def handle_msgs(self):
        while True:
            try:
                kind, payload = self.reader.msg_q.get_nowait()
            except queue.Empty:
                break
            if kind == "C":
                self.on_cfg(payload)
            elif kind == "M":
                self.on_map(payload)
            else:
                self.logmsg(payload)

    def on_map(self, p):
        try:
            self.addrs = [int(a) for a in p[:N]]
        except ValueError:
            return
        for i, a in enumerate(self.addrs):
            self.cards[i].set_present(a, 0 if i < 2 else 1)
        found = sum(1 for a in self.addrs if a)
        self.logmsg(f"{found}/4 sensores: " + "  ".join(
            f"{NAMES[i]}={'0x%02X' % a if a else '—'}" for i, a in enumerate(self.addrs)))

    def on_cfg(self, p):
        if len(p) < 12:
            return
        self.cfg = p
        g, r, o, f = (int(x) for x in p[:4])
        sz, rz, tc = float(p[6]), float(p[8]), int(p[9])
        self.z_only = p[10] == "0"
        rate = int(p[11])
        for k, v in zip(("GAIN", "RES", "OSR", "FILT"), (g, r, o, f)):
            self.cb[k].blockSignals(True)
            self.cb[k].setCurrentIndex(v)
            self.cb[k].blockSignals(False)
        self.sp_rate.setValue(rate)
        (self.btn_z if self.z_only else self.btn_xyz).setChecked(True)
        self.txt_xy.setVisible(self.z_only)
        self.update_preview()
        self.lbl_cfg.setText(
            f"<b>Activa:</b> G{g} R{r} OSR{o} FILT{f} · {'solo Z' if self.z_only else 'XYZ'} · "
            f"Z {sz:.3f} µT/LSB ±{rz / 1000:.0f} mT · tconv {tc / 1000:.2f} ms · "
            f"tasa {'máx' if rate == 0 else f'{rate} Hz'}")

    def drain(self):
        rows = []
        q = self.reader.data_q
        while True:
            try:
                rows.append(q.get_nowait())
            except queue.Empty:
                break
        if not rows:
            return 0
        ts = np.empty(len(rows))
        oks = np.empty(len(rows), np.uint8)
        vals = np.empty((len(rows), N, 4))
        for k, (t_us, ok, v) in enumerate(rows):
            if self.last_us is not None and t_us < self.last_us:
                if self.last_us > 0xFFFFFFFF - 120_000_000:   # desbordamiento de micros()
                    self.wrap += 1 << 32
                else:                                          # el ESP32 se reinició
                    self.wrap = 0
                    self.t0_us = None
                    self.ring.clear()
                    self.logmsg("Reinicio de tiempo detectado: buffer vaciado")
            self.last_us = t_us
            tu = t_us + self.wrap
            if self.t0_us is None:
                self.t0_us = tu
            ts[k] = (tu - self.t0_us) * 1e-6
            oks[k] = ok
            vals[k] = v.reshape(N, 4)
        # si hubo reinicio a mitad de bloque, quedarse con lo posterior
        bad = np.nonzero(np.diff(ts) < 0)[0]
        if len(bad):
            s = bad[-1] + 1
            ts, oks, vals = ts[s:], oks[s:], vals[s:]
        self.ring.extend(ts, vals, oks)

        z = vals[:, :, CZ] / 1000
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", RuntimeWarning)
            self.zmin = np.fmin(self.zmin, np.nanmin(z, axis=0))
            self.zmax = np.fmax(self.zmax, np.nanmax(z, axis=0))
        bits = (oks[:, None] >> np.arange(N)) & 1
        self.ok_counts += bits.sum(axis=0)
        self.ok_total += len(oks)
        self.rate_n += len(rows)

        if self.csv_writer:
            for k in range(len(ts)):
                self.csv_writer.writerow([f"{ts[k]:.6f}", int(oks[k])] +
                                         ["nan" if math.isnan(x) else f"{x:.1f}"
                                          for x in vals[k].ravel()])
            self.rec_rows += len(ts)
        return len(rows)

    # ------------------------------------------------------------------ refresco
    def tick(self):
        self.handle_msgs()
        self.drain()
        self.frame += 1

        now = time.time()
        if now - self.rate_t >= 1.0:
            self.rate = self.rate_n / (now - self.rate_t)
            self.ok_frac = self.ok_counts / max(self.ok_total, 1)
            self.rate_n, self.rate_t = 0, now
            self.ok_counts[:] = 0
            self.ok_total = 0
            self.lbl_rate.setText(f"{self.rate:6.0f} Hz")
            self.lbl_conn.setStyleSheet(
                f"color: {'#4ade80' if self.rate > 0 else '#facc15'}; font-size: 12px;"
                " font-weight: 700; background: transparent;")
            if self.csv_writer:
                self.lbl_rec.setText(f"● REC {self.rec_rows} filas")

        if self.ring.count == 0 or self.paused:
            return

        t, v, _ = self.ring.last(self.window_s)
        d = (v - self.offsets) / 1000                        # mT, con tara si la hay
        x = t - t[-1]
        tab = self.tabs.currentIndex()
        if tab == 0:
            for i in range(N):
                self.c_all[i].setData(x, d[:, i, CZ])
            self.p_all.setXRange(-self.window_s, 0, padding=0)
        elif tab == 1:
            for i in range(N):
                self.c_each[i].setData(x, d[:, i, CZ])
            self.p_each[0].setXRange(-self.window_s, 0, padding=0)
        elif tab == 2:
            for i in range(N):
                self.c_x[i].setData(x, d[:, i, CX])
                self.c_y[i].setData(x, d[:, i, CY])
            self.p_x.setXRange(-self.window_s, 0, padding=0)
            if self.z_only:
                vr = self.p_x.viewRange()
                self.txt_xy.setPos(sum(vr[0]) / 2, sum(vr[1]) / 2)
        elif tab == 3 and self.frame % 6 == 0:
            self.update_fft()

        if self.frame % 3 == 0:
            self.update_cards_and_map(tab)

    def recent_mean(self, seconds):
        _, v, _ = self.ring.last(seconds)
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", RuntimeWarning)
            return np.nanmean(v, axis=0)

    def noise_ut(self, seconds):
        """σ del ruido por canal, robusto: 1.4826·MAD(diff)/√2.
        Las diferencias quitan la señal lenta y la mediana ignora los flancos de la pisada."""
        _, v, _ = self.ring.last(seconds)
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", RuntimeWarning)
            d = np.diff(v, axis=0)
            mad = np.nanmedian(np.abs(d - np.nanmedian(d, axis=0)), axis=0)
            return 1.4826 * mad / math.sqrt(2)

    def update_cards_and_map(self, tab):
        mean = self.recent_mean(0.08)
        std = self.noise_ut(0.5)
        disp = (mean - self.offsets) / 1000                 # mT
        absz = mean[:, CZ] / 1000
        for i, card in enumerate(self.cards):
            if self.addrs[i] == 0:
                continue
            zd = disp[i, CZ]
            if not math.isfinite(zd):
                card.lbl_z.setText("  nan")
                card.set_state("SIN LECTURA", "#ff3b5c")
                continue
            card.lbl_z.setText(f"{zd:+7.2f}")
            card.lbl_unit.setText("mT  ΔBz" if self.tared else "mT  Bz")
            okp = self.ok_frac[i] * 100
            if okp >= 99.5:
                card.set_state(f"OK {okp:.0f}%", "#4ade80")
            else:
                card.set_state(f"{okp:.1f}% válidas", "#facc15" if okp > 90 else "#ff3b5c")
            sub = f"σ {std[i, CZ]:5.1f} µT   T {mean[i, CT]:4.1f} °C"
            if self.tared:
                sub += f"   abs {absz[i]:+6.2f}"
            card.lbl_sub.setText(sub)
            card.lbl_stats.setText(f"mín {self.zmin[i]:+6.2f}  máx {self.zmax[i]:+6.2f}  "
                                   f"pico {max(abs(self.zmin[i]), abs(self.zmax[i])):5.2f}")
            babs = abs(absz[i])
            if not self.z_only and math.isfinite(mean[i, CX]):
                babs = float(np.linalg.norm(mean[i, :3])) / 1000
            card.set_gauge(babs)
            if tab == 1:
                vr = self.p_each[i].viewRange()
                self.txt_each[i].setPos(vr[0][1], vr[1][1])
                self.txt_each[i].setText(f"{zd:+.2f} mT")

        # mapa 2x2 (bilineal)
        vals = np.nan_to_num(disp[:, CZ])
        G = np.zeros((2, 2))
        for i in range(N):
            c, r = self.positions[i]
            G[r, c] = vals[i]
        u = np.clip(np.linspace(-0.25, 1.25, 72), 0, 1)
        top = G[0, 0] * (1 - u) + G[0, 1] * u
        bot = G[1, 0] * (1 - u) + G[1, 1] * u
        img = top[None, :] * (1 - u[:, None]) + bot[None, :] * u[:, None]
        target = max(0.5, float(np.max(np.abs(vals))) * 1.15)
        self.map_lvl = target if target > self.map_lvl else self.map_lvl * 0.97 + target * 0.03
        self.img.setImage(img, autoLevels=False)
        self.img.setRect(self.map_rect)
        self.cbar.setLevels((-self.map_lvl, self.map_lvl))
        for i in range(N):
            self.map_txt[i].setText(f"{NAMES[i]}  {vals[i]:+.1f}")

        # centro de presión (pesos = |ΔBz|)
        if self.tared:
            w = np.abs(vals)
            tot = w.sum()
            if tot > 0.4:
                px = sum(w[i] * self.positions[i][0] for i in range(N)) / tot
                py = sum(w[i] * self.positions[i][1] for i in range(N)) / tot
                self.cop_trail.append((px, py))
                self.cop_pt.setData([px], [py])
                self.lbl_cop.setText(f"Centro de presión  x={px:.2f}  y={py:.2f}   Σ|ΔBz| = {tot:.1f} mT")
            else:
                if self.cop_trail:
                    self.cop_trail.popleft()
                self.cop_pt.setData([], [])
                self.lbl_cop.setText("Sin carga (Σ|ΔBz| < 0.4 mT)")
            if self.cop_trail:
                tr = np.array(self.cop_trail)
                self.cop_line.setData(tr[:, 0], tr[:, 1])
            else:
                self.cop_line.setData([], [])
        else:
            self.cop_pt.setData([], [])
            self.cop_line.setData([], [])

    def update_fft(self):
        t, v = self.ring.last_n(4096)
        if len(t) < 64:
            return
        dt = np.median(np.diff(t))
        if not dt > 0:
            return
        fs = 1 / dt
        win = np.hanning(len(t))
        f = np.fft.rfftfreq(len(t), dt)[1:]
        for i in range(N):
            z = v[:, i, CZ]
            good = np.isfinite(z)
            if good.sum() < len(z) * 0.9:
                self.c_fft[i].setData([], [])
                continue
            idx = np.arange(len(z))
            z = np.interp(idx, idx[good], z[good])
            z = z - z.mean()
            amp = 2 * np.abs(np.fft.rfft(z * win))[1:] / win.sum()
            self.c_fft[i].setData(f, np.maximum(amp, 1e-3))
        self.p_fft.setXRange(0, fs / 2, padding=0)

    def closeEvent(self, ev):
        self.toggle_record(False)
        self.reader.close()
        ev.accept()


# ----------------------------- main ------------------------------------------
def pick_port():
    ports = list(serial.tools.list_ports.comports())
    usb = [p for p in ports if any(k in (p.description or "") + p.device
                                   for k in ("USB", "ACM", "CP210", "CH340", "UART"))]
    cands = usb or ports
    if not cands:
        sys.exit("No se encontró ningún puerto serial. Usa --port o --demo.")
    if len(cands) > 1:
        print("Varios puertos encontrados, usando el primero:", [p.device for p in cands])
    return cands[0].device


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser(description="Visor de 4 MLX90393 (eje Z)")
    ap.add_argument("--port", help="p.ej. COM5 o /dev/ttyUSB0 (auto si se omite)")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--demo", action="store_true", help="datos simulados, sin ESP32")
    ap.add_argument("--window", type=float, default=6.0, help="ventana visible [s]")
    ap.add_argument("--layout", default="12/34",
                    help="disposición física 2x2, fila superior/fila inferior (ej. 12/34, 13/24)")
    ap.add_argument("--out", default=os.path.join(here, "datos"), help="carpeta de los CSV")
    args = ap.parse_args()

    if args.demo:
        reader = DemoReader()
    else:
        port = args.port or pick_port()
        print(f"Conectando a {port} @ {args.baud}")
        reader = SerialReader(port, args.baud)
    reader.start()
    if not args.demo:
        reader.send("cfg")

    app = QtWidgets.QApplication(sys.argv)
    app.setStyle("Fusion")
    app.setStyleSheet(QSS)
    win = QuadViewer(reader, args.window, args.layout, args.out)
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
