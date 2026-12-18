#!/usr/bin/env python3
"""
viewer_grid.py — Visor en grilla 2x3: el pie con el mapa de carga + una tarjeta por sensor.

  - Primer espacio: mapa de calor del pie (misma lógica que viewer_pie.py) con el COP.
  - Los 5 espacios restantes: un sensor de pie_config.json cada uno, en el orden de "puntos".
    Cada tarjeta tiene Bx, By y Bz en tres gráficas apiladas y una barra vertical con la
    distancia imán-sensor (calibración de pie_config.json), la marca de la tara y la compresión.
  - Zoom: rueda del ratón = zoom en Y; arrastrar = mover en Y. "Ventana" fija los segundos
    visibles; con "Pausa" también se puede hacer zoom y mover en X (todas las gráficas a la vez).
  - Clic derecho sobre una gráfica: fijar inicio y fin del eje Y (en esa gráfica o en la misma
    componente de todos los sensores), o volver al rango automático.
    El rango automático nunca baja de MIN_SPAN_MT, para no amplificar el ruido.
  - "Tara" SIN carga fija la distancia de referencia de cada sensor (y Bx, By de referencia).
  - Botón 2D/3D en la tarjeta del pie: mapa de calor o plantilla 3D (OpenGL, insole3d.py) en la que
    la capa superior se desplaza con ΔBx/ΔBy (cortante). Sin calibración de cortante: el slider
    "Sensibilidad" fija cuántos mm de dibujo corresponden a 1 mT. La orientación de cada sensor
    respecto al pie está en pie_config.json ("eje_x", "eje_y").
  - "Grabar CSV" (barra superior): guarda cada muestra en capturas/ (formato en el README principal).
  - Sensores con "diferencial" (talón y mediopié, dos imanes por sensor; ver diferencial.py): en el
    mapa salen como dos puntos (medial y lateral) y su tarjeta muestra la flexión de cada imán en vez
    de la distancia. Botones Reposo / Máx. M / Máx. L de la tarjeta = capturar su calibración;
    "Copiar calib." (barra superior) la copia para pegarla en pie_config.json. No dan cortante (su Bx
    es la señal diferencial).

Uso:
    python viewer_grid.py                    # autodetecta el puerto, pie del config
    python viewer_grid.py --port COM5 --pie izq
"""

import argparse
import json
import math
import time
from collections import deque
from itertools import islice
from pathlib import Path

import numpy as np
import pyqtgraph as pg
from pyqtgraph.Qt import QtCore, QtGui, QtWidgets

from viewer import LIMIT, SENS_XY, SENS_Z, RateMeter, Reader, find_port, sensor_id, signed, status_text
from viewer_pie import FOOT_OUTLINE, GRID_MM, distance_mm, inside_polygon
import diferencial as dif
from registro import RecordButton

try:
    from insole3d import Insole3D
except ImportError as e:              # falta PyOpenGL: el visor funciona igual, sin la vista 3D
    Insole3D, GL_ERROR = None, str(e)

HERE = Path(__file__).resolve().parent
WINDOW_S = 6.0                 # ventana inicial [s]
WINDOW_MAX_S = 60.0
MIN_SPAN_MT = 2.0              # alto mínimo del eje Y en automático [mT]
TRAIL_S = 2.0                  # estela del COP [s]
SHEAR_DEFAULT = 10             # sensibilidad inicial del cortante [mm de dibujo por mT]
SHEAR_MAX = 40
# ejes del pie: +x = medial -> lateral, +y = talón -> punta
FOOT_AXES = {"+x": (1, 0), "-x": (-1, 0), "+y": (0, 1), "-y": (0, -1)}
AXES = [("Bx", "#ff6b6b"), ("By", "#51cf66"), ("Bz", "#4dabf7")]
OK, WARN, BAD = "#3fb950", "#ffb020", "#ff4d6d"

STYLE = """
QWidget{background:#0e1116;color:#c9d1d9;font-size:12px}
QFrame#card{background:#141a21;border:1px solid #232b35;border-radius:10px}
QLabel#title{font-size:14px;font-weight:600;background:transparent}
QLabel#muted{color:#7d8590;background:transparent}
QPushButton{background:#1b222b;border:1px solid #2d3743;border-radius:6px;padding:5px 12px}
QPushButton:hover{border-color:#4dabf7}
QPushButton#primary{background:#1f6feb;border:0;color:white}
QPushButton:checked{background:#ffb020;color:#111;border:0}
QDoubleSpinBox,QPlainTextEdit{background:#141a21;border:1px solid #2d3743;border-radius:6px;padding:2px}
QMenu{background:#1b222b;border:1px solid #2d3743}
QMenu::item:selected{background:#1f6feb}
"""


# ------------------------------ widgets --------------------------------------
class DistanceBar(QtWidgets.QWidget):
    """Barra vertical: altura = distancia imán-sensor; línea de la tara; compresión rayada."""

    def __init__(self, color, d_max):
        super().__init__()
        self.color, self.d_max = QtGui.QColor(color), d_max
        self.d = self.base = math.nan
        self.out_of_range = False
        self.setFixedWidth(92)
        self.setMinimumHeight(120)

    def set_values(self, d, base, out_of_range):
        self.d, self.base, self.out_of_range = d, base, out_of_range
        self.update()

    def paintEvent(self, _):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing)
        top, bot, x, w = 34, self.height() - 26, 40, 22
        y = lambda d: bot - (bot - top) * min(max(d, 0), self.d_max) / self.d_max   # noqa: E731
        f = p.font()
        f.setPointSize(8)
        p.setFont(f)
        p.setPen(QtGui.QColor("#6e7681"))
        step = 2 if self.d_max > 5 else 1
        for mm in range(0, int(self.d_max) + 1, step):
            p.drawLine(x - 5, int(y(mm)), x - 1, int(y(mm)))
            p.drawText(QtCore.QRectF(0, y(mm) - 7, x - 8, 14), QtCore.Qt.AlignmentFlag.AlignRight, str(mm))
        p.setPen(QtCore.Qt.PenStyle.NoPen)
        p.setBrush(QtGui.QColor("#1f2630"))
        p.drawRoundedRect(QtCore.QRectF(x, top, w, bot - top), 6, 6)
        has_d, has_base = not math.isnan(self.d), not math.isnan(self.base)
        if has_d:
            grad = QtGui.QLinearGradient(0, bot, 0, top)
            c0 = QtGui.QColor(self.color)
            c0.setAlpha(110)
            grad.setColorAt(0, c0)
            grad.setColorAt(1, self.color)
            p.setBrush(grad)
            p.drawRoundedRect(QtCore.QRectF(x, y(self.d), w, bot - y(self.d)), 6, 6)
        if has_d and has_base and self.base > self.d:
            p.setBrush(QtGui.QBrush(QtGui.QColor(WARN), QtCore.Qt.BrushStyle.BDiagPattern))
            p.drawRect(QtCore.QRectF(x, y(self.base), w, y(self.d) - y(self.base)))
        if has_base:
            p.setPen(QtGui.QPen(QtGui.QColor("#e6edf3"), 1.5, QtCore.Qt.PenStyle.DashLine))
            p.drawLine(QtCore.QPointF(x - 4, y(self.base)), QtCore.QPointF(x + w + 4, y(self.base)))
            p.setPen(QtGui.QColor("#9aa4ae"))
            p.drawText(QtCore.QPointF(x + w + 6, y(self.base) + 4), "tara")
        if has_d:
            p.setPen(QtGui.QPen(QtGui.QColor("#0e1116"), 2))
            p.setBrush(QtGui.QColor("#ffffff"))
            p.drawRoundedRect(QtCore.QRectF(x - 5, y(self.d) - 4, w + 10, 8), 4, 4)
        p.setPen(QtGui.QColor(WARN if self.out_of_range else "#e6edf3"))
        f.setPointSize(15)
        f.setBold(True)
        p.setFont(f)
        p.drawText(QtCore.QRectF(0, 0, self.width(), 26), QtCore.Qt.AlignmentFlag.AlignCenter,
                   (f"{self.d:.2f}" + ("*" if self.out_of_range else "")) if has_d else "—")
        p.setPen(QtGui.QColor("#9aa4ae"))
        f.setPointSize(8)
        f.setBold(False)
        p.setFont(f)
        txt = f"comp {max(self.base - self.d, 0):.2f} mm" if has_d and has_base else "mm"
        p.drawText(QtCore.QRectF(0, bot + 6, self.width(), 16), QtCore.Qt.AlignmentFlag.AlignCenter, txt)
        p.end()


class FlexBars(QtWidgets.QWidget):
    """Dos barras verticales (imán medial y lateral de un sensor diferencial): fracción de la
    flexión máxima calibrada, 0 = reposo, 1 = máxima (línea discontinua)."""

    def __init__(self, color):
        super().__init__()
        self.color = QtGui.QColor(color)
        self.a = (math.nan, math.nan)
        self.text = "sin calibrar"
        self.setFixedWidth(92)
        self.setMinimumHeight(120)

    def set_values(self, a, text):
        self.a, self.text = a, text
        self.update()

    def paintEvent(self, _):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing)
        top, bot, w = 34, self.height() - 26, 22
        y = lambda v: bot - (bot - top) * min(max(v, 0), 1.2) / 1.2      # noqa: E731
        f = p.font()
        for k, (name, x) in enumerate((("M", 16), ("L", 54))):
            p.setPen(QtCore.Qt.PenStyle.NoPen)
            p.setBrush(QtGui.QColor("#1f2630"))
            p.drawRoundedRect(QtCore.QRectF(x, top, w, bot - top), 6, 6)
            v = self.a[k]
            if not math.isnan(v):
                p.setBrush(self.color)
                p.drawRoundedRect(QtCore.QRectF(x, y(v), w, bot - y(v)), 6, 6)
            p.setPen(QtGui.QPen(QtGui.QColor("#e6edf3"), 1.2, QtCore.Qt.PenStyle.DashLine))
            p.drawLine(QtCore.QPointF(x - 3, y(1)), QtCore.QPointF(x + w + 3, y(1)))
            p.setPen(QtGui.QColor("#e6edf3"))
            f.setPointSize(10)
            f.setBold(True)
            p.setFont(f)
            p.drawText(QtCore.QRectF(x - 8, 0, w + 16, 16), QtCore.Qt.AlignmentFlag.AlignCenter, name)
            f.setPointSize(8)
            f.setBold(False)
            p.setFont(f)
            p.drawText(QtCore.QRectF(x - 10, 16, w + 20, 16), QtCore.Qt.AlignmentFlag.AlignCenter,
                       "—" if math.isnan(v) else f"{100 * v:.0f}%")
        p.setPen(QtGui.QColor("#9aa4ae"))
        p.drawText(QtCore.QRectF(0, bot + 6, self.width(), 16), QtCore.Qt.AlignmentFlag.AlignCenter, self.text)
        p.end()


class FieldPlot:
    """Una gráfica de una componente con rango Y automático (con alto mínimo) o manual."""

    def __init__(self, plot, name, color, on_menu):
        self.plot, self.name = plot, name
        self.auto = True
        plot.showGrid(x=True, y=True, alpha=0.15)
        plot.setLabel("left", f"<span style='color:{color}'>{name}</span>")
        plot.getAxis("left").setWidth(44)
        plot.setClipToView(True)
        plot.setDownsampling(auto=True, mode="peak")
        plot.disableAutoRange()
        plot.setMouseEnabled(x=False, y=True)
        self.curve = plot.plot(pen=pg.mkPen(color, width=1.5), connect="finite")
        self.limits = [plot.addLine(y=0, pen=pg.mkPen("#555", style=QtCore.Qt.PenStyle.DashLine))
                       for _ in range(2)]
        vb = plot.getViewBox()
        vb.sigRangeChangedManually.connect(lambda *_: setattr(self, "auto", False))
        # menú propio de clic derecho (reemplaza al de pyqtgraph; "Export..." sigue disponible)
        plot.setMenuEnabled(False, enableViewBoxMenu=None)
        menu = QtWidgets.QMenu()
        menu.addAction("Fijar inicio y fin del eje Y…", lambda: on_menu("range", self))
        menu.addAction("Y automático", lambda: self.set_auto())
        menu.addSeparator()
        menu.addAction(f"{name} automático en todos los sensores", lambda: on_menu("auto_comp", self))
        menu.addAction("Todo automático", lambda: on_menu("auto_all", self))
        vb.menu = menu

    def set_auto(self):
        self.auto = True

    def set_range(self, lo, hi):
        self.auto = False
        self.plot.setYRange(lo, hi, padding=0)

    def update(self, t, y):
        self.curve.setData(t, y)
        if not self.auto or len(y) == 0:
            return
        a = np.asarray(y, dtype=float)
        a = a[np.isfinite(a)]
        if not a.size:
            return
        lo, hi = float(a.min()), float(a.max())
        pad = 0.1 * (hi - lo)
        lo, hi = lo - pad, hi + pad
        if hi - lo < MIN_SPAN_MT:
            mid = (hi + lo) / 2
            lo, hi = mid - MIN_SPAN_MT / 2, mid + MIN_SPAN_MT / 2
        self.plot.setYRange(lo, hi, padding=0)


class RangeDialog(QtWidgets.QDialog):
    def __init__(self, parent, name, lo, hi):
        super().__init__(parent)
        self.setWindowTitle(f"Rango del eje Y — {name}")
        form = QtWidgets.QFormLayout(self)
        self.lo, self.hi = (QtWidgets.QDoubleSpinBox(decimals=3, singleStep=0.5, suffix=" mT") for _ in range(2))
        for sb, v in ((self.lo, lo), (self.hi, hi)):
            sb.setRange(-1000, 1000)
            sb.setValue(v)
        form.addRow("Inicio", self.lo)
        form.addRow("Fin", self.hi)
        self.all = QtWidgets.QCheckBox(f"Aplicar a {name} de todos los sensores")
        form.addRow(self.all)
        bb = QtWidgets.QDialogButtonBox(QtWidgets.QDialogButtonBox.StandardButton.Ok
                                        | QtWidgets.QDialogButtonBox.StandardButton.Cancel)
        bb.accepted.connect(self.accept)
        bb.rejected.connect(self.reject)
        form.addRow(bb)


def card_frame(title, color):
    card = QtWidgets.QFrame()
    card.setObjectName("card")
    lay = QtWidgets.QVBoxLayout(card)
    lay.setContentsMargins(10, 8, 10, 8)
    lay.setSpacing(4)
    head = QtWidgets.QHBoxLayout()
    dot = QtWidgets.QLabel("●")
    dot.setStyleSheet(f"color:{color};font-size:14px;background:transparent")
    t = QtWidgets.QLabel(title)
    t.setObjectName("title")
    head.addWidget(dot)
    head.addWidget(t)
    head.addStretch()
    chip = QtWidgets.QLabel()
    head.addWidget(chip)
    lay.addLayout(head)
    return card, lay, chip


def set_chip(chip, text, color):
    chip.setText(text)
    chip.setStyleSheet(f"color:{color};border:1px solid {color};border-radius:8px;padding:1px 7px;"
                       "font-size:11px;background:transparent")


# ------------------------------ ventana ---------------------------------------
class GridViewer(QtWidgets.QMainWindow):
    def __init__(self, reader, cfg, side):
        super().__init__()
        self.reader = reader
        self.setWindowTitle(f"StrideSensor — grilla de sensores (pie {side})")
        self.resize(1600, 1000)

        W = cfg["ancho_mm"]
        fx = (lambda x: W - x) if side == "izq" else (lambda x: x)
        self.th, self.th_total = cfg["umbral_mm"], cfg["umbral_total_mm"]
        self.side = side
        self.points = [dict(p, id=sensor_id(p["id"]), x=fx(p["x"]), idx=None, color=p.get("color", "#fff"),
                            cal=p.get("calibracion", cfg["calibracion"]),
                            ex=np.array(FOOT_AXES[p.get("eje_x", "+x")], float),
                            ey=np.array(FOOT_AXES[p.get("eje_y", "+y")], float)) for p in cfg["puntos"]][:5]
        # puntos del mapa: uno por sensor, o dos (medial, lateral) si el sensor es diferencial
        self.mpts = [dict(q, x=fx(q["x"])) for q in dif.map_points(cfg["puntos"][:5])]
        self.pos = np.array([[q["x"], q["y"]] for q in self.mpts], dtype=float)

        # estado
        self.cfg_sensor = (0, 2, 0, 2)
        self.n_sens = 0
        self.t0 = None
        self.wrap = self.last_us = 0
        self.data = []             # por sensor detectado: deques t, x, y, z
        self.state = []
        self.acc = []              # (Bx, By, Bz) desde el último refresco
        self.recent = []           # (Bx, By, Bz) de ~0.5 s, para la tara
        self.base = None           # distancia [mm] en la tara, por punto
        self.b0 = None             # (Bx, By, Bz) en la tara, por punto
        self.trail = deque()
        self.rate, self.rate_t = RateMeter(), time.time()

        # ---- barra superior
        central = QtWidgets.QWidget()
        root = QtWidgets.QVBoxLayout(central)
        root.setContentsMargins(12, 10, 12, 10)
        top = QtWidgets.QHBoxLayout()
        h = QtWidgets.QLabel("StrideSensor — sensores")
        h.setObjectName("title")
        top.addWidget(h)
        top.addSpacing(16)
        self.lbl_status = QtWidgets.QLabel("Esperando sensores…")
        self.lbl_status.setObjectName("muted")
        # Ignored: un mensaje largo no puede ensanchar la barra ni redimensionar la grilla
        self.lbl_status.setSizePolicy(QtWidgets.QSizePolicy.Policy.Ignored,
                                      QtWidgets.QSizePolicy.Policy.Preferred)
        self.lbl_status.setMinimumWidth(80)
        top.addWidget(self.lbl_status, 1)
        self.lbl_rate = QtWidgets.QLabel("Fs —")
        self.lbl_rate.setObjectName("muted")
        self.lbl_rate.setToolTip("Frecuencia de muestreo medida con el reloj de la ESP (t_us de cada línea D), "
                                 "no con la llegada al PC. Hueco = intervalo > 1.5 × la mediana.")
        top.addWidget(self.lbl_rate)
        top.addSpacing(16)
        top.addWidget(QtWidgets.QLabel("Ventana"))
        self.spin_win = QtWidgets.QDoubleSpinBox(suffix=" s", decimals=1, singleStep=0.5)
        self.spin_win.setRange(0.2, WINDOW_MAX_S)
        self.spin_win.setValue(WINDOW_S)
        top.addWidget(self.spin_win)
        self.btn_pause = QtWidgets.QPushButton("Pausa", checkable=True)
        self.btn_pause.setToolTip("Congela las gráficas para hacer zoom libre en X e Y (los datos se siguen guardando)")
        self.btn_pause.toggled.connect(self.set_paused)
        top.addWidget(self.btn_pause)
        b_auto = QtWidgets.QPushButton("Auto Y")
        b_auto.setToolTip("Vuelve todas las gráficas al rango Y automático")
        b_auto.clicked.connect(lambda: [fp.set_auto() for fp in self.field_plots])
        top.addWidget(b_auto)
        self.btn_log = QtWidgets.QPushButton("Mensajes", checkable=True)
        self.btn_log.setToolTip("Abre el registro de mensajes en una ventana aparte")
        top.addWidget(self.btn_log)
        if any(dif.is_dif(p) for p in self.points):
            b_cal = QtWidgets.QPushButton("Copiar calib.")
            b_cal.setToolTip("Copia la calibración de los sensores diferenciales para pegarla en pie_config.json")
            b_cal.clicked.connect(self.copy_calibration)
            top.addWidget(b_cal)
        top.addWidget(RecordButton(self.reader, self.note, {p["id"]: p["nombre"] for p in self.points}))
        b_tare = QtWidgets.QPushButton("Tara (sin carga)")
        b_tare.setObjectName("primary")
        b_tare.clicked.connect(self.tare)
        top.addWidget(b_tare)
        root.addLayout(top)

        # ---- grilla
        grid = QtWidgets.QGridLayout()
        grid.setSpacing(10)
        grid.addWidget(self.build_foot(cfg, fx, side), 0, 0)
        self.cards = []
        self.field_plots = []
        for k, p in enumerate(self.points):
            card = self.build_card(p)
            r, c = divmod(k + 1, 3)
            grid.addWidget(card, r, c)
        for r in range(2):
            grid.setRowStretch(r, 1)
        for c in range(3):
            grid.setColumnStretch(c, 1)
        root.addLayout(grid, 1)

        # registro de mensajes: ventana aparte opcional, nunca dentro del HUD
        self.log_win = QtWidgets.QWidget(self, QtCore.Qt.WindowType.Tool)
        self.log_win.setWindowTitle("Mensajes")
        self.log_win.resize(720, 320)
        lw = QtWidgets.QVBoxLayout(self.log_win)
        lw.setContentsMargins(6, 6, 6, 6)
        self.log = QtWidgets.QPlainTextEdit(readOnly=True)
        self.log.setMaximumBlockCount(5000)
        lw.addWidget(self.log)
        self.log_win.closeEvent = lambda e: (self.btn_log.setChecked(False), e.accept())
        self.btn_log.toggled.connect(self.toggle_log)
        self.setCentralWidget(central)

        self.note(f"guardando todo el serial en {self.reader.log_path}")
        self.note(f"calibración Bz->d: {cfg['calibracion'].get('fuente', '')}")
        self.timer = QtCore.QTimer(timeout=self.tick)
        self.timer.start(33)
        QtCore.QTimer.singleShot(500, lambda: self.reader.send("cfg"))
        self.draw_foot(np.zeros(len(self.mpts)), None)
        for p in self.points:
            if dif.is_dif(p):
                d = p["diferencial"]
                self.note(f"{p['nombre']}: diferencial " + ("calibrado" if dif.calibrated(d)
                          else "SIN CALIBRAR (botones Reposo / Máx. M / Máx. L de su tarjeta)"))
                for w in dif.check(d):
                    self.note(f"AVISO {p['nombre']}: {w}")

    # ---------- construcción
    def build_foot(self, cfg, fx, side):
        L, W = cfg["largo_mm"], cfg["ancho_mm"]
        xs = np.arange(0, W + GRID_MM, GRID_MM)
        ys = np.arange(0, L + GRID_MM, GRID_MM)
        gx, gy = np.meshgrid(xs, ys, indexing="ij")
        outline = [(fx(u * W), v * L) for u, v in FOOT_OUTLINE]
        self.mask = inside_polygon(gx, gy, outline)
        s = cfg["sigma_mm"]
        self.kern = np.array([np.exp(-((gx - x) ** 2 + (gy - y) ** 2) / (2 * s * s)) for x, y in self.pos])
        self.den = np.maximum(self.kern.sum(0), 1.0)
        scale = cfg.get("escala_max_pct", 100)

        card, lay, self.foot_chip = card_frame(f"Pie {'izquierdo' if fx(0) else 'derecho'} — carga", "#e6edf3")
        glw = pg.GraphicsLayoutWidget()
        glw.setBackground("#141a21")
        plot = glw.addPlot()
        plot.setAspectLocked(True)
        plot.hideAxis("left")
        plot.hideAxis("bottom")
        plot.setMenuEnabled(False)
        self.img = pg.ImageItem()
        self.img_rect = QtCore.QRectF(-GRID_MM / 2, -GRID_MM / 2, len(xs) * GRID_MM, len(ys) * GRID_MM)
        cmap = pg.colormap.get("inferno")
        self.img.setColorMap(cmap)
        self.img.setLevels((0, scale))
        plot.addItem(self.img)
        bar = pg.ColorBarItem(values=(0, scale), colorMap=cmap, width=12, label="% carga", interactive=False)
        bar.setImageItem(self.img, insert_in=plot)
        ox, oy = zip(*(outline + outline[:1]))
        plot.plot(ox, oy, pen=pg.mkPen("#ccc", width=2))
        plot.addItem(pg.ScatterPlotItem(pos=self.pos, size=11, brush=None,
                                        pen=[pg.mkPen(p["color"], width=3) for p in self.mpts]))
        self.foot_labels = []
        for p in self.mpts:
            t = pg.TextItem(anchor=(0.5, 1.5), color=p["color"])
            t.setPos(p["x"], p["y"])
            plot.addItem(t)
            self.foot_labels.append(t)
        self.trail_curve = plot.plot(pen=pg.mkPen("#0cf", width=2))
        self.cop = pg.ScatterPlotItem(size=16, symbol="+", pen=pg.mkPen("#0cf", width=3))
        plot.addItem(self.cop)
        self.foot_stack = QtWidgets.QStackedWidget()
        self.foot_stack.addWidget(glw)
        self.insole = None
        self.btn_3d = QtWidgets.QPushButton("3D", checkable=True)
        self.btn_3d.setToolTip("Alterna entre el mapa de calor 2D y la plantilla 3D")
        self.btn_3d.toggled.connect(self.set_3d)
        if Insole3D is None:
            self.btn_3d.setEnabled(False)
            self.btn_3d.setToolTip(f"Vista 3D no disponible: {GL_ERROR} (pip install PyOpenGL)")
        self.cfg_3d = dict(cfg, puntos=dif.map_points(cfg["puntos"][:5]))
        lay.itemAt(0).layout().addWidget(self.btn_3d)
        lay.addWidget(self.foot_stack, 1)
        # controles 3D, debajo del mapa
        self.row_3d = QtWidgets.QWidget()
        r3 = QtWidgets.QHBoxLayout(self.row_3d)
        r3.setContentsMargins(0, 0, 0, 0)
        r3.addWidget(QtWidgets.QLabel("Sensibilidad cortante"))
        self.sl_shear = QtWidgets.QSlider(QtCore.Qt.Orientation.Horizontal)
        self.sl_shear.setRange(0, SHEAR_MAX)
        self.sl_shear.setValue(SHEAR_DEFAULT)
        self.sl_shear.setToolTip("mm de desplazamiento dibujado por cada mT de cambio en Bx/By (sin calibrar)")
        r3.addWidget(self.sl_shear, 1)
        lbl = QtWidgets.QLabel(f"{SHEAR_DEFAULT} mm/mT")
        lbl.setMinimumWidth(64)
        self.sl_shear.valueChanged.connect(lambda v: lbl.setText(f"{v} mm/mT"))
        r3.addWidget(lbl)
        b_iso = QtWidgets.QPushButton("Vista iso")
        b_iso.setToolTip("Vuelve a la vista isométrica (arrastrar = girar, rueda = zoom)")
        b_iso.clicked.connect(lambda: self.insole and self.insole.reset_view())
        r3.addWidget(b_iso)
        self.row_3d.setVisible(False)
        lay.addWidget(self.row_3d)
        self.foot_sub = QtWidgets.QLabel("Pulsar Tara SIN carga para empezar")
        self.foot_sub.setObjectName("muted")
        lay.addWidget(self.foot_sub)
        return card

    def build_card(self, p):
        card, lay, chip = card_frame(f"{p['nombre']}  ({p['id']})", p["color"])
        set_chip(chip, "no conectado", BAD)
        row = QtWidgets.QHBoxLayout()
        row.setSpacing(6)
        glw = pg.GraphicsLayoutWidget()
        glw.setBackground("#141a21")
        glw.ci.setSpacing(2)
        fps = []
        for k, (name, color) in enumerate(AXES):
            plot = glw.addPlot(row=k, col=0)
            fp = FieldPlot(plot, name, color, self.on_plot_menu)
            if k < 2:
                plot.getAxis("bottom").setStyle(showValues=False)
            else:
                plot.setLabel("bottom", "t", "s")
            if self.field_plots or fps:                       # X enlazado entre todas las gráficas
                plot.setXLink((self.field_plots or fps)[0].plot)
            fps.append(fp)
        self.field_plots.extend(fps)
        row.addWidget(glw, 1)
        if dif.is_dif(p):
            bar = FlexBars(p["color"])
        else:
            d_max = distance_mm(p["cal"]["z_min_mT"], p["cal"])[0]
            bar = DistanceBar(p["color"], max(d_max, 1.0))
        row.addWidget(bar)
        lay.addLayout(row, 1)
        if dif.is_dif(p):                          # captura de la calibración diferencial
            cal = QtWidgets.QHBoxLayout()
            tips = {"reposo": "Sin carga", "medial": "Solo el imán medial hundido al máximo",
                    "lateral": "Solo el imán lateral hundido al máximo"}
            for pose, txt in (("reposo", "Reposo"), ("medial", "Máx. M"), ("lateral", "Máx. L")):
                b = QtWidgets.QPushButton(txt)
                b.setToolTip(tips[pose] + ": guarda la media de las últimas 150 muestras")
                b.clicked.connect(lambda _, pt=p, ps=pose: self.capture(pt, ps))
                cal.addWidget(b)
            lay.addLayout(cal)
        vals = QtWidgets.QLabel("—")
        vals.setStyleSheet("background:transparent")
        lay.addWidget(vals)
        self.cards.append(dict(chip=chip, plots=fps, bar=bar, vals=vals))
        return card

    # ---------- interacción
    def on_plot_menu(self, action, fp):
        k = AXES.index(next(a for a in AXES if a[0] == fp.name))
        same = [c["plots"][k] for c in self.cards]
        if action == "auto_comp":
            for f in same:
                f.set_auto()
        elif action == "auto_all":
            for f in self.field_plots:
                f.set_auto()
        elif action == "range":
            lo, hi = fp.plot.getViewBox().viewRange()[1]
            dlg = RangeDialog(self, fp.name, lo, hi)
            if dlg.exec() and dlg.hi.value() > dlg.lo.value():
                for f in (same if dlg.all.isChecked() else [fp]):
                    f.set_range(dlg.lo.value(), dlg.hi.value())

    def set_3d(self, on):
        if on and self.insole is None:          # se crea al primer uso (contexto OpenGL)
            self.insole = Insole3D(self.cfg_3d, self.side)
            self.foot_stack.addWidget(self.insole)
        self.foot_stack.setCurrentIndex(1 if on else 0)
        self.btn_3d.setText("2D" if on else "3D")
        self.row_3d.setVisible(on)

    def set_paused(self, paused):
        for fp in self.field_plots:
            fp.plot.setMouseEnabled(x=paused, y=True)

    def toggle_log(self, on):
        self.log_win.setVisible(on)
        if on:
            self.btn_log.setText("Mensajes")
            self.log_win.raise_()

    def note(self, text):
        self.log.appendPlainText(f"{time.strftime('%H:%M:%S')}  {text}")
        first = text.split("\n")[0]
        self.lbl_status.setText(first)
        self.lbl_status.setToolTip(text)
        if "AVISO" in text and not self.btn_log.isChecked():
            self.btn_log.setText("Mensajes (!)")

    def tare(self):
        if not self.recent or not any(self.recent):
            self.note("tara: sin datos todavía")
            return
        self.base, self.b0 = [], []
        for p in self.points:
            i = p["idx"]
            r = np.array(self.recent[i]) if i is not None and self.recent[i] else None
            self.b0.append(r.mean(0) if r is not None else np.full(3, math.nan))
            self.base.append(distance_mm(self.b0[-1][2], p["cal"])[0] if r is not None and not dif.is_dif(p)
                             else math.nan)
        self.trail.clear()
        self.reader.recording.comment("tara")
        self.note("tara (d sin carga): " + ", ".join(
            f"{p['nombre']}=" + ("diferencial" if dif.is_dif(p) else "—" if math.isnan(b) else f"{b:.2f} mm")
            for p, b in zip(self.points, self.base)))

    def capture(self, p, pose):
        i = p["idx"]
        if i is None or i >= len(self.recent) or not self.recent[i]:
            self.note(f"{p['nombre']}: sin datos del sensor")
            return
        txt = dif.capture(p, pose, np.array(self.recent[i]).mean(0))
        self.reader.recording.comment("calibración diferencial " + txt.split("\n")[0])
        for line in txt.split("\n"):
            self.note(line.strip())

    def copy_calibration(self):
        txt = dif.snippet(self.points)
        QtWidgets.QApplication.clipboard().setText(txt)
        self.btn_log.setChecked(True)
        self.note("calibración copiada al portapapeles (pegar en pie_config.json):")
        for line in txt.split("\n"):
            self.log.appendPlainText("    " + line)

    # ---------- protocolo
    def on_line(self, line):
        f = line.split(",")
        if line.startswith("D,"):
            self.on_data(f)
        elif line.startswith("S,"):
            self.n_sens = int(f[1])
            ids = [sensor_id(s) for s in f[2:2 + self.n_sens]]
            self.data = [[deque(maxlen=100000) for _ in range(4)] for _ in range(self.n_sens)]
            self.state = ["—"] * self.n_sens
            self.acc = [[] for _ in range(self.n_sens)]
            self.last_b = [np.full(3, math.nan) for _ in range(self.n_sens)]
            self.recent = [deque(maxlen=150) for _ in range(self.n_sens)]
            self.base = self.b0 = None
            self.t0 = None
            for p in self.points:
                p["idx"] = ids.index(p["id"]) if p["id"] in ids else None
            known = {p["id"]: p["nombre"] for p in self.points}
            self.note(f"{self.n_sens} sensor(es): " + ", ".join(f"{known.get(s, '?')}={s}" for s in ids)
                      + " — pulsar Tara sin carga")
            missing = [f"{p['nombre']} ({p['id']})" for p in self.points if p["idx"] is None]
            if missing:
                self.note(f"AVISO: no se detectó {', '.join(missing)}")
            extra = [s for s in ids if s not in known]
            if extra:
                self.note(f"AVISO: sensores sin punto en el config (no se muestran): {', '.join(extra)}")
        elif line.startswith("C,"):
            g, r = int(f[1]), int(f[2])
            self.cfg_sensor = tuple(int(v) for v in f[1:5])
            self.base = self.b0 = None
            sxy, sz = SENS_XY[g] * 2 ** r, SENS_Z[g] * 2 ** r
            for c in self.cards:
                for fp, s in zip(c["plots"], (sxy, sxy, sz)):
                    for sign, ln in zip((1, -1), fp.limits):
                        ln.setValue(sign * s * LIMIT[r] / 1000)
            self.note(f"config: gain={f[1]} res={f[2]} osr={f[3]} filt={f[4]} — repetir la Tara")
        else:
            self.note(line.lstrip("#"))

    def on_data(self, f):
        n = self.n_sens
        if len(f) != 2 + 6 * n:
            return
        g, r = self.cfg_sensor[:2]
        sens = (SENS_XY[g] * 2 ** r / 1000, SENS_XY[g] * 2 ** r / 1000, SENS_Z[g] * 2 ** r / 1000)
        t_us = int(f[1])
        if self.t0 is None:
            self.t0, self.wrap, self.last_us = t_us, 0, t_us
        if t_us < self.last_us:                       # micros() da la vuelta cada ~71 min
            self.wrap += 1 << 32
        self.last_us = t_us
        t = (t_us + self.wrap - self.t0) / 1e6
        self.rate.add(t_us)
        for i in range(n):
            sm, rm, *raw = (int(v) for v in f[2 + 6 * i: 8 + 6 * i])
            d = self.data[i]
            d[0].append(t)
            if sm < 0 or sm & 0x10 or rm < 0 or rm & 0x10:
                self.state[i] = "ERR " + status_text(rm if 0 <= sm and not sm & 0x10 else sm)
                for k in range(3):
                    d[k + 1].append(math.nan)
                continue
            lsb = [signed(v, r) for v in raw[1:]]
            for k in range(3):
                d[k + 1].append(lsb[k] * sens[k])
            self.state[i] = "SAT" if any(abs(v) >= 0.98 * LIMIT[r] for v in lsb) else "OK"
            b = tuple(lsb[k] * sens[k] for k in range(3))
            self.acc[i].append(b)
            self.recent[i].append(b)

    # ---------- bucle
    def tick(self):
        while not self.reader.lines.empty():
            line = self.reader.lines.get_nowait()
            try:
                self.on_line(line)
            except (ValueError, IndexError):
                self.note(f"línea no válida: {line}")
        now = time.time()
        if now - self.rate_t >= 1.0:
            self.rate_t = now
            self.lbl_rate.setText(self.rate.text())
        if not self.n_sens:
            return

        # --- gráficas
        paused, win = self.btn_pause.isChecked(), self.spin_win.value()
        t_end = None
        if not paused:
            for c, p in zip(self.cards, self.points):
                i = p["idx"]
                if i is None or not self.data[i][0]:
                    continue
                # solo las muestras de la ventana, contadas desde el final (sin copiar todo el historial)
                t0 = self.data[i][0][-1] - win
                n = next((k for k, v in enumerate(reversed(self.data[i][0])) if v < t0), len(self.data[i][0]))
                t = list(islice(reversed(self.data[i][0]), n))[::-1]
                for k, fp in enumerate(c["plots"]):
                    fp.update(t, list(islice(reversed(self.data[i][k + 1]), n))[::-1])
                t_end = t[-1] if t_end is None else max(t_end, t[-1])
            if t_end is not None:
                self.field_plots[0].plot.setXRange(t_end - win, t_end, padding=0)   # el resto está enlazado

        # --- distancias, carga y mapa
        # sin muestras nuevas en este refresco: se mantiene el último valor (evita parpadeos)
        self.last_b = [np.mean(a, axis=0) if a else b for a, b in zip(self.acc, self.last_b)]
        bz = [b[2] for b in self.last_b]
        self.acc = [[] for _ in range(self.n_sens)]
        dist, in_range, loads = [], [], []       # loads: por sensor, [c] o [c_medial, c_lateral] [mm]
        flex = []                                 # por sensor: (a_medial, a_lateral) o None
        for row, p in enumerate(self.points):
            i = p["idx"]
            nout = 2 if dif.is_dif(p) else 1
            flex.append(None)
            if i is None or math.isnan(bz[i]):
                dist.append(math.nan)
                in_range.append(True)
                loads.append([math.nan] * nout)
                continue
            if dif.is_dif(p):
                dist.append(math.nan)
                in_range.append(True)
                if self.b0 is None or np.isnan(self.b0[row]).any() or self.state[i] != "OK":
                    loads.append([math.nan] * 2)
                    continue
                a = dif.unmix(self.last_b[i] - self.b0[row], p["diferencial"])
                flex[row] = a
                fmax = p["diferencial"].get("flexion_max_mm", 3.0)
                loads.append([v * fmax if v * fmax > self.th else (math.nan if math.isnan(v) else 0.0) for v in a])
                continue
            d, ok = distance_mm(bz[i], p["cal"])
            dist.append(d)
            in_range.append(ok)
            if self.base is None or math.isnan(self.base[row]) or self.state[i] != "OK":
                loads.append([math.nan])
            else:
                comp = self.base[row] - d
                loads.append([comp if comp > self.th else 0.0])

        loads_m = [v for l in loads for v in l]  # mismo orden que self.mpts
        valid = np.nan_to_num(np.array(loads_m, float))
        total = valid.sum()
        pct = np.zeros(len(self.mpts))
        cop = None
        if self.base is None:
            self.foot_sub.setText("Pulsar Tara SIN carga para empezar")
        elif total < self.th_total:
            self.foot_sub.setText(f"Sin carga (compresión total {total:.2f} mm < {self.th_total} mm)")
        else:
            pct = 100 * valid / total
            cop = (pct[:, None] * self.pos).sum(0) / 100
            self.trail.append((now, cop))
            self.foot_sub.setText(f"Compresión total {total:.2f} mm · COP x={cop[0]:.0f} y={cop[1]:.0f} mm")
        while self.trail and now - self.trail[0][0] > TRAIL_S:
            self.trail.popleft()
        if self.foot_stack.currentIndex() == 1:
            self.insole.set_state(self.shear_vectors(), valid, pct)
        else:
            self.draw_foot(pct, cop)

        # --- tarjetas
        k0 = 0                                    # índice del primer punto del mapa de cada sensor
        for row, (c, p) in enumerate(zip(self.cards, self.points)):
            i, k, k0 = p["idx"], k0, k0 + len(loads[row])
            is_dif = dif.is_dif(p)
            if i is None:
                set_chip(c["chip"], "no conectado", BAD)
                if is_dif:
                    c["bar"].set_values((math.nan, math.nan), "—")
                else:
                    c["bar"].set_values(math.nan, math.nan, False)
                continue
            state = self.state[i]
            color = OK if state == "OK" else (WARN if state == "SAT" else BAD)
            if is_dif:
                calib = dif.calibrated(p["diferencial"])
                c["bar"].set_values(flex[row] or (math.nan, math.nan),
                                    "sin calibrar" if not calib else "pulsar Tara" if self.b0 is None else "flexión")
                if state == "OK" and not calib:
                    state, color = "sin calibrar", WARN
                share = f"M {pct[k]:.0f}% L {pct[k + 1]:.0f}% · " if cop is not None else ""
            else:
                base = self.base[row] if self.base is not None else math.nan
                c["bar"].set_values(dist[row], base, not in_range[row])
                if state == "OK" and not in_range[row]:
                    state, color = "fuera de calibración", WARN
                share = f"{pct[k]:.0f}% · " if cop is not None else ""
            set_chip(c["chip"], share + state, color)
            d = self.data[i]
            if d[0]:
                c["vals"].setText("   ".join(f"<span style='color:{col}'>{n} <b>{d[k + 1][-1]:+.2f}</b></span>"
                                               for k, (n, col) in enumerate(AXES)) + " mT")

    def shear_vectors(self):
        """Desplazamiento de la capa superior en cada sensor [mm de dibujo], en ejes del dibujo.
        ΔB = B - B(tara) en ejes del sensor, × signo de Bz (polaridad del imán: el desplazamiento
        del imán tiene el signo de Bx·Bz en un dipolo), rotado a ejes del pie con eje_x / eje_y."""
        out = np.zeros((len(self.mpts), 2))     # uno por punto del mapa; los diferenciales quedan en 0
        if self.b0 is None:
            return out
        k = self.sl_shear.value()
        for m, q in enumerate(self.mpts):
            row = q["row"]
            p = self.points[row]
            i = p["idx"]
            if dif.is_dif(p) or i is None or self.state[i] != "OK" or np.isnan(self.b0[row]).any():
                continue
            d = (self.last_b[i][:2] - self.b0[row][:2]) * math.copysign(1, self.b0[row][2])
            v = d[0] * p["ex"] + d[1] * p["ey"]
            if self.side == "izq":
                v[0] = -v[0]                     # el dibujo del pie izquierdo está espejado en x
            out[m] = k * v
        return out

    def draw_foot(self, pct, cop):
        img = np.where(self.mask, np.tensordot(pct, self.kern, axes=1) / self.den, np.nan)
        self.img.setImage(img, autoLevels=False)
        self.img.setRect(self.img_rect)
        for t, v in zip(self.foot_labels, pct):
            t.setText(f"{v:.0f}%")
        self.cop.setData(pos=[cop] if cop is not None else [])
        if self.trail:
            tr = np.array([c for _, c in self.trail])
            self.trail_curve.setData(tr[:, 0], tr[:, 1])
        else:
            self.trail_curve.setData([], [])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port")
    ap.add_argument("--config", default=str(HERE / "pie_config.json"))
    ap.add_argument("--pie", choices=["der", "izq"], help="pie (por defecto, el del config)")
    args = ap.parse_args()
    cfg = json.loads(Path(args.config).read_text(encoding="utf-8"))
    port = args.port or find_port()
    if not port:
        raise SystemExit("No se encontró puerto serial; usar --port")
    reader = Reader(port)
    reader.start()
    pg.setConfigOptions(antialias=True, background="#141a21", foreground="#c9d1d9")
    app = QtWidgets.QApplication([])
    app.setStyleSheet(STYLE)
    win = GridViewer(reader, cfg, args.pie or cfg.get("pie", "der"))
    win.show()
    app.exec()


if __name__ == "__main__":
    main()
