#!/usr/bin/env python3
"""
viewer_pie.py — Visor EXPERIMENTAL de distribución de carga en el pie (solo eje Z).

  - Mapa de calor sobre la silueta del pie: cada sensor aporta su % de la carga total,
    interpolado con gaussianas entre los puntos.
  - Bz -> distancia imán-sensor con la curva del banco de calibración (pie_config.json,
    "calibracion"): d = poly(|Bz|^(-1/3)). Por ahora la del primer sensor para todos.
  - Carga de cada sensor = compresión = d en la tara − d  [mm]. Pulsar "Tara" SIN carga.
  - Centro de presión (COP) y su estela de los últimos segundos.
  - Posiciones de los sensores en pie_config.json (o --config otro.json).

Uso:
    python viewer_pie.py                     # autodetecta el puerto, pie derecho
    python viewer_pie.py --port COM5 --pie izq
"""

import argparse
import json
import math
import time
from collections import deque
from pathlib import Path

import numpy as np
import pyqtgraph as pg
from pyqtgraph.Qt import QtCore, QtWidgets

from viewer import LIMIT, SENS_Z, Reader, find_port, signed, status_text

HERE = Path(__file__).resolve().parent
TRAIL_S = 2.0          # duración de la estela del COP
GRID_MM = 2.0          # resolución del mapa

# Silueta de un pie derecho visto desde arriba, normalizada (x: 0 medial -> 1 lateral, y: 0 talón -> 1 punta)
FOOT_OUTLINE = [
    (0.50, 0.00), (0.70, 0.02), (0.82, 0.08), (0.86, 0.18), (0.84, 0.32), (0.86, 0.46),
    (0.92, 0.58), (0.98, 0.68), (0.97, 0.78), (0.90, 0.85), (0.78, 0.90), (0.64, 0.94),
    (0.50, 0.97), (0.38, 1.00), (0.24, 1.00), (0.12, 0.96), (0.05, 0.87), (0.02, 0.74),
    (0.10, 0.60), (0.20, 0.48), (0.22, 0.36), (0.18, 0.20), (0.22, 0.08), (0.34, 0.02),
]


def distance_mm(bz, cal):
    """Bz [mT] -> (distancia [mm], dentro del rango calibrado). Fuera del rango se recorta."""
    zmin, zmax = cal["z_min_mT"], cal["z_max_mT"]
    a = min(max(abs(bz), zmin), zmax)
    return float(np.polyval(cal["coef"], a ** (-1 / 3))), zmin <= abs(bz) <= zmax


def inside_polygon(px, py, poly):
    """Máscara booleana de los puntos (px, py) dentro del polígono (ray casting)."""
    inside = np.zeros(px.shape, dtype=bool)
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        crosses = (y1 > py) != (y2 > py)
        x_at = x1 + (py - y1) * (x2 - x1) / (y2 - y1 + 1e-12)
        inside ^= crosses & (px < x_at)
    return inside


class PieViewer(QtWidgets.QMainWindow):
    def __init__(self, reader, cfg, side):
        super().__init__()
        self.reader = reader
        self.setWindowTitle(f"StrideSensor — distribución de carga (pie {side}, eje Z)")
        self.resize(1250, 850)

        L, W = cfg["largo_mm"], cfg["ancho_mm"]
        mirror = side == "izq"
        fx = (lambda x: W - x) if mirror else (lambda x: x)
        self.sigma = cfg["sigma_mm"]
        self.th = cfg["umbral_mm"]
        self.th_total = cfg["umbral_total_mm"]
        # cada punto puede tener su propia "calibracion"; si no, usa la global
        self.points = [dict(p, x=fx(p["x"]), cal=p.get("calibracion", cfg["calibracion"]))
                       for p in cfg["puntos"]]
        self.pos = np.array([[p["x"], p["y"]] for p in self.points], dtype=float)

        # rejilla y máscara del pie
        xs = np.arange(0, W + GRID_MM, GRID_MM)
        ys = np.arange(0, L + GRID_MM, GRID_MM)
        self.gx, self.gy = np.meshgrid(xs, ys, indexing="ij")          # [x, y] para ImageItem
        outline = [(fx(u * W), v * L) for u, v in FOOT_OUTLINE]
        self.mask = inside_polygon(self.gx, self.gy, outline)
        # pesos gaussianos de cada sensor sobre la rejilla (se calculan una vez)
        d2 = [(self.gx - x) ** 2 + (self.gy - y) ** 2 for x, y in self.pos]
        self.kern = np.array([np.exp(-v / (2 * self.sigma ** 2)) for v in d2])
        # Cerca de los sensores (suma de pesos >= 1) es un promedio ponderado: en cada sensor vale su %.
        # Lejos (suma < 1) se desvanece hacia 0.
        self.den = np.maximum(self.kern.sum(0), 1.0)
        self.scale = cfg.get("escala_max_pct", 100)

        # estado
        self.cfg_sensor = (0, 2, 0, 2)
        self.n_sens = 0
        self.acc = []              # Bz acumulado desde el último refresco, por sensor
        self.recent = []           # Bz de ~0.5 s, para la tara
        self.base = None           # distancia [mm] en la tara, por punto
        self.state = []
        self.trail = deque()
        self.note_cal = cfg["calibracion"].get("fuente", "")

        # ---- mapa
        glw = pg.GraphicsLayoutWidget()
        self.plot = glw.addPlot()
        self.plot.setAspectLocked(True)
        self.plot.hideAxis("left")
        self.plot.hideAxis("bottom")
        self.img = pg.ImageItem()
        self.rect = QtCore.QRectF(-GRID_MM / 2, -GRID_MM / 2, len(xs) * GRID_MM, len(ys) * GRID_MM)
        cmap = pg.colormap.get("inferno")
        self.img.setColorMap(cmap)
        self.img.setLevels((0, self.scale))
        self.plot.addItem(self.img)
        bar = pg.ColorBarItem(values=(0, self.scale), colorMap=cmap, label="% de la carga", interactive=False)
        bar.setImageItem(self.img, insert_in=self.plot)
        ox, oy = zip(*(outline + outline[:1]))
        self.plot.plot(ox, oy, pen=pg.mkPen("#ccc", width=2))
        self.scatter = pg.ScatterPlotItem(pos=self.pos, size=14, pen=pg.mkPen("w", width=2), brush=None)
        self.plot.addItem(self.scatter)
        self.labels = []
        for p in self.points:
            t = pg.TextItem(anchor=(0.5, 1.4), color="w")
            t.setPos(p["x"], p["y"])
            self.plot.addItem(t)
            self.labels.append(t)
        self.trail_curve = self.plot.plot(pen=pg.mkPen("#0cf", width=2))
        self.cop = pg.ScatterPlotItem(size=18, symbol="+", pen=pg.mkPen("#0cf", width=3))
        self.plot.addItem(self.cop)

        # ---- panel
        panel = QtWidgets.QWidget()
        pl = QtWidgets.QVBoxLayout(panel)
        btn = QtWidgets.QPushButton("Tara (sin carga)")
        btn.clicked.connect(self.tare)
        pl.addWidget(btn)
        self.lbl = QtWidgets.QLabel("Esperando sensores…")
        pl.addWidget(self.lbl)
        self.table = QtWidgets.QTableWidget(len(self.points), 6)
        self.table.setHorizontalHeaderLabels(["Punto", "Bz [mT]", "d [mm]", "Compresión [mm]", "%", "Estado"])
        self.table.horizontalHeader().setStretchLastSection(True)
        self.table.setMaximumHeight(170)
        for i, p in enumerate(self.points):
            self.table.setItem(i, 0, QtWidgets.QTableWidgetItem(f"S{p['sensor']} {p['nombre']}"))
        pl.addWidget(self.table)
        pl.addWidget(QtWidgets.QLabel("Mensajes del ESP32"))
        self.log = QtWidgets.QPlainTextEdit(readOnly=True)
        self.log.setMaximumBlockCount(5000)
        pl.addWidget(self.log, 1)
        b_copy = QtWidgets.QPushButton("Copiar")
        b_copy.clicked.connect(lambda: QtWidgets.QApplication.clipboard().setText(
            self.log.toPlainText() + f"\n[log completo: {self.reader.log_path}]\n"))
        pl.addWidget(b_copy)

        split = QtWidgets.QSplitter()
        split.addWidget(glw)
        split.addWidget(panel)
        split.setStretchFactor(0, 2)
        split.setStretchFactor(1, 1)
        self.setCentralWidget(split)

        self.note(f"guardando todo el serial en {self.reader.log_path}")
        self.note(f"calibración Bz->d: {self.note_cal}")
        self.timer = QtCore.QTimer(timeout=self.tick)
        self.timer.start(33)
        QtCore.QTimer.singleShot(500, lambda: self.reader.send("cfg"))
        self.draw(np.zeros(len(self.points)), None)

    def note(self, text):
        self.log.appendPlainText(f"{time.strftime('%H:%M:%S')}  {text}")

    def tare(self):
        if not self.recent or not any(self.recent):
            self.note("tara: sin datos todavía")
            return
        self.base = []
        for p in self.points:
            i = p["sensor"] - 1
            r = self.recent[i] if i < self.n_sens else None
            self.base.append(distance_mm(np.mean(r), p["cal"])[0] if r else math.nan)
        self.trail.clear()
        self.note("tara (d sin carga): " + ", ".join(
            f"{p['nombre']}={b:.2f} mm" for p, b in zip(self.points, self.base)))

    # ---------- protocolo
    def on_line(self, line):
        f = line.split(",")
        if line.startswith("S,"):
            self.n_sens = int(f[1])
            self.acc = [[] for _ in range(self.n_sens)]
            self.recent = [deque(maxlen=150) for _ in range(self.n_sens)]
            self.state = ["—"] * self.n_sens
            self.base = None
            self.note(f"{self.n_sens} sensor(es): {', '.join(f[2:])} — pulsar Tara sin carga")
            missing = [p["sensor"] for p in self.points if p["sensor"] > self.n_sens]
            if missing:
                self.note(f"AVISO: el config usa S{missing} pero solo hay {self.n_sens} sensores")
        elif line.startswith("C,"):
            self.cfg_sensor = tuple(int(v) for v in f[1:5])
            self.base = None
            self.note(f"config: gain={f[1]} res={f[2]} osr={f[3]} filt={f[4]} — repetir la Tara")
        elif line.startswith("D,"):
            if len(f) != 2 + 6 * self.n_sens:
                return
            g, r = self.cfg_sensor[:2]
            sz = SENS_Z[g] * 2 ** r / 1000
            for i in range(self.n_sens):
                sm, rm, _, _, _, z = (int(v) for v in f[2 + 6 * i: 8 + 6 * i])
                if sm < 0 or sm & 0x10 or rm < 0 or rm & 0x10:
                    self.state[i] = "ERR " + status_text(rm if 0 <= sm and not sm & 0x10 else sm)
                    continue
                lsb = signed(z, r)
                self.state[i] = "SAT" if abs(lsb) >= 0.98 * LIMIT[r] else "OK"
                self.acc[i].append(lsb * sz)
                self.recent[i].append(lsb * sz)
        else:
            self.note(line.lstrip("#"))

    # ---------- cálculo y dibujo
    def tick(self):
        while not self.reader.lines.empty():
            try:
                self.on_line(self.reader.lines.get_nowait())
            except (ValueError, IndexError) as e:
                self.note(f"línea no válida ({e})")
        if not self.n_sens:
            return

        bz = [np.mean(a) if a else math.nan for a in self.acc]
        self.acc = [[] for _ in range(self.n_sens)]
        dist, in_range = [], []
        for p in self.points:
            i = p["sensor"] - 1
            if i >= self.n_sens or math.isnan(bz[i]):
                dist.append(math.nan)
                in_range.append(True)
                continue
            d, ok = distance_mm(bz[i], p["cal"])
            dist.append(d)
            in_range.append(ok)
        nan = [math.nan] * len(self.points)
        if self.base is None:
            self.lbl.setText("Pulsar Tara SIN carga para empezar")
            self.fill_table(bz, dist, in_range, nan, nan)
            return

        loads = []
        for row, p in enumerate(self.points):
            i = p["sensor"] - 1
            if i >= self.n_sens or math.isnan(dist[row]) or self.state[i] != "OK":
                loads.append(math.nan)
                continue
            comp = self.base[row] - dist[row]
            loads.append(comp if comp > self.th else 0.0)
        valid = np.nan_to_num(np.array(loads))
        total = valid.sum()
        now = time.time()
        if total < self.th_total:
            pct = np.zeros(len(self.points))
            self.lbl.setText(f"Sin carga (compresión total {total:.2f} mm < {self.th_total} mm)")
            cop = None
        else:
            pct = 100 * valid / total
            cop = (pct[:, None] * self.pos).sum(0) / 100
            self.trail.append((now, cop))
            self.lbl.setText(f"Compresión total: {total:.2f} mm   COP: x={cop[0]:.0f} mm, y={cop[1]:.0f} mm")
        while self.trail and now - self.trail[0][0] > TRAIL_S:
            self.trail.popleft()
        self.draw(pct, cop)
        self.fill_table(bz, dist, in_range, loads, pct)

    def draw(self, pct, cop):
        img = np.where(self.mask, np.tensordot(pct, self.kern, axes=1) / self.den, np.nan)
        self.img.setImage(img, autoLevels=False)
        self.img.setRect(self.rect)                 # píxeles -> mm (tras cada setImage)
        for t, p, v in zip(self.labels, self.points, pct):
            t.setText(f"{p['nombre']}\n{v:.0f}%")
        if cop is None:
            self.cop.setData([])
        else:
            self.cop.setData(pos=[cop])
        if self.trail:
            tr = np.array([c for _, c in self.trail])
            self.trail_curve.setData(tr[:, 0], tr[:, 1])
        else:
            self.trail_curve.setData([], [])

    def fill_table(self, bz, dist, in_range, loads, pct):
        def cell(r, c, text, color=None):
            item = QtWidgets.QTableWidgetItem(text)
            if color:
                item.setForeground(pg.mkColor(color))
            self.table.setItem(r, c, item)

        for row, p in enumerate(self.points):
            i = p["sensor"] - 1
            if i >= self.n_sens:
                cell(row, 5, "no conectado", "#d00")
                continue
            cell(row, 1, f"{bz[i]:.2f}")
            cell(row, 2, f"{dist[row]:.2f}" + ("" if in_range[row] else " *"))
            cell(row, 3, f"{loads[row]:.2f}")
            cell(row, 4, f"{pct[row]:.0f}")
            state = self.state[i]
            if state == "OK" and not in_range[row]:
                state = "OK, fuera de calibración (*)"
            cell(row, 5, state, "#3a3" if state == "OK" else ("#c80" if state.startswith("OK") else "#d00"))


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
    app = QtWidgets.QApplication([])
    win = PieViewer(reader, cfg, args.pie or cfg.get("pie", "der"))
    win.show()
    app.exec()


if __name__ == "__main__":
    main()
