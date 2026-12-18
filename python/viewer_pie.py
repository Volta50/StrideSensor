#!/usr/bin/env python3
"""
viewer_pie.py — Visor EXPERIMENTAL de distribución de carga en el pie (solo eje Z).

  - Mapa de calor sobre la silueta del pie: cada sensor aporta su % de la carga total,
    interpolado con gaussianas entre los puntos.
  - Bz -> distancia imán-sensor con la curva del banco de calibración (pie_config.json,
    "calibracion"): d = poly(|Bz|^(-1/3)). Por ahora la del primer sensor para todos.
  - Carga de cada sensor = compresión = d en la tara − d  [mm]. Pulsar "Tara" SIN carga.
  - Centro de presión (COP) y su estela de los últimos segundos.
  - Posiciones, nombres y colores de los sensores en pie_config.json (o --config otro.json).
    Cada punto se identifica por "<bus>:<addr>" (línea S del firmware), no por el orden de detección.
  - "Grabar CSV": guarda cada muestra en capturas/ (formato en el README principal).
  - Puntos con "diferencial" (talón y mediopié): dos imanes sobre un sensor; cada uno sale en el
    mapa como dos puntos, medial y lateral (ver diferencial.py). Su calibración se captura en el
    panel "Imanes diferenciales" y se copia a pie_config.json con "Copiar calibración".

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

import diferencial as dif
from registro import RecordButton
from viewer import LIMIT, SENS_XY, SENS_Z, RateMeter, Reader, find_port, sensor_id, signed, status_text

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
    """Bz [mT] -> (distancia [mm], dentro del rango calibrado). Fuera del rango se recorta.
    "offset_mm" (opcional) se suma al polinomio: corrige un offset del banco de calibración."""
    zmin, zmax = cal["z_min_mT"], cal["z_max_mT"]
    a = min(max(abs(bz), zmin), zmax)
    d = float(np.polyval(cal["coef"], a ** (-1 / 3))) + cal.get("offset_mm", 0.0)
    return d, zmin <= abs(bz) <= zmax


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
        # "idx" = posición del sensor en la línea D (None si no está conectado); se fija al llegar la línea S
        self.points = [dict(p, id=sensor_id(p["id"]), x=fx(p["x"]), idx=None, color=p.get("color", "#fff"),
                            cal=p.get("calibracion", cfg["calibracion"])) for p in cfg["puntos"]]
        # puntos del mapa: uno por sensor, o dos (medial, lateral) si el sensor es diferencial
        self.mpts = [dict(q, x=fx(q["x"])) for q in dif.map_points(cfg["puntos"])]
        self.pos = np.array([[q["x"], q["y"]] for q in self.mpts], dtype=float)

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
        self.acc = []              # (Bx, By, Bz) acumulado desde el último refresco, por sensor
        self.recent = []           # (Bx, By, Bz) de las últimas 150 muestras, para la tara y la calibración diferencial
        self.base = None           # distancia [mm] en la tara, por punto
        self.b0 = None             # (Bx, By, Bz) en la tara, por punto
        self.state = []
        self.trail = deque()
        self.rate, self.rate_t = RateMeter(), 0.0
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
        self.scatter = pg.ScatterPlotItem(pos=self.pos, size=14, brush=None,
                                          pen=[pg.mkPen(p["color"], width=3) for p in self.mpts])
        self.plot.addItem(self.scatter)
        self.labels = []
        for p in self.mpts:
            t = pg.TextItem(anchor=(0.5, 1.4), color=p["color"])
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
        pl.addWidget(RecordButton(self.reader, self.note, {p["id"]: p["nombre"] for p in self.points}))
        self.lbl = QtWidgets.QLabel("Esperando sensores…")
        pl.addWidget(self.lbl)
        self.lbl_rate = QtWidgets.QLabel("Fs —")
        self.lbl_rate.setToolTip("Frecuencia de muestreo medida con el reloj de la ESP (t_us de cada línea D), "
                                 "no con la llegada al PC. Hueco = intervalo > 1.5 × la mediana.")
        pl.addWidget(self.lbl_rate)
        self.table = QtWidgets.QTableWidget(len(self.points), 6)
        self.table.setHorizontalHeaderLabels(["Punto", "Bz [mT]", "d [mm]", "Compresión [mm]", "%", "Estado"])
        self.table.horizontalHeader().setStretchLastSection(True)
        self.table.setMaximumHeight(170)
        self.table.setToolTip("Puntos diferenciales: compresión y % del imán medial (M) / lateral (L)")
        for i, p in enumerate(self.points):
            item = QtWidgets.QTableWidgetItem(f"{p['nombre']} ({p['id']})")
            item.setForeground(pg.mkColor(p["color"]))
            self.table.setItem(i, 0, item)
        pl.addWidget(self.table)
        self.dif_rows = [r for r, p in enumerate(self.points) if dif.is_dif(p)]
        if self.dif_rows:
            box = QtWidgets.QGroupBox("Imanes diferenciales — calibración")
            bl = QtWidgets.QGridLayout(box)
            self.cmb_dif = QtWidgets.QComboBox()
            for r in self.dif_rows:
                self.cmb_dif.addItem(f"{self.points[r]['nombre']} ({self.points[r]['id']})", r)
            bl.addWidget(self.cmb_dif, 0, 0, 1, 3)
            tips = {"reposo": "Sin carga", "medial": "Solo el imán medial hundido al máximo",
                    "lateral": "Solo el imán lateral hundido al máximo"}
            for k, (pose, txt) in enumerate((("reposo", "Reposo"), ("medial", "Máx. medial"), ("lateral", "Máx. lateral"))):
                b = QtWidgets.QPushButton(txt)
                b.setToolTip(tips[pose] + ": guarda la media de las últimas 150 muestras")
                b.clicked.connect(lambda _, ps=pose: self.capture(self.cmb_dif.currentData(), ps))
                bl.addWidget(b, 1, k)
            b = QtWidgets.QPushButton("Copiar calibración")
            b.setToolTip("Copia la clave \"diferencial\" de cada punto para pegarla en pie_config.json")
            b.clicked.connect(self.copy_calibration)
            bl.addWidget(b, 2, 0, 1, 3)
            pl.addWidget(box)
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
        self.draw(np.zeros(len(self.mpts)), None)
        for p in self.points:
            if dif.is_dif(p):
                d = p["diferencial"]
                self.note(f"{p['nombre']}: diferencial " + ("calibrado" if dif.calibrated(d)
                          else "SIN CALIBRAR (Reposo / Máx. medial / Máx. lateral)"))
                for w in dif.check(d):
                    self.note(f"   AVISO {p['nombre']}: {w}")

    def note(self, text):
        self.log.appendPlainText(f"{time.strftime('%H:%M:%S')}  {text}")

    def recent_mean(self, row):
        i = self.points[row]["idx"]
        r = self.recent[i] if i is not None and i < len(self.recent) else None
        return np.mean(np.array(r), axis=0) if r else None

    def tare(self):
        if not self.recent or not any(self.recent):
            self.note("tara: sin datos todavía")
            return
        self.base, self.b0 = [], []
        for row, p in enumerate(self.points):
            b = self.recent_mean(row)
            self.b0.append(b if b is not None else np.full(3, math.nan))
            self.base.append(distance_mm(b[2], p["cal"])[0] if b is not None and not dif.is_dif(p) else math.nan)
        self.trail.clear()
        self.reader.recording.comment("tara")
        self.note("tara (d sin carga): " + ", ".join(
            f"{p['nombre']}=" + ("diferencial" if dif.is_dif(p) else f"{b:.2f} mm")
            for p, b in zip(self.points, self.base)))

    def capture(self, row, pose):
        b = self.recent_mean(row)
        if b is None:
            self.note(f"{self.points[row]['nombre']}: sin datos del sensor")
            return
        txt = dif.capture(self.points[row], pose, b)
        self.reader.recording.comment("calibración diferencial " + txt.split("\n")[0])
        self.note(txt)

    def copy_calibration(self):
        txt = dif.snippet(self.points)
        QtWidgets.QApplication.clipboard().setText(txt)
        self.note("calibración copiada al portapapeles:\n" + txt)

    # ---------- protocolo
    def on_line(self, line):
        f = line.split(",")
        if line.startswith("S,"):
            self.n_sens = int(f[1])
            self.acc = [[] for _ in range(self.n_sens)]
            self.recent = [deque(maxlen=150) for _ in range(self.n_sens)]
            self.state = ["—"] * self.n_sens
            self.base = self.b0 = None
            ids = [sensor_id(s) for s in f[2:2 + self.n_sens]]
            for p in self.points:
                p["idx"] = ids.index(p["id"]) if p["id"] in ids else None
            known = {p["id"]: p["nombre"] for p in self.points}
            self.note(f"{self.n_sens} sensor(es): " + ", ".join(f"{known.get(s, '?')}={s}" for s in ids)
                      + " — pulsar Tara sin carga")
            missing = [f"{p['nombre']} ({p['id']})" for p in self.points if p["idx"] is None]
            if missing:
                self.note(f"AVISO: no se detectó {', '.join(missing)}")
        elif line.startswith("C,"):
            self.cfg_sensor = tuple(int(v) for v in f[1:5])
            self.base = self.b0 = None
            self.note(f"config: gain={f[1]} res={f[2]} osr={f[3]} filt={f[4]} — repetir la Tara")
        elif line.startswith("D,"):
            if len(f) != 2 + 6 * self.n_sens:
                return
            self.rate.add(int(f[1]))
            g, r = self.cfg_sensor[:2]
            sens = (SENS_XY[g] * 2 ** r / 1000, SENS_XY[g] * 2 ** r / 1000, SENS_Z[g] * 2 ** r / 1000)
            for i in range(self.n_sens):
                sm, rm, _, *raw = (int(v) for v in f[2 + 6 * i: 8 + 6 * i])
                if sm < 0 or sm & 0x10 or rm < 0 or rm & 0x10:
                    self.state[i] = "ERR " + status_text(rm if 0 <= sm and not sm & 0x10 else sm)
                    continue
                lsb = [signed(v, r) for v in raw]
                self.state[i] = "SAT" if any(abs(v) >= 0.98 * LIMIT[r] for v in lsb) else "OK"
                b = tuple(v * k for v, k in zip(lsb, sens))
                self.acc[i].append(b)
                self.recent[i].append(b)
        else:
            self.note(line.lstrip("#"))

    # ---------- cálculo y dibujo
    def tick(self):
        while not self.reader.lines.empty():
            try:
                self.on_line(self.reader.lines.get_nowait())
            except (ValueError, IndexError) as e:
                self.note(f"línea no válida ({e})")
        if time.time() - self.rate_t >= 1.0:
            self.rate_t = time.time()
            self.lbl_rate.setText(self.rate.text())
        if not self.n_sens:
            return

        bm = [np.mean(np.array(a), axis=0) if a else np.full(3, math.nan) for a in self.acc]
        self.acc = [[] for _ in range(self.n_sens)]
        bz = [v[2] for v in bm]
        dist, in_range = [], []
        for p in self.points:
            i = p["idx"]
            if i is None or math.isnan(bz[i]) or dif.is_dif(p):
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

        # carga por sensor: lista de 1 valor (normal) o 2 (diferencial: medial, lateral) [mm]
        loads = []
        for row, p in enumerate(self.points):
            i = p["idx"]
            n_out = 2 if dif.is_dif(p) else 1
            if i is None or math.isnan(bz[i]) or self.state[i] != "OK":
                loads.append([math.nan] * n_out)
            elif dif.is_dif(p):
                a = dif.unmix(bm[i] - self.b0[row], p["diferencial"])
                fmax = p["diferencial"].get("flexion_max_mm", 3.0)
                loads.append([c * fmax if c * fmax > self.th else (math.nan if math.isnan(c) else 0.0) for c in a])
            else:
                comp = self.base[row] - dist[row]
                loads.append([comp if comp > self.th else 0.0])
        flat = np.nan_to_num(np.array([v for l in loads for v in l], float))   # mismo orden que self.mpts
        total = flat.sum()
        now = time.time()
        if total < self.th_total:
            pct = np.zeros(len(self.mpts))
            self.lbl.setText(f"Sin carga (compresión total {total:.2f} mm < {self.th_total} mm)")
            cop = None
        else:
            pct = 100 * flat / total
            cop = (pct[:, None] * self.pos).sum(0) / 100
            self.trail.append((now, cop))
            self.lbl.setText(f"Compresión total: {total:.2f} mm   COP: x={cop[0]:.0f} mm, y={cop[1]:.0f} mm")
        while self.trail and now - self.trail[0][0] > TRAIL_S:
            self.trail.popleft()
        self.draw(pct, cop)
        # % por sensor, con el mismo reparto que loads
        pcts, k = [], 0
        for l in loads:
            pcts.append(list(pct[k:k + len(l)]))
            k += len(l)
        self.fill_table(bz, dist, in_range, loads, pcts)

    def draw(self, pct, cop):
        img = np.where(self.mask, np.tensordot(pct, self.kern, axes=1) / self.den, np.nan)
        self.img.setImage(img, autoLevels=False)
        self.img.setRect(self.rect)                 # píxeles -> mm (tras cada setImage)
        for t, p, v in zip(self.labels, self.mpts, pct):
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
            i = p["idx"]
            if i is None:
                cell(row, 5, "no conectado", "#d00")
                continue
            cell(row, 1, f"{bz[i]:.2f}")
            l, pc = loads[row], pct[row]
            if dif.is_dif(p):
                cell(row, 2, "dif.")
                cell(row, 3, "—" if not isinstance(l, list) else f"M {l[0]:.2f} / L {l[1]:.2f}")
                cell(row, 4, "—" if not isinstance(pc, list) else f"M {pc[0]:.0f} / L {pc[1]:.0f}")
            else:
                cell(row, 2, f"{dist[row]:.2f}" + ("" if in_range[row] else " *"))
                cell(row, 3, f"{l[0] if isinstance(l, list) else l:.2f}")
                cell(row, 4, f"{pc[0] if isinstance(pc, list) else pc:.0f}")
            state = self.state[i]
            if dif.is_dif(p) and not dif.calibrated(p["diferencial"]):
                state = "OK, sin calibrar" if state == "OK" else state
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
