"""
registro.py — grabación de las medidas en CSV (botón "Grabar CSV" de los visores).

La grabación la hace el hilo del Reader (viewer.py) con cada línea D que llega, así que no pierde
muestras aunque la interfaz vaya lenta. Archivos en python/capturas/captura_<fecha>_<hora>.csv.
Formato: ver "Grabación en CSV" en el README principal (el visor web escribe el mismo).
"""

import re
import threading
import time
import unicodedata
from pathlib import Path

from pyqtgraph.Qt import QtCore, QtWidgets

CAPTURE_DIR = Path(__file__).resolve().parent / "capturas"
# µT/LSB con RES=0 (tabla 17, HALLCONF=0xC); copia de viewer.py para no importarlo (import circular)
SENS_XY = [0.751, 0.601, 0.451, 0.376, 0.300, 0.250, 0.200, 0.150]
SENS_Z = [1.210, 0.968, 0.726, 0.605, 0.484, 0.403, 0.323, 0.242]
LIMIT = [32767, 32767, 22000, 11000]


def _signed(raw, res):
    if res == 2:
        return raw - 32768
    if res == 3:
        return raw - 16384
    return raw - 65536 if raw >= 32768 else raw


def column_name(nombre, used):
    """'Metatarso izq' -> 'metatarso_izq' (sin tildes ni espacios), único dentro de 'used'."""
    s = unicodedata.normalize("NFKD", nombre).encode("ascii", "ignore").decode()
    s = re.sub(r"[^a-z0-9]+", "_", s.lower()).strip("_") or "s"
    base, k = s, 2
    while s in used:
        s, k = f"{base}_{k}", k + 1
    used.add(s)
    return s


class CsvRecorder:
    """Convierte cada línea D en una fila. Necesita la última línea S (sensores) y C (config)."""

    def __init__(self, path, s_line, c_line, names):
        self.path = path
        f = s_line.split(",")
        self.ids = [s.strip() for s in f[2:2 + int(f[1])]]
        self.cfg = tuple(int(v) for v in c_line.split(",")[1:5])
        used = set()
        self.cols = [column_name(names.get(sid, f"s{i + 1}"), used) for i, sid in enumerate(self.ids)]
        self.t0 = None
        self.wrap = self.last_us = 0
        self.rows = 0
        self.file = open(path, "w", encoding="utf-8", newline="")
        g, r, o, fl = self.cfg
        w = self.file.write
        w(f"# StrideSensor — captura iniciada {time.strftime('%Y-%m-%d %H:%M:%S')}\n")
        w(f"# config gain={g} res={r} osr={o} filt={fl}\n")
        w("# sensores " + " ".join(f"{c}={sid}" for c, sid in zip(self.cols, self.ids)) + "\n")
        w("t_s,t_us," + ",".join(f"{c}_bx_mT,{c}_by_mT,{c}_bz_mT,{c}_estado" for c in self.cols) + "\n")

    def comment(self, text):
        t = f"t_s={self._t_last:.6f} " if self.t0 is not None else ""
        self.file.write(f"# {t}{text}\n")

    def config(self, c_line):
        self.cfg = tuple(int(v) for v in c_line.split(",")[1:5])
        self.comment("config gain={} res={} osr={} filt={}".format(*self.cfg))

    def data(self, line):
        f = line.split(",")
        if len(f) != 2 + 6 * len(self.ids):
            return
        t_us = int(f[1])
        if self.t0 is None:
            self.t0 = self.last_us = t_us
        if t_us < self.last_us:                      # micros() de 32 bits da la vuelta cada ~71 min
            self.wrap += 1 << 32
        self.last_us = t_us
        self._t_last = (t_us + self.wrap - self.t0) / 1e6
        g, r = self.cfg[:2]
        sens = (SENS_XY[g] * 2 ** r / 1000, SENS_XY[g] * 2 ** r / 1000, SENS_Z[g] * 2 ** r / 1000)
        out = [f"{self._t_last:.6f}", str(t_us)]
        for i in range(len(self.ids)):
            sm, rm, _, *raw = (int(v) for v in f[2 + 6 * i: 8 + 6 * i])
            if sm < 0 or sm & 0x10 or rm < 0 or rm & 0x10:
                out += ["", "", "", "ERR"]
                continue
            lsb = [_signed(v, r) for v in raw]
            out += [f"{v * k:.4f}" for v, k in zip(lsb, sens)]
            out.append("SAT" if any(abs(v) >= 0.98 * LIMIT[r] for v in lsb) else "OK")
        self.file.write(",".join(out) + "\n")
        self.rows += 1

    def close(self):
        self.file.close()


class Recording:
    """Lo usa el Reader: sigue las líneas S y C y, si hay grabación activa, la alimenta."""

    def __init__(self):
        self.lock = threading.Lock()
        self.s_line = self.c_line = None
        self.rec = None
        self.stopped_reason = None       # por qué se detuvo sola (lo muestra el botón)

    def feed(self, line):
        with self.lock:
            if line.startswith("D,"):
                if self.rec:
                    try:
                        self.rec.data(line)
                    except (ValueError, IndexError):
                        pass
            elif line.startswith("S,"):
                self.s_line = line
                if self.rec:              # cambian las columnas: se cierra este archivo
                    self._stop("cambiaron los sensores (línea S)")
            elif line.startswith("C,"):
                self.c_line = line
                if self.rec:
                    self.rec.config(line)

    def start(self, names):
        """names = {'<bus>:<addr>': nombre}. Devuelve la ruta, o lanza RuntimeError."""
        with self.lock:
            if not self.s_line or not self.c_line:
                raise RuntimeError("todavía no llegaron las líneas S y C del firmware (probar 'cfg')")
            CAPTURE_DIR.mkdir(exist_ok=True)
            path = CAPTURE_DIR / f"captura_{time.strftime('%Y%m%d_%H%M%S')}.csv"
            self.rec = CsvRecorder(path, self.s_line, self.c_line, names)
            self.stopped_reason = None
            return path

    def _stop(self, reason=None):
        rec, self.rec = self.rec, None
        if rec:
            rec.close()
            self.stopped_reason = reason and f"{reason}; {rec.rows} filas en {rec.path}"
        return rec

    def stop(self):
        with self.lock:
            return self._stop()

    def comment(self, text):
        with self.lock:
            if self.rec:
                self.rec.comment(text)


class RecordButton(QtWidgets.QPushButton):
    """Botón "Grabar CSV" / "Detener (12.3 s · 3700 filas)". names: {'<bus>:<addr>': nombre}."""

    def __init__(self, reader, note, names):
        super().__init__("● Grabar CSV")
        self.reader, self.note, self.names = reader, note, names
        self.setToolTip(f"Graba cada muestra (Bx, By, Bz en mT y estado de cada sensor) en {CAPTURE_DIR}")
        self.clicked.connect(self.toggle)
        self.t_start = 0.0
        self.timer = QtCore.QTimer(self, timeout=self.refresh)
        self.timer.start(250)

    def toggle(self):
        rec = self.reader.recording
        if rec.rec:
            r = rec.stop()
            self.note(f"grabación detenida: {r.rows} filas en {r.path}")
        else:
            try:
                path = rec.start(self.names)
            except (RuntimeError, OSError) as e:
                self.note(f"no se pudo grabar: {e}")
                return
            self.t_start = time.time()
            self.note(f"grabando en {path}")
        self.refresh()

    def refresh(self):
        rec = self.reader.recording
        if rec.rec:
            self.setText(f"■ Detener ({time.time() - self.t_start:.0f} s · {rec.rec.rows} filas)")
            self.setStyleSheet("background:#d33;color:white;font-weight:600")
        else:
            if rec.stopped_reason:
                self.note(f"grabación detenida sola: {rec.stopped_reason}")
                rec.stopped_reason = None
            self.setText("● Grabar CSV")
            self.setStyleSheet("")
