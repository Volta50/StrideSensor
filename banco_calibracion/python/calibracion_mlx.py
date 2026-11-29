#!/usr/bin/env python3
"""
calibracion_mlx.py — Consola de calibración distancia <-> campo del MLX90393 con el
banco de paso a paso (firmware MLX90393_Stepper.ino). VERSIÓN DE PRUEBAS.

Rango de interés: ~1 a 10 mm. Posición positiva = el imán se aleja del sensor.

Uso:
    python calibracion_mlx.py                    # autodetecta el puerto
    python calibracion_mlx.py --port COM5
    python calibracion_mlx.py --fit datos/calib_XXXX.csv [--canal B] [--modelo pot] [--grado 2] [--plot]

Comandos de la consola (comas o espacios, da igual):
  Banco
    m <dx>              mueve dx mm y toma una ráfaga
    g <x>               va a x mm (absoluto) y toma una ráfaga
    s                   ráfaga sin mover
    bg                  ráfaga de FONDO (sin imán) en la posición actual
    z [mm]              fija la posición actual como 0 (o como mm)
    p | i | cfg | regs  posición | parámetros | config del sensor | registros
    n <N> | dt <ms> | w <ms> | b <mm> | lim <min> <max>|on|off | e 0|1
    set <g> <r> <o> <f> ganancia, resolución, OSR, filtro del MLX90393
    live [s]            lectura continua durante s segundos (def. 5) para alinear
  Barridos
    sweep <a> <b> <paso> [reps] [iv] [fondo]
                        recorre de a hasta b mm. Recomendado de lejos a cerca
                        (p.ej. sweep 10 1 0.25). 'iv' = ida y vuelta (histéresis),
                        'fondo' = marca las medidas como fondo (barrido sin imán).
                        Ctrl+C lo interrumpe.
  Datos
    list                tabla de medidas
    undo                borra la última medida
    canal B|X|Y|Z       canal usado en el ajuste (def. B = |B| corregido)
    fit [modelo] [grado]   modelos: pot (def.), dipolo, poly, tabla
    plot                gráfica del último ajuste (requiere matplotlib)
    raw <texto>         envía texto tal cual al ESP32
    h | q
"""

import argparse
import csv
import math
import os
import sys
import time
from datetime import datetime

import numpy as np

try:
    import serial
    import serial.tools.list_ports
except ImportError:  # el modo --fit no lo necesita
    serial = None

STAT_KEYS = ("x", "y", "z", "b", "t")       # µT->mT en x,y,z,b; t en °C
SUMMARY_FIELDS = (["n", "tipo", "objetivo_mm", "pos_mm", "rep", "sentido", "hora",
                   "muestras", "errores", "dur_ms"]
                  + [f"{k}_{s}" for k in STAT_KEYS for s in ("mean", "std", "min", "max")]
                  + ["gain", "res", "osr", "filt"])
RAW_FIELDS = ["n", "tipo", "pos_mm", "i", "t_us", "x_mT", "y_mT", "z_mT", "b_mT", "t_C"]
MODELS = ("pot", "dipolo", "poly", "tabla")


class BenchError(Exception):
    pass


# =============================================================================
#                               Comunicación
# =============================================================================
class Bench:
    def __init__(self, port, baud):
        self.ser = serial.Serial(port, baud, timeout=0.1)
        self.cfg = {}
        self.info = {}
        time.sleep(1.5)            # abrir el puerto reinicia el ESP32
        self.drain(1.5, show=True)

    def close(self):
        self.ser.close()

    def send(self, text):
        self.ser.write((text.strip() + "\n").encode())

    def readline(self):
        return self.ser.readline().decode(errors="replace").strip()

    def drain(self, seconds=0.3, show=False):
        end = time.time() + seconds
        while time.time() < end:
            ln = self.readline()
            if ln:
                self._side(ln, show)

    def _side(self, ln, show=True):
        """Procesa líneas que pueden llegar en cualquier momento."""
        if ln.startswith("C,"):
            self._parse_cfg(ln)
        elif ln.startswith("INFO,"):
            self._parse_info(ln)
        if show and (ln.startswith("#") or ln.startswith("C,") or ln.startswith("INFO,")):
            print("  " + ln)

    def _parse_cfg(self, ln):
        f = ln.split(",")
        keys = ("gain", "res", "osr", "filt", "hallconf", "sens_xy", "sens_z",
                "range_xy_uT", "range_z_uT", "tconv_us")
        try:
            self.cfg = {k: float(v) for k, v in zip(keys, f[1:])}
        except ValueError:
            pass

    def _parse_info(self, ln):
        f = ln.split(",")
        keys = ("pos_mm", "n", "dt_ms", "settle_ms", "backlash_mm", "lim_on",
                "lim_min", "lim_max", "motor_off", "pasos_mm")
        try:
            self.info = {k: float(v) for k, v in zip(keys, f[1:])}
        except ValueError:
            pass

    def transact(self, cmd, until, timeout=3.0):
        """Envía cmd y recoge líneas hasta recibir una de tipo `until`.
        El plazo se alarga con lo que anuncian MOVE y WAIT."""
        self.send(cmd)
        lines = []
        deadline = time.time() + timeout
        while time.time() < deadline:
            ln = self.readline()
            if not ln:
                continue
            kind = ln.split(",", 1)[0]
            if ln.startswith("#") or kind in ("C", "INFO"):
                self._side(ln)
                if kind not in until:
                    continue
            if kind == "ERR":
                raise BenchError(ln[4:])
            if kind == "D":
                continue
            lines.append(ln)
            f = ln.split(",")
            try:
                if kind == "MOVE":
                    deadline = time.time() + float(f[3]) / 1000 + 3
                elif kind == "WAIT":
                    deadline = time.time() + float(f[1]) / 1000 + 3
                elif kind in ("BEGIN", "S"):
                    deadline = max(deadline, time.time() + 2)
            except (ValueError, IndexError):
                pass
            if kind in until:
                return lines
        raise BenchError(f"sin respuesta a '{cmd}' (timeout)")

    def burst(self, cmd):
        """Comando que termina en ráfaga (m, g, s). Devuelve dict con las muestras."""
        lines = self.transact(cmd, ("END",))
        pos, samples, end = None, [], None
        for ln in lines:
            f = ln.split(",")
            if f[0] == "POS":
                pos = float(f[1])
            elif f[0] == "BEGIN":
                pos = float(f[1])
            elif f[0] == "S":
                samples.append([float(v) for v in f[2:7]])  # t_us, x, y, z, temp
            elif f[0] == "END":
                end = f
        if end is None or pos is None:
            raise BenchError("ráfaga incompleta")
        arr = np.array(samples, dtype=float).reshape(-1, 5)
        arr[:, 1:4] /= 1000.0                              # µT -> mT
        return {"pos": pos, "samples": arr,
                "errores": int(end[3]) if len(end) > 3 else 0,
                "dur_ms": float(end[2])}

    def simple(self, cmd, until=("POS",)):
        return self.transact(cmd, until)


# =============================================================================
#                               Sesión / datos
# =============================================================================
class Session:
    def __init__(self, out_dir, rows=None, raw=None, path=None):
        self.rows = rows or []
        self.raw = raw or []
        if path:
            self.path = path
            self.raw_path = path.replace(".csv", "_crudo.csv")
        else:
            os.makedirs(out_dir, exist_ok=True)
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            self.path = os.path.join(out_dir, f"calib_{stamp}.csv")
            self.raw_path = os.path.join(out_dir, f"calib_{stamp}_crudo.csv")

    @classmethod
    def load(cls, path):
        with open(path, newline="") as fh:
            rows = list(csv.DictReader(fh))
        for r in rows:
            for k, v in r.items():
                if k not in ("tipo", "sentido", "hora"):
                    try:
                        r[k] = float(v)
                    except (TypeError, ValueError):
                        pass
        return cls(None, rows=rows, path=path)

    def add(self, meas, tipo, objetivo, rep, sentido, cfg):
        s = meas["samples"]
        if len(s) == 0:
            raise BenchError("ráfaga sin muestras válidas")
        n = (int(self.rows[-1]["n"]) + 1) if self.rows else 1
        b = np.linalg.norm(s[:, 1:4], axis=1)
        cols = {"x": s[:, 1], "y": s[:, 2], "z": s[:, 3], "b": b, "t": s[:, 4]}
        row = {"n": n, "tipo": tipo, "objetivo_mm": objetivo if objetivo is not None else "",
               "pos_mm": meas["pos"], "rep": rep, "sentido": sentido,
               "hora": datetime.now().strftime("%H:%M:%S"),
               "muestras": len(s), "errores": meas["errores"], "dur_ms": meas["dur_ms"]}
        for k, v in cols.items():
            row[f"{k}_mean"] = float(np.mean(v))
            row[f"{k}_std"] = float(np.std(v, ddof=1)) if len(v) > 1 else 0.0
            row[f"{k}_min"] = float(np.min(v))
            row[f"{k}_max"] = float(np.max(v))
        for k in ("gain", "res", "osr", "filt"):
            row[k] = int(cfg[k]) if k in cfg else ""
        self.rows.append(row)
        for i, smp in enumerate(s):
            self.raw.append([n, tipo, meas["pos"], i, int(smp[0]),
                             smp[1], smp[2], smp[3], b[i], smp[4]])
        self.save()
        return row

    def undo(self):
        if not self.rows:
            return None
        row = self.rows.pop()
        self.raw = [r for r in self.raw if r[0] != row["n"]]
        self.save()
        return row

    def save(self):
        with open(self.path, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=SUMMARY_FIELDS)
            w.writeheader()
            for r in self.rows:
                w.writerow({k: (f"{v:.6g}" if isinstance(v, float) else v) for k, v in r.items()})
        with open(self.raw_path, "w", newline="") as fh:
            w = csv.writer(fh)
            w.writerow(RAW_FIELDS)
            for r in self.raw:
                w.writerow(r[:5] + [f"{v:.4f}" for v in r[5:]])


def print_row(r):
    print(f"  #{int(r['n']):3d} {r['tipo']:5s} pos={float(r['pos_mm']):7.3f} mm  "
          f"X={r['x_mean']:8.3f} Y={r['y_mean']:8.3f} Z={r['z_mean']:8.3f} "
          f"|B|={r['b_mean']:8.3f} mT  σ|B|={r['b_std'] * 1000:6.1f} µT  "
          f"n={int(r['muestras'])}" + (f"  ERR={int(r['errores'])}" if r["errores"] else ""))


def print_list(rows):
    if not rows:
        print("  (sin medidas)")
    for r in rows:
        print_row(r)


def sat_warning(row, cfg):
    """Avisa si alguna muestra se acerca al límite de la config o a la saturación del sensor."""
    msgs = []
    if max(abs(row["z_min"]), abs(row["z_max"]), abs(row["x_min"]), abs(row["x_max"]),
           abs(row["y_min"]), abs(row["y_max"])) > 45:
        msgs.append("campo > 45 mT: cerca de la saturación magnética (~50 mT)")
    if cfg:
        lim_xy = cfg.get("range_xy_uT", 1e9) / 1000 * 0.95
        lim_z = cfg.get("range_z_uT", 1e9) / 1000 * 0.95
        if max(abs(row["x_min"]), abs(row["x_max"]), abs(row["y_min"]), abs(row["y_max"])) > lim_xy \
                or max(abs(row["z_min"]), abs(row["z_max"])) > lim_z:
            msgs.append("lectura cerca del fondo de escala: bajar ganancia/subir RES")
    for m in msgs:
        print("  ¡AVISO! " + m)


# =============================================================================
#                               Ajuste
# =============================================================================
def channel_data(rows, canal):
    """Devuelve (d, v, sigma_v, info) del canal elegido, con el fondo restado."""
    cal = [r for r in rows if r["tipo"] == "cal"]
    bg = [r for r in rows if r["tipo"] == "fondo"]
    if not cal:
        raise BenchError("no hay medidas de calibración")
    d = np.array([float(r["pos_mm"]) for r in cal])
    vec = np.array([[r["x_mean"], r["y_mean"], r["z_mean"]] for r in cal], dtype=float)
    info = "sin fondo"
    if bg:
        bp = np.array([float(r["pos_mm"]) for r in bg])
        bv = np.array([[r["x_mean"], r["y_mean"], r["z_mean"]] for r in bg], dtype=float)
        if len(np.unique(np.round(bp, 3))) >= 2:
            o = np.argsort(bp)
            off = np.column_stack([np.interp(d, bp[o], bv[o, k]) for k in range(3)])
            info = f"fondo interpolado por posición ({len(bg)} medidas)"
        else:
            off = np.tile(bv.mean(axis=0), (len(d), 1))
            info = f"fondo constante X={off[0, 0]:.3f} Y={off[0, 1]:.3f} Z={off[0, 2]:.3f} mT"
        vec = vec - off
    canal = canal.upper()
    if canal == "B":
        v = np.linalg.norm(vec, axis=1)
        sig = np.array([r["b_std"] for r in cal], dtype=float)
    else:
        k = "XYZ".index(canal)
        v = vec[:, k]
        sig = np.array([r[f"{canal.lower()}_std"] for r in cal], dtype=float)
    return d, v, sig, info


def _deriv(f, v):
    h = np.maximum(np.abs(v) * 1e-4, 1e-6)
    return (f(v + h) - f(v - h)) / (2 * h)


def fit_pot(d, v, grado):
    """d = poly(u), u = |v|^(-1/3). Un dipolo en el eje da d ≈ a·u + b (lineal)."""
    u = np.abs(v) ** (-1.0 / 3.0)
    c = np.polyfit(u, d, grado)
    f = lambda vv: np.polyval(c, np.abs(vv) ** (-1.0 / 3.0))
    terms = " + ".join(f"({ci:.6g})*powf(u,{grado - i})" if grado - i > 1 else
                       (f"({ci:.6g})*u" if grado - i == 1 else f"({ci:.6g})")
                       for i, ci in enumerate(c))
    code = (f"// d [mm] a partir de B [mT] (modelo pot, grado {grado})\n"
            f"float distancia_mm(float B) {{\n"
            f"  float u = powf(fabsf(B), -1.0f/3.0f);\n"
            f"  return {terms};\n}}")
    return f, code, f"d = poly{grado}(|B|^(-1/3))"


def fit_dipolo(d, v, _grado):
    """v = k/(d+d0)^p + c. Rejilla en (d0, p) y mínimos cuadrados lineales en (k, c)."""
    def solve(d0, p):
        A = np.column_stack([(d + d0) ** (-p), np.ones_like(d)])
        sol, *_ = np.linalg.lstsq(A, v, rcond=None)
        return float(np.sum((A @ sol - v) ** 2)), sol

    best = None
    d0s = np.linspace(-d.min() + 0.05, 30, 300)
    ps = np.linspace(1.0, 5.0, 81)
    for _ in range(3):                                   # rejilla que se va refinando
        for d0 in d0s:
            for p in ps:
                sse, sol = solve(d0, p)
                if best is None or sse < best[0]:
                    best = (sse, d0, p, sol)
        _, d0b, pb, _ = best
        sd0, sp = (d0s[1] - d0s[0]) * 2, (ps[1] - ps[0]) * 2
        d0s = np.linspace(max(-d.min() + 0.01, d0b - sd0), d0b + sd0, 41)
        ps = np.linspace(max(0.5, pb - sp), pb + sp, 41)
    _, d0, p, (k, c0) = best

    def f(vv):
        ratio = k / (np.asarray(vv, dtype=float) - c0)
        with np.errstate(invalid="ignore"):
            return np.where(ratio > 0, ratio ** (1.0 / p), np.nan) - d0
    code = (f"// d [mm] a partir del canal [mT] (modelo dipolo: v = k/(d+d0)^p + c)\n"
            f"float distancia_mm(float v) {{\n"
            f"  const float k = {k:.6g}f, d0 = {d0:.6g}f, p = {p:.6g}f, c = {c0:.6g}f;\n"
            f"  float r = k / (v - c);\n"
            f"  if (r <= 0) return NAN;\n"
            f"  return powf(r, 1.0f/p) - d0;\n}}")
    return f, code, f"v = {k:.4g}/(d{d0:+.4g})^{p:.3f} {c0:+.4g}"


def fit_poly(d, v, grado):
    c = np.polyfit(v, d, grado)
    f = lambda vv: np.polyval(c, vv)
    terms = " + ".join(f"({ci:.6g})*powf(v,{grado - i})" if grado - i > 1 else
                       (f"({ci:.6g})*v" if grado - i == 1 else f"({ci:.6g})")
                       for i, ci in enumerate(c))
    code = f"float distancia_mm(float v) {{\n  return {terms};\n}}"
    return f, code, f"d = poly{grado}(v)"


def fit_tabla(d, v, _grado):
    # promediar repeticiones por posición
    keys = np.round(d, 3)
    ud = np.unique(keys)
    vv = np.array([v[keys == k].mean() for k in ud])
    o = np.argsort(vv)
    xs, ys = vv[o], ud[o]
    if np.any(np.diff(ys) * np.sign(np.diff(ys)[0]) < 0):
        print("  ¡AVISO! la tabla no es monótona: el canal no es invertible en todo el rango")
    f = lambda q: np.interp(q, xs, ys, left=np.nan, right=np.nan)
    xs_s = ", ".join(f"{x:.4f}f" for x in xs)
    ys_s = ", ".join(f"{y:.4f}f" for y in ys)
    code = (f"// Tabla canal [mT] -> d [mm], interpolación lineal ({len(xs)} puntos)\n"
            f"const int NT = {len(xs)};\n"
            f"const float TB[NT] = {{{xs_s}}};\n"
            f"const float TD[NT] = {{{ys_s}}};\n"
            f"float distancia_mm(float v) {{\n"
            f"  if (v <= TB[0] || v >= TB[NT-1]) return NAN;\n"
            f"  int i = 1; while (TB[i] < v) i++;\n"
            f"  float a = (v - TB[i-1]) / (TB[i] - TB[i-1]);\n"
            f"  return TD[i-1] + a * (TD[i] - TD[i-1]);\n}}")
    return f, code, f"tabla ({len(xs)} puntos)"


FITTERS = {"pot": fit_pot, "dipolo": fit_dipolo, "poly": fit_poly, "tabla": fit_tabla}


def run_fit(rows, canal="B", modelo="pot", grado=2):
    d, v, sig, info = channel_data(rows, canal)
    if len(d) < 3:
        raise BenchError("hacen falta al menos 3 medidas de calibración")
    if modelo == "pot" and np.any(np.abs(v) < 1e-6):
        raise BenchError("canal con valores ~0: usa otro canal o modelo")
    f, code, desc = FITTERS[modelo](d, v, grado)
    pred = f(v)
    err = pred - d
    ok = np.isfinite(err)
    rmse = math.sqrt(np.mean(err[ok] ** 2)) if ok.any() else float("nan")
    ss_tot = np.sum((d[ok] - d[ok].mean()) ** 2)
    r2 = 1 - np.sum(err[ok] ** 2) / ss_tot if ss_tot > 0 else float("nan")
    res_mm = np.abs(_deriv(f, v)) * sig                    # resolución 1σ de una muestra
    n_s = np.array([r["muestras"] for r in rows if r["tipo"] == "cal"], dtype=float)

    print(f"\n  Canal {canal.upper()} — {info}")
    print(f"  Modelo {modelo}: {desc}")
    print(f"  R² = {r2:.6f}   RMSE = {rmse * 1000:.1f} µm   máx |err| = {np.nanmax(np.abs(err)) * 1000:.1f} µm"
          f"   ({ok.sum()}/{len(d)} puntos válidos)")
    if modelo == "tabla":
        print("  (la tabla pasa por los puntos medidos: el error en los nodos es ~0 por construcción)")
    print(f"  {'d [mm]':>8} {'canal [mT]':>11} {'dB/dd [mT/mm]':>14} {'pred [mm]':>10} "
          f"{'err [µm]':>9} {'res 1σ [µm]':>12} {'res media [µm]':>15}")
    sens = np.gradient(v, d) if len(np.unique(d)) == len(d) else np.full_like(d, np.nan)
    for i in np.argsort(d):
        print(f"  {d[i]:8.3f} {v[i]:11.4f} {sens[i]:14.3f} {pred[i]:10.4f} "
              f"{err[i] * 1000:9.1f} {res_mm[i] * 1000:12.2f} {res_mm[i] / math.sqrt(n_s[i]) * 1000:15.3f}")
    print("\n  Para el ESP32:\n" + "\n".join("    " + ln for ln in code.splitlines()) + "\n")
    return {"d": d, "v": v, "f": f, "err": err, "canal": canal.upper(), "modelo": modelo, "desc": desc}


def plot_fit(res):
    try:
        import matplotlib.pyplot as plt
    except ImportError:
        print("  matplotlib no está instalado (pip install matplotlib)")
        return
    d, v, f, err = res["d"], res["v"], res["f"], res["err"]
    vv = np.linspace(v.min(), v.max(), 400)
    fig, (a1, a2) = plt.subplots(2, 1, sharex=True, figsize=(7, 7))
    a1.plot(d, v, "o", label="medido")
    a1.plot(f(vv), vv, "-", label=res["desc"])
    a1.set_ylabel(f"{res['canal']} [mT]")
    a1.legend()
    a1.grid(alpha=0.3)
    a2.axhline(0, color="k", lw=0.8)
    a2.plot(d, err * 1000, "o")
    a2.set_xlabel("posición [mm]")
    a2.set_ylabel("error [µm]")
    a2.grid(alpha=0.3)
    fig.suptitle(f"Calibración MLX90393 — modelo {res['modelo']}")
    fig.tight_layout()
    plt.show()


# =============================================================================
#                               Consola
# =============================================================================
def sweep_points(a, b, step):
    step = abs(step)
    if step == 0:
        raise BenchError("paso = 0")
    n = int(round(abs(b - a) / step))
    sgn = 1 if b >= a else -1
    pts = [round(a + sgn * i * step, 4) for i in range(n + 1)]
    if abs(pts[-1] - b) > 1e-6:
        pts.append(b)
    return pts


def do_sweep(bench, sess, args):
    nums = [t for t in args if t not in ("iv", "fondo")]
    if len(nums) < 3:
        raise BenchError("uso: sweep <a> <b> <paso> [reps] [iv] [fondo]")
    a, b, step = float(nums[0]), float(nums[1]), float(nums[2])
    reps = int(nums[3]) if len(nums) > 3 else 1
    tipo = "fondo" if "fondo" in args else "cal"
    spm = bench.info.get("pasos_mm", 25.0)
    if abs(step * spm - round(step * spm)) > 1e-6:
        print(f"  aviso: {step} mm no es un número entero de pasos ({1 / spm:.4g} mm/paso); "
              f"las posiciones se redondearán al paso más cercano (se guarda la real)")
    ida = sweep_points(a, b, step)
    plan = []
    for rep in range(1, reps + 1):
        plan += [(x, rep, "ida") for x in ida]
        if "iv" in args:
            plan += [(x, rep, "vuelta") for x in ida[-2::-1]]
    info = bench.info
    est = len(plan) * (info.get("settle_ms", 500) + info.get("n", 100) * max(info.get("dt_ms", 10), 6)) / 1000
    print(f"  {len(plan)} puntos ({tipo}), ~{est / 60:.1f} min. Ctrl+C para interrumpir.")
    try:
        for k, (x, rep, sentido) in enumerate(plan, 1):
            meas = bench.burst(f"g,{x:.4f}")
            row = sess.add(meas, tipo, x, rep, sentido, bench.cfg)
            print(f"  [{k}/{len(plan)}]", end="")
            print_row(row)
            sat_warning(row, bench.cfg)
    except KeyboardInterrupt:
        print("\n  Barrido interrumpido; esperando a que el ESP32 termine…")
        bench.drain(3.0)


def console(bench, sess, canal):
    last_fit = None
    print(f"\n  Guardando en {sess.path}\n  Escribe 'h' para ayuda.\n")
    for cmd, until in (("cfg", ("C",)), ("i", ("INFO",))):
        try:
            bench.simple(cmd, until)
        except BenchError as e:
            print("  ", e)
    while True:
        try:
            line = input("cal> ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            break
        if not line:
            continue
        tok = line.replace(",", " ").split()
        c, args = tok[0].lower(), tok[1:]
        try:
            if c in ("q", "quit", "exit"):
                break
            elif c == "h":
                print(__doc__.split("Comandos de la consola")[1])
            elif c in ("m", "g", "s", "bg"):
                if c in ("m", "g") and len(args) != 1:
                    raise BenchError(f"uso: {c} <mm>")
                fw = "s" if c in ("s", "bg") else f"{c},{args[0]}"
                meas = bench.burst(fw)
                objetivo = float(args[0]) if c == "g" else None
                row = sess.add(meas, "fondo" if c == "bg" else "cal", objetivo, 1,
                               "manual", bench.cfg)
                print_row(row)
                sat_warning(row, bench.cfg)
            elif c == "z":
                print("  " + bench.simple("z" + ("," + args[0] if args else ""))[-1])
            elif c == "p":
                print("  " + bench.simple("p")[-1])
            elif c == "i":
                print("  " + bench.simple("i", ("INFO",))[-1])
            elif c == "cfg":
                print("  " + bench.simple("cfg", ("C",))[-1])
            elif c == "set":
                print("  " + bench.simple("set," + ",".join(args), ("C",))[-1])
            elif c in ("n", "dt", "w", "b", "e", "lim"):
                print("  " + bench.simple(c + "," + ",".join(args), ("INFO",))[-1])
            elif c == "regs":
                bench.send("regs")
                bench.drain(0.5, show=True)
            elif c == "live":
                secs = float(args[0]) if args else 5.0
                bench.send("c")
                end = time.time() + secs
                while time.time() < end:
                    ln = bench.readline()
                    if ln.startswith("D,"):
                        f = [float(x) for x in ln.split(",")[1:6]]
                        x, y, z = f[1] / 1000, f[2] / 1000, f[3] / 1000
                        print(f"\r  X={x:8.3f} Y={y:8.3f} Z={z:8.3f} |B|={math.sqrt(x*x+y*y+z*z):8.3f} mT   ",
                              end="", flush=True)
                bench.send("c")
                bench.drain(0.3)
                print()
            elif c == "sweep":
                do_sweep(bench, sess, args)
            elif c == "list":
                print_list(sess.rows)
            elif c == "undo":
                r = sess.undo()
                print("  borrada:" if r else "  nada que borrar")
                if r:
                    print_row(r)
            elif c == "canal":
                if not args or args[0].upper() not in ("B", "X", "Y", "Z"):
                    raise BenchError("uso: canal B|X|Y|Z")
                canal = args[0].upper()
                print(f"  canal = {canal}")
            elif c == "fit":
                modelo = args[0].lower() if args else "pot"
                if modelo not in MODELS:
                    raise BenchError(f"modelos: {', '.join(MODELS)}")
                grado = int(args[1]) if len(args) > 1 else (2 if modelo == "pot" else 3)
                last_fit = run_fit(sess.rows, canal, modelo, grado)
            elif c == "plot":
                if last_fit is None:
                    raise BenchError("primero 'fit'")
                plot_fit(last_fit)
            elif c == "raw":
                bench.send(" ".join(args).replace(" ", ","))
                bench.drain(1.0, show=True)
            else:
                raise BenchError(f"comando desconocido '{c}' (h = ayuda)")
        except BenchError as e:
            print(f"  ERROR: {e}")
        except ValueError as e:
            print(f"  ERROR de formato: {e}")


def pick_port():
    ports = list(serial.tools.list_ports.comports())
    usb = [p for p in ports if any(s in (p.description + p.device).upper()
                                   for s in ("USB", "ACM", "CP210", "CH340", "UART"))]
    cands = usb or ports
    if not cands:
        sys.exit("No se encontró ningún puerto serial. Usa --port.")
    if len(cands) > 1:
        print("Varios puertos, usando el primero:", [p.device for p in cands])
    return cands[0].device


def main():
    for st in (sys.stdout, sys.stderr):          # consola de Windows: µ, σ, ²
        try:
            st.reconfigure(encoding="utf-8", errors="replace")
        except (AttributeError, ValueError):
            pass
    ap = argparse.ArgumentParser(description="Calibración MLX90393 con banco de paso a paso")
    ap.add_argument("--port", help="p.ej. COM5 o /dev/ttyUSB0 (auto si se omite)")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--out", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "datos"),
                    help="carpeta de salida")
    ap.add_argument("--canal", default="B", choices=["B", "X", "Y", "Z", "b", "x", "y", "z"])
    ap.add_argument("--fit", metavar="CSV", help="solo ajustar un CSV ya guardado (sin hardware)")
    ap.add_argument("--modelo", default="pot", choices=MODELS)
    ap.add_argument("--grado", type=int)
    ap.add_argument("--plot", action="store_true")
    a = ap.parse_args()

    if a.fit:
        sess = Session.load(a.fit)
        grado = a.grado if a.grado is not None else (2 if a.modelo == "pot" else 3)
        res = run_fit(sess.rows, a.canal, a.modelo, grado)
        if a.plot:
            plot_fit(res)
        return

    if serial is None:
        sys.exit("Falta pyserial: pip install pyserial")
    port = a.port or pick_port()
    print(f"Conectando a {port} @ {a.baud}")
    bench = Bench(port, a.baud)
    try:
        console(bench, Session(a.out), a.canal.upper())
    finally:
        bench.close()


if __name__ == "__main__":
    main()
