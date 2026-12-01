#!/usr/bin/env python3
"""
graficas_z.py — Canal Z y ajuste polinómico POR REPETICIÓN (o por tramo ida/vuelta) a partir
de un CSV de calibracion_mlx.py.

Cada repetición se ajusta por separado, así una pérdida de pasos entre repeticiones
(p.ej. driver caliente) no contamina el ajuste.

Modelos (ambos son np.polyfit de la distancia):
  pot  (def.)  d = poly(u),  u = |Z|^(-1/3)   el campo de un imán cae ~1/d³, así que d es casi
                                              lineal en u: pocos coeficientes, error de decenas de µm
  poly         d = poly(Z)                    polinomio directo en Z; sigue mal la curva 1/d³

Uso:
    python graficas_z.py                          # último CSV, pot grado 3, una curva por repetición
    python graficas_z.py --por tramo              # una curva por repetición y sentido (ida/vuelta)
    python graficas_z.py --modelo poly --grado 5
    python graficas_z.py --zmax 45                # descarta |Z| > 45 mT (cerca de saturación)
    python graficas_z.py datos/calib_XXXX.csv --no-show

Guarda <csv>_Z_<modelo><grado>_<por>[_zmaxN].png junto al CSV e imprime, por grupo, el error
y el código C de distancia_mm().
"""

import argparse
import glob
import math
import os

import numpy as np

from calibracion_mlx import Session, fit_poly, fit_pot

BSAT_MT = 50.0
COLORS = ["#4363d8", "#e6194b", "#3cb44b", "#f58231", "#911eb4", "#42d4f4", "#9a6324", "#808000"]
FITTERS = {"pot": fit_pot, "poly": fit_poly}


def latest_csv(folder):
    files = [f for f in glob.glob(os.path.join(folder, "calib_*.csv")) if not f.endswith("_crudo.csv")]
    if not files:
        raise SystemExit(f"no hay CSV en {folder}")
    return max(files, key=os.path.getmtime)


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser(description="Z y ajuste polinómico por repetición")
    ap.add_argument("csv", nargs="?", help="CSV de resumen (por defecto el último de datos/)")
    ap.add_argument("--modelo", choices=list(FITTERS), default="pot")
    ap.add_argument("--grado", type=int, default=3)
    ap.add_argument("--por", choices=["rep", "tramo"], default="rep",
                    help="rep = una curva por repetición; tramo = por repetición y sentido")
    ap.add_argument("--zmax", type=float, help="descarta puntos con |Z| mayor (mT)")
    ap.add_argument("--no-show", action="store_true")
    a = ap.parse_args()

    path = a.csv or latest_csv(os.path.join(here, "datos"))
    rows = [r for r in Session.load(path).rows if r["tipo"] == "cal"]
    excl = []
    if a.zmax is not None:
        excl = [r for r in rows if abs(r["z_mean"]) > a.zmax]
        rows = [r for r in rows if abs(r["z_mean"]) <= a.zmax]

    def key(r):
        return (int(r["rep"]),) if a.por == "rep" else (int(r["rep"]), r["sentido"])

    groups = sorted({key(r) for r in rows})
    fitter = FITTERS[a.modelo]

    import matplotlib.pyplot as plt
    fig, (a1, a2) = plt.subplots(2, 1, sharex=True, figsize=(10, 8.5), height_ratios=[3, 2])

    print(f"\n  {os.path.basename(path)} — modelo {a.modelo} grado {a.grado}, una curva por "
          f"{'repetición' if a.por == 'rep' else 'repetición y sentido'}"
          + (f"; {len(excl)} puntos descartados por |Z| > {a.zmax:g} mT" if excl else ""))
    print(f"  {'grupo':<16}{'puntos':>7}{'RMSE [µm]':>11}{'máx |err| [µm]':>16}{'R²':>11}")
    summary = []
    for gi, g in enumerate(groups):
        sel = [r for r in rows if key(r) == g]
        name = f"rep {g[0]}" + (f" {g[1]}" if len(g) > 1 else "")
        if len(sel) <= a.grado:
            print(f"  {name:<16} muy pocos puntos, se omite")
            continue
        d = np.array([float(r["pos_mm"]) for r in sel])
        z = np.array([r["z_mean"] for r in sel])
        zs = np.array([r["z_std"] for r in sel])
        sen = np.array([r["sentido"] for r in sel])
        f, code, desc = fitter(d, z, a.grado)
        err = f(z) - d
        rmse = math.sqrt(np.mean(err ** 2))
        r2 = 1 - np.sum(err ** 2) / np.sum((d - d.mean()) ** 2)
        summary.append((name, len(sel), rmse, np.max(np.abs(err)), r2, code))
        print(f"  {name:<16}{len(sel):>7}{rmse * 1000:>11.0f}{np.max(np.abs(err)) * 1000:>16.0f}{r2:>11.6f}")

        col = COLORS[gi % len(COLORS)]
        for s, mk in (("ida", "o"), ("vuelta", "s"), ("manual", "D")):
            m = sen == s
            if not m.any():
                continue
            hollow = s == "vuelta"
            a1.errorbar(d[m], z[m], yerr=zs[m], fmt=mk, ms=3.5, color=col, mfc="none" if hollow else col,
                        lw=0.6, alpha=0.8)
            a2.plot(d[m], err[m] * 1000, mk, ms=3.5, color=col, mfc="none" if hollow else col)
        zz = np.linspace(z.min(), z.max(), 400)
        a1.plot(f(zz), zz, "-", color=col, lw=1.4,
                label=f"{name}: RMSE {rmse * 1000:.0f} µm, máx {np.max(np.abs(err)) * 1000:.0f} µm")

    if excl:
        a1.plot([float(r["pos_mm"]) for r in excl], [r["z_mean"] for r in excl], "x", color="0.4",
                label=f"descartados (|Z| > {a.zmax:g} mT)")
    zall = [abs(r["z_mean"]) for r in rows + excl]
    if zall and max(zall) > 0.8 * BSAT_MT:
        sign = 1 if np.mean([r["z_mean"] for r in rows]) > 0 else -1
        a1.axhline(sign * BSAT_MT, color="red", ls="-.", lw=0.8, label="saturación ~50 mT")

    model_txt = "d = poly(|Z|^(-1/3))" if a.modelo == "pot" else "d = poly(Z)"
    a1.set_title(f"Canal Z — {os.path.basename(path)}\nAjuste {model_txt}, grado {a.grado}, "
                 f"por {'repetición' if a.por == 'rep' else 'repetición y sentido'}   (● ida, □ vuelta)")
    a1.set_ylabel("Z [mT]  (media de la ráfaga ± σ)")
    a1.grid(alpha=0.3)
    a1.legend(fontsize=8)
    a2.axhline(0, color="k", lw=0.8)
    a2.set_xlabel("posición [mm]")
    a2.set_ylabel("error del ajuste [µm]\n(d predicha − d real)")
    a2.grid(alpha=0.3)
    fig.tight_layout()

    print("\n  Para el ESP32 (una función por grupo):")
    for name, _, _, _, _, code in summary:
        print(f"\n    // --- {name} ---")
        print("\n".join("    " + ln for ln in code.splitlines()))

    tag = f"_Z_{a.modelo}{a.grado}_{a.por}" + (f"_zmax{a.zmax:g}" if a.zmax is not None else "")
    out = path.replace(".csv", f"{tag}.png")
    fig.savefig(out, dpi=130)
    print(f"\n  Gráfica guardada en {out}")
    if not a.no_show:
        plt.show()


if __name__ == "__main__":
    main()
