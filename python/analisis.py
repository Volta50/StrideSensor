#!/usr/bin/env python3
# analisis.py — Caracterización del MLX90393 a partir de los logs del visor (python/logs/sesion_*.log).
#   python python/analisis.py                      -> analiza el log más reciente
#   python python/analisis.py python/logs/sesion_X.log --sensor 2 --t-start 5   (--sensor 0 = todos)
#   python python/analisis.py --demo               -> valida el código con datos sintéticos
# Requiere: pip install -r python/requirements-analisis.txt

import argparse
import csv
import json
import re
import unicodedata
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy import signal

# Datasheet (igual que viewer.py)
SENS_XY = [0.751, 0.601, 0.451, 0.376, 0.300, 0.250, 0.200, 0.150]   # µT/LSB con RES=0
SENS_Z = [1.210, 0.968, 0.726, 0.605, 0.484, 0.403, 0.323, 0.242]
LIMIT = [32767, 32767, 22000, 11000]                                  # |LSB| máx por RES
EJES = ["X", "Y", "Z"]
LINE_RE = re.compile(r"(?:^|\s)([DCS],.*)$")
GAP_S = 1.0                 # hueco entre muestras que corta el segmento [s]
WRAP_MARGIN_US = 60_000_000 # t_us que retrocede desde menos de 60 s antes de 2^32 = vuelta de micros()
HERE = Path(__file__).resolve().parent
LOG_DIR = HERE / "logs"     # donde viewer.py guarda sesion_*.log
OUT_DIR = HERE / "analisis_resultados"
CONFIG = HERE / "pie_config.json"


def nombres_sensores():
    """{'<bus>:<addr>': 'talon'} desde pie_config.json (sin tildes, para nombres de archivo)."""
    try:
        puntos = json.loads(CONFIG.read_text(encoding="utf-8"))["puntos"]
    except (OSError, ValueError, KeyError):
        return {}
    out = {}
    for pt in puntos:
        bus, addr = str(pt["id"]).split(":")
        n = unicodedata.normalize("NFKD", pt.get("nombre", "")).encode("ascii", "ignore").decode()
        out[f"{int(bus)}:{int(addr, 16):02X}"] = re.sub(r"[^a-z0-9]+", "_", n.lower()).strip("_")
    return out


def signed(raw, res):
    """Palabra cruda de 16 bits -> LSB con signo (TCMP_EN=0)."""
    raw = np.asarray(raw, dtype=np.int64)
    if res == 2:
        return raw - 32768
    if res == 3:
        return raw - 16384
    return np.where(raw >= 32768, raw - 65536, raw)


def sens_uT(eje, gain, res):
    """Sensibilidad en µT/LSB."""
    return (SENS_Z if eje == "Z" else SENS_XY)[gain] * 2 ** res


#  1. Lectura del log
def parse_log(path, gap_s=GAP_S):
    """
    Devuelve una lista de 'segmentos': tramos continuos con la misma configuración.
    Cada segmento = dict(cfg=(g,r,o,f), tconv_us, n_sens, t_us=[...], rows=[[(sm,rm,T,X,Y,Z) por sensor]]).

    El firmware repite S y C cada vez que el visor manda 'cfg' o 'set', aunque no cambie nada:
    una C igual a la vigente NO corta el segmento. Se corta solo si
      - cambia la configuración o el número de sensores, o
      - se rompe la continuidad del reloj: t_us retrocede sin ser la vuelta de micros()
        (la ESP se reinició) o hay un hueco de más de gap_s segundos.
    """
    cfg, tconv, n_sens, ids = None, 0, None, []
    segs, cur = [], None
    for line in Path(path).read_text(encoding="utf-8", errors="replace").splitlines():
        m = LINE_RE.search(line.strip())
        if not m:
            continue
        txt = m.group(1)
        f = txt.split(",")
        try:
            if txt[0] == "S":
                n_sens = int(f[1])
                ids = [f"{int(b)}:{int(a, 16):02X}" for b, a in (x.strip().split(":") for x in f[2:2 + n_sens])]
            elif txt[0] == "C":
                cfg = tuple(int(v) for v in f[1:5])
                tconv = int(f[5]) if len(f) > 5 else 0
            elif txt[0] == "D":
                if cfg is None:
                    continue                    # sin línea C no sabemos convertir
                n = (len(f) - 2) // 6
                if len(f) != 2 + 6 * n or (n_sens is not None and n != n_sens):
                    continue                    # línea truncada
                vals = [int(v) for v in f[1:]]
                t_us = vals[0]
                if cur is not None:
                    d = t_us - cur["t_us"][-1]
                    if d < 0 and cur["t_us"][-1] > 2 ** 32 - WRAP_MARGIN_US:
                        d += 2 ** 32            # vuelta de micros(): sigue el mismo segmento
                    if (cfg, n, ids) != (cur["cfg"], cur["n_sens"], cur["ids"]) or d < 0 or d > gap_s * 1e6:
                        cur = None
                if cur is None:
                    cur = dict(cfg=cfg, tconv_us=tconv, n_sens=n, ids=list(ids), t_us=[], rows=[])
                    segs.append(cur)
                cur["t_us"].append(t_us)
                cur["rows"].append([tuple(vals[1 + 6 * i: 7 + 6 * i]) for i in range(n)])
        except (ValueError, IndexError):
            continue
    return segs


def unwrap_time(t_us):
    """micros() da la vuelta cada 2^32 µs (~71 min). Devuelve segundos desde la primera muestra."""
    t = np.asarray(t_us, dtype=np.int64)
    d = np.diff(t)
    d[d < 0] += 2 ** 32
    return np.concatenate([[0], np.cumsum(d)]) / 1e6


# 2-4. Análisis 
def analizar_segmento(seg, sensor, args, etiqueta, outdir, n_seg=1):
    """Analiza el segmento n_seg (1..) de un log para un sensor (1..n). Devuelve filas para el CSV."""
    g, r, o, f = seg["cfg"]
    if sensor > seg["n_sens"]:
        print(f"  (segmento cfg={seg['cfg']}: solo tiene {seg['n_sens']} sensor(es), se omite)")
        return []
    sid = seg["ids"][sensor - 1] if len(seg["ids"]) == seg["n_sens"] else "?"
    snom = args.nombres.get(sid) or f"S{sensor}"
    t = unwrap_time(seg["t_us"])
    data = np.array([row[sensor - 1] for row in seg["rows"]], dtype=np.int64)   # N x 6
    sm, rm, raw = data[:, 0], data[:, 1], data[:, 3:6]                           # X,Y,Z crudos

    # ventana temporal opcional
    sel = (t >= args.t_start) & (t <= (args.t_end if args.t_end else np.inf))
    t, sm, rm, raw = t[sel], sm[sel], rm[sel], raw[sel]
    if len(t) < args.min_samples:
        print(f"  (cfg={seg['cfg']}: solo {len(t)} muestras, mínimo {args.min_samples}; se omite)")
        return []

    err = (sm < 0) | ((sm & 0x10) != 0) | (rm < 0) | ((rm & 0x10) != 0)
    lsb = np.stack([signed(raw[:, k], r) for k in range(3)], axis=1)
    sat = (np.abs(lsb) >= 0.98 * LIMIT[r]).any(axis=1)
    ok = ~err & ~sat
    n_err, n_sat = int(err.sum()), int((sat & ~err).sum())

    # muestreo (con TODAS las tramas, válidas o no: es el ritmo real del sistema)
    dt = np.diff(t)
    fs = (len(t) - 1) / (t[-1] - t[0])
    jitter_ms = dt.std(ddof=1) * 1e3
    nyq = fs / 2

    # señal en mT
    B = np.stack([lsb[:, k] * sens_uT(EJES[k], g, r) / 1000 for k in range(3)], axis=1)
    tv = t[ok]
    if len(tv) < args.min_samples:
        print(f"  (cfg={seg['cfg']}: muy pocas muestras válidas; se omite)")
        return []

    # remuestreo uniforme (Welch necesita muestreo regular; rellena huecos por errores)
    tu = np.arange(tv[0], tv[-1], 1 / fs)
    Bu = np.stack([np.interp(tu, tv, B[ok, k]) for k in range(3)], axis=1)
    nper = min(len(tu), max(256, int(fs * args.seg_s)))

    rows, psds = [], []
    for k, eje in enumerate(EJES):
        x = B[ok, k]
        media, std = x.mean(), x.std(ddof=1)
        rms = np.sqrt(np.mean((x - media) ** 2))
        pp = x.max() - x.min()
        s = sens_uT(eje, g, r)
        std_lsb = std * 1000 / s

        fr, P = signal.welch(Bu[:, k], fs, window="hann", nperseg=nper,
                             noverlap=nper // 2, detrend="constant", scaling="density")
        psds.append((fr, P))
        df = fr[1] - fr[0]
        cum = np.cumsum(P[1:]) * df
        f99 = fr[1:][np.searchsorted(cum, 0.99 * cum[-1])]
        piso = np.median(P[1:])
        idx, props = signal.find_peaks(P[1:], height=args.factor_pico * piso)
        orden = np.argsort(props["peak_heights"])[::-1][:5]
        picos = [f"{fr[1:][idx[j]]:.1f}" for j in orden]
        rows.append(dict(
            etiqueta=etiqueta, segmento=n_seg, sensor=snom, id=sid, gain=g, res=r, osr=o, filt=f,
            tconv_us=seg["tconv_us"], eje=eje, N_validas=int(ok.sum()), N_error=n_err,
            N_sat=n_sat, fs_Hz=round(fs, 2), nyquist_Hz=round(nyq, 2),
            jitter_ms=round(jitter_ms, 4), media_mT=round(media, 5), std_mT=round(std, 5),
            rms_mT=round(rms, 5), pp_mT=round(pp, 5), sens_uT_LSB=round(s, 4),
            std_LSB=round(std_lsb, 2), f99_Hz=round(float(f99), 2),
            picos_Hz=" ".join(picos),
        ))

    # gráficas
    nombre = f"{etiqueta}_seg{n_seg}_{snom}_cfg{g}{r}{o}{f}"
    fig, ax = plt.subplots(2, 2, figsize=(13, 8))
    for k, eje in enumerate(EJES):
        ax[0, 0].plot(tv, B[ok, k], lw=0.7, label=eje)
        ax[0, 1].hist(B[ok, k] - B[ok, k].mean(), bins=60, alpha=0.5, label=eje)
        fr, P = psds[k]
        ax[1, 0].loglog(fr[1:], np.sqrt(P[1:]) * 1000, lw=1, label=eje)
    ax[0, 0].set(title="Señal en el tiempo", xlabel="t [s]", ylabel="B [mT]")
    ax[0, 1].set(title="Histograma del ruido (sin la media)", xlabel="B − media [mT]")
    ax[1, 0].set(title=f"Densidad espectral (Welch), Nyquist = {nyq:.0f} Hz",
                 xlabel="f [Hz]", ylabel="µT/√Hz")
    ax[1, 1].hist(dt * 1e3, bins=60)
    ax[1, 1].set(title=f"Intervalo entre muestras (fs ≈ {fs:.0f} Hz, jitter {jitter_ms:.3f} ms)",
                 xlabel="dt [ms]")
    for a in (ax[0, 0], ax[0, 1], ax[1, 0]):
        a.legend()
        a.grid(alpha=0.3, which="both")
    fig.suptitle(f"{etiqueta} — segmento {n_seg} — {snom} ({sid}) — GAIN={g} RES={r} OSR={o} FILT={f}")
    fig.tight_layout()
    png = outdir / f"{nombre}.png"
    fig.savefig(png, dpi=130)
    plt.close(fig)
    print(f"  seg {n_seg} {snom} ({t[-1] - t[0]:.1f} s) cfg g={g} r={r} o={o} f={f}: N={int(ok.sum())} (err {n_err}, sat {n_sat}), "
          f"fs={fs:.1f} Hz, jitter={jitter_ms:.3f} ms  ->  {png.name}")
    for row in rows:
        print(f"    {row['eje']}: media={row['media_mT']:+.4f} mT  std={row['std_mT']:.4f} mT "
              f"({row['std_LSB']:.1f} LSB)  pp={row['pp_mT']:.4f}  f99={row['f99_Hz']} Hz  "
              f"picos={row['picos_Hz'] or '-'}")
    return rows


def main():
    ap = argparse.ArgumentParser(description="Análisis estadístico y espectral del MLX90393")
    ap.add_argument("logs", nargs="*",
                    help="archivos .log del visor (por defecto, el más reciente de python/logs/)")
    ap.add_argument("--sensor", type=int, default=0,
                    help="sensor a analizar (1..n, orden de la línea S); 0 = todos (por defecto)")
    ap.add_argument("--out", default=str(OUT_DIR), help="carpeta de salida (por defecto python/analisis_resultados/)")
    ap.add_argument("--t-start", type=float, default=0.0, help="inicio de la ventana [s]")
    ap.add_argument("--t-end", type=float, default=0.0, help="fin de la ventana [s] (0 = hasta el final)")
    ap.add_argument("--seg-s", type=float, default=2.0, help="duración de cada segmento de Welch [s]")
    ap.add_argument("--factor-pico", type=float, default=10.0,
                    help="un pico cuenta si supera X veces el piso (mediana) del espectro")
    ap.add_argument("--min-samples", type=int, default=200)
    ap.add_argument("--gap-s", type=float, default=GAP_S,
                    help="un hueco mayor que esto entre muestras corta el segmento [s]")
    ap.add_argument("--demo", action="store_true", help="genera logs sintéticos y los analiza")
    args = ap.parse_args()
    args.nombres = nombres_sensores()

    outdir = Path(args.out)
    outdir.mkdir(parents=True, exist_ok=True)
    files = [Path(p) for p in args.logs]
    if args.demo:
        files = generar_demo(outdir)
    elif not files:
        logs = sorted(LOG_DIR.glob("sesion_*.log"), key=lambda p: p.stat().st_mtime)
        if not logs:
            ap.error(f"no hay logs en {LOG_DIR}: indica un .log (o usa --demo)")
        files = [logs[-1]]

    todas = []
    for p in files:
        print(f"\n== {p.name}")
        segs = parse_log(p, args.gap_s)
        if not segs:
            print("  no se encontraron líneas D válidas (¿falta la línea C,... de configuración?)")
        for i, seg in enumerate(segs, 1):
            for sn in ([args.sensor] if args.sensor else range(1, seg["n_sens"] + 1)):
                todas += analizar_segmento(seg, sn, args, p.stem, outdir, i)

    if todas:
        csv_path = outdir / "resumen.csv"
        with open(csv_path, "w", newline="", encoding="utf-8") as fh:
            w = csv.DictWriter(fh, fieldnames=list(todas[0].keys()))
            w.writeheader()
            w.writerows(todas)
        print(f"\nResumen: {csv_path}   Gráficas en: {outdir}/")


# Datos sintéticos (para validar el código)
def generar_demo(outdir):
    """
    Crea dos logs con el mismo formato del visor y valores CONOCIDOS:
      demo_quieto.log      Z: 1.5 mT + ruido 0.015 mT + 60 Hz de 0.03 mT
      demo_movimiento.log  Z: 1.5 mT + ruido 0.015 mT + 60 Hz de 0.03 mT + 20 Hz de 0.20 mT
    X: 0.3 mT y Y: -0.2 mT, ruido 0.012 mT. Muestreo ~500 Hz con jitter, y algunos errores.
    """
    rng = np.random.default_rng(1)
    g, r = 0, 2
    sx, sz = sens_uT("X", g, r) / 1000, sens_uT("Z", g, r) / 1000      # mT/LSB
    print("\nVALORES ESPERADOS (demo):")
    print("  quieto:     Z media 1.500, std ≈ 0.0260 mT (ruido 0.015 + 60 Hz 0.03/√2), pico en 60 Hz")
    print("  movimiento: Z media 1.500, std ≈ 0.1441 mT, picos en 20 Hz y 60 Hz, fs ≈ 500 Hz")
    print("  X: media 0.300, std ≈ 0.012 | Y: media -0.200, std ≈ 0.012 (ambos)")
    archivos = []
    for nombre, a20 in (("demo_quieto", 0.0), ("demo_movimiento", 0.20)):
        p = outdir / f"{nombre}.log"
        t_us = 1_000_000
        t0 = 1_700_000_000.0
        with open(p, "w", encoding="utf-8") as fh:
            fh.write(f"{t0:.3f} < S,1,0:0C\n{t0:.3f} < C,{g},{r},0,2,2500\n")
            for i in range(10_000):
                t_us += int(rng.normal(2000, 80))
                ts = t_us / 1e6
                z = 1.5 + rng.normal(0, 0.015) + 0.03 * np.sin(2 * np.pi * 60 * ts) \
                    + a20 * np.sin(2 * np.pi * 20 * ts)
                x = 0.3 + rng.normal(0, 0.012)
                y = -0.2 + rng.normal(0, 0.012)
                lx, ly, lz = round(x / sx), round(y / sx), round(z / sz)
                sm = 0x00
                if i % 997 == 0:
                    sm = -1                      # simula un fallo I2C
                fh.write(f"{t0 + ts:.3f} < D,{t_us},{sm},0,30000,{lx + 32768},{ly + 32768},{lz + 32768}\n")
        archivos.append(p)
    return archivos


if __name__ == "__main__":
    main()