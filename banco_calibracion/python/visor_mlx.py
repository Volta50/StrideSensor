#!/usr/bin/env python3
"""
visor_mlx.py — Ventana en vivo para calibracion_mlx.py (banco MLX90393 + paso a paso).

La abre la consola en un proceso aparte (solo un programa puede tener abierto el puerto
serie, así que la consola lo lee y le reenvía los datos por una cola). No se ejecuta solo.

  - Arriba: X, Y, Z y |B| en el tiempo (lectura continua y muestras de cada ráfaga), con
    el fondo de escala de la config actual y la saturación del sensor (~50 mT).
  - Abajo: media de cada medida frente a la posición (calibración ● / fondo ×).
  - Derecha: gain / res / osr / filt con vista previa de rango y resolución, botón para
    aplicarlos al ESP32 y botón de lectura continua.

Mensajes consola -> visor (tuplas):
    ("D", t, x, y, z, temp)        muestra continua (mT, °C, t = time.time())
    ("burst", pos, samples)        samples: filas [t_us, x, y, z, temp] en mT
    ("row", row) | ("rows", rows)  medida nueva | lista completa (tras undo)
    ("cfg", cfg) ("pos", mm) ("live", bool) ("status", texto) ("quit",)
Mensajes visor -> consola:
    ("set", g, r, o, f) ("live", bool) ("closed",)
"""

import queue
import time
from collections import deque

# Tabla 17 del datasheet (HALLCONF=0xC, RES=0), igual que en el firmware
SENS_XY_RES0 = [0.751, 0.601, 0.451, 0.376, 0.300, 0.250, 0.200, 0.150]
SENS_Z_RES0 = [1.210, 0.968, 0.726, 0.605, 0.484, 0.403, 0.323, 0.242]
RES_LIMIT = [32767, 32767, 22000, 11000]
BSAT_MT = 50.0
WINDOW_S = 15.0
CHANNELS = ("X", "Y", "Z", "|B|")
COLORS = {"X": "#e6194b", "Y": "#3cb44b", "Z": "#4363d8", "|B|": "#f58231"}


def osr_filt_ok(o, f):
    """Con HALLCONF=0xC no se permiten OSR=0 con FILT 0/1 ni OSR=1 con FILT 0."""
    return not ((o == 0 and f < 2) or (o == 1 and f == 0))


def tconv_us(o, f):
    """Misma estimación que computeTconvUs() del firmware."""
    tm = 67 + 64 * (1 << o) * (2 + (1 << f))
    total = 264 + 432 + 3 * tm + (67 + 192) + 120
    return total + total // 10 + 100


def describe(g, r, o, f):
    sxy = SENS_XY_RES0[g] * (1 << r)
    sz = SENS_Z_RES0[g] * (1 << r)
    return {"sens_xy": sxy, "sens_z": sz,
            "range_xy": sxy * RES_LIMIT[r] / 1000, "range_z": sz * RES_LIMIT[r] / 1000,
            "tconv_ms": tconv_us(o, f) / 1000}


def _cfg_text(d):
    return (f" XY ±{d['range_xy']:5.1f} mT  {d['sens_xy']:.3f} µT/LSB\n"
            f" Z  ±{d['range_z']:5.1f} mT  {d['sens_z']:.3f} µT/LSB\n"
            f" {d['tconv_ms']:.2f} ms/medida")


def run(q_in, q_out):
    try:
        import matplotlib.pyplot as plt
        from matplotlib.widgets import Button, Slider
    except ImportError:
        q_out.put(("closed", "matplotlib no está instalado (pip install matplotlib)"))
        return

    buf = deque()                      # (t, x, y, z, b)
    rows = []
    st = {"cfg": {}, "pos": None, "live": False, "status": "", "last": None}

    fig = plt.figure("Banco MLX90393 — visor", figsize=(13, 8))
    gs = fig.add_gridspec(2, 1, left=0.06, right=0.72, top=0.94, bottom=0.07, hspace=0.32)
    ax_live = fig.add_subplot(gs[0])
    ax_pos = fig.add_subplot(gs[1])

    # --- gráfica en vivo -----------------------------------------------------
    live_lines = {ch: ax_live.plot([], [], color=COLORS[ch], lw=1.2, label=ch)[0] for ch in CHANNELS}
    lim_lines = {
        "xy": [ax_live.axhline(0, color="0.55", ls="--", lw=0.8, label="fondo de escala XY") ,
               ax_live.axhline(0, color="0.55", ls="--", lw=0.8)],
        "z": [ax_live.axhline(0, color="0.3", ls=":", lw=1.0, label="fondo de escala Z"),
              ax_live.axhline(0, color="0.3", ls=":", lw=1.0)],
    }
    ax_live.axhline(BSAT_MT, color="red", ls="-.", lw=0.8, label="saturación ~50 mT")
    ax_live.axhline(-BSAT_MT, color="red", ls="-.", lw=0.8)
    for ln in lim_lines["xy"] + lim_lines["z"]:
        ln.set_visible(False)
    ax_live.set_xlim(-WINDOW_S, 0)
    ax_live.set_xlabel("tiempo [s]")
    ax_live.set_ylabel("campo [mT]")
    ax_live.grid(alpha=0.3)
    ax_live.legend(loc="upper left", fontsize=8, ncol=4)

    # --- campo frente a posición --------------------------------------------
    pos_cal = {ch: ax_pos.plot([], [], "o", color=COLORS[ch], ms=4, label=ch)[0] for ch in CHANNELS}
    pos_bg = {ch: ax_pos.plot([], [], "x", color=COLORS[ch], ms=5)[0] for ch in CHANNELS}
    last_mark, = ax_pos.plot([], [], "o", mfc="none", mec="k", ms=11, label="última")
    pos_vline = ax_pos.axvline(0, color="k", lw=0.8, alpha=0.5)
    pos_vline.set_visible(False)
    ax_pos.set_xlabel("posición [mm]  (● calibración, × fondo)")
    ax_pos.set_ylabel("media de la ráfaga [mT]")
    ax_pos.grid(alpha=0.3)
    ax_pos.legend(loc="upper right", fontsize=8, ncol=5)

    # --- controles -------------------------------------------------------------
    fig.text(0.76, 0.955, "Configuración del MLX90393", fontsize=11, weight="bold")
    sliders = {}
    for i, (name, vmax, init) in enumerate((("gain", 7, 0), ("res", 3, 1), ("osr", 3, 1), ("filt", 7, 3))):
        ax_s = fig.add_axes([0.80, 0.90 - i * 0.045, 0.15, 0.03])
        sliders[name] = Slider(ax_s, name, 0, vmax, valinit=init, valstep=1, valfmt="%d")
    ax_apply = fig.add_axes([0.76, 0.69, 0.10, 0.045])
    ax_max = fig.add_axes([0.87, 0.69, 0.10, 0.045])
    ax_live_btn = fig.add_axes([0.76, 0.63, 0.21, 0.045])
    ax_clear = fig.add_axes([0.76, 0.57, 0.21, 0.045])
    b_apply = Button(ax_apply, "Aplicar")
    b_max = Button(ax_max, "Máx. rango")
    b_live = Button(ax_live_btn, "Lectura continua: OFF")
    b_clear = Button(ax_clear, "Limpiar gráfica en vivo")
    txt_sel = fig.text(0.76, 0.545, "", fontsize=9, family="monospace", va="top")
    txt_cur = fig.text(0.76, 0.40, "", fontsize=9, family="monospace", va="top")
    txt_now = fig.text(0.76, 0.25, "", fontsize=9, family="monospace", va="top")
    txt_status = fig.text(0.76, 0.08, "", fontsize=9, va="top", wrap=True)

    def sel_values():
        return tuple(int(sliders[k].val) for k in ("gain", "res", "osr", "filt"))

    def update_preview(_=None):
        g, r, o, f = sel_values()
        s = "Seleccionado:\n" + _cfg_text(describe(g, r, o, f))
        if not osr_filt_ok(o, f):
            s += "\n ✗ OSR/FILT no permitido"
        elif describe(g, r, o, f)["range_xy"] > BSAT_MT:
            s += "\n (>50 mT el sensor satura igual)"
        txt_sel.set_text(s)
        fig.canvas.draw_idle()

    def update_current():
        c = st["cfg"]
        if not c:
            txt_cur.set_text("Actual (ESP32):\n esperando…")
            return
        d = {"sens_xy": c["sens_xy"], "sens_z": c["sens_z"], "range_xy": c["range_xy_uT"] / 1000,
             "range_z": c["range_z_uT"] / 1000, "tconv_ms": c["tconv_us"] / 1000}
        txt_cur.set_text(f"Actual (ESP32): g{int(c['gain'])} r{int(c['res'])} "
                         f"o{int(c['osr'])} f{int(c['filt'])}\n" + _cfg_text(d))
        for sign, ln in zip((1, -1), lim_lines["xy"]):
            ln.set_ydata([sign * d["range_xy"]] * 2)
            ln.set_visible(True)
        for sign, ln in zip((1, -1), lim_lines["z"]):
            ln.set_ydata([sign * d["range_z"]] * 2)
            ln.set_visible(True)

    def set_status(s):
        st["status"] = s
        txt_status.set_text(s)

    def on_apply(_):
        g, r, o, f = sel_values()
        if not osr_filt_ok(o, f):
            set_status(f"OSR={o}/FILT={f} no está permitido con HALLCONF=0xC")
        else:
            q_out.put(("set", g, r, o, f))
            set_status(f"Enviando gain={g} res={r} osr={o} filt={f}… (si hay un barrido en "
                       f"curso se aplica al terminar)")
        fig.canvas.draw_idle()

    def on_max(_):
        sliders["gain"].set_val(0)
        sliders["res"].set_val(2)

    def on_live(_):
        q_out.put(("live", not st["live"]))
        set_status("Cambiando lectura continua…")
        fig.canvas.draw_idle()

    def on_clear(_):
        buf.clear()

    for s in sliders.values():
        s.on_changed(update_preview)
    b_apply.on_clicked(on_apply)
    b_max.on_clicked(on_max)
    b_live.on_clicked(on_live)
    b_clear.on_clicked(on_clear)
    fig.canvas.mpl_connect("close_event", lambda _e: q_out.put(("closed",)))

    # --- recepción de datos ----------------------------------------------------
    def handle(m):
        k = m[0]
        if k == "D":
            _, t, x, y, z, temp = m
            b = (x * x + y * y + z * z) ** 0.5
            buf.append((t, x, y, z, b))
            st["last"] = (x, y, z, b, temp)
        elif k == "burst":
            _, pos, samples = m
            if len(samples):
                now, t_last = time.time(), samples[-1][0]
                for t_us, x, y, z, temp in samples:
                    buf.append((now - (t_last - t_us) / 1e6, x, y, z, (x * x + y * y + z * z) ** 0.5))
                x, y, z, temp = samples[-1][1:5]
                st["last"] = (x, y, z, (x * x + y * y + z * z) ** 0.5, temp)
            st["pos"] = pos
            return "pos"
        elif k == "row":
            rows.append(m[1])
            return "pos"
        elif k == "rows":
            rows[:] = m[1]
            return "pos"
        elif k == "cfg":
            st["cfg"] = m[1]
            c = m[1]
            if c:
                for name in ("gain", "res", "osr", "filt"):
                    if name in c and int(sliders[name].val) != int(c[name]):
                        sliders[name].set_val(int(c[name]))
            update_current()
        elif k == "pos":
            st["pos"] = m[1]
            return "pos"
        elif k == "live":
            st["live"] = bool(m[1])
            b_live.label.set_text(f"Lectura continua: {'ON' if st['live'] else 'OFF'}")
            set_status(f"Lectura continua {'activada' if st['live'] else 'desactivada'}")
        elif k == "status":
            set_status(m[1])
        elif k == "quit":
            plt.close(fig)
        return None

    def redraw_live():
        now = time.time()
        while buf and buf[0][0] < now - WINDOW_S:
            buf.popleft()
        if buf:
            cols = list(zip(*buf))
            ts = [t - now for t in cols[0]]
            for i, ch in enumerate(CHANNELS):
                live_lines[ch].set_data(ts, cols[i + 1])
            lo = min(min(c) for c in cols[1:5])
            hi = max(max(c) for c in cols[1:5])
            lo, hi = min(lo, 0.0), max(hi, 0.0)
            pad = max((hi - lo) * 0.1, 0.5)
            lo, hi = lo - pad, hi + pad
            # mostrar fondo de escala / saturación cuando el campo pasa de la mitad
            peak = max(abs(lo), abs(hi))
            c = st["cfg"]
            refs = [BSAT_MT] + ([c["range_xy_uT"] / 1000, c["range_z_uT"] / 1000] if c else [])
            for ref in refs:
                if peak >= 0.5 * ref:
                    hi = max(hi, ref * 1.05) if hi > 0 else hi
                    lo = min(lo, -ref * 1.05) if lo < 0 else lo
            ax_live.set_ylim(lo, hi)
        else:
            for ln in live_lines.values():
                ln.set_data([], [])
        if st["last"]:
            x, y, z, b, temp = st["last"]
            txt_now.set_text(f"Última muestra:\n X   = {x:8.3f} mT\n Y   = {y:8.3f} mT\n"
                             f" Z   = {z:8.3f} mT\n |B| = {b:8.3f} mT\n T   = {temp:6.1f} °C")
        pos = st["pos"]
        ax_live.set_title("Campo en vivo" + (f"   —   posición {pos:.3f} mm" if pos is not None else ""),
                          fontsize=10)

    def redraw_pos():
        for ch, key in zip(CHANNELS, ("x_mean", "y_mean", "z_mean", "b_mean")):
            for tipo, lines in (("cal", pos_cal), ("fondo", pos_bg)):
                sel = [r for r in rows if r.get("tipo") == tipo]
                lines[ch].set_data([float(r["pos_mm"]) for r in sel], [float(r[key]) for r in sel])
        if rows:
            r = rows[-1]
            last_mark.set_data([float(r["pos_mm"])], [float(r["b_mean"])])
        else:
            last_mark.set_data([], [])
        if st["pos"] is not None:
            pos_vline.set_xdata([st["pos"]] * 2)
            pos_vline.set_visible(True)
        ax_pos.relim()
        ax_pos.autoscale_view()
        ax_pos.set_title(f"Medidas: {sum(r.get('tipo') == 'cal' for r in rows)} calibración, "
                         f"{sum(r.get('tipo') == 'fondo' for r in rows)} fondo", fontsize=10)

    def tick():
        need_pos = False
        try:
            for _ in range(5000):
                if handle(q_in.get_nowait()) == "pos":
                    need_pos = True
        except queue.Empty:
            pass
        except (EOFError, OSError):          # la consola se cerró
            plt.close(fig)
            return
        redraw_live()
        if need_pos:
            redraw_pos()
        fig.canvas.draw_idle()

    update_preview()
    update_current()
    redraw_pos()
    timer = fig.canvas.new_timer(interval=100)
    timer.add_callback(tick)
    timer.start()
    plt.show()
