"""
diferencial.py — puntos con dos imanes diferenciales (talón y mediopié), para detectar pronación.

Montaje (por punto): un MLX90393 y, 12 mm por encima, dos imanes separados "separacion_mm"
en la dirección medial -> lateral, con el sensor centrado entre los dos.
  - Hundir UN imán cambia sobre todo Bx (uno lo sube y el otro lo baja): reparto medial/lateral.
  - Hundir los DOS cambia Bz: carga total del punto.

Calibración (clave "diferencial" del punto en pie_config.json, en mT y en ejes del sensor):
  b_reposo_mT       B sin carga
  b_max_medial_mT   B con solo el imán medial en flexión máxima (hundido al máximo)
  b_max_lateral_mT  B con solo el imán lateral en flexión máxima
  signo_bx          +1 si hundir el imán medial SUBE Bx, -1 si lo baja. Solo se usa para avisar
                    si una captura no cuadra (p. ej. medial y lateral intercambiados).
  flexion_max_mm    hundimiento del imán en "flexión máxima" [mm]: pasa la fracción a mm, para
                    que la carga se pueda sumar con la compresión de los demás sensores.

Modelo (lineal, superposición de los dos imanes):
  B - B(tara) ≈ a·(B_max_medial - B_reposo) + b·(B_max_lateral - B_reposo)
a y b (0 = reposo, 1 = flexión máxima) salen por mínimos cuadrados con los tres ejes.
El campo no es lineal con la distancia (≈ 1/r³), así que a y b son fracciones del CAMBIO de
campo, no del recorrido: valen 0 y 1 en los extremos y entre medias son aproximados.
"""

import json
import math

import numpy as np

POSES = {"reposo": "b_reposo_mT", "medial": "b_max_medial_mT", "lateral": "b_max_lateral_mT"}
SIDES = (("medial", -1), ("lateral", 1))     # el medial está hacia x menor (x = 0 borde medial)
MIN_DELTA_MT = 0.2                           # cambio mínimo esperable al hundir un imán
MAX_COS = 0.95                               # más parecidos que esto: no se pueden separar


def is_dif(p):
    return isinstance(p.get("diferencial"), dict)


def calibrated(d):
    return all(d.get(k) is not None for k in POSES.values())


def map_points(puntos):
    """Puntos del mapa de carga: uno por sensor normal y dos (medial, lateral) por sensor diferencial.
    x en coordenadas del config (sin espejar). "row" = índice del sensor en puntos; "lado" = None,
    "medial" o "lateral"."""
    out = []
    for row, p in enumerate(puntos):
        if not is_dif(p):
            out.append(dict(p, row=row, lado=None))
            continue
        h = p["diferencial"].get("separacion_mm", 20) / 2
        for lado, s in SIDES:
            out.append(dict(p, x=p["x"] + s * h, nombre=f"{p['nombre']} {lado[0].upper()}", row=row, lado=lado))
    return out


def directions(d):
    r = np.asarray(d["b_reposo_mT"], float)
    return np.asarray(d["b_max_medial_mT"], float) - r, np.asarray(d["b_max_lateral_mT"], float) - r


def unmix(db, d):
    """db = B - B(tara) [mT] en ejes del sensor -> (a_medial, a_lateral) en fracción de la flexión
    máxima (pueden salir un poco negativas o > 1 por ruido). (nan, nan) sin calibración válida."""
    if not calibrated(d):
        return math.nan, math.nan
    m, l = directions(d)
    g = np.array([[m @ m, m @ l], [m @ l, l @ l]])
    if g[0, 0] * g[1, 1] == 0 or np.linalg.det(g) <= 1e-6 * g[0, 0] * g[1, 1]:
        return math.nan, math.nan
    a, b = np.linalg.solve(g, [m @ db, l @ db])
    return float(a), float(b)


def check(d):
    """Avisos sobre la calibración de un punto (lista vacía si está bien o incompleta)."""
    if not calibrated(d):
        return []
    m, l = directions(d)
    out = []
    for name, v in (("medial", m), ("lateral", l)):
        if np.linalg.norm(v) < MIN_DELTA_MT:
            out.append(f"el imán {name} casi no cambia B ({np.linalg.norm(v):.2f} mT): ¿estaba hundido?")
    if np.linalg.norm(m) and np.linalg.norm(l):
        cos = (m @ l) / (np.linalg.norm(m) * np.linalg.norm(l))
        if cos > MAX_COS:
            out.append(f"medial y lateral cambian B casi igual (cos = {cos:.2f}): no se pueden separar")
    sg = d.get("signo_bx", -1)
    if m[0] * sg < 0 and l[0] * sg > 0:
        out.append(f"ΔBx tiene el signo contrario a signo_bx = {sg:+d} en los dos imanes: "
                   "¿medial y lateral intercambiados, o el signo está mal?")
    elif m[0] * sg < 0:
        out.append(f"hundir el medial cambia Bx con signo contrario a signo_bx = {sg:+d}")
    elif l[0] * sg > 0:
        out.append(f"hundir el lateral cambia Bx con el mismo signo que el medial (signo_bx = {sg:+d})")
    return out


def capture(p, pose, b):
    """Guarda B medio (3 valores, mT) como la pose "reposo" / "medial" / "lateral" del punto p.
    Devuelve el texto para el registro, con los avisos si ya están las tres poses."""
    d = p["diferencial"]
    d[POSES[pose]] = [round(float(v), 3) for v in b]
    txt = f"{p['nombre']}: {pose} = ({', '.join(f'{v:+.3f}' for v in d[POSES[pose]])}) mT"
    if calibrated(d):
        m, l = directions(d)
        txt += f" · ΔB medial ({', '.join(f'{v:+.2f}' for v in m)}), lateral ({', '.join(f'{v:+.2f}' for v in l)})"
        txt += "".join(f"\n   AVISO: {w}" for w in check(d))
    return txt


def snippet(puntos):
    """Texto para pegar en pie_config.json: la clave "diferencial" de cada punto diferencial."""
    lines = []
    for p in puntos:
        if is_dif(p):
            lines.append(f"// {p['nombre']} ({p['id']}): reemplazar su clave \"diferencial\" por")
            lines.append(f"\"diferencial\": {json.dumps(p['diferencial'], ensure_ascii=False)}")
    return "\n".join(lines)
