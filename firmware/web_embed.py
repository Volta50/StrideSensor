"""Mete la página web (web/) dentro de los firmwares WiFi como web_files.h (archivos en gzip).

    python firmware/web_embed.py

Hay que volver a ejecutarlo tras cambiar algo en web/ o en python/pie_config.json y antes de
compilar desde Arduino IDE. PlatformIO lo ejecuta solo antes de cada compilación.
"""
import gzip
from pathlib import Path

try:
    ROOT = Path(__file__).resolve().parent.parent
except NameError:                       # ejecutado por PlatformIO (SCons): cwd = carpeta del firmware
    ROOT = Path.cwd().resolve().parent.parent
TARGETS = [ROOT / "firmware" / "StrideSensorWiFi", ROOT / "firmware" / "StrideSensorC3WiFi"]
TYPES = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8",
         ".json": "application/json; charset=utf-8"}


def files():
    for name in ["index.html", "app.js", "protocol.js", "simulator.js", "pie.js", "rate.js", "insole3d.js", "diferencial.js", "gestures.js", "gestos-ui.js"]:
        yield "/" + name, ROOT / "web" / name
    # pie.js busca primero pie_config.json junto a la página
    own = ROOT / "web" / "pie_config.json"
    yield "/pie_config.json", own if own.exists() else ROOT / "python" / "pie_config.json"


def build():
    out = ["// Generado por firmware/web_embed.py a partir de web/ — no editar a mano.",
           "#pragma once", "#include <stdint.h>", "#include <stddef.h>", "",
           "struct WebFile { const char *path, *type; const uint8_t *data; size_t len; };", ""]
    table, total = [], 0
    for i, (path, src) in enumerate(files()):
        data = gzip.compress(src.read_bytes(), compresslevel=9, mtime=0)
        total += len(data)
        hexes = ",".join(f"0x{b:02x}" for b in data)
        rows = [hexes[k:k + 120] for k in range(0, len(hexes), 120)]
        out.append(f"// {src.relative_to(ROOT)} ({src.stat().st_size} B -> {len(data)} B gzip)")
        out.append(f"static const uint8_t WF{i}[] = {{\n" + "\n".join(rows) + "\n};")
        table.append(f'  {{"{path}", "{TYPES[src.suffix]}", WF{i}, sizeof(WF{i})}},')
    out += ["", "static const WebFile WEB_FILES[] = {", *table, "};",
            "static const int WEB_N = sizeof(WEB_FILES) / sizeof(WEB_FILES[0]);", ""]
    text = "\n".join(out)
    for t in TARGETS:
        dst = t / "web_files.h"
        if not dst.exists() or dst.read_text() != text:
            dst.write_text(text)
            print(f"{dst.relative_to(ROOT)}: {total} B")


build()
