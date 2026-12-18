# Visor web (`web/`)

Versión en navegador de `python/viewer.py` + `python/viewer_pie.py`, sin dependencias.

## Uso
Servir desde la **raíz del repo** (los módulos JS y `fetch` no funcionan con `file://`):
```
python -m http.server 8000
```
y abrir `http://localhost:8000/web/` en **Chrome o Edge**.

Fuentes de datos (barra superior):
- **Simulador**: 5 sensores con una pisada sintética; sirve sin hardware.
- **USB**: ESP32 por cable con el firmware actual (`firmware/StrideSensor` o `StrideSensorC3`), vía Web Serial a 921600 baud. Pide elegir el puerto. Solo Chrome/Edge y desde `localhost` (o HTTPS). Cierra antes el visor Python: el puerto no se puede compartir.
- **WiFi**: WebSocket en `ws://<host>/ws` (por defecto `192.168.4.1`), con `firmware/StrideSensorWiFi` o `StrideSensorC3WiFi`. Esos firmwares también sirven esta página, en `http://192.168.4.1`; si la sirve la ESP, la página entra sola en modo WiFi (lo sabe porque `GET /esp` responde). Tras cambiar algo aquí, ejecutar `python firmware/web_embed.py` para que el firmware lleve la versión nueva.

## Archivos
- `protocol.js`: parseo de las líneas `S`/`C`/`D`/`#` y conversión a mT (mismo protocolo que el README principal).
- `simulator.js`: falsa ESP32 con el mismo protocolo y comandos.
- `pie.js`: mapa de carga del pie (port de `viewer_pie.py`). Usa `web/pie_config.json` si existe; si no, `../python/pie_config.json`; si no, una calibración de demostración.
- `insole3d.js`: plantilla 3D en WebGL puro (port de `python/insole3d.py`). Botón **Vista 3D** del panel *Carga del pie*: capa superior que baja con la compresión, se colorea con el % de carga y se desplaza con el cortante (ΔBx/ΔBy desde la Tara, rotado a ejes del pie con `eje_x`/`eje_y`). **Sensibilidad cortante** = mm dibujados por mT (sin calibrar). Arrastrar = girar, Ctrl+rueda o pellizcar = zoom, **Vista iso** restablece la vista. El simulador también genera cortante.
- `diferencial.js`: sensores con dos imanes (talón, mediopié; port de `python/diferencial.py`). Panel **Imanes diferenciales** para capturar Reposo / Máx. M / Máx. L y copiar la calibración (ver el README principal). El simulador también simula estos dos sensores como diferenciales.
- **● Grabar CSV** (barra superior): graba cada muestra y descarga el `.csv` al detener (formato en el README principal, igual que los visores Python).
- `rate.js`: Fs real a partir del `t_us` de la ESP (barra superior y debajo de las gráficas), igual que `RateMeter` en `python/viewer.py`.
- `app.js`, `index.html`: interfaz (tarjetas por sensor, Bx/By/Bz de los últimos 10 s, configuración, consola de comandos).
- `test.mjs`, `test-sim.mjs`: pruebas rápidas con Node (`node web/test.mjs`).
