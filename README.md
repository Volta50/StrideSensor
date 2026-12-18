# StrideSensor — MLX90393 + ESP32

## Archivos
- `firmware/StrideSensor/StrideSensor.ino`: detecta de 1 a 5 MLX90393 en los dos buses I2C, los configura, mide y envía los valores **crudos** con sus status bytes.
- `firmware/StrideSensorC3/StrideSensorC3.ino`: misma función y mismo protocolo para **ESP32-C3 Super Mini**, de 1 a 5 sensores en dos buses I2C por software (ver abajo).
- `firmware/StrideSensorWiFi/`, `firmware/StrideSensorC3WiFi/`: **versión WiFi** de los dos firmwares anteriores; la ESP crea su red y sirve el visor web al teléfono (ver "Visor web por WiFi").
- `python/viewer.py`: gráficas en tiempo real, cambio de configuración, estado por sensor y registro de mensajes del ESP32.
- `python/viewer_pie.py`: mapa de calor de la carga en el pie (ver abajo).
- `python/viewer_grid.py`: grilla 2x3 con el pie (mapa 2D o plantilla 3D) y una tarjeta por sensor con Bx/By/Bz y la distancia (ver abajo).
- `python/analisis.py`: análisis offline de ruido y espectro (Welch) del MLX90393 a partir de los logs `python/logs/sesion_*.log` del visor; una gráfica PNG por segmento y `resumen.csv` en `python/analisis_resultados/`. Sin argumentos analiza el log más reciente; `--demo` lo valida con datos sintéticos. Dependencias extra: `pip install -r python/requirements-analisis.txt`.
- `python/insole3d.py`: plantilla 3D en OpenGL que usa `viewer_grid.py` (`python python/insole3d.py` la muestra sola con una pisada simulada).
- `web/`: el mismo visor (señales + carga en el pie en 2D o en la plantilla 3D) en el navegador, con simulador y conexión USB por Web Serial (ver `web/README.md`).
- `banco_calibracion/`: banco de calibración con motor paso a paso (independiente, ver su README).

## Conexión
Todos los sensores: VDD y CS a 3V3, GND común.

| Bus | SDA | SCL | Sensores previstos |
|---|---|---|---|
| `Wire` (bus0) | GPIO21 | GPIO22 | 3: hallux 0x0C, metatarso izq 0x0D, metatarso der 0x0E |
| `Wire1` (bus1) | GPIO23 | GPIO4 | 2: talón 0x0C, mediopié 0x0F |

Es el mismo reparto por bus y dirección que en la C3, así que `pie_config.json` sirve para las dos placas.

- Se buscan sensores en 0x0C–0x1B en ambos buses (máx. 5). Dos sensores en el mismo bus necesitan direcciones distintas (A0/A1).
- Pull-ups de 4.7 kΩ en SDA/SCL de cada bus si el breakout no los trae.

### ESP32-C3 Super Mini (`StrideSensorC3`)
La C3 tiene un solo controlador I2C, así que los dos buses se manejan por software (bit-banging).

| Bus | SDA | SCL | Sensores previstos |
|---|---|---|---|
| bus0 | GPIO4 | GPIO3 | 3: hallux 0x0C, metatarso izq 0x0D, metatarso der 0x0E |
| bus1 | GPIO6 | GPIO7 | 2: talón 0x0C, mediopié 0x0F |

- Máx. 5 sensores en total; en cada bus, direcciones distintas (A0/A1).
- Pull-ups externos de 2.2–4.7 kΩ obligatorios (los internos de ~45 kΩ no bastan).
- Arduino IDE: placa *ESP32C3 Dev Module*, **USB CDC On Boot: Enabled** (si no, no compila: la Super Mini no tiene conversor USB-UART).
- `arduino-cli compile --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc firmware/StrideSensorC3`
- PlatformIO: `pio run -d firmware/StrideSensorC3 -t upload` (config en `firmware/StrideSensorC3/platformio.ini`).

## Talón y mediopié: imanes diferenciales (pronación)
En el talón (`1:0C`) y el mediopié (`1:0F`) hay **dos imanes** a 12 mm sobre el sensor, separados 20 mm de medial a lateral. Hundir uno solo cambia sobre todo Bx (uno lo sube y el otro lo baja); hundir los dos cambia Bz. En el mapa cada uno sale como dos puntos, **M** (medial) y **L** (lateral), y el reparto entre los dos da la pronación/supinación.

- Configuración: clave `diferencial` del punto en `python/pie_config.json` (explicada en `_diferencial` y en `python/diferencial.py`).
- **Calibración** (por sensor, con el firmware normal): capturar **Reposo** (sin carga), **Máx. medial** (solo el imán medial hundido al máximo) y **Máx. lateral**. Cada botón guarda la media de las últimas 150 muestras. Luego, **Copiar calibración** y pegar la clave `diferencial` en `pie_config.json`. Sin pegarla, la captura se pierde al cerrar el visor.
  - `viewer_pie.py`: panel *Imanes diferenciales*. `viewer_grid.py`: botones en la tarjeta del sensor y *Copiar calib.* arriba. Web: *Carga del pie → Imanes diferenciales*.
- Modelo: `B − B(tara) ≈ a·(B_máx_medial − B_reposo) + b·(B_máx_lateral − B_reposo)`, por mínimos cuadrados con los 3 ejes; `a`, `b` = fracción de la flexión máxima, × `flexion_max_mm` para sumarla con la compresión de los demás sensores. Sigue haciendo falta la **Tara**.
- `signo_bx` (+1 = hundir el medial sube Bx): solo para avisar si una captura no cuadra (p. ej. medial y lateral intercambiados).
- Limitación: el campo va como ≈ 1/r³, así que `a` y `b` son exactos en reposo y en flexión máxima pero **subestiman los valores intermedios** (con dipolos ideales, medio recorrido da ≈ 0.25–0.35). Sirve para comparar medial con lateral; no es una medida en mm.
- Los diferenciales no dan cortante en la vista 3D (su Bx es la señal medial/lateral).

## Uso
1. Cargar `firmware/StrideSensor/StrideSensor.ino` con Arduino IDE (placa ESP32).
2. `pip install -r python/requirements.txt`
3. `python python/viewer.py` (o `--port COM5`)

## Visor web (`web/`)
No necesita instalar nada más que Python (solo para servir los archivos). Detalles en `web/README.md`.

### En el mismo PC
1. Desde la **raíz del repo**: `python -m http.server 8000` (no abrir `index.html` con doble clic: con `file://` no cargan los módulos JS ni `pie_config.json`).
2. Abrir `http://localhost:8000/web/` en **Chrome o Edge**.
3. Elegir la fuente en la barra superior:
   - **Simulador**: datos sintéticos, sin hardware.
   - **USB**: conectar la ESP32 por cable y elegir el puerto. Cerrar antes el visor Python (el puerto no se comparte).

### En un teléfono (u otro equipo de la red)
1. PC y teléfono en la **misma red WiFi**.
2. En el PC, desde la raíz del repo: `python -m http.server 8000 --bind 0.0.0.0`
3. Averiguar la IP del PC: `ipconfig` (Windows) o `ip addr` / `hostname -I` (Linux), p. ej. `192.168.1.50`.
4. En el teléfono abrir `http://192.168.1.50:8000/web/`.
5. Si no carga, permitir Python / el puerto 8000 en el firewall del PC (en Windows, aceptar el aviso marcando "redes privadas"), o comprobar que la red no aísla a los clientes (redes de invitados, eduroam, etc.).

Limitaciones en el teléfono:
- **USB no funciona**: Web Serial exige `localhost` o HTTPS y aquí la página se abre por `http://<IP>` (además, en navegadores móviles el soporte es limitado o nulo). La ESP32 por cable va conectada al PC y se ve desde el PC.
- **Simulador** funciona igual que en el PC.
- Para ver la ESP32 real en el teléfono, usar la versión WiFi del firmware (siguiente apartado).

### Visor web por WiFi, servido por la propia ESP (sin PC)
Firmwares `firmware/StrideSensorWiFi` (ESP32) y `firmware/StrideSensorC3WiFi` (C3 Super Mini). Hacen lo mismo que los originales, con el mismo cableado y el mismo protocolo; además crean una red WiFi, sirven la página web desde la ESP y mandan los datos por WebSocket. El serial sigue funcionando igual, así que los visores Python también sirven con ellos. Los firmwares originales no se tocaron.

1. Cargar el firmware:
   - PlatformIO: `pio run -d firmware/StrideSensorC3WiFi -t upload` (o `firmware/StrideSensorWiFi`).
   - Arduino IDE: abrir el `.ino` de la carpeta, con la misma configuración de placa que el firmware original. No necesita librerías extra.
2. En el teléfono, conectarse a la red **`StrideSensor`** (ESP32) o **`StrideSensorC3`** (C3). La clave es `stridesensor`. El teléfono avisará de que la red no tiene internet: hay que quedarse conectado igual.
3. Abrir **`http://192.168.4.1`**. La página entra sola en modo **WiFi**.

- Un solo navegador a la vez: si se conecta otro, el anterior se desconecta.
- **Estadísticas del WiFi** (debajo de las gráficas): cada segundo la ESP manda, solo por WebSocket, una línea `W,<ms>,<D hechas>,<D enviadas>,<D descartadas>,<bytes enviados>,<rssi>,<chip>`. La página la muestra así: `WiFi (ESP32-C3): la ESP mide 310 Hz · llegan 305 Hz · descartadas 1.6 % · 45 kB/s · señal −52 dBm`.
  - *mide*: muestras por segundo que hace la ESP con el WiFi activo.
  - *llegan*: las que recibe el teléfono.
  - *descartadas*: las que la ESP no pudo enviar.
  - Para elegir placa, comparar estas cifras entre el ESP32 (el WiFi va en el otro núcleo) y el C3 (un solo núcleo, compartido con el WiFi), con la misma configuración del sensor y a la misma distancia. Para ver cuánto le quita el WiFi al muestreo, comparar *mide* con el *Fs real* que da el firmware USB.
- Si el WiFi no da abasto, la ESP descarta lotes de líneas enteros y lo avisa en *Mensajes* (`#WiFi: … bytes descartados`).
- Para usar la red de casa en vez de la red propia de la ESP, definir `WIFI_STA_SSID` / `WIFI_STA_PASS` en `WebLink.h`. La IP sale por el serial y también se puede abrir `http://stridesensor.local`. Si no logra conectar en 15 s, la ESP crea su propia red.
- La página va **embebida** en el firmware (`web_files.h`, en gzip). Si cambias algo en `web/` o en `python/pie_config.json`, ejecuta `python firmware/web_embed.py` antes de compilar con Arduino IDE (PlatformIO lo hace solo).
- C3 Super Mini: la potencia de WiFi se baja a 8.5 dBm porque, con la máxima, a muchas de estas placas no se les puede conectar nada por su antena. El alcance es de unos pocos metros.

## Visor
- Bx, By, Bz en mT de todos los sensores; líneas discontinuas = rango de la config actual.
- Tabla por sensor: Bz, |B| y estado:
  - `OK`
  - `SAT`: algún eje al ≥98 % del rango de salida → subir rango (bajar GAIN o subir RES).
  - `ERR SM …` / `ERR RM …`: el sensor rechazó la medida o no respondió, con el status byte decodificado.
- **Fs real** (también en `viewer_pie.py`, `viewer_grid.py` y la web): frecuencia de muestreo medida con el `t_us` de la ESP, no con la llegada al PC, en los últimos 2 s. Se muestra con el intervalo mediano ± su desviación, el intervalo máximo y el % de **huecos** (intervalos de más de 1.5 veces la mediana: líneas perdidas, sobre todo por WiFi, o el firmware ocupado recuperando un bus o atendiendo un comando).
- Configuración GAIN / RES / OSR / DIG_FILT con vista previa de sensibilidad, rango y tiempo de conversión.
- **Mensajes del ESP32**: todo lo que envía el firmware, más los errores de lectura (máx. 1 línea/s por sensor, con los datos crudos). Botón **Copiar** para pegarlo al depurar.
- Campo de comando para enviar comandos a mano.

**"No aparece ningún sensor" al conectar.** Pasa por dos motivos, con el mismo síntoma (nada llega al PC):
- El CP2102 se queda con otro baud si el puerto se abre justo al enchufar el USB: la ESP transmite bien, pero al PC llega basura (o nada) hasta reconfigurar el puerto.
- La ESP no arranca al darle corriente y no hace nada hasta pulsar EN. Es típico de las DevKit con poco condensador en EN; el arreglo de hardware es poner 1–10 µF entre EN y GND.

Los visores Python fuerzan el baud al abrir. Además, como el firmware siempre manda algo al menos cada 2 s, si tras abrir no llega ninguna línea válida en 2.5 s, los visores (Python y web por USB) se recuperan solos: primero reabren el puerto y, si sigue sin llegar nada válido, reinician la ESP por RTS → EN. Cada paso queda en *Mensajes* y en el log (`# sin datos…`, `# llegan datos: recuperado …`). Los visores Python también reabren el puerto si desaparece (cable, reinicio de la C3) y ya no eligen un `/dev/ttyS*`/`COM1` de la placa base cuando aún no hay adaptador USB: lo esperan hasta 5 s.

**Un bus entero no aparece** (`#bus0: ningun dispositivo responde`). Los firmwares de la ESP32 normal (`StrideSensor`, `StrideSensorWiFi`) miden entonces el estado de las líneas: `#bus0: SDA GPIO21 …; SCL GPIO22 …`.
- `ALTA con pull-up externo`: el cable llega al pin. Revisar VDD/GND de los sensores o sus direcciones.
- `FLOTANDO`: no llega ningún cable a ese GPIO (pin equivocado o conexión suelta).
- `en BAJO`: corto a GND, o sensores sin VDD (un MLX sin alimentación tira las líneas a GND).

Se informa al arrancar y con el comando `scan`.

**Scanner I2C** (`firmware/I2CScanner`, ESP32 y C3): firmware aparte solo para revisar el cableado. Cada segundo barre los dos buses y dice qué sensor falta; avisa al instante cuando una dirección APARECE o DESAPARECE (falso contacto); comprueba que cada MLX contesta de verdad (EX y lectura de un registro); y cada 10 barridos da un resumen (`7/10` = intermitente) con el estado de SDA/SCL de los buses incompletos.
- Cargar: `pio run -d firmware/I2CScanner -e esp32dev -t upload` (o `-e c3supermini`).
- Ver: `pio device monitor -d firmware/I2CScanner`, o *Mensajes* de `viewer.py` (todas sus líneas empiezan por `#`).
- Comandos: `r` (reiniciar estadísticas), `l` (líneas ahora), `i2c <khz>`.
- Después, volver a cargar el firmware de medida.
- Limitación: dos sensores con la misma dirección (A0/A1 iguales) en un bus responden como uno solo. Ojo: los pines del bus 0 cambian de placa a placa: **GPIO21/22 en la ESP32**, GPIO4/3 en la C3.

El sensor empieza a saturarse magnéticamente a ~50 mT (BSAT); por encima no confiar en la lectura aunque no marque `SAT`.

## Grabación en CSV
Botón **● Grabar CSV** en todos los visores. Pulsarlo de nuevo (**■ Detener**) cierra el archivo.
- Python (`viewer.py`, `viewer_pie.py`, `viewer_grid.py`): escribe en `python/capturas/captura_<AAAAMMDD>_<HHMMSS>.csv`. Graba el hilo que lee el serial, así que no se pierden muestras aunque la interfaz vaya lenta.
- Web: guarda en memoria y **descarga** `captura_<AAAAMMDD>_<HHMMSS>.csv` al detener (≈ 150 B por fila: unos 30 MB cada 10 min a 300 Hz). También se detiene y descarga si se cambia de fuente (Simulador / USB / WiFi).
- Si llega una línea `S` nueva (cambian los sensores, p. ej. tras `scan` o un reinicio de la ESP), la grabación se detiene sola, porque cambiarían las columnas.

Formato (UTF-8, separado por comas, punto decimal, una fila por línea `D`):
```
# StrideSensor — captura iniciada 2026-12-17 18:29:00
# config gain=0 res=2 osr=0 filt=2
# sensores hallux=0:0C metatarso_izq=0:0D metatarso_der=0:0E talon=1:0C mediopie=1:0F
t_s,t_us,hallux_bx_mT,hallux_by_mT,hallux_bz_mT,hallux_estado,metatarso_izq_bx_mT,...,mediopie_estado
0.000000,363547,0.0120,0.0090,2.0231,OK,-0.0090,-0.0030,1.9989,OK,...
0.003333,366880,0.0090,0.0120,2.0376,OK,,,,ERR,...
# t_s=1.087799 tara
# t_s=4.200000 config gain=1 res=2 osr=0 filt=2
```
| Columna | Contenido |
|---|---|
| `t_s` | segundos desde la primera fila, con el reloj de la ESP (`t_us`, corregido cuando `micros()` da la vuelta). Fs real = 1 / diferencia de `t_s`. |
| `t_us` | `t_us` de la línea `D` tal cual (µs de la ESP, 32 bits). |
| `<sensor>_bx_mT`, `_by_mT`, `_bz_mT` | campo en mT, en ejes del sensor, convertido con la config vigente en esa fila. Vacíos si `estado` = `ERR`. |
| `<sensor>_estado` | `OK`, `SAT` (algún eje ≥ 98 % del rango: no fiarse del valor) o `ERR` (el sensor rechazó la medida o no respondió). |

- `<sensor>` = nombre del punto en `pie_config.json` en minúsculas, sin tildes y con `_` (o `s1`, `s2`… si no está en el config). Columnas en el orden de la línea `S`. La línea `# sensores` da el `bus:addr` de cada uno.
- Líneas `#` intermedias = eventos en ese instante: `tara`, cambio de `config` (desde ahí los mT usan la nueva sensibilidad) y capturas de `calibración diferencial`.
- Solo se graban las medidas. La carga, el % y la flexión medial/lateral se recalculan a partir de ellas con `pie_config.json`.
- Leer con pandas: `pd.read_csv(ruta, comment="#")`.

## Protocolo serial (921600 baud)
ESP32 → PC
```
S,<n>,<bus>:<addr>,...                      sensores encontrados (addr en hex)
C,<gain>,<res>,<osr>,<filt>,<tconv_us>
D,<t_us>,<sm>,<rm>,<T>,<X>,<Y>,<Z>,...      6 campos por sensor
#<texto>
```
- `sm`, `rm`: status byte de los comandos SM y RM (`-1` = sin respuesta I2C). Bit 0x10 = ERROR.
- `T X Y Z`: palabras crudas de 16 bits. Conversión (TCMP_EN=0, tabla 21): RES 0/1 → complemento a 2; RES 2 → `raw − 32768`; RES 3 → `raw − 16384`. Luego × sensibilidad (tabla 17 × 2^RES).

PC → ESP32
```
set <gain 0-7> <res 0-3> <osr 0-3> <filt 0-7>
cfg     reenvía S y C
scan    vuelve a buscar sensores
regs    vuelca registros 0x00–0x02 de cada sensor
```
Con HALLCONF=0xC no se permiten OSR=0 con FILT 0/1 ni OSR=1 con FILT 0.

## Visor experimental: distribución de carga en el pie (`python/viewer_pie.py`)
Mapa de calor del % de carga de cada sensor (solo eje Z), interpolado sobre la silueta del pie, con el centro de presión (COP) y su estela de 2 s.

```
python python/viewer_pie.py                 # pie derecho (por defecto del config)
python python/viewer_pie.py --pie izq       # espeja las coordenadas
python python/viewer_pie.py --config otro.json
```
1. Con el pie **sin carga**, pulsar **Tara**. Repetirla si cambias la configuración del sensor.
2. Bz se convierte a distancia imán–sensor con la curva del banco de calibración (`"calibracion"` en el config): `d = poly(|Bz|^(-1/3)) + offset_mm`. **Por ahora se usa la del primer sensor para los 5** (`calib_20261130_222644.csv`, rep 1, RMSE 70 µm, válida para |Bz| entre 2 y 52 mT ≈ 12 a 2 mm). El banco se calibró con 2 mm de offset, así que `offset_mm = 2` (no afecta la compresión ni el %, porque se cancela con la tara). Fuera de ese rango se recorta y la tabla lo marca con `*`.
3. Carga de cada sensor = compresión = d en la tara − d (mm). Por debajo de `umbral_mm` cuenta como 0.
4. Color = % de la suma de las compresiones. Si la suma es menor que `umbral_total_mm`, muestra "Sin carga".
5. Un sensor con `ERR` o `SAT` queda fuera del total.

Cuando tengas la curva de cada sensor, agrega `"calibracion": {...}` dentro de su punto, con el mismo formato que la global.

Posiciones en `python/pie_config.json`: mm sobre un pie derecho visto desde arriba (x = 0 borde medial, y = 0 talón). Cada punto se identifica por `"id": "<bus>:<addr>"` (tal como lo informa la ESP32 en la línea `S`), así que el mapeo no cambia si falta un sensor. El nombre y el `"color"` de cada sensor se usan en **todos** los visores (`viewer.py`, `viewer_pie.py`, `viewer_grid.py` y `web/`).

| Sensor | Bus (firmware C3) | Dirección | Color | `eje_x` | `eje_y` |
|---|---|---|---|---|---|
| Talón | 1 (GPIO6/7) | 0x0C | rosado `#ff5fa2` | `-x`* | `-y` (punta→talón) |
| Mediopié | 1 (GPIO6/7) | 0x0F | verde `#3ddc84` | `+x`* | `+y` (talón→punta) |
| Metatarso izq (1º, medial) | 0 (GPIO4/3) | 0x0D | naranja `#ff9f1c` | `+y` (talón→punta) | `-x`* |
| Metatarso der (5º, lateral) | 0 (GPIO4/3) | 0x0E | cyan `#22d3ee` | `-y` (punta→talón) | `+x`* |
| Hallux | 0 (GPIO4/3) | 0x0C | morado `#a970ff` | `+y` (talón→punta) | `-x`* |

`eje_x` / `eje_y`: hacia dónde apuntan los ejes X e Y del sensor en ejes del pie (`+x` medial→lateral, `+y` talón→punta). Solo se usan para el cortante de la vista 3D. \* = deducido con la regla de la mano derecha suponiendo que la Z del sensor apunta hacia el imán; si un sensor está montado con la Z hacia abajo, invertir ese signo.

Orden de detección (S1…S5): bus 0 y luego bus 1, por dirección → hallux, metatarso izq, metatarso der, talón, mediopié.

## Visor en grilla (`python/viewer_grid.py`)
Grilla 2x3: el primer espacio es el pie y los otros 5 son los sensores de `pie_config.json`, en el orden de `"puntos"`.

```
python python/viewer_grid.py                # autodetecta el puerto
python python/viewer_grid.py --port COM5 --pie izq
```

- **Tarjeta de cada sensor:** Bx, By y Bz en tres gráficas apiladas (eje de tiempo compartido) y una barra vertical con la distancia imán–sensor: línea discontinua = tara, rayado naranja = compresión. Estado `OK` / `SAT` / `ERR` / `fuera de calibración` y % de carga.
- **Zoom:** rueda = zoom en Y, arrastrar = mover en Y. **Ventana** fija los segundos visibles; con **Pausa** también se hace zoom y se mueve en X (todas las gráficas a la vez).
- **Clic derecho en una gráfica:** fijar inicio y fin del eje Y (en esa gráfica o en la misma componente de todos los sensores), volver a automático, o todo automático. En automático el eje Y nunca mide menos de 2 mT, para que el ruido no parezca señal. **Auto Y** restablece todas.
- **Tara (sin carga):** guarda la distancia y Bx/By/Bz de referencia de cada sensor.
- **Botón 3D/2D** en la tarjeta del pie: mapa de calor 2D (como `viewer_pie.py`) o plantilla 3D (OpenGL):
  - capa inferior fija; la superior baja con la compresión, se colorea con el % de carga y se desplaza con el cortante;
  - cortante = (Bx, By) − (Bx, By) en la tara, × signo de Bz (polaridad del imán), rotado a ejes del pie con `eje_x` / `eje_y`;
  - **aún no hay calibración de cortante**: el slider **Sensibilidad cortante** (debajo del mapa) fija cuántos mm de dibujo corresponden a 1 mT;
  - arrastrar = girar, rueda = zoom, **Vista iso** vuelve a la vista isométrica.
- **Mensajes** muestra el registro del ESP32 (todo el serial se guarda además en `python/logs/`).

La vista 3D necesita PyOpenGL (incluido en `requirements.txt`); sin él, el botón 3D queda desactivado y lo demás funciona igual. Si se ejecuta forzando X11 en una sesión Wayland (`QT_QPA_PLATFORM=xcb`) y la vista 3D da errores de contexto, usar `PYOPENGL_PLATFORM=glx`.
