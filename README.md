# StrideSensor — MLX90393 + ESP32

## Archivos
- `firmware/StrideSensor/StrideSensor.ino`: detecta de 1 a 4 MLX90393 en los dos buses I2C, los configura, mide y envía los valores **crudos** con sus status bytes.
- `python/viewer.py`: gráficas en tiempo real, cambio de configuración, estado por sensor y registro de mensajes del ESP32.
- `banco_calibracion/`: banco de calibración con motor paso a paso (independiente, ver su README).

## Conexión
Todos los sensores: VDD y CS a 3V3, GND común.

| Bus | SDA | SCL |
|---|---|---|
| `Wire` (bus0) | GPIO21 | GPIO22 |
| `Wire1` (bus1) | GPIO23 | GPIO4 |

- Se buscan sensores en 0x0C–0x1B en ambos buses (máx. 4). Dos sensores en el mismo bus necesitan direcciones distintas (A0/A1).
- Pull-ups de 4.7 kΩ en SDA/SCL de cada bus si el breakout no los trae.

## Uso
1. Cargar `firmware/StrideSensor/StrideSensor.ino` con Arduino IDE (placa ESP32).
2. `pip install -r python/requirements.txt`
3. `python python/viewer.py` (o `--port COM5`)

## Visor
- Bx, By, Bz en mT de todos los sensores; líneas discontinuas = rango de la config actual.
- Tabla por sensor: Bz, |B| y estado:
  - `OK`
  - `SAT`: algún eje al ≥98 % del rango de salida → subir rango (bajar GAIN o subir RES).
  - `ERR SM …` / `ERR RM …`: el sensor rechazó la medida o no respondió, con el status byte decodificado.
- Configuración GAIN / RES / OSR / DIG_FILT con vista previa de sensibilidad, rango y tiempo de conversión.
- **Mensajes del ESP32**: todo lo que envía el firmware, más los errores de lectura (máx. 1 línea/s por sensor, con los datos crudos). Botón **Copiar** para pegarlo al depurar.
- Campo de comando para enviar comandos a mano.

El sensor empieza a saturarse magnéticamente a ~50 mT (BSAT); por encima no confiar en la lectura aunque no marque `SAT`.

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
2. Bz se convierte a distancia imán–sensor con la curva del banco de calibración (`"calibracion"` en el config): `d = poly(|Bz|^(-1/3))`. **Por ahora se usa la del primer sensor para los 4** (`calib_20261130_222644.csv`, rep 1, RMSE 70 µm, válida para |Bz| entre 2 y 52 mT ≈ 10 a 0 mm). Fuera de ese rango se recorta y la tabla lo marca con `*`.
3. Carga de cada sensor = compresión = d en la tara − d (mm). Por debajo de `umbral_mm` cuenta como 0.
4. Color = % de la suma de las 4 compresiones. Si la suma es menor que `umbral_total_mm`, muestra "Sin carga".
5. Un sensor con `ERR` o `SAT` queda fuera del total.

Cuando tengas la curva de cada sensor, agrega `"calibracion": {...}` dentro de su punto, con el mismo formato que la global.

Posiciones en `python/pie_config.json`: mm sobre un pie derecho visto desde arriba (x = 0 borde medial, y = 0 talón), y qué sensor S1–S4 va en cada punto. Por defecto: talón, 1er metatarso, 5º metatarso y hallux.
