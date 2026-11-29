# StrideSensor — MLX90393 + ESP32

## Archivos
- `firmware/MLX90393_Range/MLX90393_Range.ino`: lee el sensor por I2C y envía los datos por serial.
- `python/mlx_viewer.py`: muestra los datos en tiempo real y deja cambiar la configuración del sensor.

## Conexión
| MLX90393 | ESP32 |
|---|---|
| VDD, CS | 3V3 |
| GND | GND |
| SDA | GPIO21 |
| SCL | GPIO22 |

La dirección I2C se detecta automáticamente.

## Configuración actual (mayor rango)
- `GAIN_SEL=0`, `RES=2`, `HALLCONF=0xC`
- XY: ±66 mT (3.0 µT/LSB) · Z: ±106 mT (4.8 µT/LSB)
- El sensor empieza a saturarse a ~50 mT; por encima no confiar en la lectura.

## Uso
1. Cargar el `.ino` con Arduino IDE.
2. `python python/mlx_viewer.py --port /dev/ttyUSB0`

## El visualizador
- Gráficas de X, Y, Z y |B| en mT.
- Guarda mínimo, máximo y pico de cada eje.
- Recomienda la ganancia y resolución con mejor precisión que cubre los picos medidos.
- Graba los datos a CSV.

## v2: pasos por capas (`python/mlx_viewer_v2.py`)
Igual que el visualizador, pero añade un panel **Pasos por capas**:
1. Elegir el número de capas (de 2 mm cada una) en el selector, o escribir `m,x` en *Comando* (p.ej. `m,2`) y pulsar Enter.
2. Fijar el **Tiempo del paso** (s). Pulsar **Iniciar paso** (o la tecla Espacio) y dar el paso: la captura termina sola al cumplirse ese tiempo, medido con el reloj del ESP32. Con 0 (*manual*) se termina con **Terminar paso** (Espacio o Enter en *Comando*); en cualquier caso se puede cortar antes a mano.
3. Cada paso se guarda como una fila en `pasos_capas_<fecha>.csv` con `etiqueta` (m,x), `capas` y `espesor_mm`. Para **cada canal (X, Y, Z, |B|) por separado** guarda `<c>_base_mT` (media de 0.3 s antes de empezar), `<c>_prom_mT` (promedio de todas las muestras entre Iniciar y Terminar) y `d<c>_mT` (promedio − base). También guarda `tiempo_paso_s` (el configurado, o `manual`), la duración real y la configuración del sensor.
4. En la gráfica *Pasos por capas* se elige el **canal** (X, Y, Z, |B| o Todos) y el **valor** (Promedio o ΔB). La tabla muestra la media y σ por número de capas. **Borrar último paso** quita un paso mal hecho.
