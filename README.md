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

## 4 sensores a la vez (`firmware/MLX90393_Quad` + `python/quad_viewer.py`)

Prueba de 4 MLX90393 en los dos buses I2C del ESP32, 2 por bus, con énfasis en Bz.

| Bus | SDA | SCL | Sensores |
|---|---|---|---|
| `Wire` (bus0) | D21 (GPIO21) | D22 (GPIO22) | S1, S2 |
| `Wire1` (bus1) | D23 (GPIO23) | D4 (GPIO4) | S3, S4 |

- D23 y D4 no son pines de arranque; se evitan D2, D5 y D15 (con pull-up, D2 puede impedir flashear).
- Todos: VDD y CS a 3V3, GND común. Pull-ups de 4.7 kΩ en SDA/SCL de **cada** bus si el breakout no los trae.
- **Los dos sensores de un mismo bus deben tener direcciones distintas** (jumpers A0/A1). Se detectan solas
  (0x0C–0x1B); en cada bus el de dirección más baja es S1 (o S3).
- Los 4 se disparan juntos, se espera una sola conversión y luego se leen: las 4 muestras son del mismo instante.
- Por defecto: `axes z` (solo Z + temperatura, ~280 Hz), GAIN 0, RES 1 (Z ±79 mT, 2.42 µT/LSB), OSR 1, FILT 3.
  `axes xyz` mide los tres ejes (más lento).
- Comandos: `set g r o f`, `gain/res/osr/filt <v>`, `axes z|xyz`, `rate <hz>` (0 = máx), `scan`, `regs <1-4>`, `cfg`, `start`/`stop`.
- Trama: `Q,<t_us>,<okmask>,x1,y1,z1,t1,…,x4,y4,z4,t4` (µT, °C; `nan` si el eje no se mide o falló la lectura).

```
python python/quad_viewer.py --port COM5          # --demo para probar sin hardware
python python/quad_viewer.py --layout 13/24       # disposición física 2x2 (fila de arriba / fila de abajo)
```

El visor muestra Bz superpuesto o por sensor, una tarjeta por sensor (Bz, σ de ruido, temperatura, mín/máx,
% de lecturas válidas, medidor de saturación a 50 mT), un mapa 2x2 interpolado con el **centro de presión**
(pulsar Tara sin carga), Bx/By en modo XYZ y el espectro de Bz. Graba a `python/datos/quad_<fecha>.csv`.
Atajos: Espacio pausa · T tara · Shift+T quitar tara · R grabar · C reiniciar estadísticas · 1–4 pestañas.
