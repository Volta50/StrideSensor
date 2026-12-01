# Banco de calibración MLX90393 + paso a paso (versión de pruebas)

Calibra la relación **distancia imán–sensor ↔ campo** en el rango útil **~1 a 10 mm**,
reutilizando el banco ESP32 + DRV8825 + NEMA17 + tornillo de 8 mm/vuelta
(ver `../contexto_stepper/contexto_banco_mlx90393.md`).

- `firmware/MLX90393_Stepper/MLX90393_Stepper.ino`: motor + lectura del MLX90393 en un solo sketch.
- `python/calibracion_mlx.py`: consola interactiva, barridos automáticos, CSV y ajuste.
- `python/visor_mlx.py`: ventana en vivo que abre la consola (no se ejecuta sola).

> No se ha probado en hardware. El firmware compila (esp32 core 3.3.12) y el script de Python
> se probó contra un ESP32 simulado.

## Conexión

| Elemento | ESP32 |
|---|---|
| DRV8825 STEP / DIR | GPIO19 / GPIO18 |
| DRV8825 EN | GND (o un GPIO en `PIN_EN` para poder apagar el motor al medir) |
| MLX90393 VDD, CS | 3V3 |
| MLX90393 SDA / SCL | GPIO21 / GPIO22 |

Igual que en el banco original: RESET+SLEEP a 5 V, 100 µF en VMOT, Vref = 0.35 V, GND común.
**No conectar/desconectar el motor con VMOT encendido.**

## Resolución mecánica

8 mm/vuelta ÷ 200 pasos = **0.04 mm/paso** a paso completo (25 pasos/mm). Usar pasos de barrido
que sean múltiplos de 0.04 mm (0.2, 0.4, 1.0 …); con 0.25 o 0.5 el script avisa y guarda la
posición real redondeada. Con microstepping (`MICROSTEP` en el sketch y jumpers M0–M2) baja a
0.005 mm con 1/8.

## Configuración por defecto

| Parámetro | Valor | Comando |
|---|---|---|
| Sensor | GAIN 0, RES 1, OSR 1, FILT 3 (XY ±49 mT, Z ±79 mT, ~5.7 ms/medida) | `set g r o f`, `gain`/`res`/`osr`/`filt <v>` o el visor |
| Ráfaga | 100 muestras cada 10 ms | `n`, `dt` |
| Asentamiento tras mover | 500 ms | `w` |
| Holgura (backlash) | 0 mm (off) | `b` |
| Límites blandos | 0 … 25 mm | `lim` |

Las medidas previas (`python/SB_pasos_capas_*.csv`) dan Z ≈ −37 mT a ~2 mm, así que a 1 mm es
probable acercarse a la **saturación (~50 mT)**. El script avisa si una ráfaga pasa de 45 mT o se
acerca al fondo de escala.

## Procedimiento sugerido

```
python python/calibracion_mlx.py --port COM5
```

1. **Sentido del motor**: `m 1` debe **alejar** el imán. Si lo acerca, poner `DIR_POSITIVE LOW`.
2. **Cero**: llevar el imán a contacto (o a un tope conocido) y `z` (o `z 0.5` si hay un separador
   de 0.5 mm). Los límites blandos (0–25 mm) protegen el sensor solo si el cero es correcto.
3. **Alinear**: `live 10` muestra X/Y/Z en vivo; centrar el imán en el eje del sensor
   (X e Y mínimos en la posición más cercana).
4. **Fondo (sin imán)**: quitar el imán y `sweep 10 1 1 1 fondo`. Si es el sensor el que se mueve
   respecto del motor/acero, el fondo cambia con la posición y se interpola. Si no, basta con `bg`.
5. **Holgura**: medir con `sweep 10 1 0.4 1 iv` (ida y vuelta) y comparar ida/vuelta en `list`.
   Si hay diferencia, `b 0.5`: la aproximación final a cada punto se hace siempre hacia el
   sensor, y el sobrepaso se hace alejándose (nunca hacia el sensor).
6. **Calibración**: `sweep 10 1 0.2 3` (de lejos a cerca, 3 repeticiones).
7. **Ajuste**: `fit` (pot), `fit dipolo`, `fit tabla`, `canal Z` … y `plot`.

Ctrl+C interrumpe un barrido. `undo` borra la última medida. Los datos se guardan en
`python/datos/calib_<fecha>.csv` (una fila por medida) y `calib_<fecha>_crudo.csv` (cada muestra).

Para volver a ajustar sin hardware:
```
python python/calibracion_mlx.py --fit python/datos/calib_XXXX.csv --modelo dipolo --plot
```

## Visor en vivo

Al arrancar la consola se abre una ventana (`--sin-visor` para no abrirla; `visor` la reabre).
Solo un programa puede tener abierto COM5, así que la consola es la dueña del puerto y le pasa
los datos a la ventana; mientras estás en el prompt un hilo de fondo sigue leyendo.

- **Campo en vivo**: X, Y, Z y |B| de los últimos 15 s (lectura continua y muestras de cada
  ráfaga). Cuando el campo pasa de la mitad del fondo de escala o de los 50 mT, aparecen esas
  líneas para ver el margen.
- **Campo vs posición**: la media de cada medida (● calibración, × fondo), la última marcada y la
  posición actual del carro. Se actualiza en cada punto del `sweep` y con `undo`.
- **Configuración**: sliders de gain/res/osr/filt con vista previa del rango y la resolución
  (avisa si OSR/FILT no está permitido), **Aplicar** la envía al ESP32, **Máx. rango** pone
  gain 0 / res 2. Si hay un barrido en marcha, el cambio se aplica al terminar.
- **Lectura continua ON/OFF**: el ESP32 manda líneas D (~50 Hz) también mientras no haces nada.
  Se pausa sola durante las ráfagas (el firmware no mide en continuo mientras mueve o muestrea).

Desde la consola también: `set g r o f` o cambiar uno solo con `gain 2`, `res 0`, `osr 1`,
`filt 3`; `cfg` muestra rango y resolución de la config actual.

## Modelos de ajuste

El canal por defecto es **|B|** con el fondo restado vector a vector (`canal X|Y|Z` para un eje).

| Modelo | Forma | Comentario |
|---|---|---|
| `pot` (def.) | d = poly(\|B\|^(-1/3)), grado 2 | Un dipolo en eje da d ≈ a·\|B\|^(-1/3) + b: casi lineal, fácil de evaluar en el ESP32 |
| `dipolo` | B = k/(d+d0)^p + c | Físico; ajusta k, d0, p y el offset c. Inversa explícita |
| `poly` | d = poly(B), grado 3 | El del banco original; ajusta mal un 1/r³ en todo el rango |
| `tabla` | interpolación lineal | Sin modelo; el error en los nodos es 0 por construcción |

`fit` imprime, por punto: sensibilidad dB/dd, error del ajuste y la **resolución estimada**
(σ de una muestra ÷ |dB/dd|, y la misma dividida por √n para la media de la ráfaga), además del
código C de `distancia_mm()` para pegar en el firmware.

## Comandos (firmware)

Se pueden enviar desde el monitor serie (921600 baudios) o con `raw` desde la consola:
`m,<dx_mm>`, `g,<x_mm>`, `s`, `z[,mm]`, `p`, `i`, `n,<N>`, `dt,<ms>`, `w,<ms>`, `b,<mm>`,
`lim,<min>,<max>|on|off`, `e,<0|1>`, `c[,0|1]`, `set,<g>,<r>,<o>,<f>`, `cfg`, `regs`, `h`.
El protocolo completo de respuestas está en la cabecera del `.ino`.

## Pendiente / a validar en hardware

- Que 100 muestras × 10 ms se cumplen con OSR 1/FILT 3 (mirar `dur_ms` y `errores` en el CSV).
- Influencia del motor: comparar una ráfaga con el driver activo y con `e,1`
  (necesita `PIN_EN`; al desactivar el driver el eje queda libre y con microstepping puede perder
  la posición fina).
- Repetibilidad del cero y holgura real del tornillo.
- Deriva térmica: la temperatura del sensor se guarda en cada medida (`t_mean`).
