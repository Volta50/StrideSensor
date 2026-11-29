# Contexto: banco de calibración con paso a paso → calibrar MLX90393 + imán embebido

Este documento resume un banco de calibración que ya existe (hecho en otro proyecto para un sensor de nivel analógico) para reutilizarlo en un nuevo objetivo: **calibrar la relación posición ↔ campo magnético de un MLX90393 con un imán embebido**. El usuario es Tiago (habla español).

---

## 1. Hardware del banco (establecido y probado)

| Elemento | Detalle |
|---|---|
| Microcontrolador | ESP32 |
| Driver | DRV8825 |
| Motor | NEMA17 corto (42×42×33 mm, sin etiqueta), 1.8° → 200 pasos/vuelta |
| Corriente | ajustada a 0.7 A → **Vref = 0.35 V** (DRV8825: Vref = I / 2) |
| Transmisión | tornillo de 8 mm/vuelta → **250 pasos/cm a paso completo** |
| Pines | STEP = GPIO33, DIR = GPIO32 |
| Cableado DRV8825 | RESET y SLEEP unidos a 5 V, EN a GND, condensador 100 µF en VMOT, GND común |
| Velocidad | medio periodo de STEP ≈ 800 µs funciona bien a paso completo |

Notas prácticas:
- **No conectar/desconectar el motor con VMOT encendido** (puede dañar el DRV8825).
- GPIO34–39 del ESP32 son **solo entrada**.
- El zumbido en reposo es normal (corriente de retención). Se reduce con microstepping, bajando corriente o controlando EN (desactivar el driver en reposo; ojo, el eje queda libre).
- Si se cambian los jumpers M0/M1/M2 (microstepping), hay que cambiar la constante `MICROSTEP` del sketch.

## 2. Firmware actual (`esp32_MuestreoCSV.ino`)

Constantes clave: `MICROSTEP = 1`, `LEAD_MM_PER_REV = 8.0`, `STEPS_PER_CM` (derivado), `STEP_HALF_PERIOD_US = 800`, `DIR_POSITIVE = HIGH` (poner `LOW` si el carro va al revés), `MAX_MOVE_CM = 50` (rechaza movimientos mayores), `SETTLE_MS = 5000`. La posición se lleva en pasos (`positionSteps`), relativa al último `z`; al encender vale 0. No hay finales de carrera ni homing.

Muestreo actual: 100 muestras en 1 s (cada 10 ms) del ADC en GPIO34 con `analogReadMilliVolts`; primero muestrea y luego imprime, para que el Serial no afecte al timing.

### Protocolo serie (115200 baudios, comandos terminados en `\n`)

| Comando | Acción |
|---|---|
| `m,<dx_cm>` | mueve dx cm (negativo o decimal OK, ej. `m,1`, `m,-0.5`), espera 5 s, descarta lo recibido por serie durante la espera y toma la ráfaga |
| `s` | toma la ráfaga en la posición actual, sin mover |
| `z` / `z,<cm>` | define la posición actual como 0 o como `<cm>` |
| `p` | muestra la posición |
| `c` | lectura continua on/off (desactivada por defecto) |
| `h` | ayuda |

Respuestas (las parsea el script Python):
```
MOVE,<dx_cm>,<pasos>,<duracion_estimada_ms>
POS,<posicion_cm>
WAIT,<ms>
BEGIN,<posicion_cm>      # etiqueta = posición absoluta
S,<indice>,<mV>          # x100
END,<n_muestras>,<duracion_ms>
ERR,<mensaje>
```
`s` responde solo BEGIN/S/END; `z` y `p` responden `POS,<cm>`.

## 3. Script PC (`calibracion.py`)

Python + `pyserial` + `numpy`. Consola interactiva: reenvía `m,<dx>`, `s`, `z[,cm]`, `p` al ESP32 y añade `list`, `undo`, `fit [grado]`, `q`. Alarga el timeout según los tiempos que anuncian `MOVE` y `WAIT`. Guarda:
- `calibracion.csv`: una fila por medición (posición, n, media, std, min, max, mediana…).
- `calibracion_crudo.csv`: las 100 muestras de cada medición.

`fit` hace un ajuste polinómico (`np.polyfit`) posición = f(V) e imprime R², RMSE, residuos y la fórmula para el ESP32. Las estadísticas se calculan en Python, no en el ESP32.

## 4. Estado al traspaso

- **El sketch actual (versión con motor) no se ha compilado ni verificado en hardware todavía.** La parte de motor sí se probó por separado (velocidad, corriente).
- Hay versiones anteriores sin motor en `respaldo/` (`esp32_MuestreoCSV_v1.ino`, `calibracion_v1.py`).
- Pendiente en el proyecto original: un modo automático (barrido) tras el manual.

---

## 5. Qué cambiaría para el MLX90393 — **sugerencias, nada decidido**

Puntos abiertos para resolver en el nuevo proyecto:

1. **Lectura por I2C en vez de ADC.** Pines I2C por defecto del ESP32: **SDA = GPIO21, SCL = GPIO22**. Alimentar el MLX90393 a **3.3 V** (no 5 V). No chocan con STEP/DIR (33/32). Confirmar la dirección I2C del módulo (depende de los pines A0/A1).
2. **Librería**: por ejemplo Adafruit_MLX90393 u otra; elegir y fijar ganancia, resolución, filtro digital y oversampling (afectan ruido y tiempo de conversión).
3. **Datos X/Y/Z en vez de mV.** Cambiar las líneas `S,<i>,<mV>` a algo como `S,<i>,<x>,<y>,<z>` (µT), y quizá también temperatura. Adaptar el parseo, los CSV (`mean_x`, `std_x`, …) y las estadísticas en Python.
4. **Ritmo de muestreo**: 100 muestras cada 10 ms puede no ser alcanzable según la configuración del MLX90393; revisar N y el intervalo según el tiempo de conversión real.
5. **Ajuste**: ahora `fit` ajusta posición = f(V) con un solo canal. Con campo de un imán habrá que decidir qué usar (|B|, un eje, atan2 de dos ejes…) y qué modelo (polinomio, 1/r³, tabla con interpolación).
6. **Interferencias magnéticas**: el motor paso a paso (imán y corriente de retención) y piezas de acero del banco pueden alterar la medida. Valorar distancia al motor, medir con el motor desactivado (EN a un GPIO) y tomar una referencia sin imán (offset de fondo).
7. **Montaje mecánico**: decidir qué se mueve (imán o sensor), alineación con el eje del tornillo y un punto de cero repetible.
