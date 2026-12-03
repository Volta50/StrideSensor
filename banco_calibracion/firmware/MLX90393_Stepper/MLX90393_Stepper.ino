/*
  MLX90393_Stepper.ino  —  Banco de calibración: ESP32 + DRV8825/NEMA17 + MLX90393
  ---------------------------------------------------------------------------------
  VERSIÓN DE PRUEBAS. Mueve el imán (o el sensor) con el paso a paso y toma ráfagas
  de X/Y/Z del MLX90393 en cada posición, para calibrar distancia <-> campo en el
  rango útil de ~1 a 10 mm.

  Unidades: posición en mm (no cm como en el banco original), campo en µT.
  Convención: posición POSITIVA = el imán se ALEJA del sensor. El 0 lo fija el
  usuario con 'z' (p.ej. imán tocando la cara del sensor), no hay homing.

  Conexiones (ESP32 DevKit):
      DRV8825 STEP -> GPIO19   DIR -> GPIO18   (EN -> GND, o a PIN_EN si se define)
      DRV8825 RESET+SLEEP -> 5V, 100 µF en VMOT, GND común
      MLX90393 VDD,CS -> 3V3   GND -> GND   SDA -> GPIO21   SCL -> GPIO22

  Protocolo serie (921600 baud, comandos terminados en '\n', separados por comas):
    PC -> ESP32
      m,<dx_mm>        mueve dx mm relativo, espera asentamiento y toma ráfaga
      g,<x_mm>         va a la posición absoluta x mm y toma ráfaga
      s                ráfaga en la posición actual, sin mover
      z | z,<mm>       fija la posición actual como 0 o como <mm>
      p                posición
      i                parámetros (línea INFO)
      n,<N>            muestras por ráfaga (1..MAX_SAMPLES)
      dt,<ms>          intervalo entre muestras (ms, admite decimales)
      w,<ms>           tiempo de asentamiento tras mover
      b,<mm>           compensación de holgura (0 = off). Con b>0 la aproximación
                       final a cada punto es SIEMPRE en sentido negativo (hacia el
                       sensor); el sobrepaso se hace alejándose del sensor.
      lim,<min>,<max>  límites blandos en mm  |  lim,off  |  lim,on
      e,<0|1>          1 = desactivar el driver durante asentamiento+ráfaga
                       (necesita PIN_EN >= 0; el eje queda libre)
      c | c,<0|1>     lectura continua: alterna, o fija off/on (líneas D)
      set,<g>,<r>,<o>,<f>   ganancia, resolución, OSR, filtro digital del MLX90393
      cfg              reenvía la línea C
      regs             vuelca registros 0x00..0x02
      h                ayuda
    ESP32 -> PC
      MOVE,<dx_mm>,<pasos>,<duracion_estimada_ms>
      POS,<pos_mm>
      WAIT,<ms>                      asentamiento + duración de la ráfaga
      BEGIN,<pos_mm>,<n>
      S,<i>,<t_us>,<x_uT>,<y_uT>,<z_uT>,<temp_C>
      END,<n_ok>,<duracion_ms>,<n_err>
      D,<t_us>,<x_uT>,<y_uT>,<z_uT>,<temp_C>          (modo continuo)
      C,<gain>,<res>,<osr>,<filt>,<hallconf>,<sensXY>,<sensZ>,<rangeXY_uT>,<rangeZ_uT>,<tconv_us>
      INFO,<pos_mm>,<n>,<dt_ms>,<settle_ms>,<backlash_mm>,<lim_on>,<lim_min>,<lim_max>,<motor_off>,<pasos_por_mm>
      ERR,<mensaje>
      #<texto informativo>
*/

#include <Wire.h>

// ============================ Hardware ========================================
#define PIN_SDA     21
#define PIN_SCL     22
#define PIN_STEP    19
#define PIN_DIR     18
#define PIN_EN      -1        // -1: EN cableado a GND. Poner un GPIO (no 34-39) para controlarlo.
#define I2C_FREQ    400000
#define SERIAL_BAUD 921600

// ============================ Mecánica ========================================
const int      MICROSTEP          = 1;      // cambiar si se cambian M0/M1/M2
const int      FULL_STEPS_PER_REV = 200;    // 1.8°
const float    LEAD_MM_PER_REV    = 8.0f;   // tornillo 8 mm/vuelta
const float    STEPS_PER_MM       = FULL_STEPS_PER_REV * MICROSTEP / LEAD_MM_PER_REV;  // 25 a paso completo
const uint32_t STEP_HALF_PERIOD_US = 800 / MICROSTEP;   // ≈ 20 mm/s a cualquier microstepping
#define DIR_POSITIVE LOW                    // poner LOW si 'm,1' acerca el imán en vez de alejarlo
const float    MAX_MOVE_MM        = 30.0f;  // rechaza movimientos mayores
const int      MAX_SAMPLES        = 400;

// ============================ MLX90393 ========================================
#define CMD_SM  0x30
#define CMD_RM  0x40
#define CMD_RR  0x50
#define CMD_WR  0x60
#define CMD_EX  0x80
#define CMD_RT  0xF0
#define AXES_ZYXT 0x0F
#define ST_ERROR 0x10

// Tabla 17 (HALLCONF=0xC, 25°C, TC off), RES=0. Para RES=n se multiplica por 2^n.
const float SENS_XY_RES0[8] = {0.751, 0.601, 0.451, 0.376, 0.300, 0.250, 0.200, 0.150};
const float SENS_Z_RES0[8]  = {1.210, 0.968, 0.726, 0.605, 0.484, 0.403, 0.323, 0.242};
const int32_t RES_LIMIT[4]  = {32767, 32767, 22000, 11000};

uint8_t  mlxAddr = 0;
uint8_t  cfgGain = 0;      // máximo rango: a 1 mm el imán puede acercarse a la saturación (~50 mT)
uint8_t  cfgRes  = 1;      // XY ±49 mT (1.5 µT/LSB), Z ±79 mT (2.4 µT/LSB)
uint8_t  cfgOsr  = 1;      // OSR=1/FILT=3: ~5.7 ms por medida, menos ruido que 0/2
uint8_t  cfgFilt = 3;
const uint8_t cfgHall = 0x0C;
uint32_t tconvUs = 0;

// ============================ Estado del banco ================================
long     positionSteps    = 0;
uint32_t settleMs         = 500;     // el imán no necesita los 5 s del sensor de nivel
int      nSamples         = 100;
uint32_t sampleIntervalUs = 10000;   // 100 muestras en 1 s
float    backlashMm       = 0.0f;
bool     limitsOn         = true;
float    limMinMm         = 0.0f;
float    limMaxMm         = 25.0f;
bool     motorOffSampling = false;
bool     continuous       = false;
uint32_t lastContUs       = 0;
String   rxLine;

struct Sample { uint32_t t; float x, y, z, temp; };
Sample samples[MAX_SAMPLES];

// =============================================================================
//                              MLX90393 (I2C)
// =============================================================================
bool mlxTransfer(const uint8_t *tx, uint8_t len, uint8_t *rx, uint8_t rlen) {
  Wire.beginTransmission(mlxAddr);
  Wire.write(tx, len);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)mlxAddr, (int)rlen) != rlen) return false;
  for (uint8_t i = 0; i < rlen; i++) rx[i] = Wire.read();
  return true;
}

int mlxCommand(uint8_t cmd) {
  uint8_t st;
  if (!mlxTransfer(&cmd, 1, &st, 1)) return -1;
  return st;
}

bool mlxReadReg(uint8_t reg, uint16_t &val) {
  uint8_t tx[2] = {CMD_RR, (uint8_t)(reg << 2)};
  uint8_t rx[3];
  if (!mlxTransfer(tx, 2, rx, 3) || (rx[0] & ST_ERROR)) return false;
  val = ((uint16_t)rx[1] << 8) | rx[2];
  return true;
}

bool mlxWriteReg(uint8_t reg, uint16_t val) {
  uint8_t tx[4] = {CMD_WR, (uint8_t)(val >> 8), (uint8_t)(val & 0xFF), (uint8_t)(reg << 2)};
  uint8_t st;
  if (!mlxTransfer(tx, 4, &st, 1)) return false;
  return !(st & ST_ERROR);
}

float sensXY() { return SENS_XY_RES0[cfgGain] * (1 << cfgRes); }
float sensZ()  { return SENS_Z_RES0[cfgGain]  * (1 << cfgRes); }

bool osrFiltAllowed(uint8_t osr, uint8_t filt) {
  if (osr == 0 && filt < 2) return false;
  if (osr == 1 && filt == 0) return false;
  return true;
}

uint32_t computeTconvUs() {
  uint32_t tm = 67 + 64UL * (1UL << cfgOsr) * (2 + (1UL << cfgFilt));
  uint32_t tt = 67 + 192UL;
  uint32_t total = 264 + 432 + 3 * tm + tt + 120;
  return total + total / 10 + 100;
}

bool applyConfig() {
  uint16_t r0, r1, r2;
  mlxCommand(CMD_EX);
  if (!mlxReadReg(0x00, r0) || !mlxReadReg(0x01, r1) || !mlxReadReg(0x02, r2)) return false;
  r0 = (r0 & ~0x01FF) | ((uint16_t)(cfgGain & 7) << 4) | (cfgHall & 0x0F);
  r1 &= ~(1 << 10);
  r2 = (r2 & ~0x1FFF)
     | ((uint16_t)cfgRes << 9) | ((uint16_t)cfgRes << 7) | ((uint16_t)cfgRes << 5)
     | ((uint16_t)(cfgFilt & 7) << 2) | (cfgOsr & 3);
  if (!mlxWriteReg(0x00, r0) || !mlxWriteReg(0x01, r1) || !mlxWriteReg(0x02, r2)) return false;
  tconvUs = computeTconvUs();
  return true;
}

void printConfig() {
  Serial.printf("C,%u,%u,%u,%u,%u,%.3f,%.3f,%.0f,%.0f,%lu\n",
                cfgGain, cfgRes, cfgOsr, cfgFilt, cfgHall, sensXY(), sensZ(),
                sensXY() * RES_LIMIT[cfgRes], sensZ() * RES_LIMIT[cfgRes],
                (unsigned long)tconvUs);
}

int32_t rawToSigned(uint16_t raw) {
  switch (cfgRes) {
    case 2:  return (int32_t)raw - 32768;
    case 3:  return (int32_t)raw - 16384;
    default: return (int16_t)raw;
  }
}

bool measure(float &x, float &y, float &z, float &tC) {
  int st = mlxCommand(CMD_SM | AXES_ZYXT);
  if (st < 0 || (st & ST_ERROR)) return false;
  delayMicroseconds(tconvUs);
  uint8_t cmd = CMD_RM | AXES_ZYXT, buf[9];
  for (int attempt = 0; attempt < 3; attempt++) {
    if (mlxTransfer(&cmd, 1, buf, 9) && !(buf[0] & ST_ERROR)) {
      uint16_t t = ((uint16_t)buf[1] << 8) | buf[2];
      x = rawToSigned(((uint16_t)buf[3] << 8) | buf[4]) * sensXY();
      y = rawToSigned(((uint16_t)buf[5] << 8) | buf[6]) * sensXY();
      z = rawToSigned(((uint16_t)buf[7] << 8) | buf[8]) * sensZ();
      tC = 25.0f + ((float)t - 46244.0f) / 45.2f;
      return true;
    }
    delayMicroseconds(300);
  }
  return false;
}

bool findSensor() {
  for (uint8_t a = 0x0C; a <= 0x1B; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      mlxAddr = a;
      int st = mlxCommand(CMD_EX);
      if (st >= 0 && !(st & ST_ERROR)) return true;
    }
  }
  mlxAddr = 0;
  return false;
}

// =============================================================================
//                              Motor
// =============================================================================
float posMm() { return positionSteps / STEPS_PER_MM; }

void driverEnable(bool on) {
#if PIN_EN >= 0
  digitalWrite(PIN_EN, on ? LOW : HIGH);   // EN activo en bajo
  if (on) delay(2);
#endif
}

void stepMotor(long steps) {
  if (steps == 0) return;
  digitalWrite(PIN_DIR, steps > 0 ? DIR_POSITIVE : !DIR_POSITIVE);
  delayMicroseconds(5);                    // tSU DIR del DRV8825 (650 ns) con margen
  long n = labs(steps);
  for (long i = 0; i < n; i++) {
    digitalWrite(PIN_STEP, HIGH); delayMicroseconds(STEP_HALF_PERIOD_US);
    digitalWrite(PIN_STEP, LOW);  delayMicroseconds(STEP_HALF_PERIOD_US);
  }
  positionSteps += steps;
}

void printPos() { Serial.printf("POS,%.4f\n", posMm()); }

// Lleva el carro a targetMm. Devuelve false (y ERR) si se rechaza.
bool goToMm(float targetMm) {
  if (limitsOn && (targetMm < limMinMm - 1e-4f || targetMm > limMaxMm + 1e-4f)) {
    Serial.printf("ERR,fuera de limites [%.3f, %.3f] mm (usar z o lim)\n", limMinMm, limMaxMm);
    return false;
  }
  float dMm = targetMm - posMm();
  if (fabsf(dMm) > MAX_MOVE_MM) {
    Serial.printf("ERR,movimiento de %.3f mm > MAX_MOVE_MM (%.1f)\n", dMm, MAX_MOVE_MM);
    return false;
  }
  long tgt   = lroundf(targetMm * STEPS_PER_MM);
  long delta = tgt - positionSteps;
  long bl    = lroundf(backlashMm * STEPS_PER_MM);
  bool overshoot = (bl > 0 && delta > 0);  // si se aleja, sobrepasa y vuelve hacia el sensor
  long total = overshoot ? delta + 2 * bl : labs(delta);
  uint32_t estMs = (uint32_t)((uint64_t)total * 2 * STEP_HALF_PERIOD_US / 1000);

  Serial.printf("MOVE,%.4f,%ld,%lu\n", dMm, delta, (unsigned long)estMs);
  driverEnable(true);
  if (overshoot) { stepMotor(delta + bl); delay(50); stepMotor(-bl); }
  else           { stepMotor(delta); }
  printPos();
  return true;
}

// =============================================================================
//                              Ráfaga
// =============================================================================
void takeBurst(uint32_t settle) {
  uint32_t estMs = settle + (uint32_t)((uint64_t)nSamples * (sampleIntervalUs > tconvUs ? sampleIntervalUs : tconvUs) / 1000);
  Serial.printf("WAIT,%lu\n", (unsigned long)estMs);
  Serial.flush();
  if (motorOffSampling) driverEnable(false);
  delay(settle);

  // 1) muestrear (sin imprimir, para no afectar al ritmo)
  int ok = 0, err = 0;
  uint32_t t0 = micros();
  for (int i = 0; i < nSamples; i++) {
    uint32_t target = t0 + (uint32_t)i * sampleIntervalUs;
    while ((int32_t)(micros() - target) < 0) { }
    Sample &s = samples[ok];
    s.t = micros() - t0;
    if (measure(s.x, s.y, s.z, s.temp)) ok++;
    else err++;
  }
  uint32_t durMs = (micros() - t0) / 1000;
  if (motorOffSampling) driverEnable(true);

  // descartar lo recibido durante la espera
  while (Serial.available()) Serial.read();

  // 2) imprimir
  Serial.printf("BEGIN,%.4f,%d\n", posMm(), ok);
  for (int i = 0; i < ok; i++) {
    Serial.printf("S,%d,%lu,%.1f,%.1f,%.1f,%.2f\n", i, (unsigned long)samples[i].t,
                  samples[i].x, samples[i].y, samples[i].z, samples[i].temp);
  }
  Serial.printf("END,%d,%lu,%d\n", ok, (unsigned long)durMs, err);
}

// =============================================================================
//                              Comandos
// =============================================================================
void printInfo() {
  Serial.printf("INFO,%.4f,%d,%.3f,%lu,%.4f,%d,%.3f,%.3f,%d,%.3f\n",
                posMm(), nSamples, sampleIntervalUs / 1000.0f, (unsigned long)settleMs,
                backlashMm, limitsOn ? 1 : 0, limMinMm, limMaxMm,
                motorOffSampling ? 1 : 0, STEPS_PER_MM);
}

void printHelp() {
  Serial.println("#m,<dx_mm>  g,<x_mm>  s  z[,mm]  p  i  n,<N>  dt,<ms>  w,<ms>  b,<mm>");
  Serial.println("#lim,<min>,<max>|on|off  e,<0|1>  c[,0|1]  set,<g>,<r>,<o>,<f>  cfg  regs  h");
  Serial.println("#posicion positiva = el iman se aleja del sensor");
}

void handleCommand(String line) {
  line.trim();
  line.toLowerCase();
  if (line.length() == 0) return;

  // separar por comas (máx. 6 campos)
  String f[6];
  int nf = 0, start = 0;
  while (nf < 6) {
    int c = line.indexOf(',', start);
    f[nf++] = (c < 0) ? line.substring(start) : line.substring(start, c);
    if (c < 0) break;
    start = c + 1;
  }
  for (int i = 0; i < nf; i++) f[i].trim();
  String k = f[0];

  if (k == "m" && nf == 2) {
    if (goToMm(posMm() + f[1].toFloat())) takeBurst(settleMs);
  }
  else if (k == "g" && nf == 2) {
    if (goToMm(f[1].toFloat())) takeBurst(settleMs);
  }
  else if (k == "s") { takeBurst(motorOffSampling ? 50 : 0); }
  else if (k == "z") {
    float v = (nf == 2) ? f[1].toFloat() : 0.0f;
    positionSteps = lroundf(v * STEPS_PER_MM);
    printPos();
  }
  else if (k == "p") { printPos(); }
  else if (k == "i") { printInfo(); }
  else if (k == "n" && nf == 2) {
    int v = f[1].toInt();
    if (v < 1 || v > MAX_SAMPLES) { Serial.printf("ERR,n fuera de rango (1..%d)\n", MAX_SAMPLES); return; }
    nSamples = v; printInfo();
  }
  else if (k == "dt" && nf == 2) {
    float v = f[1].toFloat();
    if (v < 0 || v > 1000) { Serial.println("ERR,dt fuera de rango (0..1000 ms)"); return; }
    sampleIntervalUs = (uint32_t)(v * 1000.0f);
    if (sampleIntervalUs < tconvUs + 500)
      Serial.printf("#aviso: dt < tconv+I2C (%lu us); se muestreara a la maxima velocidad\n",
                    (unsigned long)(tconvUs + 500));
    printInfo();
  }
  else if (k == "w" && nf == 2) {
    long v = f[1].toInt();
    if (v < 0 || v > 60000) { Serial.println("ERR,w fuera de rango (0..60000 ms)"); return; }
    settleMs = v; printInfo();
  }
  else if (k == "b" && nf == 2) {
    float v = f[1].toFloat();
    if (v < 0 || v > 5) { Serial.println("ERR,b fuera de rango (0..5 mm)"); return; }
    backlashMm = v; printInfo();
  }
  else if (k == "lim") {
    if (nf == 2 && f[1] == "off") limitsOn = false;
    else if (nf == 2 && f[1] == "on") limitsOn = true;
    else if (nf == 3) {
      float a = f[1].toFloat(), b = f[2].toFloat();
      if (a >= b) { Serial.println("ERR,lim: min debe ser < max"); return; }
      limMinMm = a; limMaxMm = b; limitsOn = true;
    } else { Serial.println("ERR,uso: lim,<min>,<max> | lim,on | lim,off"); return; }
    printInfo();
  }
  else if (k == "e" && nf == 2) {
#if PIN_EN >= 0
    motorOffSampling = f[1].toInt() != 0;
    printInfo();
#else
    Serial.println("ERR,PIN_EN no definido en el firmware (EN cableado a GND)");
#endif
  }
  else if (k == "c") {
    continuous = (nf == 2) ? (f[1].toInt() != 0) : !continuous;   // c,1 | c,0 | c (alterna)
    Serial.printf("#continuo %s\n", continuous ? "on" : "off");
  }
  else if (k == "set" && nf == 5) {
    int g = f[1].toInt(), r = f[2].toInt(), o = f[3].toInt(), fl = f[4].toInt();
    if (g < 0 || g > 7 || r < 0 || r > 3 || o < 0 || o > 3 || fl < 0 || fl > 7) {
      Serial.println("ERR,uso: set,<gain 0-7>,<res 0-3>,<osr 0-3>,<filt 0-7>"); return;
    }
    if (!osrFiltAllowed(o, fl)) { Serial.printf("ERR,OSR=%d/FILT=%d no permitido con HALLCONF=0xC\n", o, fl); return; }
    cfgGain = g; cfgRes = r; cfgOsr = o; cfgFilt = fl;
    if (!applyConfig()) { Serial.println("ERR,no se pudo escribir la configuracion"); return; }
    printConfig();
  }
  else if (k == "cfg") { printConfig(); }
  else if (k == "regs") {
    for (uint8_t i = 0; i < 3; i++) {
      uint16_t v;
      if (mlxReadReg(i, v)) Serial.printf("#reg 0x%02X = 0x%04X\n", i, v);
      else                  Serial.printf("#reg 0x%02X = error\n", i);
    }
  }
  else if (k == "h") { printHelp(); }
  else { Serial.printf("ERR,comando desconocido: '%s'\n", line.c_str()); }
}

void pollSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (rxLine.length()) handleCommand(rxLine);
      rxLine = "";
    } else if (rxLine.length() < 64) {
      rxLine += c;
    }
  }
}

// =============================================================================
//                              Setup / Loop
// =============================================================================
void setup() {
  Serial.begin(SERIAL_BAUD);
  pinMode(PIN_STEP, OUTPUT);
  pinMode(PIN_DIR, OUTPUT);
  digitalWrite(PIN_STEP, LOW);
#if PIN_EN >= 0
  pinMode(PIN_EN, OUTPUT);
  driverEnable(true);
#endif
  delay(300);
  Wire.begin(PIN_SDA, PIN_SCL, I2C_FREQ);

  Serial.println("#Banco MLX90393 + paso a paso (version de pruebas)");
  while (!findSensor()) {
    Serial.println("#ERR MLX90393 no encontrado (0x0C-0x1B). Revisar cableado / CS=VDD");
    delay(1000);
  }
  Serial.printf("#MLX90393 en 0x%02X\n", mlxAddr);

  mlxCommand(CMD_EX);
  Wire.beginTransmission(mlxAddr); Wire.write((uint8_t)CMD_RT); Wire.endTransmission();
  delay(5);
  if (!applyConfig()) Serial.println("#ERR fallo al configurar el MLX90393");
  printConfig();
  printInfo();
  printHelp();
}

void loop() {
  pollSerial();
  if (continuous && (uint32_t)(micros() - lastContUs) >= (sampleIntervalUs > 20000 ? sampleIntervalUs : 20000)) {
    lastContUs = micros();
    float x, y, z, t;
    if (measure(x, y, z, t))
      Serial.printf("D,%lu,%.1f,%.1f,%.1f,%.2f\n", (unsigned long)lastContUs, x, y, z, t);
  }
}
