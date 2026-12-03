/*
  MLX90393_Quad.ino  —  ESP32 + 4 x MLX90393 en los dos buses I2C (2 sensores por bus)
  -------------------------------------------------------------------------------------
  Prueba de los 4 sensores a la vez, con énfasis en el eje Z.

  Muestreo SIMULTÁNEO: en cada ciclo se lanza Start-Measurement en los 4 sensores,
  se espera UNA vez el tiempo de conversión y luego se leen los 4. Así las 4 medidas
  corresponden al mismo instante (desfase < ~0.3 ms) y el ciclo dura casi lo mismo
  que con un solo sensor.

  Modo por defecto: "axes z" -> solo Z + temperatura (más rápido, ~280 Hz con OSR1/FILT3).
  Con "axes xyz" se miden X, Y, Z y temperatura.

  Conexiones (ESP32 DevKit):
      Bus 0 (Wire) : SDA -> D21 (GPIO21)   SCL -> D22 (GPIO22)   -> sensores S1, S2
      Bus 1 (Wire1): SDA -> D23 (GPIO23)   SCL -> D4  (GPIO4)    -> sensores S3, S4
      (D23 y D4 no son pines de arranque; se evitan D2, D5 y D15, que sí lo son.)
      Todos: VDD, CS -> 3V3   GND -> GND
      Pull-ups de 4.7 kΩ a 3V3 en SDA y SCL de CADA bus (si el breakout no los trae).

  ¡IMPORTANTE! Los dos sensores de un mismo bus deben tener DIRECCIONES DISTINTAS
  (pines/jumpers A0/A1 del breakout). Las direcciones se detectan solas (0x0C-0x1B):
  en cada bus el de dirección más baja es el primero (S1 o S3).

  Protocolo serial (921600 baud, líneas terminadas en '\n'):
    ESP32 -> PC
      Q,<t_us>,<okmask>,<x1>,<y1>,<z1>,<t1>,<x2>,<y2>,<z2>,<t2>,<x3>,...,<t4>
            campo en µT, temperatura en °C. okmask: bit i = sensor i+1 leído bien.
            Ejes no medidos o sensores sin lectura -> "nan".
      M,<addr1>,<addr2>,<addr3>,<addr4>        dirección de cada sensor (0 = no encontrado)
      C,<gain>,<res>,<osr>,<filt>,<hallconf>,<sensXY>,<sensZ>,<rangeXY_uT>,<rangeZ_uT>,
        <tconv_us>,<axes>,<rate_hz>            axes: 0 = solo Z, 1 = XYZ; rate 0 = máximo
      #<texto informativo / errores>
    PC -> ESP32
      gain <0..7>   res <0..3>   osr <0..3>   filt <0..7>
      set <gain> <res> <osr> <filt>   (cambio atómico, se aplica a los 4 sensores)
      axes z | axes xyz
      rate <hz>     (0 = lo más rápido posible)
      scan          (vuelve a buscar los sensores y los reconfigura)
      cfg           (reenvía líneas M y C)
      regs <1..4>   (vuelca registros 0x00..0x02 de un sensor)
      start | stop  (streaming on/off)
*/

#include <Wire.h>

// ------------------------- Configuración de hardware -------------------------
#define BUS0_SDA    21
#define BUS0_SCL    22
#define BUS1_SDA    23
#define BUS1_SCL    4
#define I2C_FREQ    400000
#define SERIAL_BAUD 921600
#define N_SENS      4

// ------------------------- Comandos MLX90393 (Tabla 11) ----------------------
#define CMD_SM  0x30   // Start Single Measurement
#define CMD_RM  0x40   // Read Measurement
#define CMD_RR  0x50   // Read Register
#define CMD_WR  0x60   // Write Register
#define CMD_EX  0x80   // Exit
#define CMD_RT  0xF0   // Reset
#define MASK_ZYXT 0x0F
#define MASK_ZT   0x09 // Z + temperatura

#define ST_ERROR 0x10

// ------------------------- Tabla de sensibilidad -----------------------------
// Tabla 17 (HALLCONF=0xC, 25°C, TC off), RES=0. Para RES=n se multiplica por 2^n.
const float SENS_XY_RES0[8] = {0.751, 0.601, 0.451, 0.376, 0.300, 0.250, 0.200, 0.150};
const float SENS_Z_RES0[8]  = {1.210, 0.968, 0.726, 0.605, 0.484, 0.403, 0.323, 0.242};
const int32_t RES_LIMIT[4]  = {32767, 32767, 22000, 11000};   // Tabla 21, TCMP_EN=0

// ------------------------- Estado ---------------------------------------------
struct Mlx {
  TwoWire *bus;
  uint8_t  busId;
  uint8_t  addr;        // 0 = no encontrado
  bool     ok;          // última lectura válida
  bool     started;     // SM aceptado en este ciclo
  uint16_t failStreak;
  uint32_t lastErrMs;
  uint32_t lastRecoverMs;
  float    x, y, z, t;
};
Mlx sens[N_SENS];

uint8_t  cfgGain  = 0;     // máximo rango (el imán puede llegar cerca de 50 mT)
uint8_t  cfgRes   = 1;     // XY ±49 mT (1.50 µT/LSB), Z ±79 mT (2.42 µT/LSB)
uint8_t  cfgOsr   = 1;     // OSR1/FILT3: buen compromiso ruido / velocidad
uint8_t  cfgFilt  = 3;
const uint8_t cfgHall = 0x0C;
bool     zOnly    = true;  // énfasis en Z
uint32_t tconvUs  = 0;
uint16_t rateHz   = 0;     // 0 = máximo
uint32_t lastCycleUs = 0;
bool     streaming = true;
String   rxLine;

// =============================================================================
//                              Capa I2C
// =============================================================================
bool mlxTransfer(Mlx &s, const uint8_t *tx, uint8_t len, uint8_t *rx, uint8_t rlen) {
  s.bus->beginTransmission(s.addr);
  s.bus->write(tx, len);
  if (s.bus->endTransmission(false) != 0) return false;     // repeated start
  if (s.bus->requestFrom((int)s.addr, (int)rlen) != rlen) return false;
  for (uint8_t i = 0; i < rlen; i++) rx[i] = s.bus->read();
  return true;
}

int mlxCommand(Mlx &s, uint8_t cmd) {        // devuelve status o -1
  uint8_t st;
  if (!mlxTransfer(s, &cmd, 1, &st, 1)) return -1;
  return st;
}

bool mlxReadReg(Mlx &s, uint8_t reg, uint16_t &val) {
  uint8_t tx[2] = {CMD_RR, (uint8_t)(reg << 2)};
  uint8_t rx[3];
  if (!mlxTransfer(s, tx, 2, rx, 3) || (rx[0] & ST_ERROR)) return false;
  val = ((uint16_t)rx[1] << 8) | rx[2];
  return true;
}

bool mlxWriteReg(Mlx &s, uint8_t reg, uint16_t val) {
  uint8_t tx[4] = {CMD_WR, (uint8_t)(val >> 8), (uint8_t)(val & 0xFF), (uint8_t)(reg << 2)};
  uint8_t st;
  if (!mlxTransfer(s, tx, 4, &st, 1)) return false;
  return !(st & ST_ERROR);
}

// =============================================================================
//                            Configuración
// =============================================================================
float sensXY() { return SENS_XY_RES0[cfgGain] * (1 << cfgRes); }
float sensZ()  { return SENS_Z_RES0[cfgGain]  * (1 << cfgRes); }
uint8_t axesMask() { return zOnly ? MASK_ZT : MASK_ZYXT; }

// Con HALLCONF=0xC no se permiten: OSR=0 con FILT 0/1, y OSR=1 con FILT 0 (sección 16.2.5)
bool osrFiltAllowed(uint8_t osr, uint8_t filt) {
  if (osr == 0 && filt < 2) return false;
  if (osr == 1 && filt == 0) return false;
  return true;
}

// Tiempo de Single Measurement (Tabla 8) para los ejes activos, con margen
uint32_t computeTconvUs() {
  uint32_t nAx = zOnly ? 1 : 3;
  uint32_t tm = 67 + 64UL * (1UL << cfgOsr) * (2 + (1UL << cfgFilt));  // por eje magnético
  uint32_t tt = 67 + 192UL;                                             // temperatura, OSR2 = 0
  uint32_t total = 264 + 432 + nAx * tm + tt + 120;                     // TSTBY, TACTIVE, TCONV_END
  return total + total / 10 + 100;                                      // +10% + 100 us
}

bool applyConfig(Mlx &s) {
  uint16_t r0, r1, r2;
  mlxCommand(s, CMD_EX);
  if (!mlxReadReg(s, 0x00, r0) || !mlxReadReg(s, 0x01, r1) || !mlxReadReg(s, 0x02, r2)) return false;
  r0 = (r0 & ~0x01FF) | ((uint16_t)(cfgGain & 7) << 4) | (cfgHall & 0x0F);
  r1 &= ~(1 << 10);                                       // TCMP_EN = 0
  r2 = (r2 & ~0x1FFF)
     | ((uint16_t)cfgRes << 9) | ((uint16_t)cfgRes << 7) | ((uint16_t)cfgRes << 5)
     | ((uint16_t)(cfgFilt & 7) << 2) | (cfgOsr & 3);
  return mlxWriteReg(s, 0x00, r0) && mlxWriteReg(s, 0x01, r1) && mlxWriteReg(s, 0x02, r2);
}

bool applyConfigAll() {
  bool allOk = true;
  for (int i = 0; i < N_SENS; i++) {
    if (!sens[i].addr) continue;
    if (!applyConfig(sens[i])) {
      Serial.printf("#ERR S%d: no se pudo escribir la configuracion\n", i + 1);
      allOk = false;
    }
  }
  tconvUs = computeTconvUs();
  return allOk;
}

void printMap() {
  Serial.printf("M,%u,%u,%u,%u\n", sens[0].addr, sens[1].addr, sens[2].addr, sens[3].addr);
}

void printConfig() {
  Serial.printf("C,%u,%u,%u,%u,%u,%.3f,%.3f,%.0f,%.0f,%lu,%u,%u\n",
                cfgGain, cfgRes, cfgOsr, cfgFilt, cfgHall,
                sensXY(), sensZ(),
                sensXY() * RES_LIMIT[cfgRes], sensZ() * RES_LIMIT[cfgRes],
                (unsigned long)tconvUs, zOnly ? 0 : 1, rateHz);
}

// =============================================================================
//                         Detección de sensores
// =============================================================================
void resetSensor(Mlx &s) {
  mlxCommand(s, CMD_EX);
  s.bus->beginTransmission(s.addr);           // reset: no devuelve status
  s.bus->write((uint8_t)CMD_RT);
  s.bus->endTransmission();
}

// Busca hasta 2 sensores en un bus y los asigna a los slots first, first+1
void scanBus(TwoWire *bus, uint8_t busId, int first) {
  int slot = first;
  for (uint8_t a = 0x0C; a <= 0x1B && slot < first + 2; a++) {
    bus->beginTransmission(a);
    if (bus->endTransmission() != 0) continue;
    Mlx &s = sens[slot];
    s.addr = a;
    int st = mlxCommand(s, CMD_EX);
    if (st >= 0 && !(st & ST_ERROR)) {
      Serial.printf("#S%d -> bus%u (SDA %d / SCL %d), direccion 0x%02X\n", slot + 1, busId,
                    busId ? BUS1_SDA : BUS0_SDA, busId ? BUS1_SCL : BUS0_SCL, a);
      slot++;
    } else {
      s.addr = 0;
    }
  }
  for (int i = slot; i < first + 2; i++)
    Serial.printf("#ERR S%d no encontrado en bus%u\n", i + 1, busId);
}

void scanAll() {
  for (int i = 0; i < N_SENS; i++) {
    sens[i].addr = 0; sens[i].ok = false; sens[i].failStreak = 0;
    sens[i].x = sens[i].y = sens[i].z = sens[i].t = NAN;
  }
  scanBus(&Wire,  0, 0);
  scanBus(&Wire1, 1, 2);
  for (int i = 0; i < N_SENS; i++) if (sens[i].addr) resetSensor(sens[i]);
  delay(5);
  applyConfigAll();
  printMap();
  printConfig();
}

// =============================================================================
//                              Medición
// =============================================================================
int32_t rawToSigned(uint16_t raw) {          // Tabla 21, TCMP_EN = 0
  switch (cfgRes) {
    case 2:  return (int32_t)raw - 32768;
    case 3:  return (int32_t)raw - 16384;
    default: return (int16_t)raw;
  }
}

static inline uint16_t be16(const uint8_t *p) { return ((uint16_t)p[0] << 8) | p[1]; }

bool readResult(Mlx &s) {
  uint8_t cmd = CMD_RM | axesMask();
  uint8_t n = zOnly ? 5 : 9, buf[9];
  for (int attempt = 0; attempt < 3; attempt++) {
    if (mlxTransfer(s, &cmd, 1, buf, n) && !(buf[0] & ST_ERROR)) {
      // Orden de los datos: T, X, Y, Z (solo los ejes seleccionados)
      s.t = 25.0f + ((float)be16(buf + 1) - 46244.0f) / 45.2f;   // Tabla 7
      if (zOnly) {
        s.x = s.y = NAN;
        s.z = rawToSigned(be16(buf + 3)) * sensZ();
      } else {
        s.x = rawToSigned(be16(buf + 3)) * sensXY();
        s.y = rawToSigned(be16(buf + 5)) * sensXY();
        s.z = rawToSigned(be16(buf + 7)) * sensZ();
      }
      return true;
    }
    delayMicroseconds(300);                    // DRDY aún bajo: reintentar
  }
  return false;
}

void noteFailure(int i, const char *stage) {
  Mlx &s = sens[i];
  s.ok = false;
  s.x = s.y = s.z = s.t = NAN;
  s.failStreak++;
  uint32_t now = millis();
  if (now - s.lastErrMs > 1000) {              // como mucho 1 aviso/s por sensor
    s.lastErrMs = now;
    Serial.printf("#ERR S%d lectura (%s), %u fallos seguidos\n", i + 1, stage, s.failStreak);
  }
  // Tras muchos fallos seguidos se intenta recuperar el sensor (1 vez/s)
  if (s.failStreak >= 50 && now - s.lastRecoverMs > 1000) {
    s.lastRecoverMs = now;
    if (applyConfig(s)) Serial.printf("#S%d reconfigurado\n", i + 1);
  }
}

void measureAll(uint32_t &ts) {
  uint8_t cmd = CMD_SM | axesMask();
  ts = micros();
  for (int i = 0; i < N_SENS; i++) {
    Mlx &s = sens[i];
    s.started = false;
    if (!s.addr) continue;
    int st = mlxCommand(s, cmd);
    if (st >= 0 && !(st & ST_ERROR)) s.started = true;
    else noteFailure(i, "SM");
  }
  uint32_t tLast = micros();
  while (micros() - tLast < tconvUs) { /* espera de conversión */ }

  for (int i = 0; i < N_SENS; i++) {
    Mlx &s = sens[i];
    if (!s.started) continue;
    if (readResult(s)) { s.ok = true; s.failStreak = 0; }
    else noteFailure(i, "RM");
  }
}

void appendVal(char *&p, char *end, float v, const char *fmt) {
  if (isnan(v)) p += snprintf(p, end - p, ",nan");
  else          p += snprintf(p, end - p, fmt, v);
}

void sendFrame(uint32_t ts) {
  static char line[256];
  char *p = line, *end = line + sizeof(line);
  uint8_t okMask = 0;
  for (int i = 0; i < N_SENS; i++) if (sens[i].addr && sens[i].ok) okMask |= 1 << i;
  p += snprintf(p, end - p, "Q,%lu,%u", (unsigned long)ts, okMask);
  for (int i = 0; i < N_SENS; i++) {
    appendVal(p, end, sens[i].x, ",%.1f");
    appendVal(p, end, sens[i].y, ",%.1f");
    appendVal(p, end, sens[i].z, ",%.1f");
    appendVal(p, end, sens[i].t, ",%.1f");
  }
  p += snprintf(p, end - p, "\n");
  Serial.write((const uint8_t *)line, p - line);
}

// =============================================================================
//                         Comandos por serial
// =============================================================================
void handleCommand(String line) {
  line.trim();
  line.toLowerCase();
  if (line.length() == 0) return;

  int sp = line.indexOf(' ');
  String key = sp > 0 ? line.substring(0, sp) : line;
  String arg = sp > 0 ? line.substring(sp + 1) : "";
  arg.trim();
  int val = arg.length() ? arg.toInt() : -1;

  uint8_t g = cfgGain, r = cfgRes, o = cfgOsr, f = cfgFilt;

  if      (key == "gain" && val >= 0 && val <= 7) g = val;
  else if (key == "res"  && val >= 0 && val <= 3) r = val;
  else if (key == "osr"  && val >= 0 && val <= 3) o = val;
  else if (key == "filt" && val >= 0 && val <= 7) f = val;
  else if (key == "set") {
    int a, b, c, d;
    if (sscanf(arg.c_str(), "%d %d %d %d", &a, &b, &c, &d) != 4 ||
        a < 0 || a > 7 || b < 0 || b > 3 || c < 0 || c > 3 || d < 0 || d > 7) {
      Serial.println("#ERR uso: set <gain 0-7> <res 0-3> <osr 0-3> <filt 0-7>");
      return;
    }
    g = a; r = b; o = c; f = d;
  }
  else if (key == "axes") {
    if      (arg == "z")   zOnly = true;
    else if (arg == "xyz") zOnly = false;
    else { Serial.println("#ERR uso: axes z | axes xyz"); return; }
    tconvUs = computeTconvUs();
    printConfig();
    return;
  }
  else if (key == "rate" && val >= 0 && val <= 2000) { rateHz = val; printConfig(); return; }
  else if (key == "scan")  { scanAll(); return; }
  else if (key == "cfg")   { printMap(); printConfig(); return; }
  else if (key == "start") { streaming = true;  Serial.println("#streaming on");  return; }
  else if (key == "stop")  { streaming = false; Serial.println("#streaming off"); return; }
  else if (key == "regs" && val >= 1 && val <= N_SENS) {
    Mlx &s = sens[val - 1];
    if (!s.addr) { Serial.printf("#ERR S%d no encontrado\n", val); return; }
    mlxCommand(s, CMD_EX);
    for (uint8_t i = 0; i < 3; i++) {
      uint16_t v;
      if (mlxReadReg(s, i, v)) Serial.printf("#S%d reg 0x%02X = 0x%04X\n", val, i, v);
      else                     Serial.printf("#S%d reg 0x%02X = read error\n", val, i);
    }
    return;
  }
  else { Serial.printf("#ERR comando desconocido: '%s'\n", line.c_str()); return; }

  if (!osrFiltAllowed(o, f)) {
    Serial.printf("#ERR OSR=%u/FILT=%u no permitido con HALLCONF=0xC\n", o, f);
    printConfig();
    return;
  }
  cfgGain = g; cfgRes = r; cfgOsr = o; cfgFilt = f;
  applyConfigAll();
  printConfig();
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
  delay(300);
  Wire.begin(BUS0_SDA, BUS0_SCL, I2C_FREQ);
  Wire1.begin(BUS1_SDA, BUS1_SCL, I2C_FREQ);
  Wire.setTimeOut(20);                          // ms: que un bus colgado no bloquee el loop
  Wire1.setTimeOut(20);

  sens[0].bus = &Wire;  sens[0].busId = 0;
  sens[1].bus = &Wire;  sens[1].busId = 0;
  sens[2].bus = &Wire1; sens[2].busId = 1;
  sens[3].bus = &Wire1; sens[3].busId = 1;

  Serial.println("#MLX90393 x4 (2 buses I2C) - ESP32");
  scanAll();
  int found = 0;
  for (int i = 0; i < N_SENS; i++) if (sens[i].addr) found++;
  Serial.printf("#%d/4 sensores encontrados. 'scan' para volver a buscar\n", found);
}

void loop() {
  pollSerial();
  if (!streaming) { delay(5); return; }

  bool any = false;
  for (int i = 0; i < N_SENS; i++) if (sens[i].addr) any = true;
  if (!any) {                                   // nada conectado: reintentar cada 2 s
    static uint32_t lastScan = 0;
    if (millis() - lastScan > 2000) { lastScan = millis(); scanAll(); }
    return;
  }

  if (rateHz) {
    uint32_t period = 1000000UL / rateHz;
    if (micros() - lastCycleUs < period) return;
    lastCycleUs += period;
    if (micros() - lastCycleUs > period) lastCycleUs = micros();   // no acumular atraso
  }

  uint32_t ts;
  measureAll(ts);
  sendFrame(ts);
}
