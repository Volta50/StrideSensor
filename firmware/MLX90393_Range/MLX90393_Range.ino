/*
  MLX90393_Range.ino  —  ESP32 + MLX90393 (I2C), driver a nivel de registro
  ---------------------------------------------------------------------------
  Iteración 1: configuración de MAYOR RANGO para caracterizar el rango de trabajo.

  Por defecto:  GAIN_SEL = 0, RES_XYZ = 2, HALLCONF = 0xC, TCMP_EN = 0
                -> XY: 3.004 uT/LSB, rango ±22000 LSB = ±66.1 mT
                -> Z : 4.840 uT/LSB, rango ±22000 LSB = ±106.5 mT
                (RES=3 da exactamente el mismo rango con la mitad de resolución,
                 por eso se usa RES=2). Ojo: el datasheet indica inicio de
                 saturación magnética a ~50 mT (BSAT), por encima no confiar.

  Conexiones (ESP32 DevKit):
      MLX90393 VDD -> 3V3      GND -> GND
      SDA -> GPIO21            SCL -> GPIO22
      CS  -> 3V3 (modo I2C)    A0/A1 -> según breakout (dirección auto-detectada)

  Protocolo serial (921600 baud, líneas terminadas en '\n'):
    ESP32 -> PC
      D,<t_us>,<x_uT>,<y_uT>,<z_uT>,<temp_C>,<rawX>,<rawY>,<rawZ>
      C,<gain>,<res>,<osr>,<filt>,<hallconf>,<sensXY>,<sensZ>,<rangeXY_uT>,<rangeZ_uT>,<tconv_us>
      #<texto informativo / errores>
    PC -> ESP32
      gain <0..7>   res <0..3>   osr <0..3>   filt <0..7>
      set <gain> <res> <osr> <filt>   (cambio atómico de todo)
      cfg           (reenvía línea C)
      regs          (vuelca registros 0x00..0x02)
      start | stop  (streaming on/off)
*/

#include <Wire.h>

// ------------------------- Configuración de hardware -------------------------
#define PIN_SDA     21
#define PIN_SCL     22
#define I2C_FREQ    100000
#define SERIAL_BAUD 921600

// ------------------------- Comandos MLX90393 (Tabla 11) ----------------------
#define CMD_SB  0x10   // Start Burst
#define CMD_SM  0x30   // Start Single Measurement
#define CMD_RM  0x40   // Read Measurement
#define CMD_RR  0x50   // Read Register
#define CMD_WR  0x60   // Write Register
#define CMD_EX  0x80   // Exit
#define CMD_RT  0xF0   // Reset
#define AXES_ZYXT 0x0F

// Bits del status byte (Tabla 12)
#define ST_ERROR 0x10
#define ST_RS    0x04

// ------------------------- Tabla de sensibilidad -----------------------------
// Tabla 17 (HALLCONF=0xC, 25°C, TC off), RES=0. Para RES=n se multiplica por 2^n.
const float SENS_XY_RES0[8] = {0.751, 0.601, 0.451, 0.376, 0.300, 0.250, 0.200, 0.150};
const float SENS_Z_RES0[8]  = {1.210, 0.968, 0.726, 0.605, 0.484, 0.403, 0.323, 0.242};
// Límite de salida en LSB según RES (Tabla 21, TCMP_EN=0)
const int32_t RES_LIMIT[4]  = {32767, 32767, 22000, 11000};

// ------------------------- Estado ---------------------------------------------
uint8_t  mlxAddr  = 0;
uint8_t  cfgGain  = 0;     // máximo rango
uint8_t  cfgRes   = 2;     // máximo rango con mejor resolución
uint8_t  cfgOsr   = 0;
uint8_t  cfgFilt  = 2;     // OSR=0/FILT=2 es la combinación más rápida permitida con HALLCONF=0xC
const uint8_t cfgHall = 0x0C;
uint32_t tconvUs  = 0;
bool     streaming = true;
String   rxLine;

// =============================================================================
//                              Capa I2C
// =============================================================================
// Envía 'len' bytes y lee 'rlen' bytes de respuesta (el 1º es siempre status).
bool mlxTransfer(const uint8_t *tx, uint8_t len, uint8_t *rx, uint8_t rlen) {
  Wire.beginTransmission(mlxAddr);
  Wire.write(tx, len);
  if (Wire.endTransmission(false) != 0) return false;  // repeated start
  if (Wire.requestFrom((int)mlxAddr, (int)rlen) != rlen) return false;
  for (uint8_t i = 0; i < rlen; i++) rx[i] = Wire.read();
  return true;
}

int mlxCommand(uint8_t cmd) {               // devuelve status o -1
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

// =============================================================================
//                            Configuración
// =============================================================================
float sensXY() { return SENS_XY_RES0[cfgGain] * (1 << cfgRes); }
float sensZ()  { return SENS_Z_RES0[cfgGain]  * (1 << cfgRes); }

// Con HALLCONF=0xC no se permiten: OSR=0 con FILT 0/1, y OSR=1 con FILT 0 (celdas rojas, sección 16.2.5)
bool osrFiltAllowed(uint8_t osr, uint8_t filt) {
  if (cfgHall != 0x0C) return true;
  if (osr == 0 && filt < 2) return false;
  if (osr == 1 && filt == 0) return false;
  return true;
}

// Tiempo total de Single Measurement (Tabla 8) con margen por tolerancia de oscilador
uint32_t computeTconvUs() {
  uint32_t tm = 67 + 64UL * (1UL << cfgOsr) * (2 + (1UL << cfgFilt));  // por eje
  uint32_t tt = 67 + 192UL * 1;                                         // OSR2 = 0
  uint32_t total = 264 + 432 + 3 * tm + tt + 120;                       // TSTBY,TACTIVE,TCONV_END (max)
  return total + total / 10 + 100;                                      // +10% + 100 us
}

bool applyConfig() {
  uint16_t r0, r1, r2;
  mlxCommand(CMD_EX);
  if (!mlxReadReg(0x00, r0) || !mlxReadReg(0x01, r1) || !mlxReadReg(0x02, r2)) return false;

  // Reg 0x00: [8]=BIST, [7]=Z_SERIES, [6:4]=GAIN_SEL, [3:0]=HALLCONF  (se preserva ANA_RESERVED)
  r0 = (r0 & ~0x01FF) | ((uint16_t)(cfgGain & 7) << 4) | (cfgHall & 0x0F);
  // Reg 0x01: [10]=TCMP_EN -> 0 (salida en formato documentado en Tabla 21)
  r1 &= ~(1 << 10);
  // Reg 0x02: [12:11]=OSR2, [10:9]=RES_Z, [8:7]=RES_Y, [6:5]=RES_X, [4:2]=DIG_FILT, [1:0]=OSR
  r2 = (r2 & ~0x1FFF)
     | ((uint16_t)cfgRes << 9) | ((uint16_t)cfgRes << 7) | ((uint16_t)cfgRes << 5)
     | ((uint16_t)(cfgFilt & 7) << 2) | (cfgOsr & 3);

  if (!mlxWriteReg(0x00, r0) || !mlxWriteReg(0x01, r1) || !mlxWriteReg(0x02, r2)) return false;
  tconvUs = computeTconvUs();
  return true;
}

void printConfig() {
  Serial.printf("C,%u,%u,%u,%u,%u,%.3f,%.3f,%.0f,%.0f,%lu\n",
                cfgGain, cfgRes, cfgOsr, cfgFilt, cfgHall,
                sensXY(), sensZ(),
                sensXY() * RES_LIMIT[cfgRes], sensZ() * RES_LIMIT[cfgRes],
                (unsigned long)tconvUs);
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

// Diagnóstico del último fallo de measure(): etapa y status byte (-1 = NACK / bytes incompletos)
const char *lastErrStage = "";
int         lastErrStatus = 0;

bool measure(float &x, float &y, float &z, float &tC, int32_t &rx, int32_t &ry, int32_t &rz) {
  int st = mlxCommand(CMD_SM | AXES_ZYXT);
  if (st < 0 || (st & ST_ERROR)) { lastErrStage = "SM"; lastErrStatus = st; return false; }
  delayMicroseconds(tconvUs);

  uint8_t cmd = CMD_RM | AXES_ZYXT, buf[9];
  for (int attempt = 0; attempt < 3; attempt++) {
    bool ok = mlxTransfer(&cmd, 1, buf, 9);
    lastErrStage = "RM"; lastErrStatus = ok ? buf[0] : -1;
    if (ok && !(buf[0] & ST_ERROR)) {
      uint16_t t  = ((uint16_t)buf[1] << 8) | buf[2];
      rx = rawToSigned(((uint16_t)buf[3] << 8) | buf[4]);
      ry = rawToSigned(((uint16_t)buf[5] << 8) | buf[6]);
      rz = rawToSigned(((uint16_t)buf[7] << 8) | buf[8]);
      x = rx * sensXY();
      y = ry * sensXY();
      z = rz * sensZ();
      tC = 25.0f + ((float)t - 46244.0f) / 45.2f;   // Tabla 7
      return true;
    }
    delayMicroseconds(300);                         // DRDY aún bajo: reintentar
  }
  return false;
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
  int val = sp > 0 ? line.substring(sp + 1).toInt() : -1;

  uint8_t g = cfgGain, r = cfgRes, o = cfgOsr, f = cfgFilt;

  if      (key == "gain" && val >= 0 && val <= 7) g = val;
  else if (key == "res"  && val >= 0 && val <= 3) r = val;
  else if (key == "osr"  && val >= 0 && val <= 3) o = val;
  else if (key == "filt" && val >= 0 && val <= 7) f = val;
  else if (key == "set") {
    int a, b, c, d;
    if (sscanf(line.c_str() + 4, "%d %d %d %d", &a, &b, &c, &d) != 4 ||
        a < 0 || a > 7 || b < 0 || b > 3 || c < 0 || c > 3 || d < 0 || d > 7) {
      Serial.println("#ERR uso: set <gain 0-7> <res 0-3> <osr 0-3> <filt 0-7>");
      return;
    }
    g = a; r = b; o = c; f = d;
  }
  else if (key == "cfg")   { printConfig(); return; }
  else if (key == "start") { streaming = true;  Serial.println("#streaming on");  return; }
  else if (key == "stop")  { streaming = false; Serial.println("#streaming off"); return; }
  else if (key == "regs") {
    for (uint8_t i = 0; i < 3; i++) {
      uint16_t v;
      if (mlxReadReg(i, v)) Serial.printf("#reg 0x%02X = 0x%04X\n", i, v);
      else                  Serial.printf("#reg 0x%02X = read error\n", i);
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
  if (!applyConfig()) Serial.println("#ERR no se pudo escribir la configuracion");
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

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(300);
  Wire.begin(PIN_SDA, PIN_SCL, I2C_FREQ);

  Serial.println("#MLX90393 range finder - ESP32");
  while (!findSensor()) {
    Serial.println("#ERR MLX90393 no encontrado (0x0C-0x1B). Revisar cableado / CS=VDD");
    delay(1000);
  }
  Serial.printf("#MLX90393 en 0x%02X\n", mlxAddr);

  mlxCommand(CMD_EX);
  uint8_t rt = CMD_RT;                      // reset: no devuelve status
  Wire.beginTransmission(mlxAddr); Wire.write(rt); Wire.endTransmission();
  delay(5);

  if (!applyConfig()) Serial.println("#ERR fallo al configurar");
  printConfig();
}

void loop() {
  pollSerial();
  if (!streaming) { delay(5); return; }

  float x, y, z, t;
  int32_t rx, ry, rz;
  uint32_t ts = micros();
  if (measure(x, y, z, t, rx, ry, rz)) {
    Serial.printf("D,%lu,%.1f,%.1f,%.1f,%.2f,%ld,%ld,%ld\n",
                  (unsigned long)ts, x, y, z, t, (long)rx, (long)ry, (long)rz);
  } else {
    if (lastErrStatus < 0) Serial.printf("#ERR lectura (%s: sin respuesta I2C)\n", lastErrStage);
    else                   Serial.printf("#ERR lectura (%s: status=0x%02X)\n", lastErrStage, lastErrStatus);
    delay(10);
  }
}
