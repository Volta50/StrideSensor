/*
  StrideSensor.ino — ESP32 + 1 a 4 MLX90393 por I2C
  ---------------------------------------------------
  El firmware solo hace lo mínimo: configura los sensores, mide y envía los
  valores CRUDOS junto con los status bytes. Toda la conversión a mT, la
  detección de saturación y la interpretación de errores se hace en el PC
  (python/viewer.py). Así ninguna lectura se descarta en silencio.

  Conexiones (ESP32 DevKit). Todos los sensores: VDD y CS -> 3V3, GND -> GND.
      Bus 0 (Wire) : SDA GPIO21, SCL GPIO22
      Bus 1 (Wire1): SDA GPIO23, SCL GPIO4
  Se buscan sensores en 0x0C-0x1B en ambos buses (máx. 4 en total). Dos
  sensores en el mismo bus necesitan direcciones distintas (A0/A1).

  Serial 921600 baud, líneas terminadas en '\n'.
  ESP32 -> PC
    S,<n>,<bus>:<addr>,...           sensores encontrados (addr en hex)
    C,<gain>,<res>,<osr>,<filt>,<tconv_us>
    D,<t_us>,<sm>,<rm>,<T>,<X>,<Y>,<Z>,...   6 campos por sensor:
        sm, rm = status byte de SM y de RM (-1 = sin respuesta I2C)
        T, X, Y, Z = palabras crudas de 16 bits tal como las da el sensor
    #<texto>                         mensajes / errores
  PC -> ESP32
    set <gain 0-7> <res 0-3> <osr 0-3> <filt 0-7>
    cfg     reenvía S y C
    scan    vuelve a buscar los sensores y los configura
    regs    vuelca los registros 0x00-0x02 de cada sensor
*/

#include <Wire.h>

#define SERIAL_BAUD 921600
#define I2C_FREQ    100000   // igual que el Range que funcionaba; 400 kHz puede fallar con cables largos
#define MAX_SENS    4

// Comandos (datasheet, tabla 11)
#define CMD_SM 0x30
#define CMD_RM 0x40
#define CMD_RR 0x50
#define CMD_WR 0x60
#define CMD_EX 0x80
#define CMD_RT 0xF0
#define ZYXT   0x0F
#define ST_ERROR 0x10   // tabla 12
#define HALLCONF 0x0C

struct Sensor { TwoWire *bus; uint8_t busId; uint8_t addr; };
Sensor sens[MAX_SENS];
int nSens = 0;

uint8_t gain = 0, res = 2, osr = 0, filt = 2;   // máximo rango, lo más rápido permitido
uint32_t tconvUs = 0;

// ------------------------------- I2C -----------------------------------------
// Envía tx y lee rlen bytes (el primero es el status). Devuelve false si no hay respuesta.
bool xfer(Sensor &s, const uint8_t *tx, uint8_t len, uint8_t *rx, uint8_t rlen) {
  s.bus->beginTransmission(s.addr);
  s.bus->write(tx, len);
  if (s.bus->endTransmission(false) != 0) return false;
  if (s.bus->requestFrom((int)s.addr, (int)rlen) != rlen) return false;
  for (uint8_t i = 0; i < rlen; i++) rx[i] = s.bus->read();
  return true;
}

int command(Sensor &s, uint8_t cmd) {              // status o -1
  uint8_t st;
  return xfer(s, &cmd, 1, &st, 1) ? st : -1;
}

int readReg(Sensor &s, uint8_t reg, uint16_t &val) { // status o -1
  uint8_t tx[2] = {CMD_RR, (uint8_t)(reg << 2)}, rx[3];
  if (!xfer(s, tx, 2, rx, 3)) return -1;
  val = ((uint16_t)rx[1] << 8) | rx[2];
  return rx[0];
}

int writeReg(Sensor &s, uint8_t reg, uint16_t val) { // status o -1
  uint8_t tx[4] = {CMD_WR, (uint8_t)(val >> 8), (uint8_t)val, (uint8_t)(reg << 2)}, st;
  return xfer(s, tx, 4, &st, 1) ? st : -1;
}

bool bad(int st) { return st < 0 || (st & ST_ERROR); }

// ---------------------------- Configuración ----------------------------------
// Datasheet 16.2.5: con HALLCONF=0xC no se permiten OSR=0/FILT<2 ni OSR=1/FILT=0
bool allowed(int o, int f) { return !((o == 0 && f < 2) || (o == 1 && f == 0)); }

// Tabla 8 (valores máximos) + 10 % de tolerancia del oscilador + 100 us
uint32_t computeTconv() {
  uint32_t axis = 67 + 64UL * (1UL << osr) * (2 + (1UL << filt));
  uint32_t total = 264 + 432 + 3 * axis + 259 + 120;   // TSTBY + TACTIVE + XYZ + T + TCONV_END
  return total + total / 10 + 100;
}

// Lee-modifica-escribe los registros 0x00-0x02 y verifica leyendo de vuelta.
bool configure(int i) {
  Sensor &s = sens[i];
  command(s, CMD_EX);
  delayMicroseconds(200);

  uint16_t r[3];
  for (uint8_t k = 0; k < 3; k++) {
    int st = readReg(s, k, r[k]);
    if (bad(st)) { Serial.printf("#ERR S%d RR reg%u status=%d\n", i + 1, k, st); return false; }
  }
  // reg0: [8]BIST [7]Z_SERIES [6:4]GAIN_SEL [3:0]HALLCONF   (bits 15:9 reservados, se conservan)
  r[0] = (r[0] & 0xFE00) | (gain << 4) | HALLCONF;
  // reg1: [10]TCMP_EN = 0  (formato de salida de la tabla 21)
  r[1] &= ~(1 << 10);
  // reg2: [12:11]OSR2=0 [10:9]RES_Z [8:7]RES_Y [6:5]RES_X [4:2]DIG_FILT [1:0]OSR
  r[2] = (r[2] & 0xE000) | (res << 9) | (res << 7) | (res << 5) | (filt << 2) | osr;

  for (uint8_t k = 0; k < 3; k++) {
    uint16_t back = 0;
    int st = writeReg(s, k, r[k]);
    if (bad(st)) { Serial.printf("#ERR S%d WR reg%u status=%d\n", i + 1, k, st); return false; }
    st = readReg(s, k, back);
    if (bad(st) || back != r[k]) {
      Serial.printf("#ERR S%d verificacion reg%u: escrito 0x%04X leido 0x%04X status=%d\n",
                    i + 1, k, r[k], back, st);
      return false;
    }
  }
  return true;
}

void configureAll() {
  tconvUs = computeTconv();
  for (int i = 0; i < nSens; i++)
    if (configure(i)) Serial.printf("#S%d configurado\n", i + 1);
}

// ------------------------------- Detección -----------------------------------
// Informa todo lo que responde en el bus (0x08-0x77) para poder diagnosticar el cableado,
// y registra como sensor lo que esté en 0x0C-0x1B y acepte el comando EX.
void scanBus(TwoWire &bus, uint8_t busId) {
  int acks = 0;
  for (uint8_t a = 0x08; a <= 0x77; a++) {
    bus.beginTransmission(a);
    if (bus.endTransmission() != 0) continue;
    acks++;
    if (a < 0x0C || a > 0x1B || nSens >= MAX_SENS) {
      Serial.printf("#bus%u: 0x%02X responde (no es MLX90393 o ya hay %d)\n", busId, a, MAX_SENS);
      continue;
    }
    Sensor &s = sens[nSens];
    s.bus = &bus; s.busId = busId; s.addr = a;
    int st = command(s, CMD_EX);
    if (bad(st)) {
      Serial.printf("#bus%u: 0x%02X responde pero EX devuelve status=%d\n", busId, a, st);
      continue;
    }
    Serial.printf("#bus%u: MLX90393 en 0x%02X\n", busId, a);
    uint8_t rt = CMD_RT;                            // reset: no devuelve status
    bus.beginTransmission(a); bus.write(rt); bus.endTransmission();
    nSens++;
  }
  if (acks == 0) Serial.printf("#bus%u: ningun dispositivo responde\n", busId);
}

void printInfo() {
  Serial.printf("S,%d", nSens);
  for (int i = 0; i < nSens; i++) Serial.printf(",%u:%02X", sens[i].busId, sens[i].addr);
  Serial.printf("\nC,%u,%u,%u,%u,%lu\n", gain, res, osr, filt, (unsigned long)tconvUs);
}

void scan() {
  nSens = 0;
  scanBus(Wire, 0);
  scanBus(Wire1, 1);
  delay(5);                                         // tras RT
  if (nSens == 0) Serial.println("#ERR ningun MLX90393 encontrado (0x0C-0x1B en ambos buses)");
  configureAll();
  printInfo();
}

// ------------------------------- Comandos ------------------------------------
void handle(String line) {
  line.trim();
  line.toLowerCase();
  int g, r, o, f;
  if (sscanf(line.c_str(), "set %d %d %d %d", &g, &r, &o, &f) == 4) {
    if (g < 0 || g > 7 || r < 0 || r > 3 || o < 0 || o > 3 || f < 0 || f > 7)
      Serial.println("#ERR uso: set <gain 0-7> <res 0-3> <osr 0-3> <filt 0-7>");
    else if (!allowed(o, f))
      Serial.printf("#ERR OSR=%d con FILT=%d no permitido con HALLCONF=0xC\n", o, f);
    else {
      gain = g; res = r; osr = o; filt = f;
      configureAll();
    }
    printInfo();
  }
  else if (line == "cfg")  printInfo();
  else if (line == "scan") scan();
  else if (line == "regs") {
    for (int i = 0; i < nSens; i++) {
      command(sens[i], CMD_EX);
      for (uint8_t k = 0; k < 3; k++) {
        uint16_t v = 0;
        int st = readReg(sens[i], k, v);
        Serial.printf("#S%d reg%u = 0x%04X (status=%d)\n", i + 1, k, v, st);
      }
    }
  }
  else if (line.length()) Serial.printf("#ERR comando desconocido: '%s'\n", line.c_str());
}

void pollSerial() {
  static String buf;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { handle(buf); buf = ""; }
    else if (buf.length() < 64) buf += c;
  }
}

// ------------------------------- Main ----------------------------------------
void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(300);
  Wire.begin(21, 22, I2C_FREQ);
  Wire1.begin(23, 4, I2C_FREQ);
  Serial.println("#StrideSensor");
  scan();
}

void loop() {
  pollSerial();
  if (nSens == 0) {                                 // reintentar la búsqueda cada 2 s
    static uint32_t lastScan = 0;
    if (millis() - lastScan > 2000) { lastScan = millis(); scan(); }
    delay(10);
    return;
  }

  // Disparar todos a la vez, esperar una conversión, leer todos.
  int sm[MAX_SENS], rm[MAX_SENS];
  uint8_t buf[MAX_SENS][9];
  uint32_t t = micros();
  for (int i = 0; i < nSens; i++) sm[i] = command(sens[i], CMD_SM | ZYXT);
  delayMicroseconds(tconvUs);

  for (int i = 0; i < nSens; i++) {
    memset(buf[i], 0, 9);
    rm[i] = -1;
    if (bad(sm[i])) continue;
    uint8_t cmd = CMD_RM | ZYXT;
    for (int attempt = 0; attempt < 2; attempt++) {           // 2º intento por si DRDY llega tarde
      rm[i] = xfer(sens[i], &cmd, 1, buf[i], 9) ? buf[i][0] : -1;
      if (!bad(rm[i])) break;
      delayMicroseconds(500);
    }
    if (bad(rm[i])) command(sens[i], CMD_EX);                 // cancelar medida pendiente
  }

  // Salida: D,t, y por sensor sm,rm,T,X,Y,Z (crudos, big-endian, orden T X Y Z del datasheet)
  char line[200];
  int n = snprintf(line, sizeof(line), "D,%lu", (unsigned long)t);
  for (int i = 0; i < nSens; i++) {
    uint8_t *b = buf[i];
    n += snprintf(line + n, sizeof(line) - n, ",%d,%d,%u,%u,%u,%u", sm[i], rm[i],
                  (b[1] << 8) | b[2], (b[3] << 8) | b[4], (b[5] << 8) | b[6], (b[7] << 8) | b[8]);
  }
  line[n++] = '\n';
  Serial.write((uint8_t *)line, n);
}
