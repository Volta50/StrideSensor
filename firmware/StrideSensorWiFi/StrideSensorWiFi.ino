/*
  StrideSensorWiFi.ino — ESP32 + 1 a 5 MLX90393 por I2C, con WiFi
  ----------------------------------------------------------------

  VERSIÓN WiFi: igual que firmware/StrideSensor, y además crea una red WiFi y sirve la página
  web (web/) desde la propia ESP. Conectarse a la red 'StrideSensor' (clave 'stridesensor') y abrir
  http://192.168.4.1 en el teléfono. Los datos y comandos van por WebSocket (ws://<ip>/ws) con el
  mismo protocolo; el serial sigue funcionando igual. Red, clave y modo estación: WIFI_* en WebLink.h
  (o definirlos antes del #include). La página se embebe en web_files.h: tras cambiar web/ ejecutar
  python firmware/web_embed.py (PlatformIO lo hace solo).

  El firmware solo hace lo mínimo: configura los sensores, mide y envía los
  valores CRUDOS junto con los status bytes. Toda la conversión a mT, la
  detección de saturación y la interpretación de errores se hace en el PC
  (python/viewer.py). Así ninguna lectura se descarta en silencio.

  Conexiones (ESP32 DevKit). Todos los sensores: VDD y CS -> 3V3, GND -> GND.
      Bus 0 (Wire) : SDA GPIO21, SCL GPIO22   hallux 0x0C, metatarso izq 0x0D, metatarso der 0x0E
      Bus 1 (Wire1): SDA GPIO23, SCL GPIO4    talón 0x0C, mediopié 0x0F
      (mismo reparto que firmware/StrideSensorC3; posiciones y colores en python/pie_config.json,
       por <bus>:<addr>)
  Se buscan sensores en 0x0C-0x1B en ambos buses (máx. 5 en total). Dos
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
    i2c <khz>   cambia el reloj I2C de ambos buses (100-400); 400 solo con pull-ups externos

  Si un bus deja de responder RECOVERY_FAILS ciclos seguidos se libera (9 pulsos de SCL + STOP),
  se reinicia el controlador y se reconfiguran sus sensores. Se informa con '#bus<n>: recuperado'.
*/

#include <Wire.h>
#include "WebLink.h"                // Out: Serial + WiFi

#define SERIAL_BAUD 921600
#define I2C_FREQ    100000   // por defecto; 400 kHz (comando 'i2c 400') necesita pull-ups externos de 2.2-4.7k
#define I2C_TIMEOUT_MS 5     // un bus colgado no bloquea el loop más de esto
#define RECOVERY_FAILS 3     // ciclos seguidos sin respuesta antes de liberar el bus (máx. 1 vez/s)
#define MAX_SENS    5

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

struct Bus { TwoWire *wire; uint8_t sda, scl; uint8_t fails; uint32_t lastRec; };
Bus buses[2] = { {&Wire, 21, 22, 0, 0}, {&Wire1, 23, 4, 0, 0} };
uint32_t i2cFreq = I2C_FREQ;

struct Sensor { TwoWire *bus; uint8_t busId; uint8_t addr; };
Sensor sens[MAX_SENS];
int nSens = 0;

void beginBus(Bus &b) {
  b.wire->begin(b.sda, b.scl, i2cFreq);
  b.wire->setTimeOut(I2C_TIMEOUT_MS);
}

// Libera un esclavo que se quedó a mitad de byte sujetando SDA: pulsos de SCL hasta que
// suelte SDA (máx. 9) y luego un STOP manual. Después se reinicia el controlador.
void recoverBus(Bus &b) {
  b.wire->end();
  pinMode(b.sda, INPUT_PULLUP);
  pinMode(b.scl, OUTPUT_OPEN_DRAIN);
  digitalWrite(b.scl, HIGH);
  delayMicroseconds(5);
  for (int i = 0; i < 9 && digitalRead(b.sda) == LOW; i++) {
    digitalWrite(b.scl, LOW);  delayMicroseconds(5);
    digitalWrite(b.scl, HIGH); delayMicroseconds(5);
  }
  pinMode(b.sda, OUTPUT_OPEN_DRAIN);                 // STOP: SDA sube con SCL alto
  digitalWrite(b.sda, LOW);  delayMicroseconds(5);
  digitalWrite(b.sda, HIGH); delayMicroseconds(5);
  beginBus(b);
}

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
    if (bad(st)) { Out.printf("#ERR S%d RR reg%u status=%d\n", i + 1, k, st); return false; }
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
    if (bad(st)) { Out.printf("#ERR S%d WR reg%u status=%d\n", i + 1, k, st); return false; }
    st = readReg(s, k, back);
    if (bad(st) || back != r[k]) {
      Out.printf("#ERR S%d verificacion reg%u: escrito 0x%04X leido 0x%04X status=%d\n",
                    i + 1, k, r[k], back, st);
      return false;
    }
  }
  return true;
}

void configureAll() {
  tconvUs = computeTconv();
  for (int i = 0; i < nSens; i++)
    if (configure(i)) Out.printf("#S%d configurado\n", i + 1);
}

// ------------------------------- Detección -----------------------------------
// Si nada responde en un bus: estado de SDA y SCL leídos con el pull-down y con el pull-up internos
// (~45 kΩ). Un pull-up externo (el del breakout o uno de 2.2-10k) gana al pull-down interno.
const char *lineState(uint8_t pin) {
  pinMode(pin, INPUT_PULLDOWN); delayMicroseconds(200); int d = digitalRead(pin);
  pinMode(pin, INPUT_PULLUP);   delayMicroseconds(200); int u = digitalRead(pin);
  if (d && u)   return "ALTA con pull-up externo (cable conectado)";
  if (!d && !u) return "en BAJO (corto a GND, o sensores sin VDD que la tiran a GND)";
  if (u)        return "FLOTANDO (no llega ningun cable a este pin, o no hay pull-up)";
  return "inestable";
}
void lineReport(uint8_t busId) {
  Bus &b = buses[busId];
  b.wire->end();
  const char *sda = lineState(b.sda), *scl = lineState(b.scl);
  Out.printf("#bus%u: SDA GPIO%u %s; SCL GPIO%u %s\n", busId, b.sda, sda, b.scl, scl);
  beginBus(b);
}

// Informa todo lo que responde en el bus (0x08-0x77) para poder diagnosticar el cableado,
// y registra como sensor lo que esté en 0x0C-0x1B y acepte el comando EX.
void scanBus(TwoWire &bus, uint8_t busId) {
  int acks = 0;
  for (uint8_t a = 0x08; a <= 0x77; a++) {
    bus.beginTransmission(a);
    if (bus.endTransmission() != 0) continue;
    acks++;
    if (a < 0x0C || a > 0x1B || nSens >= MAX_SENS) {
      Out.printf("#bus%u: 0x%02X responde (no es MLX90393 o ya hay %d)\n", busId, a, MAX_SENS);
      continue;
    }
    Sensor &s = sens[nSens];
    s.bus = &bus; s.busId = busId; s.addr = a;
    int st = command(s, CMD_EX);
    if (bad(st)) {
      Out.printf("#bus%u: 0x%02X responde pero EX devuelve status=%d\n", busId, a, st);
      continue;
    }
    Out.printf("#bus%u: MLX90393 en 0x%02X\n", busId, a);
    uint8_t rt = CMD_RT;                            // reset: no devuelve status
    bus.beginTransmission(a); bus.write(rt); bus.endTransmission();
    nSens++;
  }
  if (acks == 0) {
    Out.printf("#bus%u: ningun dispositivo responde\n", busId);
    lineReport(busId);
  }
}

void printInfo() {
  Out.printf("S,%d", nSens);
  for (int i = 0; i < nSens; i++) Out.printf(",%u:%02X", sens[i].busId, sens[i].addr);
  Out.printf("\nC,%u,%u,%u,%u,%lu\n", gain, res, osr, filt, (unsigned long)tconvUs);
}

void scan() {
  nSens = 0;
  scanBus(*buses[0].wire, 0);
  scanBus(*buses[1].wire, 1);
  delay(5);                                         // tras RT
  if (nSens == 0) Out.println("#ERR ningun MLX90393 encontrado (0x0C-0x1B en ambos buses)");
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
      Out.println("#ERR uso: set <gain 0-7> <res 0-3> <osr 0-3> <filt 0-7>");
    else if (!allowed(o, f))
      Out.printf("#ERR OSR=%d con FILT=%d no permitido con HALLCONF=0xC\n", o, f);
    else {
      gain = g; res = r; osr = o; filt = f;
      configureAll();
    }
    printInfo();
  }
  else if (sscanf(line.c_str(), "i2c %d", &g) == 1) {
    if (g < 10 || g > 400) Out.println("#ERR uso: i2c <khz 10-400>");
    else {
      i2cFreq = (uint32_t)g * 1000;
      for (auto &b : buses) b.wire->setClock(i2cFreq);
      Out.printf("#I2C a %d kHz\n", g);
    }
  }
  else if (line == "cfg")  printInfo();
  else if (line == "scan") scan();
  else if (line == "regs") {
    for (int i = 0; i < nSens; i++) {
      command(sens[i], CMD_EX);
      for (uint8_t k = 0; k < 3; k++) {
        uint16_t v = 0;
        int st = readReg(sens[i], k, v);
        Out.printf("#S%d reg%u = 0x%04X (status=%d)\n", i + 1, k, v, st);
      }
    }
  }
  else if (line.length()) Out.printf("#ERR comando desconocido: '%s'\n", line.c_str());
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
  Serial.setTxBufferSize(1024);                     // una línea D no bloquea el loop
  Serial.begin(SERIAL_BAUD);
  delay(300);
  for (auto &b : buses) beginBus(b);
  Out.println("#StrideSensorWiFi");
  Out.begin();
  scan();
}

void loop() {
  pollSerial();
  Out.poll(handle);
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
  char line[240];
  int n = snprintf(line, sizeof(line), "D,%lu", (unsigned long)t);
  for (int i = 0; i < nSens; i++) {
    uint8_t *b = buf[i];
    n += snprintf(line + n, sizeof(line) - n, ",%d,%d,%u,%u,%u,%u", sm[i], rm[i],
                  (b[1] << 8) | b[2], (b[3] << 8) | b[4], (b[5] << 8) | b[6], (b[7] << 8) | b[8]);
  }
  line[n++] = '\n';
  Out.write((uint8_t *)line, n);

  // Bus sin respuesta I2C (-1, no status de error) varios ciclos seguidos -> liberarlo.
  bool dead[2] = {false, false};
  for (int i = 0; i < nSens; i++)
    if (sm[i] < 0 || rm[i] < 0) dead[sens[i].busId] = true;
  for (uint8_t k = 0; k < 2; k++) {
    Bus &b = buses[k];
    b.fails = dead[k] ? b.fails + 1 : 0;
    if (b.fails < RECOVERY_FAILS || millis() - b.lastRec < 1000) continue;   // máx. 1 por segundo
    b.fails = 0;
    b.lastRec = millis();
    recoverBus(b);
    for (int i = 0; i < nSens; i++)
      if (sens[i].busId == k) configure(i);
    Out.printf("#bus%u: recuperado\n", k);
  }
}
