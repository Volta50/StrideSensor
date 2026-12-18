/*
  StrideSensorC3WiFi.ino — ESP32-C3 Super Mini + 1 a 5 MLX90393 (dos buses I2C por software), con WiFi
  -----------------------------------------------------------------------------------------------------

  VERSIÓN WiFi: igual que firmware/StrideSensorC3, y además crea una red WiFi y sirve la página
  web (web/) desde la propia ESP. Conectarse a la red 'StrideSensorC3' (clave 'stridesensor') y abrir
  http://192.168.4.1 en el teléfono. Los datos y comandos van por WebSocket (ws://<ip>/ws) con el
  mismo protocolo; el serial sigue funcionando igual. Red, clave y modo estación: WIFI_* en WebLink.h
  (o definirlos antes del #include). La página se embebe en web_files.h: tras cambiar web/ ejecutar
  python firmware/web_embed.py (PlatformIO lo hace solo).

  Misma idea y mismo protocolo serial que firmware/StrideSensor: configura los sensores,
  mide y envía los valores CRUDOS con sus status bytes. La conversión a mT y la
  interpretación de errores se hace en el PC (python/viewer.py).

  La C3 tiene un solo controlador I2C, así que los dos buses se manejan por software
  (bit-banging en modo open-drain). Los dos buses no se usan a la vez: se recorren uno tras otro.

  Conexiones (ESP32-C3 Super Mini). Todos los sensores: VDD y CS -> 3V3, GND -> GND.
      Bus 0: SDA GPIO4, SCL GPIO3   hallux 0x0C, metatarso izq 0x0D, metatarso der 0x0E
      Bus 1: SDA GPIO6, SCL GPIO7   talón 0x0C, mediopié 0x0F
      (posiciones y colores en python/pie_config.json, por <bus>:<addr>)
  Evitar GPIO2/8/9 (arranque; 8 = LED, 9 = BOOT) y GPIO20/21 (UART0).
  Pull-ups externos de 2.2-4.7k en SDA y SCL de cada bus (los internos de ~45k no bastan).
  Se buscan sensores en 0x0C-0x1B en ambos buses (máx. 5 en total). Los sensores de un mismo
  bus necesitan direcciones distintas (A0/A1 -> 4 direcciones por variante).

  Serial por USB nativo (USB-CDC), funciona con USB CDC On Boot en Enabled o Disabled.
  Líneas terminadas en '\n'.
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
    i2c <khz>   reloj I2C nominal de ambos buses (10-400); 400 solo con pull-ups externos

  Si un bus deja de responder RECOVERY_FAILS ciclos seguidos se libera (9 pulsos de SCL + STOP)
  y se reconfiguran sus sensores. Se informa con '#bus<n>: recuperado'.
*/

#include <driver/gpio.h>
#include <esp_cpu.h>

// La Super Mini no tiene conversor USB-UART: todo va por el USB nativo (HWCDC).
// Con "USB CDC On Boot: Disabled" Serial apuntaría a UART0 (GPIO20/21), así que se redirige.
#if !ARDUINO_USB_CDC_ON_BOOT
#include <HWCDC.h>
HWCDC usbSerial;
#undef Serial
#define Serial usbSerial
#endif

#define WIFI_AP_SSID "StrideSensorC3"
#include "WebLink.h"                // Out: Serial + WiFi (después de redirigir Serial)

#define I2C_FREQ       100000   // por defecto; 400 kHz (comando 'i2c 400') necesita pull-ups externos
#define I2C_STRETCH_US 1000     // máximo que se espera a que SCL suba (clock stretching / bus en corto)
#define RECOVERY_FAILS 3        // ciclos seguidos sin respuesta antes de liberar el bus (máx. 1 vez/s)
#define MAX_SENS       5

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

struct Bus { gpio_num_t sda, scl; uint8_t fails; uint32_t lastRec; };
Bus buses[2] = { {GPIO_NUM_4, GPIO_NUM_3, 0, 0}, {GPIO_NUM_6, GPIO_NUM_7, 0, 0} };

struct Sensor { uint8_t busId; uint8_t addr; };
Sensor sens[MAX_SENS];
int nSens = 0;

uint8_t gain = 0, res = 2, osr = 0, filt = 2;   // máximo rango, lo más rápido permitido
uint32_t tconvUs = 0;

// --------------------------- I2C por software --------------------------------
// Open-drain: nivel 1 = soltar la línea (la sube el pull-up), 0 = forzarla a GND.
// Las interrupciones solo alargan el bit: el maestro manda en SCL y el I2C no tiene tiempo mínimo.
uint32_t halfCycles;                               // ciclos de CPU por medio periodo de SCL

void setFreq(uint32_t hz) { halfCycles = F_CPU / (2 * hz); }

inline void halfBit() {
  uint32_t t0 = esp_cpu_get_cycle_count();
  while (esp_cpu_get_cycle_count() - t0 < halfCycles) {}
}

inline void sdaSet(Bus &b, int v) { gpio_set_level(b.sda, v); }
inline int  sdaGet(Bus &b)        { return gpio_get_level(b.sda); }

// Suelta SCL y espera a que suba de verdad (pull-up lento o esclavo estirando el reloj).
bool sclHigh(Bus &b) {
  gpio_set_level(b.scl, 1);
  uint32_t t0 = micros();
  while (!gpio_get_level(b.scl))
    if (micros() - t0 > I2C_STRETCH_US) return false;
  return true;
}
inline void sclLow(Bus &b) { gpio_set_level(b.scl, 0); }

void beginBus(Bus &b) {
  gpio_config_t io = {};
  io.pin_bit_mask = (1ULL << b.sda) | (1ULL << b.scl);
  io.mode = GPIO_MODE_INPUT_OUTPUT_OD;
  io.pull_up_en = GPIO_PULLUP_ENABLE;              // ayuda, pero no sustituye a los externos
  gpio_config(&io);
  gpio_set_level(b.sda, 1);
  gpio_set_level(b.scl, 1);
}

// START (o START repetido si SCL está bajo): SDA baja con SCL alto.
bool start(Bus &b) {
  sdaSet(b, 1); halfBit();
  if (!sclHigh(b) || !sdaGet(b)) return false;     // alguien sujeta el bus
  halfBit();
  sdaSet(b, 0); halfBit();
  sclLow(b);
  return true;
}

void stop(Bus &b) {
  sdaSet(b, 0); halfBit();
  sclHigh(b);   halfBit();
  sdaSet(b, 1); halfBit();
}

// Devuelve true si el esclavo responde ACK.
bool writeByte(Bus &b, uint8_t v) {
  for (int i = 7; i >= 0; i--) {
    sdaSet(b, (v >> i) & 1); halfBit();
    if (!sclHigh(b)) return false;
    halfBit();
    sclLow(b);
  }
  sdaSet(b, 1); halfBit();                          // soltar SDA para el ACK
  if (!sclHigh(b)) return false;
  bool ack = !sdaGet(b);
  halfBit();
  sclLow(b);
  return ack;
}

bool readByte(Bus &b, uint8_t &v, bool ack) {
  v = 0;
  sdaSet(b, 1);
  for (int i = 0; i < 8; i++) {
    halfBit();
    if (!sclHigh(b)) return false;
    v = (v << 1) | sdaGet(b);
    halfBit();
    sclLow(b);
  }
  sdaSet(b, ack ? 0 : 1); halfBit();
  if (!sclHigh(b)) return false;
  halfBit();
  sclLow(b);
  sdaSet(b, 1);
  return true;
}

// Envía tx y, si rlen > 0, lee rlen bytes tras un START repetido (el primero es el status).
// Devuelve false si no hay respuesta.
bool xfer(Sensor &s, const uint8_t *tx, uint8_t len, uint8_t *rx, uint8_t rlen) {
  Bus &b = buses[s.busId];
  bool ok = start(b) && writeByte(b, s.addr << 1);
  for (uint8_t i = 0; ok && i < len; i++) ok = writeByte(b, tx[i]);
  if (ok && rlen) {
    ok = start(b) && writeByte(b, (s.addr << 1) | 1);
    for (uint8_t i = 0; ok && i < rlen; i++) ok = readByte(b, rx[i], i < rlen - 1);
  }
  stop(b);
  return ok;
}

bool probe(Bus &b, uint8_t addr) {
  bool ok = start(b) && writeByte(b, addr << 1);
  stop(b);
  return ok;
}

// Libera un esclavo que se quedó a mitad de byte sujetando SDA: pulsos de SCL hasta que
// suelte SDA (máx. 9) y luego un STOP.
void recoverBus(Bus &b) {
  beginBus(b);
  halfBit();
  for (int i = 0; i < 9 && !sdaGet(b); i++) {
    sclLow(b); halfBit();
    sclHigh(b); halfBit();
  }
  sclLow(b); halfBit();
  stop(b);
}

// ------------------------- Comandos del MLX90393 -----------------------------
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
// Informa todo lo que responde en el bus (0x08-0x77) para poder diagnosticar el cableado,
// y registra como sensor lo que esté en 0x0C-0x1B y acepte el comando EX.
void scanBus(uint8_t busId) {
  Bus &b = buses[busId];
  int acks = 0;
  for (uint8_t a = 0x08; a <= 0x77; a++) {
    if (!probe(b, a)) continue;
    acks++;
    if (a < 0x0C || a > 0x1B || nSens >= MAX_SENS) {
      Out.printf("#bus%u: 0x%02X responde (no es MLX90393 o ya hay %d)\n", busId, a, MAX_SENS);
      continue;
    }
    Sensor &s = sens[nSens];
    s.busId = busId; s.addr = a;
    int st = command(s, CMD_EX);
    if (bad(st)) {
      Out.printf("#bus%u: 0x%02X responde pero EX devuelve status=%d\n", busId, a, st);
      continue;
    }
    Out.printf("#bus%u: MLX90393 en 0x%02X\n", busId, a);
    uint8_t rt = CMD_RT;                            // reset: no devuelve status
    xfer(s, &rt, 1, nullptr, 0);
    nSens++;
  }
  if (acks == 0) Out.printf("#bus%u: ningun dispositivo responde\n", busId);
}

void printInfo() {
  Out.printf("S,%d", nSens);
  for (int i = 0; i < nSens; i++) Out.printf(",%u:%02X", sens[i].busId, sens[i].addr);
  Out.printf("\nC,%u,%u,%u,%u,%lu\n", gain, res, osr, filt, (unsigned long)tconvUs);
}

void scan() {
  nSens = 0;
  scanBus(0);
  scanBus(1);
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
      setFreq((uint32_t)g * 1000);
      Out.printf("#I2C a %d kHz (nominal)\n", g);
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
  Serial.begin(921600);                             // USB-CDC: la velocidad no importa
  Serial.setTxTimeoutMs(0);                         // sin PC conectado no se bloquea al escribir
  delay(300);
  setFreq(I2C_FREQ);
  for (auto &b : buses) beginBus(b);
  Out.println("#StrideSensorC3WiFi");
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

  // Disparar todos, esperar una conversión, leer todos.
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
