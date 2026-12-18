/*
  I2CScanner — escáner de los dos buses I2C de StrideSensor, para diagnosticar el cableado.
  Sirve para la ESP32 DevKit y para la ESP32-C3 Super Mini (mismos pines que los firmwares).

  Cada segundo recorre 0x08-0x77 en los dos buses y, por cada dirección que responde:
    - si está en 0x0C-0x1B, comprueba que sea un MLX90393 de verdad: comando EX (status) y
      lectura del registro 0x00 (RR); "MLX OK" = las dos transferencias completas y sin ERROR.
  Informa:
    - cada barrido: qué responde y qué sensor esperado falta (según python/pie_config.json);
    - en el momento: cuando una dirección APARECE o DESAPARECE (contacto intermitente);
    - cada 10 barridos: resumen con cuántas veces respondió cada dirección (p. ej. 7/10 =
      falso contacto) y, en los buses donde falta algo, el estado de SDA/SCL:
        ALTA con pull-up externo -> el cable llega al pin; revisar VDD/GND/dirección del sensor
        FLOTANDO                 -> no llega ningún cable a ese GPIO, o no hay pull-up
        en BAJO                  -> corto a GND, o algún sensor sin VDD tira la línea a GND
  Limitación: dos sensores con la MISMA dirección en un bus (A0/A1 iguales) responden como uno
  solo. Si falta un sensor y no aparece ninguna dirección extra, revisar también sus A0/A1.

  Salida a 921600 baud, todas las líneas empiezan por '#': se ven en "Mensajes" de los visores
  (python/viewer.py, la web) o con  pio device monitor -d firmware/I2CScanner
  Comandos (terminados en '\n'):  r = reiniciar estadísticas · l = estado de las líneas ahora ·
                                  i2c <khz> = reloj (100-400)
  Para volver a medir, cargar otra vez StrideSensor / StrideSensorWiFi / StrideSensorC3.
*/

#include <Wire.h>
#include <stdarg.h>

#if CONFIG_IDF_TARGET_ESP32C3
const char *BOARD = "ESP32-C3";
const uint8_t PINS[2][2] = { {4, 3}, {6, 7} };        // {SDA, SCL}, como firmware/StrideSensorC3
#else
const char *BOARD = "ESP32";
const uint8_t PINS[2][2] = { {21, 22}, {23, 4} };     // como firmware/StrideSensor(WiFi)
#endif

struct Expected { uint8_t bus, addr; const char *name; };
const Expected EXPECTED[] = { {0, 0x0C, "hallux"}, {0, 0x0D, "metatarso izq"}, {0, 0x0E, "metatarso der"},
                              {1, 0x0C, "talon"},  {1, 0x0F, "mediopie"} };
const int N_EXP = sizeof(EXPECTED) / sizeof(EXPECTED[0]);

uint32_t i2cHz = 100000, nScans = 0;
uint16_t acks[2][128], mlxOk[2][128];      // veces que respondió / que respondió como MLX90393
bool prevSeen[2][128];

const char *expectedName(uint8_t bus, uint8_t a) {
  for (int i = 0; i < N_EXP; i++) if (EXPECTED[i].bus == bus && EXPECTED[i].addr == a) return EXPECTED[i].name;
  return nullptr;
}

// añade texto a buf sin pasarse nunca de size (n = largo actual)
void addf(char *buf, size_t size, int &n, const char *fmt, ...) {
  if (n >= (int)size - 1) return;
  va_list ap; va_start(ap, fmt);
  int k = vsnprintf(buf + n, size - n, fmt, ap);
  va_end(ap);
  n = min((int)size - 1, n + max(k, 0));
}

void busBegin(uint8_t b) {                  // un solo controlador: se cambia de pines en cada bus
  Wire.end();
  Wire.begin(PINS[b][0], PINS[b][1], i2cHz);
  Wire.setTimeOut(5);
}

bool ping(uint8_t a) {
  Wire.beginTransmission(a);
  return Wire.endTransmission() == 0;
}

bool xfer(uint8_t a, const uint8_t *tx, uint8_t len, uint8_t *rx, uint8_t rlen) {
  Wire.beginTransmission(a);
  Wire.write(tx, len);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)a, (int)rlen) != rlen) return false;
  for (uint8_t i = 0; i < rlen; i++) rx[i] = Wire.read();
  return true;
}

// EX + RR del registro 0x00. Devuelve true si contesta como un MLX90393 (sin bit ERROR).
bool mlxCheck(uint8_t a, int &st, int &reg0) {
  uint8_t ex = 0x80, rr[2] = {0x50, 0x00 << 2}, rx[3];
  st = reg0 = -1;
  if (!xfer(a, &ex, 1, rx, 1)) return false;
  st = rx[0];
  if (!xfer(a, rr, 2, rx, 3)) return false;
  reg0 = (rx[1] << 8) | rx[2];
  return !(st & 0x10) && !(rx[0] & 0x10);
}

const char *lineState(uint8_t pin) {
  pinMode(pin, INPUT_PULLDOWN); delayMicroseconds(200); int d = digitalRead(pin);
  pinMode(pin, INPUT_PULLUP);   delayMicroseconds(200); int u = digitalRead(pin);
  if (d && u)   return "ALTA con pull-up externo (cable conectado)";
  if (!d && !u) return "en BAJO (corto a GND, o sensores sin VDD que la tiran a GND)";
  if (u)        return "FLOTANDO (no llega ningun cable a este pin, o no hay pull-up)";
  return "inestable";
}

void lineReport(uint8_t b) {
  Wire.end();
  const char *sda = lineState(PINS[b][0]), *scl = lineState(PINS[b][1]);
  Serial.printf("#  bus%u lineas: SDA GPIO%u %s; SCL GPIO%u %s\n", b, PINS[b][0], sda, PINS[b][1], scl);
}

void resetStats() {
  nScans = 0;
  memset(acks, 0, sizeof(acks)); memset(mlxOk, 0, sizeof(mlxOk)); memset(prevSeen, 0, sizeof(prevSeen));
}

void scanOnce() {
  nScans++;
  bool missing[2] = {false, false};
  for (uint8_t b = 0; b < 2; b++) {
    busBegin(b);
    char line[400];
    int n = 0;
    addf(line, sizeof(line), n, "#scan %lu bus%u (SDA %u, SCL %u):", (unsigned long)nScans, b, PINS[b][0], PINS[b][1]);
    int found = 0;
    for (uint8_t a = 0x08; a <= 0x77; a++) {
      bool seen = ping(a);
      if (seen) {
        acks[b][a]++; found++;
        const char *nm = expectedName(b, a);
        int st, reg0;
        bool isMlx = a >= 0x0C && a <= 0x1B && mlxCheck(a, st, reg0);
        if (isMlx) mlxOk[b][a]++;
        if (found <= 12) addf(line, sizeof(line), n, " 0x%02X%s%s%s", a, nm ? " " : "", nm ? nm : "",
                      isMlx ? "" : (a >= 0x0C && a <= 0x1B ? " (responde pero NO como MLX)" : " (no es MLX)"));
      }
      if (nScans > 1 && seen != prevSeen[b][a]) {
        const char *nm = expectedName(b, a);
        Serial.printf("#!! bus%u 0x%02X%s%s %s\n", b, a, nm ? " " : "", nm ? nm : "", seen ? "APARECE" : "DESAPARECE");
      }
      prevSeen[b][a] = seen;
    }
    if (!found) addf(line, sizeof(line), n, " NADA responde");
    if (found > 12) addf(line, sizeof(line), n, " ... %d direcciones responden: SDA en BAJO o bus en corto (ver lineas)", found);
    for (int i = 0; i < N_EXP; i++)
      if (EXPECTED[i].bus == b && !prevSeen[b][EXPECTED[i].addr]) {
        addf(line, sizeof(line), n, " | FALTA 0x%02X %s", EXPECTED[i].addr, EXPECTED[i].name);
        missing[b] = true;
      }
    Serial.println(line);
    if (found > 12) missing[b] = true;
  }
  if (nScans % 10 == 0) {                   // resumen
    Serial.printf("#--- resumen de %lu barridos a %lu kHz (%s) ---\n", (unsigned long)nScans, (unsigned long)(i2cHz / 1000), BOARD);
    for (uint8_t b = 0; b < 2; b++) {
      for (int i = 0; i < N_EXP; i++) if (EXPECTED[i].bus == b) {
        uint8_t a = EXPECTED[i].addr;
        const char *v = acks[b][a] == nScans ? (mlxOk[b][a] == nScans ? "OK" : "responde, pero a veces no como MLX")
                      : acks[b][a] == 0 ? "NUNCA responde" : "INTERMITENTE (falso contacto)";
        Serial.printf("#  bus%u 0x%02X %-14s %3u/%lu  MLX %3u/%lu  %s\n", b, a, EXPECTED[i].name,
                      acks[b][a], (unsigned long)nScans, mlxOk[b][a], (unsigned long)nScans, v);
      }
      for (uint8_t a = 0x08; a <= 0x77; a++)
        if (acks[b][a] && !expectedName(b, a))
          Serial.printf("#  bus%u 0x%02X %-14s %3u/%lu  (no esperada: otra direccion A0/A1 u otro chip)\n",
                        b, a, "?", acks[b][a], (unsigned long)nScans);
      if (missing[b]) lineReport(b);
    }
  }
}

void pollSerial() {
  static String buf;
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n' && c != '\r') { if (buf.length() < 40) buf += c; continue; }
    buf.trim();
    int khz;
    if (buf == "r") { resetStats(); Serial.println("#estadisticas reiniciadas"); }
    else if (buf == "l") { lineReport(0); lineReport(1); }
    else if (sscanf(buf.c_str(), "i2c %d", &khz) == 1 && khz >= 10 && khz <= 400) {
      i2cHz = khz * 1000UL; resetStats(); Serial.printf("#reloj I2C %d kHz\n", khz);
    } else if (buf.length()) Serial.printf("#comandos: r (reiniciar), l (lineas), i2c <khz>; recibido '%s'\n", buf.c_str());
    buf = "";
  }
}

void setup() {
  Serial.begin(921600);
  delay(300);
  Serial.printf("#I2CScanner (%s): bus0 SDA %u SCL %u, bus1 SDA %u SCL %u, %lu kHz\n", BOARD,
                PINS[0][0], PINS[0][1], PINS[1][0], PINS[1][1], (unsigned long)(i2cHz / 1000));
  Serial.println("#comandos: r (reiniciar estadisticas), l (estado de las lineas), i2c <khz>");
  resetStats();
  lineReport(0); lineReport(1);
}

void loop() {
  static uint32_t last = 0;
  pollSerial();
  if (millis() - last >= 1000) { last = millis(); scanOnce(); }
}
