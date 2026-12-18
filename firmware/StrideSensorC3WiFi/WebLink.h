/*
  WebLink.h — salida por Serial + WiFi (página web y WebSocket) sin librerías externas.
  Mismo archivo en firmware/StrideSensorWiFi y firmware/StrideSensorC3WiFi: si cambias uno, copia al otro.

  - Out es un Print: Out.printf(...) / Out.write(...) va al Serial y, si hay un navegador
    conectado, al WebSocket. Solo se envían líneas completas, agrupadas cada FLUSH_MS.
  - Puerto 80:  GET /<archivo>  -> página de web/ (embebida en web_files.h, en gzip)
                GET /ws          -> WebSocket: ESP32 -> navegador las mismas líneas S/C/D/#,
                                    navegador -> ESP32 los mismos comandos que por serial.
  - Un solo navegador a la vez en el WebSocket (uno nuevo reemplaza al anterior).
  - Si el navegador no lee a tiempo, se descartan lotes enteros (nunca medias líneas).
  - Cada segundo, solo por WebSocket (no por serial), una línea de estadísticas del enlace:
        W,<ms>,<D hechas>,<D enviadas>,<D descartadas>,<bytes enviados>,<rssi dBm>,<chip>
    contadores acumulados desde que se conectó el navegador; la página calcula los Hz con las diferencias.
  - Todo corre en loop() (link.poll), sin tareas aparte: no hay problemas de concurrencia.
*/
#pragma once
#include <WiFi.h>
#include <ESPmDNS.h>
#include <esp_wifi.h>
#include <lwip/sockets.h>
#include <SHA1Builder.h>
#include <base64.h>
#include "web_files.h"

#ifndef WIFI_AP_SSID
#define WIFI_AP_SSID "StrideSensor"
#endif
#ifndef WIFI_AP_PASS
#define WIFI_AP_PASS "stridesensor"        // mínimo 8 caracteres
#endif
#ifndef WIFI_STA_SSID
#define WIFI_STA_SSID ""                   // vacío = la ESP crea su propia red (192.168.4.1)
#endif
#ifndef WIFI_STA_PASS
#define WIFI_STA_PASS ""
#endif
#ifndef WIFI_HOSTNAME
#define WIFI_HOSTNAME "stridesensor"       // http://stridesensor.local (mDNS) en modo estación
#endif

class WebLink : public Print {
public:
  static const int FLUSH_MS = 30;          // cada cuánto se manda un lote al navegador
  static const int PEND_MAX = 6144;        // líneas acumuladas para el próximo lote
  static const int TX_MAX   = 12288;       // bytes en vuelo hacia el navegador
  static const int HTTP_MAX = 4;           // peticiones HTTP abiertas a la vez

  void begin() {
    WiFi.persistent(false);
    WiFi.setHostname(WIFI_HOSTNAME);
    bool sta = false;
    if (strlen(WIFI_STA_SSID)) {
      WiFi.mode(WIFI_STA);
      WiFi.begin(WIFI_STA_SSID, WIFI_STA_PASS);
      lowTxPower();
      printf("#WiFi: conectando a '%s'...\n", WIFI_STA_SSID);
      for (uint32_t t0 = millis(); millis() - t0 < 15000 && WiFi.status() != WL_CONNECTED;) delay(100);
      sta = WiFi.status() == WL_CONNECTED;
      if (!sta) printf("#WiFi: no se pudo conectar a '%s', creo mi propia red\n", WIFI_STA_SSID);
    }
    if (!sta) {
      WiFi.mode(WIFI_AP);
      WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASS);
      lowTxPower();
    }
    WiFi.setSleep(false);                  // menos latencia
    ip = sta ? WiFi.localIP() : WiFi.softAPIP();
    if (MDNS.begin(WIFI_HOSTNAME)) MDNS.addService("http", "tcp", 80);
    server.begin();
    server.setNoDelay(true);
    info();
  }

  void info() {
    if (WiFi.getMode() == WIFI_AP)
      printf("#WiFi: red '%s' clave '%s' -> abrir http://%s\n", WIFI_AP_SSID, WIFI_AP_PASS, ip.toString().c_str());
    else
      printf("#WiFi: conectado a '%s' -> abrir http://%s o http://%s.local\n", WIFI_STA_SSID,
             ip.toString().c_str(), WIFI_HOSTNAME);
  }

  // Llamar en cada vuelta de loop(). onCmd recibe cada comando que llega por el WebSocket.
  void poll(void (*onCmd)(String)) {
    acceptNew();
    for (auto &h : http) if (h.c) serveHttp(h);
    if (ws) readWs(onCmd);
    if (ws) flush();
    if (ws) sendTx();
    if (millis() - lastYield > 100) { lastYield = millis(); delay(1); }   // deja correr las tareas de WiFi
  }

  bool connected() { return (bool)ws; }

  size_t write(uint8_t c) override { return write(&c, 1); }
  size_t write(const uint8_t *buf, size_t len) override {
    Serial.write(buf, len);
    for (size_t i = 0; i < len; i++) {
      uint8_t c = buf[i];
      if (atStart) curD = c == 'D';              // ¿la línea que empieza es de datos?
      atStart = c == '\n';
      if (atStart && curD) dMade++;
      if (!ws) continue;
      if (skip) {                                // descartando hasta el final de la línea cortada
        if (c == '\n') skip = false;
        continue;
      }
      if (pendLen == PEND_MAX) {                 // lleno: fuera la línea a medias, y el resto de ella
        int end = pendLen;
        while (end > 0 && pend[end - 1] != '\n') end--;
        pendLen = end;
        if (curD) dDrop++;
        skip = c != '\n';
        continue;
      }
      pend[pendLen++] = c;
    }
    return len;
  }

private:
  struct Http { NetworkClient c; char req[512]; int n; uint32_t t0; };
  NetworkServer server{80};
  IPAddress ip;
  Http http[HTTP_MAX];
  NetworkClient wsC;
  bool ws = false, skip = false, atStart = true, curD = false;
  uint8_t rx[256]; int rxLen = 0;
  char pend[PEND_MAX]; int pendLen = 0;
  uint8_t tx[TX_MAX]; int txLen = 0, txOff = 0;
  uint32_t lastFlush = 0, lastSendOk = 0, lastYield = 0, lastStats = 0;
  uint32_t dMade = 0, dSent = 0, dDrop = 0, bytesSent = 0;   // estadísticas del enlace (línea W)

  // La ESP32-C3 Super Mini tiene una antena mala: con la potencia máxima muchas no logran conectar.
  void lowTxPower() {
#if CONFIG_IDF_TARGET_ESP32C3
    WiFi.setTxPower(WIFI_POWER_8_5dBm);
#endif
  }

  void acceptNew() {
    NetworkClient c = server.accept();
    if (!c) return;
    for (auto &h : http)
      if (!h.c) { h.c = c; h.n = 0; h.t0 = millis(); return; }
    c.stop();                              // demasiadas a la vez
  }

  // Lee la petición sin bloquear; cuando está completa responde y cierra (o pasa a WebSocket).
  void serveHttp(Http &h) {
    while (h.c.available() && h.n < (int)sizeof(h.req) - 1) h.req[h.n++] = h.c.read();
    h.req[h.n] = 0;
    if (!strstr(h.req, "\r\n\r\n")) {
      if (!h.c.connected() || millis() - h.t0 > 3000 || h.n >= (int)sizeof(h.req) - 1) h.c.stop();
      return;
    }
    char path[64] = "";
    sscanf(h.req, "GET %63s", path);
    if (char *q = strchr(path, '?')) *q = 0;
    if (!strcmp(path, "/")) strcpy(path, "/index.html");

    if (!strcmp(path, "/ws") && strcasestr(h.req, "upgrade: websocket")) upgrade(h);
    else if (!strcmp(path, "/esp")) {      // la página lo usa para saber que la sirve la ESP
      h.c.print("HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\nContent-Length: 2\r\nConnection: close\r\n\r\nok");
    } else {
      const WebFile *f = nullptr;
      for (int i = 0; i < WEB_N; i++) if (!strcmp(path, WEB_FILES[i].path)) f = &WEB_FILES[i];
      if (!f) h.c.print("HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n");
      else {
        h.c.printf("HTTP/1.1 200 OK\r\nContent-Type: %s\r\nContent-Encoding: gzip\r\nContent-Length: %u\r\n"
                   "Cache-Control: no-cache\r\nConnection: close\r\n\r\n", f->type, (unsigned)f->len);
        h.c.write(f->data, f->len);       // bloquea un momento, solo al cargar la página
      }
    }
    h.c.stop();
  }

  void upgrade(Http &h) {
    const char *k = strcasestr(h.req, "sec-websocket-key:");
    char key[80] = "";
    if (k) sscanf(k + 18, " %40s", key);
    if (!key[0]) { h.c.print("HTTP/1.1 400 Bad Request\r\nContent-Length: 0\r\n\r\n"); return; }
    strcat(key, "258EAFA5-E914-47DA-95CA-C5AB0DC85B11");
    SHA1Builder sha;
    uint8_t digest[20];
    sha.begin(); sha.add((const uint8_t *)key, strlen(key)); sha.calculate(); sha.getBytes(digest);
    String acc = base64::encode(digest, 20);
    if (ws) closeWs("#WiFi: otro navegador se conecto, cierro el anterior");
    h.c.printf("HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
               "Sec-WebSocket-Accept: %s\r\n\r\n", acc.c_str());
    wsC = h.c;
    wsC.setNoDelay(true);
    int fd = wsC.fd();
    fcntl(fd, F_SETFL, fcntl(fd, F_GETFL, 0) | O_NONBLOCK);
    ws = true; skip = false; rxLen = 0; pendLen = 0; txLen = txOff = 0;
    dMade = dSent = dDrop = bytesSent = 0; lastStats = 0;
    lastFlush = lastSendOk = millis();
    h.c = NetworkClient();                 // el socket ahora es de wsC: que serveHttp no lo cierre
    Serial.println("#WiFi: navegador conectado");
  }

  void closeWs(const char *why) {
    Serial.println(why);
    wsC.stop();
    ws = false; pendLen = 0; txLen = txOff = 0;
  }

  // Tramas del navegador (siempre enmascaradas). Texto = comandos separados por '\n'.
  void readWs(void (*onCmd)(String)) {
    int n = recv(wsC.fd(), rx + rxLen, sizeof(rx) - rxLen, MSG_DONTWAIT);
    if (n == 0 || (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK)) { closeWs("#WiFi: navegador desconectado"); return; }
    if (n > 0) rxLen += n;
    for (;;) {
      if (rxLen < 2) return;
      uint8_t op = rx[0] & 0x0F;
      size_t len = rx[1] & 0x7F, hdr = 2;
      if (len == 126) { if (rxLen < 4) return; len = (rx[2] << 8) | rx[3]; hdr = 4; }
      else if (len == 127 || !(rx[1] & 0x80)) { closeWs("#WiFi: trama no valida"); return; }
      if (hdr + 4 + len > sizeof(rx)) { closeWs("#WiFi: trama demasiado larga"); return; }
      if ((size_t)rxLen < hdr + 4 + len) return;
      uint8_t *mask = rx + hdr, *p = rx + hdr + 4;
      for (size_t i = 0; i < len; i++) p[i] ^= mask[i & 3];
      if (op == 0x8) { closeWs("#WiFi: navegador cerro la conexion"); return; }
      if (op == 0x9) sendFrame(0xA, p, len);                         // ping -> pong
      if (op == 0x1) {
        String s; s.reserve(len);
        for (size_t i = 0; i <= len; i++) {
          char c = i < len ? (char)p[i] : '\n';
          if (c == '\n' || c == '\r') { if (s.length()) onCmd(s); s = ""; }
          else s += c;
        }
        if (!ws) return;                                             // por si un comando cerró
      }
      size_t used = hdr + 4 + len;
      memmove(rx, rx + used, rxLen - used);
      rxLen -= used;
    }
  }

  // Encola una trama completa o ninguna. Devuelve false si no cabe.
  bool sendFrame(uint8_t op, const uint8_t *p, size_t len) {
    size_t hdr = len < 126 ? 2 : 4;
    if (txOff && txOff == txLen) txOff = txLen = 0;
    if (txOff > 0 && txLen + hdr + len > TX_MAX) {                   // compactar
      memmove(tx, tx + txOff, txLen - txOff); txLen -= txOff; txOff = 0;
    }
    if (txLen + hdr + len > TX_MAX) return false;
    tx[txLen++] = 0x80 | op;
    if (hdr == 2) tx[txLen++] = len;
    else { tx[txLen++] = 126; tx[txLen++] = len >> 8; tx[txLen++] = len & 0xFF; }
    memcpy(tx + txLen, p, len);
    txLen += len;
    return true;
  }

  void flush() {
    if (millis() - lastFlush < FLUSH_MS && pendLen < PEND_MAX / 2) return;
    lastFlush = millis();
    if (millis() - lastStats >= 1000) { lastStats = millis(); stats(); }
    int end = pendLen;
    while (end > 0 && pend[end - 1] != '\n') end--;                  // solo líneas completas
    if (end == 0) return;
    int nd = 0;                                                      // líneas D del lote
    for (int i = 0; i < end; i++) if (pend[i] == 'D' && (i == 0 || pend[i - 1] == '\n')) nd++;
    if (sendFrame(0x1, (uint8_t *)pend, end)) dSent += nd;
    else dDrop += nd;
    memmove(pend, pend + end, pendLen - end);
    pendLen -= end;
  }

  // Línea W: solo al navegador. Va al final de pend, tras líneas completas (pend nunca queda a medias aquí,
  // porque write() solo se llama entre líneas enteras desde loop()).
  void stats() {
    int rssi = 0;
    if (WiFi.getMode() == WIFI_AP) {
      wifi_sta_list_t list;
      if (esp_wifi_ap_get_sta_list(&list) == ESP_OK && list.num) rssi = list.sta[0].rssi;
    } else rssi = WiFi.RSSI();
    char m[120];
    int n = snprintf(m, sizeof(m), "W,%lu,%lu,%lu,%lu,%lu,%d,%s\n", (unsigned long)millis(), (unsigned long)dMade,
                     (unsigned long)dSent, (unsigned long)dDrop, (unsigned long)bytesSent, rssi, ESP.getChipModel());
    if (pendLen + n <= PEND_MAX && (pendLen == 0 || pend[pendLen - 1] == '\n')) { memcpy(pend + pendLen, m, n); pendLen += n; }
  }

  void sendTx() {
    if (txOff == txLen) { lastSendOk = millis(); return; }
    int n = send(wsC.fd(), tx + txOff, txLen - txOff, MSG_DONTWAIT);
    if (n > 0) { txOff += n; bytesSent += n; lastSendOk = millis(); }
    else if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK) closeWs("#WiFi: error al enviar, navegador desconectado");
    else if (millis() - lastSendOk > 5000) closeWs("#WiFi: el navegador no lee hace 5 s, cierro");
  }
};

WebLink Out;
