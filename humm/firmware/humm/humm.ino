// HUMM firmware: KAlintech Wi-Fi sensing on an ESP32 (tested target: ESP32-WROVER-32, Arduino core 2.x/3.x).
//
// What it does:
//   1. joins your Wi-Fi (put the name/password in humm_secrets.h, never commit that file)
//   2. pings your router 100 times a second, so the router keeps replying
//   3. for every reply, the radio hands us CSI: amplitude+phase on 64 Wi-Fi subcarriers
//   4. streams each one to the PC over USB at 921600 baud, framed like OCELLUS:
//        A5 5A | type | len u16 | payload | crc8 (poly 0x07)
//      type 1 CSI    : u32 t_us, i8 rssi, i8 noise, u8 n, n x i8 (imag, real pairs)
//      type 3 STATUS : u16 csi/s, u16 ping replies/s, i8 rssi, u8 channel, u8 connected   (1 Hz)
//      type 5 TEXT   : ascii message
//   Serial commands (end with newline): "rate <hz>"  ping rate 10..200, default 100
//
// Only certified radio is used (the ESP32 itself), at normal Wi-Fi power: nothing here transmits
// anything a phone doesn't.
#include <WiFi.h>
#include "esp_wifi.h"
#include "ping/ping_sock.h"
#include "lwip/ip_addr.h"
#include "humm_secrets.h"        // #define WIFI_SSID "..."  #define WIFI_PASS "..."  (copy humm_secrets.example.h)

#define BAUD 921600
#define CSI_MAX 128

struct CsiFrame { uint32_t t_us; int8_t rssi; int8_t noise; uint8_t len; int8_t data[CSI_MAX]; };

static QueueHandle_t q;
static uint8_t bssid[6];
static volatile uint16_t csi_count = 0, ping_count = 0;
static esp_ping_handle_t ping = nullptr;
static uint16_t ping_hz = 100;

// ---------------------------------------------------------------- framing
static uint8_t crc8(const uint8_t *d, size_t n, uint8_t c = 0) {
  while (n--) { c ^= *d++; for (int i = 0; i < 8; i++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1); }
  return c;
}
static void sendPacket(uint8_t type, const uint8_t *p, uint16_t n) {
  uint8_t head[5] = {0xA5, 0x5A, type, (uint8_t)(n & 0xFF), (uint8_t)(n >> 8)};
  uint8_t c = crc8(head + 2, 3);
  c = crc8(p, n, c);
  Serial.write(head, 5); Serial.write(p, n); Serial.write(&c, 1);
}
static void sendText(const char *s) { sendPacket(5, (const uint8_t *)s, strlen(s)); }

// ---------------------------------------------------------------- CSI callback (Wi-Fi task: keep it short)
static void csiCb(void *ctx, wifi_csi_info_t *info) {
  if (!info || !info->buf || memcmp(info->mac, bssid, 6) != 0) return;     // only the router's replies
  CsiFrame f;
  f.t_us = (uint32_t)info->rx_ctrl.timestamp;
  f.rssi = info->rx_ctrl.rssi;
  f.noise = info->rx_ctrl.noise_floor;
  f.len = info->len > CSI_MAX ? CSI_MAX : info->len;
  memcpy(f.data, info->buf, f.len);
  csi_count++;
  xQueueSend(q, &f, 0);                                                     // drop if the PC can't keep up
}

static void onPingOk(esp_ping_handle_t h, void *args) { ping_count++; }

static void startPing() {
  if (ping) { esp_ping_stop(ping); esp_ping_delete_session(ping); ping = nullptr; }
  IPAddress gw = WiFi.gatewayIP();
  esp_ping_config_t cfg = ESP_PING_DEFAULT_CONFIG();
  IP_ADDR4(&cfg.target_addr, gw[0], gw[1], gw[2], gw[3]);
  cfg.count = ESP_PING_COUNT_INFINITE;
  cfg.interval_ms = 1000 / ping_hz;
  cfg.timeout_ms = 1000;
  cfg.data_size = 1;
  cfg.task_stack_size = 3072;
  esp_ping_callbacks_t cbs = {};
  cbs.on_ping_success = onPingOk;
  esp_ping_new_session(&cfg, &cbs, &ping);
  esp_ping_start(ping);
}

static void connectWifi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);                         // power saving would skip packets
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED) {
    delay(250);
    if (millis() - t0 > 20000) { sendText("wifi: still trying, check humm_secrets.h"); t0 = millis(); }
  }
  memcpy(bssid, WiFi.BSSID(), 6);
  char msg[96];
  snprintf(msg, sizeof msg, "wifi: connected ch %d rssi %d gw %s", WiFi.channel(), WiFi.RSSI(), WiFi.gatewayIP().toString().c_str());
  sendText(msg);
}

static void startCsi() {
  wifi_csi_config_t c = {};
  c.lltf_en = true;            // legacy long training field: 64 subcarriers, present in every OFDM packet
  c.htltf_en = false;
  c.stbc_htltf2_en = false;
  c.ltf_merge_en = true;
  c.channel_filter_en = false; // keep each subcarrier separate
  c.manu_scale = false;
  esp_wifi_set_csi_config(&c);
  esp_wifi_set_csi_rx_cb(csiCb, nullptr);
  esp_wifi_set_csi(true);
}

void setup() {
  Serial.begin(BAUD);
  q = xQueueCreate(64, sizeof(CsiFrame));
  delay(300);
  sendText("HUMM starting");
  connectWifi();
  startCsi();
  startPing();
  sendText("HUMM running");
}

static String line;
static void handleSerial() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n') {
      line.trim();
      if (line.startsWith("rate ")) {
        int hz = line.substring(5).toInt();
        if (hz >= 10 && hz <= 200) { ping_hz = hz; startPing(); sendText("rate set"); }
      }
      line = "";
    } else if (line.length() < 40) line += ch;
  }
}

void loop() {
  CsiFrame f;
  uint8_t buf[7 + CSI_MAX];
  while (xQueueReceive(q, &f, 0) == pdTRUE) {
    memcpy(buf, &f.t_us, 4); buf[4] = (uint8_t)f.rssi; buf[5] = (uint8_t)f.noise; buf[6] = f.len;
    memcpy(buf + 7, f.data, f.len);
    sendPacket(1, buf, 7 + f.len);
  }
  static uint32_t last = 0;
  if (millis() - last >= 1000) {
    last = millis();
    uint16_t c = csi_count, p = ping_count; csi_count = 0; ping_count = 0;
    bool ok = WiFi.status() == WL_CONNECTED;
    uint8_t s[7] = {(uint8_t)c, (uint8_t)(c >> 8), (uint8_t)p, (uint8_t)(p >> 8), (uint8_t)(int8_t)WiFi.RSSI(), (uint8_t)WiFi.channel(), (uint8_t)ok};
    sendPacket(3, s, 7);
    if (!ok) { sendText("wifi: lost, reconnecting"); connectWifi(); startPing(); }
  }
  handleSerial();
  delay(1);
}
