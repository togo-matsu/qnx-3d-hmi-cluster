#include <WiFi.h>
#include <WiFiUdp.h>
#include "esp_camera.h"

// ★ 環境に合わせて Wi-Fi 情報を変更してください
const char* WIFI_SSID = "Buffalo-2960";
const char* WIFI_PASS = "iede7sivg4eay";

// 地上側 Ubuntu VM 220 (10.0.0.155) の宛先ポート
const char* VM_IP          = "192.168.0.160";
const uint16_t MAV_UDP_PORT = 14550;
const uint16_t CAM_UDP_PORT = 5600;

// MicoAir H743 (UART4) 接続ピン: RX=D7(GPIO44), TX=D6(GPIO43)
#define FC_RX_PIN 44
#define FC_TX_PIN 1

// XIAO ESP32S3 Sense カメラピン定義
#define PWDN_GPIO_NUM  -1
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM  10
#define SIOD_GPIO_NUM  40
#define SIOC_GPIO_NUM  39
#define Y9_GPIO_NUM    48
#define Y8_GPIO_NUM    11
#define Y7_GPIO_NUM    12
#define Y6_GPIO_NUM    14
#define Y5_GPIO_NUM    16
#define Y4_GPIO_NUM    18
#define Y3_GPIO_NUM    17
#define Y2_GPIO_NUM    15
#define VSYNC_GPIO_NUM 38
#define HREF_GPIO_NUM  47
#define PCLK_GPIO_NUM  13

WiFiUDP udpMav;
bool udpBound = false;
WiFiUDP udpCam;
bool camReady = false;

uint8_t mavTxBuf[512];
size_t mavTxLen = 0;
unsigned long lastMavFlushMs = 0;

uint8_t mavRxBuf[512];
uint16_t frameId = 0;
unsigned long lastCamMs = 0;

bool initCamera() {
  camera_config_t config = {};
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0       = Y2_GPIO_NUM;
  config.pin_d1       = Y3_GPIO_NUM;
  config.pin_d2       = Y4_GPIO_NUM;
  config.pin_d3       = Y5_GPIO_NUM;
  config.pin_d4       = Y6_GPIO_NUM;
  config.pin_d5       = Y7_GPIO_NUM;
  config.pin_d6       = Y8_GPIO_NUM;
  config.pin_d7       = Y9_GPIO_NUM;
  config.pin_xclk     = XCLK_GPIO_NUM;
  config.pin_pclk     = PCLK_GPIO_NUM;
  config.pin_vsync    = VSYNC_GPIO_NUM;
  config.pin_href     = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn     = PWDN_GPIO_NUM;
  config.pin_reset    = RESET_GPIO_NUM;
  config.xclk_freq_hz = 10000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size   = FRAMESIZE_QVGA; // 320x240 (低遅延追従用)
  config.jpeg_quality = 16;             // 1フレーム約 4〜8KB
  config.fb_count     = 2;
  config.grab_mode    = CAMERA_GRAB_LATEST;

  if (esp_camera_init(&config) != ESP_OK) {
    return false;
  }
  sensor_t *s = esp_camera_sensor_get();
  if (s != NULL) {
    s->set_vflip(s, 1);
    s->set_hmirror(s, 1);
  }
  return true;
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);

  // H743 UART4 との高速 MAVLink 通信初期化
  Serial1.setRxBufferSize(4096);
  Serial1.begin(115200, SERIAL_8N1, FC_RX_PIN, FC_TX_PIN);

  camReady = initCamera();

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false); // 遅延スパイク防止のためモデムスリープ無効化
  int n = WiFi.scanNetworks();
  Serial.printf("\n[SCAN] %d networks found:\n", n);
  for (int i = 0; i < n; i++) {
    Serial.printf("  - %s (ch:%d, rssi:%d)\n", WiFi.SSID(i).c_str(), WiFi.channel(i), WiFi.RSSI(i));
  }
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  unsigned long startAttempt = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - startAttempt < 15000) {
    delay(250);
  }

  udpMav.begin(MAV_UDP_PORT);
  udpCam.begin(CAM_UDP_PORT);
}

void relayMavlink() {
  if (WiFi.status() == WL_CONNECTED && !udpBound) {
    udpMav.stop();
    udpMav.begin(MAV_UDP_PORT);
    udpBound = true;
  }
  while (Serial1.available() && mavTxLen < sizeof(mavTxBuf)) {
    mavTxBuf[mavTxLen++] = Serial1.read();
  }
  unsigned long now = millis();
  if (mavTxLen > 0 && (mavTxLen >= 280 || (now - lastMavFlushMs) >= 3)) {
    if (WiFi.status() == WL_CONNECTED) {
      udpMav.beginPacket(VM_IP, MAV_UDP_PORT);
      udpMav.write(mavTxBuf, mavTxLen);
      udpMav.endPacket();
    }
    mavTxLen = 0;
    lastMavFlushMs = now;
  }
  int pktSize;
  while ((pktSize = udpMav.parsePacket()) > 0) {
    int len = udpMav.read(mavRxBuf, sizeof(mavRxBuf));
    if (len >= 9 && memcmp(mavRxBuf, "XIAO_PING", 9) == 0) {
      IPAddress rip = udpMav.remoteIP();
      uint16_t rport = udpMav.remotePort();
      udpMav.beginPacket(rip, rport);
      udpMav.write((const uint8_t*)"XIAO_PONG", 9);
      udpMav.endPacket();
      Serial1.end();
      pinMode(FC_TX_PIN, OUTPUT);
      digitalWrite(FC_TX_PIN, LOW);
      delay(250);
      digitalWrite(FC_TX_PIN, HIGH);
      Serial1.setRxBufferSize(4096);
      Serial1.begin(115200, SERIAL_8N1, FC_RX_PIN, FC_TX_PIN);
    } else if (len > 0) {
      Serial1.write(mavRxBuf, len);
    }
  }
}

void streamCamera() {
  static unsigned long camWait=0;
  if (!camReady || WiFi.status() != WL_CONNECTED || millis() < camWait) return;

  unsigned long now = millis();
  if (now - lastCamMs < 50) return; // 約 20fps 上限
  lastCamMs = now;

  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) { camWait = millis() + 5000; return; }

  const size_t CHUNK_MAX = 1024;
  uint16_t totalChunks = (fb->len + CHUNK_MAX - 1) / CHUNK_MAX;
  uint8_t header[8];
  header[0] = 0xAA;
  header[1] = 0x55;
  header[2] = (frameId >> 8) & 0xFF;
  header[3] = frameId & 0xFF;
  header[6] = (totalChunks >> 8) & 0xFF;
  header[7] = totalChunks & 0xFF;

  for (uint16_t idx = 0; idx < totalChunks; idx++) {
    header[4] = (idx >> 8) & 0xFF;
    header[5] = idx & 0xFF;

    size_t offset = idx * CHUNK_MAX;
    size_t chunkLen = min(CHUNK_MAX, fb->len - offset);

    udpCam.beginPacket(VM_IP, CAM_UDP_PORT);
    udpCam.write(header, sizeof(header));
    udpCam.write(fb->buf + offset, chunkLen);
    udpCam.endPacket();

    relayMavlink(); // チャンク送信間も MAVLink を詰まらせない
  }

  frameId++;
  esp_camera_fb_return(fb);
}

void loop() {
  static unsigned long lastStatMs = 0;
  if (millis() - lastStatMs > 1000) {
    lastStatMs = millis();
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
    Serial.printf("[WIFI] status=%d ip=%s cam=%d\n", WiFi.status(), WiFi.localIP().toString().c_str(), camReady);
  }
  if (WiFi.status() != WL_CONNECTED) {
    static unsigned long lastReconnectMs = 0;
    if (millis() - lastReconnectMs > 5000) {
      lastReconnectMs = millis();
      udpBound = false;
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASS);
    }
  }

  relayMavlink();
  streamCamera();
}
