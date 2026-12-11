#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include <vl53l8cx.h>
#include "esp_camera.h"

const char* WIFI_SSID = "YOUR_WIFI_SSID";
const char* WIFI_PASS = "YOUR_WIFI_PASSWORD";

const char* VM_IP           = "192.168.0.160";
const uint16_t MAV_UDP_PORT = 14550;
const uint16_t CAM_UDP_PORT = 5600;
const uint16_t TOF_UDP_PORT = 5601;

// MicoAir H743 UART ピン (現行設定を自動継承)
#define FC_RX_PIN 44
#define FC_TX_PIN 1

// VL53L8CX 8x8 ToF I2C ピン (D4=GPIO5 SDA, D5=GPIO6 SCL)
#define I2C_SDA_PIN 5
#define I2C_SCL_PIN 6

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
WiFiUDP udpCam;
WiFiUDP udpTof;

VL53L8CX tofSensor(&Wire, -1, -1);
VL53L8CX_ResultsData tofResults;
bool tofReady = false;
uint16_t tofSeq = 0;
unsigned long lastTofPollMs = 0;

bool camReady = false;
uint8_t mavTxBuf[512];
size_t mavTxLen = 0;
unsigned long lastMavFlushMs = 0;
uint8_t mavRxBuf[512];
uint16_t frameId = 0;
unsigned long lastCamMs = 0;

bool initCamera() {
  camera_config_t config;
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
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size   = FRAMESIZE_QVGA;
  config.jpeg_quality = 16;
  config.fb_count     = 2;
  config.grab_mode    = CAMERA_GRAB_LATEST;
  return (esp_camera_init(&config) == ESP_OK);
}

bool initTof() {
  Wire.setBufferSize(1024);
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(400000);
  tofSensor.begin();
  if (tofSensor.init() != 0) {
    return false;
  }
  tofSensor.set_resolution(VL53L8CX_RESOLUTION_8X8);
  tofSensor.set_ranging_frequency_hz(15);
  tofSensor.start_ranging();
  return true;
}

void setup() {
  Serial.begin(115200);

  Serial1.setRxBufferSize(4096);
  Serial1.begin(921600, SERIAL_8N1, FC_RX_PIN, FC_TX_PIN);

  camReady = initCamera();
  tofReady = initTof();

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  unsigned long startAttempt = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - startAttempt < 15000) {
    delay(250);
  }

  udpMav.begin(MAV_UDP_PORT);
  udpCam.begin(CAM_UDP_PORT);
  udpTof.begin(TOF_UDP_PORT);
  Serial.printf("[BOOT] wifi=%d cam=%d tof=%d\n", WiFi.status(), camReady ? 1 : 0, tofReady ? 1 : 0);
}

void relayMavlink() {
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

  int pktSize = udpMav.parsePacket();
  if (pktSize > 0) {
    int len = udpMav.read(mavRxBuf, sizeof(mavRxBuf));
    if (len > 0) {
      Serial1.write(mavRxBuf, len);
    }
  }
}

void streamTof() {
  if (!tofReady || WiFi.status() != WL_CONNECTED) return;

  unsigned long now = millis();
  if (now - lastTofPollMs < 30) return;
  lastTofPollMs = now;

  uint8_t ready = 0;
  tofSensor.check_data_ready(&ready);
  if (!ready) return;

  tofSensor.get_ranging_data(&tofResults);

  // パケット構造 (134 bytes):
  // [0..1]=0xBB,0x66 | [2..3]=seq(BE) | [4]=valid_cnt | [5]=flags | [6..133]=64x uint16 mm(BE)
  uint8_t pkt[134];
  pkt[0] = 0xBB;
  pkt[1] = 0x66;
  pkt[2] = (tofSeq >> 8) & 0xFF;
  pkt[3] = tofSeq & 0xFF;
  pkt[5] = 0x01;

  uint8_t validCnt = 0;
  for (int i = 0; i < 64; i++) {
    uint8_t st = tofResults.target_status[i];
    int16_t rawMm = tofResults.distance_mm[i];
    uint16_t distMm = 0;
    if ((st == 5 || st == 9) && rawMm > 0 && rawMm <= 4000) {
      distMm = (uint16_t)rawMm;
      validCnt++;
    }
    pkt[6 + i * 2]     = (distMm >> 8) & 0xFF;
    pkt[6 + i * 2 + 1] = distMm & 0xFF;
  }
  pkt[4] = validCnt;

  udpTof.beginPacket(VM_IP, TOF_UDP_PORT);
  udpTof.write(pkt, sizeof(pkt));
  udpTof.endPacket();
  tofSeq++;
}

void streamCamera() {
  if (!camReady || WiFi.status() != WL_CONNECTED) return;

  unsigned long now = millis();
  if (now - lastCamMs < 50) return;
  lastCamMs = now;

  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) return;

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

    relayMavlink();
  }

  frameId++;
  esp_camera_fb_return(fb);
}

void loop() {
  if (WiFi.status() != WL_CONNECTED) {
    static unsigned long lastReconnectMs = 0;
    if (millis() - lastReconnectMs > 5000) {
      lastReconnectMs = millis();
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASS);
    }
  }

  relayMavlink();
  streamTof();
  streamCamera();
}
