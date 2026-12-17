#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include <SPI.h>
#include <vl53l8cx.h>
#include "esp_camera.h"
#include "tmf8829_shim.h"

extern "C" {
#include "tmf8829.h"
#include "tmf8829_image.h"
extern volatile uint8_t  gTmfDualReady;
extern volatile uint8_t  gTmfDualStatus;
extern volatile uint16_t gTmfDualValid;
extern volatile uint16_t gTmfDualMinMm;
extern volatile uint32_t gTmfDualFNum;
extern uint16_t gTmfDualDistMm[256];
}

const char* WIFI_SSID = "YOUR_WIFI_SSID";
const char* WIFI_PASS = "YOUR_WIFI_PASS";
const char* VM_IP     = "192.168.0.160";

const uint16_t MAV_UDP_PORT = 14550;
const uint16_t CAM_UDP_PORT = 5600;
const uint16_t TOF_UDP_PORT = 5601;  // Rear VL53L8CX 8x8 (134B)
const uint16_t TMF_UDP_PORT = 5602;  // Front TMF8829 16x16 (520B)

#define FC_RX_PIN    44
#define FC_TX_PIN    1
#define I2C_SDA_PIN  5
#define I2C_SCL_PIN  6
#define TMF_CS_PIN   2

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

WiFiUDP udpMav, udpCam, udpTof, udpTmf;

VL53L8CX tofSensor(&Wire, -1, -1);
VL53L8CX_ResultsData tofResults;
bool tofReady = false;
uint16_t tofSeq = 0;
uint16_t vl53LastMinMm = 0;
unsigned long lastTofPollMs = 0;

tmf8829Driver tmf8829;
bool tmfReady = false;
uint16_t tmfSeq = 0;
unsigned long lastTmfPollMs = 0;

bool camReady = false;
uint8_t mavTxBuf[512];
size_t mavTxLen = 0;
unsigned long lastMavFlushMs = 0;
uint8_t mavRxBuf[512];
uint16_t frameId = 0;
unsigned long lastCamMs = 0;
unsigned long lastStatMs = 0;

bool initCamera() {
  camera_config_t c;
  c.ledc_channel = LEDC_CHANNEL_0; c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = Y2_GPIO_NUM; c.pin_d1 = Y3_GPIO_NUM; c.pin_d2 = Y4_GPIO_NUM;
  c.pin_d3 = Y5_GPIO_NUM; c.pin_d4 = Y6_GPIO_NUM; c.pin_d5 = Y7_GPIO_NUM;
  c.pin_d6 = Y8_GPIO_NUM; c.pin_d7 = Y9_GPIO_NUM;
  c.pin_xclk = XCLK_GPIO_NUM; c.pin_pclk = PCLK_GPIO_NUM;
  c.pin_vsync = VSYNC_GPIO_NUM; c.pin_href = HREF_GPIO_NUM;
  c.pin_sccb_sda = SIOD_GPIO_NUM; c.pin_sccb_scl = SIOC_GPIO_NUM;
  c.pin_pwdn = PWDN_GPIO_NUM; c.pin_reset = RESET_GPIO_NUM;
  c.xclk_freq_hz = 20000000; c.pixel_format = PIXFORMAT_JPEG;
  c.frame_size = FRAMESIZE_QVGA; c.jpeg_quality = 16;
  c.fb_count = 2; c.grab_mode = CAMERA_GRAB_LATEST;
  return (esp_camera_init(&c) == ESP_OK);
}

bool initTof() {
  Wire.setBufferSize(1024);
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(400000);
  tofSensor.begin();
  if (tofSensor.init() != 0) return false;
  tofSensor.set_resolution(VL53L8CX_RESOLUTION_8X8);
  tofSensor.set_ranging_frequency_hz(15);
  tofSensor.start_ranging();
  return true;
}

bool initTmf() {
  pinMode(TMF_CS_PIN, OUTPUT);
  digitalWrite(TMF_CS_PIN, HIGH);
  configurePins(&tmf8829);
  i2cOpen(&tmf8829, 400000);
  tmf8829Enable(&tmf8829);
  delayInMicroseconds(ENABLE_TIME_MS * 1000);
  tmf8829ClkCorrection(&tmf8829, 1);
  tmf8829SetLogLevel(&tmf8829, TMF8829_LOG_LEVEL_ERROR);
  tmf8829PowerUp(&tmf8829);

  int8_t cr = tmf8829IsCpuReady(&tmf8829, CPU_READY_TIME_MS);
  uint8_t appNow = 0;
  rxReg(&tmf8829, 0, 0x00, 1, &appNow);
  if (!(cr || appNow == 0x80)) {
    Serial.printf("[TMF] INIT FAIL cr=%d APP=0x%02X\n", cr, appNow);
    return false;
  }
  tmf8829BootloaderCmdI2cOff(&tmf8829);
  int8_t st = tmf8829DownloadFirmware(
    &tmf8829, tmf8829_image_start, tmf8829_image, tmf8829_image_length, 1);
  if (st != BL_SUCCESS_OK) {
    Serial.printf("[TMF] FW FAIL st=%d\n", st);
    return false;
  }
  tmf8829GetConfiguration(&tmf8829);
  st = tmf8829StartMeasurement(&tmf8829);
  if (st != APP_SUCCESS_OK) {
    Serial.printf("[TMF] START FAIL st=%d\n", st);
    return false;
  }
  return true;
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
    if (len > 0) Serial1.write(mavRxBuf, len);
  }
}

void streamTof() {
  if (!tofReady) return;
  unsigned long now = millis();
  if (now - lastTofPollMs < 30) return;
  lastTofPollMs = now;

  uint8_t ready = 0;
  tofSensor.check_data_ready(&ready);
  if (!ready) return;
  tofSensor.get_ranging_data(&tofResults);

  uint8_t pkt[134];
  pkt[0] = 0xBB; pkt[1] = 0x66;
  pkt[2] = (tofSeq >> 8) & 0xFF; pkt[3] = tofSeq & 0xFF;
  pkt[5] = 0x01;
  uint8_t validCnt = 0;
  uint16_t minMm = 65535;
  for (int i = 0; i < 64; i++) {
    uint8_t st = tofResults.target_status[i];
    int16_t rawMm = tofResults.distance_mm[i];
    uint16_t distMm = 0;
    if ((st == 5 || st == 9) && rawMm > 0 && rawMm <= 4000) {
      distMm = (uint16_t)rawMm;
      validCnt++;
      if (distMm < minMm) minMm = distMm;
    }
    pkt[6 + i * 2] = (distMm >> 8) & 0xFF;
    pkt[6 + i * 2 + 1] = distMm & 0xFF;
  }
  pkt[4] = validCnt;
  vl53LastMinMm = (minMm == 65535) ? 0 : minMm;

  if (WiFi.status() == WL_CONNECTED) {
    udpTof.beginPacket(VM_IP, TOF_UDP_PORT);
    udpTof.write(pkt, sizeof(pkt));
    udpTof.endPacket();
  }
  tofSeq++;
}

void streamTmf() {
  if (!tmfReady) return;
  unsigned long now = millis();
  if (now - lastTmfPollMs < 15) return;
  lastTmfPollMs = now;

  if (tmf8829isDeviceWakeup(&tmf8829)) {
    uint8_t intSt = tmf8829GetAndClrInterrupts(
      &tmf8829, TMF8829_APP_INT_RESULTS | TMF8829_APP_INT_HISTOGRAMS);
    if (intSt & TMF8829_APP_INT_RESULTS) {
      tmf8829ReadResults(&tmf8829);
    }
  }
  if (!gTmfDualReady) return;
  gTmfDualReady = 0;

  // 520 bytes: [0..1]=0xCC,0x77 | [2..3]=seq(BE) | [4..5]=valid(BE) | [6]=status | [7]=0x02 | [8..519]=256x uint16 mm(BE)
  if (WiFi.status() == WL_CONNECTED) {
    uint8_t pkt[520];
    pkt[0] = 0xCC; pkt[1] = 0x77;
    pkt[2] = (tmfSeq >> 8) & 0xFF; pkt[3] = tmfSeq & 0xFF;
    uint16_t vc = gTmfDualValid;
    pkt[4] = (vc >> 8) & 0xFF; pkt[5] = vc & 0xFF;
    pkt[6] = gTmfDualStatus;
    pkt[7] = 0x02;
    for (int i = 0; i < 256; i++) {
      uint16_t mm = gTmfDualDistMm[i];
      pkt[8 + i * 2] = (mm >> 8) & 0xFF;
      pkt[8 + i * 2 + 1] = mm & 0xFF;
    }
    udpTmf.beginPacket(VM_IP, TMF_UDP_PORT);
    udpTmf.write(pkt, sizeof(pkt));
    udpTmf.endPacket();
  }
  tmfSeq++;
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
  header[0] = 0xAA; header[1] = 0x55;
  header[2] = (frameId >> 8) & 0xFF; header[3] = frameId & 0xFF;
  header[6] = (totalChunks >> 8) & 0xFF; header[7] = totalChunks & 0xFF;

  for (uint16_t idx = 0; idx < totalChunks; idx++) {
    header[4] = (idx >> 8) & 0xFF; header[5] = idx & 0xFF;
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

void setup() {
  Serial.begin(115200);
  delay(800);
  Serial1.setRxBufferSize(4096);
  Serial1.begin(115200, SERIAL_8N1, FC_RX_PIN, FC_TX_PIN);

  pinMode(TMF_CS_PIN, OUTPUT);
  digitalWrite(TMF_CS_PIN, HIGH);

  camReady = initCamera();
  tofReady = initTof();
  delay(150);
  tmfReady = initTmf();

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) {
    delay(250);
  }
  udpMav.begin(MAV_UDP_PORT);
  udpCam.begin(CAM_UDP_PORT);
  udpTof.begin(TOF_UDP_PORT);
  udpTmf.begin(TMF_UDP_PORT);
  Serial.printf("[BOOT] wifi=%d cam=%d vl53=%d tmf=%d\n",
    WiFi.status(), camReady ? 1 : 0, tofReady ? 1 : 0, tmfReady ? 1 : 0);
}

void loop() {
  if (WiFi.status() != WL_CONNECTED) {
    static unsigned long lastReconn = 0;
    if (millis() - lastReconn > 5000) {
      lastReconn = millis();
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASS);
    }
  }
  relayMavlink();
  streamTof();
  relayMavlink();
  streamTmf();
  relayMavlink();
  streamCamera();

  unsigned long now = millis();
  if (now - lastStatMs >= 1000) {
    lastStatMs = now;
    uint16_t inMin = 65535, eMin = 65535, lMin = 65535;
    uint32_t cSum = 0; uint8_t cCnt = 0;
    for (int r = 0; r < 16; r++) {
      for (int c = 0; c < 16; c++) {
        uint16_t mm = gTmfDualDistMm[r * 16 + c];
        if (mm == 0) continue;
        if (r >= 2 && r <= 13 && c >= 2 && c <= 13 && mm < inMin) inMin = mm;
        if (c >= 14 && mm < eMin) eMin = mm;
        if (c <= 1 && mm < lMin) lMin = mm;
        if ((r == 7 || r == 8) && (c == 7 || c == 8)) { cSum += mm; cCnt++; }
      }
    }
    uint16_t c4 = cCnt ? (uint16_t)(cSum / cCnt) : 0;
    Serial.printf("[DUAL] wifi=%d vl53=%u(min=%u) tmf=%u(F=%lu v=%u min=%u in=%u c4=%u L=%u R=%u st=0x%02X)\n",
      WiFi.status(), tofSeq, vl53LastMinMm,
      tmfSeq, (unsigned long)gTmfDualFNum, gTmfDualValid, gTmfDualMinMm,
      inMin == 65535 ? 0 : inMin, c4,
      lMin == 65535 ? 0 : lMin, eMin == 65535 ? 0 : eMin,
      gTmfDualStatus);
  }
}
