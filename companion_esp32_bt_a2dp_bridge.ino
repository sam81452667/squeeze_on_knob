// Install board esp32 by espressif systems
// --
// setup as esp32-dev module
// Partition Scheme: Huge APP (3MB No OTA/1MB SPIFFS)
// Port: /dev/ttyUSB0 (after flipping USB-C 180 degrees)
// --
// Serial monitor runs with 115200 baud!
//
// companion_esp32_bt_a2dp_bridge.ino
// for the 2nd ESP chip (plus bt/wifi antenna!) inside the Waveshare knob to handle A2DP audio
// 
// copy libraries to your Arduino IDE
// cd ~/Arduino/libraries
// git clone --depth 1 https://github.com/pschatzmann/ESP32-A2DP.git

// Install board esp32 by espressif systems
// --
// setup as esp32-dev module
// Partition Scheme: Huge APP (3MB No OTA/1MB SPIFFS)
// Port: /dev/ttyUSB0 (after flipping USB-C 180 degrees)
// --
// Serial monitor runs with 115200 baud!
//
// companion_esp32_bt_a2dp_bridge.ino
// for the 2nd ESP chip (plus bt/wifi antenna!) inside the Waveshare knob to handle A2DP
// 
// copy libraries to your Arduino IDE
// cd ~/Arduino/libraries
// git clone --depth 1 https://github.com

#include <Arduino.h>
#include <Preferences.h>
#include "BluetoothA2DPSource.h"

#define S3_UART_RX_PIN 23
#define S3_UART_TX_PIN 18
#define S3_UART_BAUD   2000000
#define DAC_XSMT_PIN   32

BluetoothA2DPSource a2dp_source;
Preferences btPrefs;

#define PCM_RING_SIZE 16384
static uint8_t pcmRing[PCM_RING_SIZE];
static volatile uint32_t ringHead = 0;
static volatile uint32_t ringTail = 0;

static volatile uint32_t underrunCount = 0;
static volatile uint32_t overflowCount = 0;
static volatile uint32_t badPktCount   = 0;
static volatile uint32_t bytesInTotal  = 0;
static volatile uint32_t bytesOutTotal = 0;
static volatile int32_t  lastFrameCnt  = 0;

static String        targetDeviceName = "";
static String        discoveredList[20];
static String        discoveredName[20];
static esp_bd_addr_t discoveredMac[20];
static int           discoveredCount  = 0;

inline uint32_t ringAvailable() {
  return (ringHead - ringTail) & (PCM_RING_SIZE - 1);
}

inline uint32_t ringFree() {
  return (PCM_RING_SIZE - 1) - ringAvailable();
}

void ringWrite(const uint8_t* src, size_t len) {
  bytesInTotal += len;
  if (ringFree() < len) {
    overflowCount++;
    return;
  }
  uint32_t firstChunk = min((uint32_t)len, (uint32_t)(PCM_RING_SIZE - ringHead));
  memcpy(&pcmRing[ringHead], src, firstChunk);
  if (len > firstChunk) {
    memcpy(&pcmRing[0], src + firstChunk, len - firstChunk);
  }
  ringHead = (ringHead + len) & (PCM_RING_SIZE - 1);
}

int32_t get_sound_data(Frame* frame, int32_t frame_count) {
  static bool ringPrimed = false;
  static uint32_t fracPos = 0;
  lastFrameCnt = frame_count;
  uint32_t bytesNeeded = (uint32_t)frame_count * 4;
  uint32_t avail = ringAvailable();

  if (!ringPrimed) {
    if (avail < 10240) {
      memset(frame, 0, bytesNeeded);
      return frame_count;
    }
    ringPrimed = true;
    fracPos = 0;
  }

  uint32_t availFrames = avail >> 2;
  if (availFrames < (uint32_t)(frame_count + 8)) {
    ringPrimed = false;
    underrunCount++;
    memset(frame, 0, bytesNeeded);
    return frame_count;
  }

  // Exact 1.000x pitch (65536 in 16.16 fixed point) with +/- 1% crystal drift trim around 10 KB (2560 frames)
  int32_t errFrames = (int32_t)availFrames - 2560;
  int32_t stepFP = 65536 + (errFrames / 8);
  if (stepFP < 64880) stepFP = 64880; // -1.0%
  if (stepFP > 66192) stepFP = 66192; // +1.0%

  uint32_t maxSrcFrames = availFrames - 2;
  uint32_t curFP = fracPos;
  for (int32_t i = 0; i < frame_count; i++) {
    uint32_t idx0 = curFP >> 16;
    if (idx0 >= maxSrcFrames) idx0 = maxSrcFrames - 1;
    uint32_t frac = curFP & 0xFFFF;

    uint32_t off0 = (ringTail + (idx0 << 2)) & (PCM_RING_SIZE - 1);
    uint32_t off1 = (off0 + 4) & (PCM_RING_SIZE - 1);

    int16_t l0 = (int16_t)(pcmRing[off0] | (pcmRing[(off0 + 1) & (PCM_RING_SIZE - 1)] << 8));
    int16_t r0 = (int16_t)(pcmRing[(off0 + 2) & (PCM_RING_SIZE - 1)] | (pcmRing[(off0 + 3) & (PCM_RING_SIZE - 1)] << 8));
    int16_t l1 = (int16_t)(pcmRing[off1] | (pcmRing[(off1 + 1) & (PCM_RING_SIZE - 1)] << 8));
    int16_t r1 = (int16_t)(pcmRing[(off1 + 2) & (PCM_RING_SIZE - 1)] | (pcmRing[(off1 + 3) & (PCM_RING_SIZE - 1)] << 8));

    frame[i].channel1 = (int16_t)(l0 + (((int32_t)(l1 - l0) * (int32_t)frac) >> 16));
    frame[i].channel2 = (int16_t)(r0 + (((int32_t)(r1 - r0) * (int32_t)frac) >> 16));

    curFP += (uint32_t)stepFP;
  }

  uint32_t consumedFrames = curFP >> 16;
  fracPos = curFP & 0xFFFF;
  ringTail = (ringTail + (consumedFrames << 2)) & (PCM_RING_SIZE - 1);
  bytesOutTotal += bytesNeeded;
  return frame_count;
}

bool is_valid_bt_device_scan(const char* ssid, esp_bd_addr_t address, int rssi) {
  if (!ssid || strlen(ssid) == 0) return false;
  char macStr[20];
  snprintf(macStr, sizeof(macStr), "%02x:%02x:%02x:%02x:%02x:%02x",
           address[0], address[1], address[2], address[3], address[4], address[5]);

  bool seen = false;
  for (int i = 0; i < discoveredCount; i++) {
    if (discoveredList[i] == String(macStr)) { seen = true; break; }
  }
  if (!seen && discoveredCount < 20) {
    memcpy(discoveredMac[discoveredCount], address, sizeof(esp_bd_addr_t));
    discoveredList[discoveredCount] = String(macStr);
    discoveredName[discoveredCount] = String(ssid);
    discoveredCount++;
    Serial2.printf("DEV|%s|%s|%d\n", macStr, ssid, rssi);
    Serial.printf("[BT] Found: %s (%s) RSSI=%d\n", ssid, macStr, rssi);
  }
  return false;
}

void on_connection_state(esp_a2d_connection_state_t state, void* ptr) {
  const char* st = (state == ESP_A2D_CONNECTION_STATE_CONNECTED)     ? "CONNECTED" :
                   (state == ESP_A2D_CONNECTION_STATE_CONNECTING)    ? "CONNECTING" :
                   (state == ESP_A2D_CONNECTION_STATE_DISCONNECTING) ? "DISCONNECTING" : "DISCONNECTED";
  Serial2.printf("STATE|%s|%s\n", st, targetDeviceName.c_str());
  Serial.printf("[BT] State -> %s (%s)\n", st, targetDeviceName.c_str());
  if (state == ESP_A2D_CONNECTION_STATE_CONNECTED) {
    overflowCount = 0;
    badPktCount   = 0;
    underrunCount = 0;
  } else if (state == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
    ringHead = 0;
    ringTail = 0;
  }
}

void setup() {
  pinMode(25, OUTPUT); digitalWrite(25, LOW);
  pinMode(26, OUTPUT); digitalWrite(26, LOW);
  pinMode(27, OUTPUT); digitalWrite(27, LOW);
  pinMode(DAC_XSMT_PIN, OUTPUT);
  digitalWrite(DAC_XSMT_PIN, LOW);

  Serial.begin(115200);
  Serial2.setRxBufferSize(4096);
  Serial2.begin(S3_UART_BAUD, SERIAL_8N1, S3_UART_RX_PIN, S3_UART_TX_PIN);

  uint8_t savedMac[6] = {0};
  bool hasSavedMac = false;

  btPrefs.begin("bt_bridge", true);
  targetDeviceName = btPrefs.getString("target", "");
  if (btPrefs.getBytesLength("mac") == 6) {
    btPrefs.getBytes("mac", savedMac, 6);
    hasSavedMac = true;
  }
  btPrefs.end();

  a2dp_source.set_data_callback_in_frames(get_sound_data);
  a2dp_source.set_on_connection_state_changed(on_connection_state);
  a2dp_source.set_auto_reconnect(true);
  a2dp_source.set_volume(100);

  if (hasSavedMac && targetDeviceName.length() > 0) {
    Serial.printf("[BT] Direct-MAC auto-reconnect to: %s (%02x:%02x:%02x:%02x:%02x:%02x)\n",
                  targetDeviceName.c_str(),
                  savedMac[0], savedMac[1], savedMac[2], savedMac[3], savedMac[4], savedMac[5]);
    Serial2.printf("STATE|CONNECTING|%s\n", targetDeviceName.c_str());
    a2dp_source.start();
    delay(300);
    a2dp_source.connect_to(savedMac);
  } else if (targetDeviceName.length() > 0) {
    Serial.printf("[BT] Clean boot connecting to: %s\n", targetDeviceName.c_str());
    Serial2.printf("STATE|CONNECTING|%s\n", targetDeviceName.c_str());
    a2dp_source.start(targetDeviceName.c_str());
  } else {
    Serial.println("[BT] Clean boot scan mode");
    Serial2.println("SCANNING|1");
    a2dp_source.set_ssid_callback(is_valid_bt_device_scan);
    a2dp_source.start();
  }
}

void loop() {
  enum RxState { RX_IDLE, RX_HDR_55, RX_HDR_LO, RX_HDR_HI, RX_HDR_CHK, RX_PAYLOAD };
  static RxState rxState = RX_IDLE;
  static uint8_t pktLo = 0, pktHi = 0;
  static uint16_t pktLen = 0, pktGot = 0;
  static uint8_t pktBuf[2048];
  static uint8_t rxTemp[512];
  static String cmdLine = "";

  int avail = Serial2.available();
  if (avail > 0) {
    if (avail > 512) avail = 512; // Process max 512 B per pass so Bluedroid HCI H4 never stalls!
    size_t n = Serial2.readBytes(rxTemp, avail);
    size_t pos = 0;

    while (pos < n) {
      if (rxState == RX_PAYLOAD) {
        size_t copyLen = min(n - pos, (size_t)(pktLen - pktGot));
        memcpy(pktBuf + pktGot, rxTemp + pos, copyLen);
        pktGot += copyLen;
        pos += copyLen;
        if (pktGot >= pktLen) {
          ringWrite(pktBuf, pktLen);
          rxState = RX_IDLE;
        }
        continue;
      }

      uint8_t b = rxTemp[pos++];
      switch (rxState) {
        case RX_IDLE:
          if (b == 0xAA) {
            rxState = RX_HDR_55;
          } else if (b == '\n') {
            cmdLine.trim();
            if (cmdLine.length() > 0) {
              Serial.printf("[BT] RX CMD: %s\n", cmdLine.c_str());
            }
            if (cmdLine == "CMD|SCAN") {
              btPrefs.begin("bt_bridge", false);
              btPrefs.putString("target", "");
              btPrefs.remove("mac");
              btPrefs.end();
              Serial2.println("SCANNING|1");
              delay(20);
              ESP.restart();
            } else if (cmdLine.startsWith("CMD|CONN|")) {
              String nextTarget = cmdLine.substring(9);
              nextTarget.trim();
              if (nextTarget.length() > 0) {
                int foundIdx = -1;
                for (int i = 0; i < discoveredCount; i++) {
                  if (discoveredName[i].equalsIgnoreCase(nextTarget)) {
                    foundIdx = i;
                    break;
                  }
                }
                btPrefs.begin("bt_bridge", false);
                btPrefs.putString("target", nextTarget);
                if (foundIdx >= 0) {
                  btPrefs.putBytes("mac", discoveredMac[foundIdx], 6);
                } else {
                  btPrefs.remove("mac");
                }
                btPrefs.end();
                Serial2.printf("STATE|CONNECTING|%s\n", nextTarget.c_str());
                delay(20);
                ESP.restart();
              }
            } else if (cmdLine == "CMD|DISC") {
              btPrefs.begin("bt_bridge", false);
              btPrefs.putString("target", "");
              btPrefs.end();
              Serial2.println("STATE|DISCONNECTED|");
              delay(20);
              ESP.restart();
            } else if (cmdLine.startsWith("CMD|VOL|")) {
              int v = constrain(cmdLine.substring(8).toInt(), 0, 100);
              a2dp_source.set_volume((uint8_t)v);
            } else if (cmdLine == "CMD|MUTE|1") {
              digitalWrite(DAC_XSMT_PIN, LOW);
            } else if (cmdLine == "CMD|MUTE|0") {
              digitalWrite(DAC_XSMT_PIN, HIGH);
            }
            cmdLine = "";
          } else if (b >= 32 && b < 127) {
            cmdLine += (char)b;
          }
          break;

        case RX_HDR_55:
          if (b == 0x55) rxState = RX_HDR_LO;
          else { badPktCount++; rxState = RX_IDLE; }
          break;

        case RX_HDR_LO:
          pktLo = b;
          rxState = RX_HDR_HI;
          break;

        case RX_HDR_HI:
          pktHi = b;
          rxState = RX_HDR_CHK;
          break;

        case RX_HDR_CHK: {
          uint8_t expected = (uint8_t)(0xAA ^ 0x55 ^ pktLo ^ pktHi);
          pktLen = (uint16_t)pktLo | ((uint16_t)pktHi << 8);
          if (b == expected && pktLen > 0 && pktLen <= 4096) {
            pktGot = 0;
            rxState = RX_PAYLOAD;
          } else {
            badPktCount++;
            rxState = RX_IDLE;
          }
          break;
        }

        default:
          rxState = RX_IDLE;
          break;
      }
    }
  }

  static uint32_t lastStat = 0;
  static uint32_t lastIn = 0, lastOut = 0;
  if (millis() - lastStat >= 3000) {
    uint32_t dt = millis() - lastStat;
    lastStat = millis();
    uint32_t dIn = bytesInTotal - lastIn;
    uint32_t dOut = bytesOutTotal - lastOut;
    lastIn = bytesInTotal;
    lastOut = bytesOutTotal;
    if (a2dp_source.is_connected()) {
      Serial.printf("[BT-STAT] ring=%u in=%.1fKB/s out=%.1fKB/s fc=%d under=%u over=%u bad=%u\n",
                    ringAvailable(),
                    (dIn * 1000.0f) / (dt * 1024.0f),
                    (dOut * 1000.0f) / (dt * 1024.0f),
                    (int)lastFrameCnt,
                    underrunCount, overflowCount, badPktCount);
    }
  }

  vTaskDelay(1);
}

