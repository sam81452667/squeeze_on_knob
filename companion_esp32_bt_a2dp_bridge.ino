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
static uint8_t       targetMac[6]     = {0};
static bool          hasTargetMac     = false;

static String        discoveredList[20];
static String        discoveredName[20];
static esp_bd_addr_t discoveredMac[20];
static int           discoveredCount  = 0;

#define MAX_SAVED_SPEAKERS 6
struct SavedSpeaker {
  String  name;
  uint8_t mac[6];
};
static SavedSpeaker savedSpeakers[MAX_SAVED_SPEAKERS];
static int          savedSpeakerCount = 0;

inline uint32_t ringAvailable() {
  return (ringHead - ringTail) & (PCM_RING_SIZE - 1);
}

inline uint32_t ringFree() {
  return (PCM_RING_SIZE - 1) - ringAvailable();
}

void formatMacStr(const uint8_t* mac, char* outStr) {
  snprintf(outStr, 20, "%02x:%02x:%02x:%02x:%02x:%02x",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

bool parseMacStr(const String& s, uint8_t* outMac) {
  unsigned int b[6];
  if (sscanf(s.c_str(), "%02x:%02x:%02x:%02x:%02x:%02x",
             &b[0], &b[1], &b[2], &b[3], &b[4], &b[5]) != 6) {
    return false;
  }
  for (int i = 0; i < 6; i++) outMac[i] = (uint8_t)b[i];
  return true;
}

void loadSavedSpeakers() {
  btPrefs.begin("bt_bridge", true);
  targetDeviceName = btPrefs.getString("target", "");
  if (btPrefs.getBytesLength("mac") == 6) {
    btPrefs.getBytes("mac", targetMac, 6);
    hasTargetMac = true;
  } else {
    hasTargetMac = false;
  }

  savedSpeakerCount = constrain(btPrefs.getInt("scount", 0), 0, MAX_SAVED_SPEAKERS);
  int valid = 0;
  for (int i = 0; i < savedSpeakerCount; i++) {
    String nk = "sname" + String(i);
    String mk = "smac"  + String(i);
    String nm = btPrefs.getString(nk.c_str(), "");
    if (nm.length() > 0 && btPrefs.getBytesLength(mk.c_str()) == 6) {
      savedSpeakers[valid].name = nm;
      btPrefs.getBytes(mk.c_str(), savedSpeakers[valid].mac, 6);
      valid++;
    }
  }
  savedSpeakerCount = valid;
  btPrefs.end();

  // Auto-migrate existing paired speaker into the Saved Speakers list if scount was 0
  if (savedSpeakerCount == 0 && targetDeviceName.length() > 0 && hasTargetMac) {
    saveSpeakerAsMru(targetDeviceName, targetMac);
  }
}

void saveSpeakerAsMru(const String& name, const uint8_t* mac) {
  if (name.length() == 0 || !mac) return;

  SavedSpeaker updated[MAX_SAVED_SPEAKERS];
  updated[0].name = name;
  memcpy(updated[0].mac, mac, 6);
  int cnt = 1;

  for (int i = 0; i < savedSpeakerCount && cnt < MAX_SAVED_SPEAKERS; i++) {
    if (memcmp(savedSpeakers[i].mac, mac, 6) == 0) continue;
    updated[cnt++] = savedSpeakers[i];
  }

  savedSpeakerCount = cnt;
  for (int i = 0; i < savedSpeakerCount; i++) {
    savedSpeakers[i] = updated[i];
  }

  btPrefs.begin("bt_bridge", false);
  btPrefs.putInt("scount", savedSpeakerCount);
  for (int i = 0; i < savedSpeakerCount; i++) {
    String nk = "sname" + String(i);
    String mk = "smac"  + String(i);
    btPrefs.putString(nk.c_str(), savedSpeakers[i].name);
    btPrefs.putBytes(mk.c_str(), savedSpeakers[i].mac, 6);
  }
  btPrefs.end();
}

void sendBridgeStatusToS3() {
  for (int i = 0; i < savedSpeakerCount; i++) {
    char macStr[20];
    formatMacStr(savedSpeakers[i].mac, macStr);
    Serial2.printf("SAVED|%s|%s\n", macStr, savedSpeakers[i].name.c_str());
  }
  esp_a2d_connection_state_t cs = a2dp_source.get_connection_state();
  const char* st = (cs == ESP_A2D_CONNECTION_STATE_CONNECTED)     ? "CONNECTED" :
                   (cs == ESP_A2D_CONNECTION_STATE_CONNECTING)    ? "CONNECTING" :
                   (cs == ESP_A2D_CONNECTION_STATE_DISCONNECTING) ? "DISCONNECTING" : "DISCONNECTED";
  Serial2.printf("STATE|%s|%s\n", st, targetDeviceName.c_str());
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

  int32_t errFrames = (int32_t)availFrames - 2560;
  int32_t stepFP = 65536 + (errFrames / 8);
  if (stepFP < 64880) stepFP = 64880;
  if (stepFP > 66192) stepFP = 66192;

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
  formatMacStr(address, macStr);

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
  if (state == ESP_A2D_CONNECTION_STATE_CONNECTED && targetDeviceName.length() == 0 && savedSpeakerCount > 0) {
    targetDeviceName = savedSpeakers[0].name;
    memcpy(targetMac, savedSpeakers[0].mac, 6);
    hasTargetMac = true;
  }
  const char* st = (state == ESP_A2D_CONNECTION_STATE_CONNECTED)     ? "CONNECTED" :
                   (state == ESP_A2D_CONNECTION_STATE_CONNECTING)    ? "CONNECTING" :
                   (state == ESP_A2D_CONNECTION_STATE_DISCONNECTING) ? "DISCONNECTING" : "DISCONNECTED";
  Serial2.printf("STATE|%s|%s\n", st, targetDeviceName.c_str());
  Serial.printf("[BT] State -> %s (%s)\n", st, targetDeviceName.c_str());
  if (state == ESP_A2D_CONNECTION_STATE_CONNECTED) {
    overflowCount = 0;
    badPktCount   = 0;
    underrunCount = 0;
    if (hasTargetMac && targetDeviceName.length() > 0) {
      saveSpeakerAsMru(targetDeviceName, targetMac);
      sendBridgeStatusToS3();
    }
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

  loadSavedSpeakers();

  a2dp_source.set_data_callback_in_frames(get_sound_data);
  a2dp_source.set_on_connection_state_changed(on_connection_state);
  a2dp_source.set_auto_reconnect(targetDeviceName.length() > 0);
  a2dp_source.set_volume(100);

  if (hasTargetMac && targetDeviceName.length() > 0) {
    Serial.printf("[BT] Direct-MAC auto-reconnect to: %s\n", targetDeviceName.c_str());
    sendBridgeStatusToS3();
    Serial2.printf("STATE|CONNECTING|%s\n", targetDeviceName.c_str());
    a2dp_source.start();
    delay(300);
    a2dp_source.connect_to(targetMac);
  } else if (targetDeviceName.length() > 0) {
    Serial.printf("[BT] Clean boot connecting to: %s\n", targetDeviceName.c_str());
    sendBridgeStatusToS3();
    Serial2.printf("STATE|CONNECTING|%s\n", targetDeviceName.c_str());
    a2dp_source.start(targetDeviceName.c_str());
  } else {
    Serial.println("[BT] Clean boot scan mode");
    delay(400);
    sendBridgeStatusToS3();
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
    if (avail > 512) avail = 512;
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
            if (cmdLine == "CMD|QUERY") {
              sendBridgeStatusToS3();
            } else if (cmdLine == "CMD|SCAN") {
              btPrefs.begin("bt_bridge", false);
              btPrefs.putString("target", "");
              btPrefs.remove("mac");
              btPrefs.end();
              Serial2.println("SCANNING|1");
              delay(20);
              ESP.restart();
            } else if (cmdLine.startsWith("CMD|CONN_MAC|")) {
              // CMD|CONN_MAC|<mac>|<name>
              int p1 = cmdLine.indexOf('|', 13);
              String macStr  = (p1 > 13) ? cmdLine.substring(13, p1) : "";
              String devName = (p1 > 13) ? cmdLine.substring(p1 + 1) : "";
              macStr.trim();
              devName.trim();
              uint8_t parsedMac[6];
              if (devName.length() > 0 && parseMacStr(macStr, parsedMac)) {
                saveSpeakerAsMru(devName, parsedMac);
                btPrefs.begin("bt_bridge", false);
                btPrefs.putString("target", devName);
                btPrefs.putBytes("mac", parsedMac, 6);
                btPrefs.end();
                Serial2.printf("STATE|CONNECTING|%s\n", devName.c_str());
                delay(20);
                ESP.restart();
              }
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
              btPrefs.remove("mac");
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
          if (b == expected && pktLen > 0 && pktLen <= 2048) {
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

  vTaskDelay(1);
}

