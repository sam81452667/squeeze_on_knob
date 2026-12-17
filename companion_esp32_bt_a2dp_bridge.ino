// Install board esp32 by espressif systems
// --
// setup as esp32-dev module
// Partition Scheme: Huge APP (3MB No OTA/1MB SPIFFS)
// Port: /dev/ttyUSB0 (after flipping USB-C 180 degrees)
// --
// companion_esp32_bt_a2dp_bridge.ino
// 
// copy libraries to your Arduino IDE
// cd ~/Arduino/libraries
// git clone --depth 1 https://github.com/pschatzmann/ESP32-A2DP.git

#include <Arduino.h>
#include "BluetoothA2DPSource.h"

// Internal UART link to ESP32-S3 (Schematic: ESP32_IO23 = S3_TX, ESP32_IO18 = S3_RX)
#define S3_UART_RX_PIN 23
#define S3_UART_TX_PIN 18
#define S3_UART_BAUD   2000000

BluetoothA2DPSource a2dp_source;

// 32 KB stereo PCM ring buffer (~185 ms @ 44.1 kHz 16-bit stereo)
#define PCM_RING_SIZE 32768
static uint8_t pcmRing[PCM_RING_SIZE];
static volatile uint32_t ringHead = 0;
static volatile uint32_t ringTail = 0;

static String targetDeviceName = "";
static bool   wantConnect      = false;
static bool   scanRequested    = false;
static String discoveredList[20];
static int    discoveredCount  = 0;

inline uint32_t ringAvailable() {
  return (ringHead - ringTail) & (PCM_RING_SIZE - 1);
}

inline uint32_t ringFree() {
  return (PCM_RING_SIZE - 1) - ringAvailable();
}

void ringWrite(const uint8_t* src, size_t len) {
  for (size_t i = 0; i < len; i++) {
    if (ringFree() == 0) break;
    pcmRing[ringHead] = src[i];
    ringHead = (ringHead + 1) & (PCM_RING_SIZE - 1);
  }
}

// A2DP audio callback: pulls 16-bit stereo 44.1 kHz PCM from ring buffer
int32_t get_sound_data(Frame* frame, int32_t frame_count) {
  uint32_t bytesNeeded = (uint32_t)frame_count * 4; // 2 channels * 16-bit
  uint32_t avail = ringAvailable();
  uint8_t* dst = (uint8_t*)frame;

  if (avail < bytesNeeded) {
    // Underrun / paused: output clean silence
    memset(dst, 0, bytesNeeded);
    return frame_count;
  }

  for (uint32_t i = 0; i < bytesNeeded; i++) {
    dst[i] = pcmRing[ringTail];
    ringTail = (ringTail + 1) & (PCM_RING_SIZE - 1);
  }
  return frame_count;
}

// Called by BluetoothA2DPSource during device discovery
bool is_valid_bt_device(const char* ssid, esp_bd_addr_t address, int rssi) {
  if (!ssid || strlen(ssid) == 0) return false;
  String nameStr(ssid);
  char macStr[20];
  snprintf(macStr, sizeof(macStr), "%02x:%02x:%02x:%02x:%02x:%02x",
           address[0], address[1], address[2], address[3], address[4], address[5]);

  // Report unique discovered devices to ESP32-S3 over Serial2
  bool seen = false;
  for (int i = 0; i < discoveredCount; i++) {
    if (discoveredList[i] == String(macStr)) { seen = true; break; }
  }
  if (!seen && discoveredCount < 20) {
    discoveredList[discoveredCount++] = String(macStr);
    Serial2.printf("DEV|%s|%s|%d\n", macStr, nameStr.c_str(), rssi);
    Serial.printf("[BT] Found: %s (%s) RSSI=%d\n", nameStr.c_str(), macStr, rssi);
  }

  // Connect if user selected this device name
  if (wantConnect && targetDeviceName.length() > 0 && nameStr.equalsIgnoreCase(targetDeviceName)) {
    Serial.printf("[BT] Matching target speaker: %s\n", nameStr.c_str());
    return true;
  }
  return false;
}

void on_connection_state(esp_a2d_connection_state_t state, void* ptr) {
  const char* st = (state == ESP_A2D_CONNECTION_STATE_CONNECTED)    ? "CONNECTED" :
                   (state == ESP_A2D_CONNECTION_STATE_CONNECTING)   ? "CONNECTING" :
                   (state == ESP_A2D_CONNECTION_STATE_DISCONNECTING)? "DISCONNECTING" : "DISCONNECTED";
  Serial2.printf("STATE|%s|%s\n", st, targetDeviceName.c_str());
  Serial.printf("[BT] State -> %s (%s)\n", st, targetDeviceName.c_str());
  if (state == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
    ringHead = ringTail = 0;
  }
}

#define DAC_XSMT_PIN 32 // Schematic: ESP32_IO32 -> PCM5100A XSMT (HIGH = unmute, LOW = mute)

void setup() {
  pinMode(DAC_XSMT_PIN, OUTPUT);
  digitalWrite(DAC_XSMT_PIN, HIGH); // Unmute PCM5100A 3.5mm DAC!
  
  Serial.begin(115200);
  Serial2.setRxBufferSize(16384);
  Serial2.begin(S3_UART_BAUD, SERIAL_8N1, S3_UART_RX_PIN, S3_UART_TX_PIN);

  a2dp_source.set_data_callback_in_frames(get_sound_data);
  a2dp_source.set_ssid_callback(is_valid_bt_device);
  a2dp_source.set_on_connection_state_changed(on_connection_state);
  a2dp_source.set_auto_reconnect(false);
  a2dp_source.set_volume(100);
  a2dp_source.start();

  Serial.println("[BT] Co-processor A2DP Source Ready");
  Serial2.println("READY|1");
}

// Protocol from ESP32-S3 on Serial2:
// - Audio frame: 0xAA 0x55 <len_lo> <len_hi> <pcm_bytes...>
// - Text command: "CMD|SCAN\n", "CMD|CONN|<name>\n", "CMD|DISC\n", "CMD|VOL|<0..100>\n"
void loop() {
  static String cmdLine = "";

  while (Serial2.available()) {
    uint8_t b = (uint8_t)Serial2.read();

    // Check for binary PCM frame header 0xAA 0x55
    if (b == 0xAA && Serial2.peek() == 0x55) {
      Serial2.read(); // consume 0x55
      unsigned long t0 = millis();
      while (Serial2.available() < 2 && millis() - t0 < 10) {}
      if (Serial2.available() >= 2) {
        uint16_t payloadLen = (uint16_t)Serial2.read() | ((uint16_t)Serial2.read() << 8);
        if (payloadLen > 0 && payloadLen <= 4096) {
          static uint8_t pktBuf[4096];
          size_t got = 0;
          t0 = millis();
          while (got < payloadLen && millis() - t0 < 20) {
            int avail = Serial2.available();
            if (avail > 0) {
              size_t r = Serial2.readBytes(pktBuf + got, min((size_t)avail, (size_t)(payloadLen - got)));
              got += r;
            }
          }
          if (got == payloadLen) {
            ringWrite(pktBuf, got);
          }
        }
      }
      continue;
    }

    // Otherwise parse ASCII command line
    if (b == '\n') {
      cmdLine.trim();
      if (cmdLine == "CMD|SCAN") {
        discoveredCount = 0;
        wantConnect = false;
        a2dp_source.disconnect();
        Serial2.println("SCANNING|1");
        // Re-trigger inquiry scan
        esp_bt_gap_start_discovery(ESP_BT_INQ_MODE_GENERAL_INQUIRY, 8, 0);
      } else if (cmdLine.startsWith("CMD|CONN|")) {
        targetDeviceName = cmdLine.substring(9);
        targetDeviceName.trim();
        wantConnect = true;
        Serial2.printf("STATE|CONNECTING|%s\n", targetDeviceName.c_str());
        esp_bt_gap_start_discovery(ESP_BT_INQ_MODE_GENERAL_INQUIRY, 8, 0);
      } else if (cmdLine == "CMD|DISC") {
        wantConnect = false;
        targetDeviceName = "";
        a2dp_source.disconnect();
        ringHead = ringTail = 0;
        Serial2.println("STATE|DISCONNECTED|");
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
  }

  delay(1);
}
