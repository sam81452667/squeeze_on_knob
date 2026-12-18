// Install board esp32 by espressif systems
// Installed libraries SensorLib + lvgl, ESP32-audioI2S-master 
// --
// setup as Waveshare ESP32-S3-Touch-AMOLED-1.8 (or esp32s3-dev module) 
// USB mode: USB-OTG (TinyUSB)
// USB on CDC enabled
// Flash Size: 16MB (128Mb)
// Partition Scheme: 16M Flash (3MB APP/9.9MB FATFS)
// PSRAM: OPI PSRAM
// --
// waveshare_knob_squeezelite.ino
// You need the demo files from Waveshare
//
// wget https://files.waveshare.com/wiki/ESP32-S3-Knob-Touch-LCD-1.8/ESP32-S3-Knob-Touch-LCD-1.8-Demo.zip
// unzip ESP32-S3-Knob-Touch-LCD-1.8-Demo.zip
// 
// copy libraries to your Arduino IDE
// cp -r ~/ESP32-S3-Knob-Touch-LCD-1.8-Demo/Arduino/libraries/* ~/Arduino/libraries/
//
// dependencies for the ino - please copy into your Arduino Project folder: 
// (i'm not going to upload the demo files, as they're not mine)
//
// cp ~/ESP32-S3-Knob-Touch-LCD-1.8-Demo/Arduino/examples/04_Encoder_Test/bidi_switch_knob.c ~/Arduino/waveshare_knob_squeezeclient
// cp ~/ESP32-S3-Knob-Touch-LCD-1.8-Demo/Arduino/examples/04_Encoder_Test/bidi_switch_knob.h ~/Arduino/waveshare_knob_squeezeclient
// cp ~/ESP32-S3-Knob-Touch-LCD-1.8-Demo/Arduino/examples/08_LVGL_Test/* ~/Arduino/waveshare_knob_squeezeclient
// rm ~/Arduino/waveshare_knob_squeezeclient/08_LVGL_Test.ino
// 
// remove demo picture
// sed -i '286s|lv_demo_widgets();|//lv_demo_widgets();|' ~/Arduino/waveshare_knob_squeezeclient/lcd_bsp.c
//
#include <WiFi.h>
#include <WiFiUdp.h>
#include <HTTPClient.h>
#include "Audio.h"
#include "lcd_bsp.h"
#include "cst816.h"
#include "lcd_bl_pwm_bsp.h"
#include "lcd_config.h"
#include "bidi_switch_knob.h"
#include "extra/libs/sjpg/tjpgd.h"
#include <SD_MMC.h>
#include <dirent.h>
#include <algorithm>
#include <vector>
#include "USB.h"
#include "USBMSC.h"
#include "esp32-hal-tinyusb.h"
#include "soc/rtc_cntl_reg.h"
#include "esp_system.h"
#include <WebServer.h>
#include <Preferences.h>
#include <math.h>

USBMSC msc;
volatile bool usbMscActive      = false;
volatile bool pendingUsbToggle  = false;

// --- Wi-Fi & Player Configuration (Loaded from /00-Settings.txt on SD Card) ---
char WIFI_SSID[64]   = "";
char WIFI_PASS[64]   = "";
char PLAYER_NAME[48] = "Waveshare-Knob";
char     LMS_IP_CFG[40] = "";   // Optional static/routed Lyrion server IP (e.g., 10.20.30.40)
uint16_t LMS_PORT_CFG   = 9000; // Default Lyrion HTTP port

WiFiServer sdHttpServer(8080);

// --- Secondary ESP32 Classic Bluetooth A2DP Bridge (Schematic: S3 TX=GPIO38, RX=GPIO48) ---
#define BT_UART_TX_PIN 48
#define BT_UART_RX_PIN 38
#define BT_UART_BAUD   2000000

static bool   btConnected    = false;
static String btActiveName   = "";
static String btStatusText   = "Disconnected";
static String btFoundNames[16];
String btSavedNames[6];
String btSavedMacs[6];
int    btSavedCount = 0;
static int    btFoundCount   = 0;
uint8_t volumePctToI2sSteps(int pct);
void loadOrCreateSdSettings();
void setBrowseEntry(int idx, const String& lbl, const String& id, const String& cmd, bool hasSub, bool play);
void setScreenSubmenu();
String extractArtistAlbumFromPath(const String& fullPath);
void loadSdCoverArt(const String& trackPath);
void collectSdTracksRecursive(const String& dirPath);
String buildSdStreamUrl(const String& sdPath);
bool loadM3uIntoQueue(const String& m3uPath);

struct M4aStreamContext {
  uint8_t*       moovBuf;
  uint8_t        aacProfile;
  uint8_t        srIndex;
  uint8_t        chanCfg;
  const uint8_t* stszPtr;
  uint32_t       stszCount;
  uint32_t       stszFixed;
  const uint8_t* stscPtr;
  uint32_t       stscCount;
  const uint8_t* stcoPtr;
  uint32_t       stcoCount;
  bool           isCo64;
  uint32_t       curChunk;
  uint32_t       curSampleInChunk;
  uint32_t       curSampleIdx;
  uint32_t       stscIdx;
  uint64_t       curFileOffset;
  uint8_t        frameBuf[4104]; // 7-byte ADTS header + max AAC frame
  uint16_t       frameLen;
  uint16_t       framePos;
};

static SemaphoreHandle_t btUartMutex = nullptr;


void btSendCmd(const String& cmd) {
  if (!btUartMutex) btUartMutex = xSemaphoreCreateMutex();
  Serial.printf("[BT-S3] TX -> %s\n", cmd.c_str());
  if (xSemaphoreTake(btUartMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
    Serial1.print("\n" + cmd + "\n");
    xSemaphoreGive(btUartMutex);
  }
}

void audio_process_i2s(int32_t* outBuff, int16_t validSamples, bool* continueI2S) {
  if (continueI2S) *continueI2S = true;
  if (!btConnected || validSamples <= 0 || !outBuff) return;
  if (!btUartMutex) btUartMutex = xSemaphoreCreateMutex();

  static int16_t pcm16[512];
  int idx = 0;
  while (idx < validSamples) {
    int chunk = min((int)(validSamples - idx), 512);
    for (int i = 0; i < chunk; i++) {
      pcm16[i] = (int16_t)(outBuff[idx + i] >> 16);
    }
    uint16_t byteLen = (uint16_t)(chunk * sizeof(int16_t));
    unsigned long t0 = millis();
    while (Serial1.availableForWrite() < (int)(byteLen + 5) && millis() - t0 < 5) {
      delayMicroseconds(100);
    }
    if (Serial1.availableForWrite() >= (int)(byteLen + 5)) {
      uint8_t lo = (uint8_t)(byteLen & 0xFF);
      uint8_t hi = (uint8_t)((byteLen >> 8) & 0xFF);
      uint8_t chk = (uint8_t)(0xAA ^ 0x55 ^ lo ^ hi);
      uint8_t hdr[5] = { 0xAA, 0x55, lo, hi, chk };
      if (xSemaphoreTake(btUartMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        Serial1.write(hdr, 5);
        Serial1.write((const uint8_t*)pcm16, byteLen);
        xSemaphoreGive(btUartMutex);
      }
    }
    idx += chunk;
  }
}

bool      sdShareViaLyrion = false; // false = Local DAC (offline), true = Stream via Lyrion even for self

static SemaphoreHandle_t sdBusMutex = nullptr;
String urlDecodeStr(const String& rawArg);

// --- USB mass storage

static int32_t onMscWrite(uint32_t lba, uint32_t offset, uint8_t* buffer, uint32_t bufsize) {
  uint32_t secSize = SD_MMC.sectorSize();
  if (secSize == 0) return -1;
  uint32_t numSec = bufsize / secSize;
  for (uint32_t i = 0; i < numSec; i++) {
    if (!SD_MMC.writeRAW(buffer + (i * secSize), lba + i)) {
      return -1;
    }
  }
  return bufsize;
}

static int32_t onMscRead(uint32_t lba, uint32_t offset, void* buffer, uint32_t bufsize) {
  uint32_t secSize = SD_MMC.sectorSize();
  if (secSize == 0) return -1;
  uint32_t numSec = bufsize / secSize;
  uint8_t* dst = (uint8_t*)buffer;
  for (uint32_t i = 0; i < numSec; i++) {
    if (!SD_MMC.readRAW(dst + (i * secSize), lba + i)) {
      return -1;
    }
  }
  return bufsize;
}

static bool onMscStartStop(uint8_t power_condition, bool start, bool load_eject) {
  if (load_eject) {
    pendingUsbToggle = true; // Auto-exit USB mode if user clicks "Eject" in Debian file manager!
  }
  return true;
}

#define MAX_BROWSE_ITEMS 500

// --- MicroSD Card (`SD_MMC` 4-bit: CLK=4, CMD=3, D0=5, D1=6, D2=42, D3=2) ---
#define SD_CLK_PIN 4
#define SD_CMD_PIN 3
#define SD_D0_PIN  5
#define SD_D1_PIN  6
#define SD_D2_PIN  42
#define SD_D3_PIN  2

bool        sdMounted       = false;
bool        playingFromSd   = false;
String      currentSdDir    = "/";
bool        sdRootCached    = false;
int         sdRootCacheCount = 0;

volatile int  pendingSdStep   = 0;     // -1 = Prev, +1 = Next (executed safely in loop())
volatile bool pendingSdToggle = false; // Play/Pause toggle executed safely in loop()
volatile int  pendingLmsTransport = 0; // 1 = Toggle Play/Pause, 2 = Prev, 3 = Next
volatile bool pendingSlimEof = false;


// --- Waveshare ESP32-S3-Knob-Touch-LCD-1.8 Hardware Pins ---
#define I2S_SWITCH_PIN  0   // HIGH = Route PCM5100A DAC to ESP32-S3
#define I2S_BCLK_PIN    39
#define I2S_WS_PIN      40
#define I2S_DOUT_PIN    41
#define ENCODER_A_PIN   8
#define ENCODER_B_PIN   7

// --- Lyrion Music Server (LMS) Discovery & Slimproto State ---
IPAddress lmsIP;
uint16_t  lmsHttpPort = 9000;
bool      lmsFound    = false;
char      lmsName[32] = "Searching LMS...";
char      playerId[20]; // Client MAC string ("aa:bb:cc:dd:ee:ff")
char activeTargetId[20]   = ""; // Empty = self (playerId), otherwise MAC/ID of controlled Lyrion player
char activeTargetName[36] = ""; // Display name of controlled player

const char* getTargetPlayerId() {
  return (activeTargetId[0] != '\0') ? activeTargetId : playerId;
}

bool isViewingLocalSd() {
  return playingFromSd && (activeTargetId[0] == '\0');
}
WiFiClient slimClient;
Audio      audio;

// --- Shared Playback & UI State ---
volatile int      curVolume    = 35;   // 0..100
int savedLocalVol = -1;
volatile bool     volDirty     = false;
volatile bool     isPlaying    = false;
volatile bool     uiNeedsSync  = true;
String            trackTitle   = String(PLAYER_NAME);
String            trackArtist  = "Connecting Wi-Fi...";
String            trackAlbum   = "";

unsigned long lastStatMs       = 0;
unsigned long lastMetaMs       = 0;
unsigned long lastDiscoverMs   = 0;
unsigned long lastVolSentMs    = 0;
uint32_t      streamStartMs    = 0;

// --- LVGL Widgets ---
static lv_obj_t* arc_vol       = nullptr;
static lv_obj_t* lbl_vol       = nullptr;
static lv_obj_t* lbl_server    = nullptr;
static lv_obj_t* lbl_title     = nullptr;
static lv_obj_t* lbl_artist    = nullptr;
static lv_obj_t* btn_play      = nullptr;
static lv_obj_t* lbl_play_icon = nullptr;

// --- Menu & Lyrion Library Browser State ---
enum UiScreen { SCREEN_PLAYER = 0, SCREEN_MENU = 1 };
volatile UiScreen activeScreen = SCREEN_PLAYER;
volatile int      menuIndex    = 0;
volatile bool     menuDirty    = false;

// --- PSRAM-Backed Browser & Queue Arrays (Frees ~50 KB Internal DMA DRAM for SDMMC!) ---
struct BrowseEntry {
  char label[72];
  char id[160];
  char cmd[24];
  bool hasItems;
  bool isPlayable;
};

BrowseEntry* browseItems = nullptr;
int          browseCount = 0;

char (*sdQueue)[160]     = nullptr;
int    sdQueueCount      = 0;
int    sdQueueIdx        = -1;
String lastPlayedSdPath  = "";
unsigned long sdTrackStartMs = 0;

struct BrowseLevel {
  String title;
  String cmd;
  String parentId;
  int    savedIndex;
};
BrowseLevel browseStack[6];
int         browseDepth = 0;

uint8_t     lcdBrightnessPct = 100;
uint8_t     coverDimPct      = 45;
volatile bool screenAsleep     = false;
volatile bool pendingWakeScreen = false;
static lv_obj_t* wake_overlay   = nullptr;
unsigned long sleepEnteredMs    = 0;
unsigned long lockPeekUntilMs   = 0;
unsigned long sleepTimerEndMs   = 0;   // 0 = disabled
int           sleepTimerOrigVol = -1;  // Stores volume before 10s fade-out
uint16_t               screenAutoSleepSec = 60; // 0 = Off, or 60 / 300 / 600 seconds (1m / 5m / 10m)
volatile unsigned long lastKnobActivityMs = 0;

String formatAutoSleepLabel() {
  if (screenAutoSleepSec == 0) return "Auto Screen Sleep: Off";
  return "Auto Screen Sleep: " + String(screenAutoSleepSec / 60) + "m";
}

Preferences prefs;

void saveSettingsToNvs() {
  if (!prefs.begin("knob_cfg", false)) return;
  prefs.putUChar("bright", lcdBrightnessPct);
  prefs.putUChar("dim", coverDimPct);
  prefs.putBool("sd_net", sdShareViaLyrion);
  prefs.putUShort("autosleep", screenAutoSleepSec);
  prefs.putString("target_id", String(activeTargetId));
  prefs.putString("target_name", String(activeTargetName));
  prefs.end();
  Serial.println("[NVS] Settings saved");
}

void loadSettingsFromNvs() {
  if (!prefs.begin("knob_cfg", true)) return;
  lcdBrightnessPct   = prefs.getUChar("bright", 100);
  coverDimPct        = prefs.getUChar("dim", 45);
  sdShareViaLyrion   = prefs.getBool("sd_net", false);
  screenAutoSleepSec = prefs.getUShort("autosleep", 60);

  String savedId   = prefs.getString("target_id", "");
  String savedName = prefs.getString("target_name", "");
  snprintf(activeTargetId, sizeof(activeTargetId), "%s", savedId.c_str());
  snprintf(activeTargetName, sizeof(activeTargetName), "%s", savedName.c_str());
  prefs.end();

  Serial.printf("[NVS] Loaded -> bright=%u%%, dim=%u%%, sd_net=%d, autosleep=%us, target='%s'\n",
                lcdBrightnessPct, coverDimPct, sdShareViaLyrion ? 1 : 0,
                screenAutoSleepSec, activeTargetName);
}

String formatSleepTimerLabel() {
  if (sleepTimerEndMs == 0) return "Sleep Timer: Off";
  long remMs = (long)(sleepTimerEndMs - millis());
  if (remMs <= 0) return "Sleep Timer: 0m";
  int remMin = (int)((remMs + 59999L) / 60000L);
  return "Sleep Timer: " + String(remMin) + "m";
}

static lv_obj_t* lock_panel     = nullptr;
static lv_obj_t* track_unlock   = nullptr;
static lv_obj_t* pill_unlock    = nullptr;
static lv_obj_t* lbl_lock_hint  = nullptr;


void sleepScreenNow() {
  screenAsleep    = true;
  sleepEnteredMs  = millis();
  lockPeekUntilMs = 0;
  if (pill_unlock) lv_obj_set_x(pill_unlock, 4);
  if (lbl_lock_hint) lv_obj_set_style_text_opa(lbl_lock_hint, LV_OPA_COVER, 0);
  if (lock_panel) lv_obj_clear_flag(lock_panel, LV_OBJ_FLAG_HIDDEN);
  setUpdutySubdivide(0);
}

void peekLockScreen() {
  if (!screenAsleep) return;
  if (millis() - sleepEnteredMs < 500) return;
  lockPeekUntilMs = millis() + 3500;
  uint8_t peekPwm = max((uint8_t)35, (uint8_t)((lcdBrightnessPct * 255) / 400));
  setUpdutySubdivide(peekPwm);
}

void wakeScreenNow() {
  if (!screenAsleep) return;
  screenAsleep    = false;
  lockPeekUntilMs = 0;
  lv_disp_trig_activity(NULL);
  if (lock_panel) lv_obj_add_flag(lock_panel, LV_OBJ_FLAG_HIDDEN);
  uint8_t pwm = (uint8_t)((lcdBrightnessPct * 255) / 100);
  if (pwm == 0) pwm = 64;
  setUpdutySubdivide(pwm);
  uiNeedsSync = true;
}

// --- Cover Art PSRAM Buffers & Built-in TJpgD Decoder ---
static uint8_t*     coverJpgBuf      = nullptr;
static uint16_t*    coverRgbBuf      = nullptr;
static lv_obj_t*    img_cover        = nullptr;
static lv_img_dsc_t coverImgDsc;
volatile bool       coverNeedsRedraw = false;
String              lastCoverKey     = "";
unsigned long       lastCoverTryMs   = 0;

struct JpgMemCtx {
  const uint8_t* data;
  size_t len;
  size_t pos;
};

static size_t jpgInputCb(JDEC* jd, uint8_t* buff, size_t nbyte) {
  JpgMemCtx* ctx = (JpgMemCtx*)jd->device;
  size_t rem = (ctx->pos < ctx->len) ? (ctx->len - ctx->pos) : 0;
  size_t toRead = (nbyte < rem) ? nbyte : rem;
  if (buff && toRead > 0) {
    memcpy(buff, ctx->data + ctx->pos, toRead);
  }
  ctx->pos += toRead;
  return toRead;
}

static int jpgOutputCb(JDEC* jd, void* bitmap, JRECT* rect) {
  if (!coverRgbBuf) return 0;
  uint8_t* src = (uint8_t*)bitmap; // 3 bytes per pixel (R, G, B)
  int w = rect->right - rect->left + 1;
  int h = rect->bottom - rect->top + 1;

  for (int row = 0; row < h; row++) {
    int dstY = rect->top + row;
    if (dstY >= 360) break;
    for (int col = 0; col < w; col++) {
      int dstX = rect->left + col;
      if (dstX >= 360) { src += 3; continue; }
      // Dim RGB888 to 45% brightness so artwork never blinds or washes out text
      uint16_t r = (src[0] * coverDimPct) / 100;
      uint16_t g = (src[1] * coverDimPct) / 100;
      uint16_t b = (src[2] * coverDimPct) / 100;
      src += 3;
      uint16_t rgb565 = ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
      // Byte-swap for SH8601 QSPI panel
      coverRgbBuf[dstY * 360 + dstX] = (rgb565 >> 8) | (rgb565 << 8);
    }
  }
  return 1;
}

// --- Rotary Encoder Callbacks (Waveshare bidi_switch_knob) ---
static knob_handle_t s_knob = nullptr;

volatile float menuVelocity = 0.0f; // Positive = scroll forward, Negative = scroll backward

static void on_knob_left(void* arg, void* data) {
  lastKnobActivityMs = millis();
  if (screenAsleep) {
    pendingWakeScreen = true;
    return;
  }
  if (activeScreen == SCREEN_MENU) {
    if (browseCount > 0) {
      static unsigned long lastLeftMs = 0;
      unsigned long now = millis();
      unsigned long dt = now - lastLeftMs;
      lastLeftMs = now;

      menuIndex = (menuIndex - 1 + browseCount) % browseCount;
      menuDirty = true;

      // Fast spin (< 85 ms between clicks) builds smooth coasting momentum
      if (dt > 0 && dt < 85 && browseCount > 6) {
        float boost = (85.0f - (float)dt) / 28.0f; // up to ~3 items/frame
        menuVelocity = max(menuVelocity - boost, -4.5f);
      } else {
        menuVelocity = 0.0f;
      }
    }
    return;
  }
  int v = curVolume - 3;
  if (v < 0) v = 0;
  curVolume = v;
  volDirty = true;
  uiNeedsSync = true;
}

static void on_knob_right(void* arg, void* data) {
  lastKnobActivityMs = millis();
  if (screenAsleep) {
    pendingWakeScreen = true;
    return;
  }
  if (activeScreen == SCREEN_MENU) {
    if (browseCount > 0) {
      static unsigned long lastRightMs = 0;
      unsigned long now = millis();
      unsigned long dt = now - lastRightMs;
      lastRightMs = now;

      menuIndex = (menuIndex + 1) % browseCount;
      menuDirty = true;

      // Fast spin (< 85 ms between clicks) builds smooth coasting momentum
      if (dt > 0 && dt < 85 && browseCount > 6) {
        float boost = (85.0f - (float)dt) / 28.0f;
        menuVelocity = min(menuVelocity + boost, 4.5f);
      } else {
        menuVelocity = 0.0f;
      }
    }
    return;
  }
  int v = curVolume + 3;
  if (v > 100) v = 100;
  curVolume = v;
  volDirty = true;
  uiNeedsSync = true;
}

// --- Lyrion JSON-RPC Helper ---
String sendLmsJsonRpc(const String& cmdArrayJson) {
  if (!lmsFound || WiFi.status() != WL_CONNECTED) return "";

  bool isServerCmd = cmdArrayJson.startsWith("[\"players\"");
  const char* target = isServerCmd ? "" : getTargetPlayerId();
  String payload = "{\"id\":1,\"method\":\"slim.request\",\"params\":[\"" + String(target) + "\"," + cmdArrayJson + "]}";

  WiFiClient client;
  client.setTimeout(1200);
  if (!client.connect(lmsIP, lmsHttpPort)) {
    Serial.printf("[RPC] Connect failed %s:%u\n", lmsIP.toString().c_str(), lmsHttpPort);
    return "";
  }

  client.print("POST /jsonrpc.js HTTP/1.0\r\n");
  client.print("Host: " + lmsIP.toString() + ":" + String(lmsHttpPort) + "\r\n");
  client.print("Content-Type: application/json\r\n");
  client.print("Connection: close\r\n");
  client.print("Content-Length: " + String(payload.length()) + "\r\n\r\n");
  client.print(payload);

  // Wait up to 1200ms for response start
  unsigned long t0 = millis();
  while (!client.available() && client.connected() && millis() - t0 < 1200) {
    delay(2);
  }

  // Read full HTTP response until server closes AND RX buffer stays empty
  String raw;
  raw.reserve(2048);
  unsigned long lastRxMs = millis();
  while (millis() - lastRxMs < 1200) {
    bool gotData = false;
    while (client.available()) {
      raw += (char)client.read();
      gotData = true;
    }
    if (gotData) {
      lastRxMs = millis();
    } else if (!client.connected()) {
      break;
    } else {
      delay(1);
    }
  }
  client.stop();

  int bodyStart = raw.indexOf("\r\n\r\n");
  if (bodyStart < 0) {
    Serial.printf("[RPC] Bad HTTP resp (%d bytes) target='%s' cmd=%s\n", raw.length(), target, cmdArrayJson.c_str());
    return "";
  }
  return raw.substring(bodyStart + 4);
}



String extractJsonField(const String& json, const char* key) {
  String pat = String("\"") + key + "\":";
  int idx = json.indexOf(pat);
  if (idx < 0) return "";
  int start = idx + pat.length();
  while (start < (int)json.length() && (json.charAt(start) == ' ' || json.charAt(start) == '\t')) {
    start++;
  }
  if (start >= (int)json.length() || json.charAt(start) != '"') return "";
  start++; // skip opening quote

  String out;
  for (int i = start; i < (int)json.length(); i++) {
    char c = json.charAt(i);
    if (c == '\\' && i + 1 < (int)json.length()) {
      char nxt = json.charAt(++i);
      if (nxt == '"' || nxt == '\\' || nxt == '/') out += nxt;
      continue;
    }
    if (c == '"') break;
    out += c;
  }
  return out;
}


int findJsonArrayStart(const String& json, const char* keySuffix) {
  int k = json.indexOf(keySuffix);
  if (k < 0) return -1;
  int colon = json.indexOf(':', k + strlen(keySuffix));
  if (colon < 0) return -1;
  return json.indexOf('[', colon + 1);
}

// --- Lyrion UDP Auto-Discovery (Port 3483) ---
bool discoverLyrionServer() {
  WiFiUDP udp;
  if (!udp.begin(0)) return false;

  const uint8_t pkt[] = {
    'e',
    'I', 'P', 'A', 'D', 0,
    'N', 'A', 'M', 'E', 0,
    'J', 'S', 'O', 'N', 0
  };

  udp.beginPacket(IPAddress(255, 255, 255, 255), 3483);
  udp.write(pkt, sizeof(pkt));
  udp.endPacket();

  unsigned long start = millis();
  while (millis() - start < 700) {
    int len = udp.parsePacket();
    if (len > 1) {
      uint8_t buf[128];
      int n = udp.read(buf, sizeof(buf) - 1);
      if (n > 1 && buf[0] == 'E') {
        lmsIP = udp.remoteIP();
        lmsHttpPort = 9000;
        snprintf(lmsName, sizeof(lmsName), "LMS (%s)", lmsIP.toString().c_str());

        int pos = 1;
        while (pos + 5 <= n) {
          char tag[5] = { (char)buf[pos], (char)buf[pos+1], (char)buf[pos+2], (char)buf[pos+3], 0 };
          uint8_t tlen = buf[pos + 4];
          pos += 5;
          if (pos + tlen > n) break;
          char val[64] = {0};
          memcpy(val, &buf[pos], min((int)tlen, 63));
          if (strcmp(tag, "NAME") == 0 && tlen > 0) {
            snprintf(lmsName, sizeof(lmsName), "%s", val);
          } else if (strcmp(tag, "JSON") == 0 && tlen > 0) {
            uint16_t p = (uint16_t)atoi(val);
            if (p > 0) lmsHttpPort = p;
          }
          pos += tlen;
        }
        lmsFound = true;
        Serial.printf("Found LMS: %s at %s:%u\n", lmsName, lmsIP.toString().c_str(), lmsHttpPort);
        udp.stop();
        uiNeedsSync = true;
        return true;
      }
    }
    delay(10);
  }
  udp.stop();

    // Cross-subnet fallback if UDP broadcast discovery did not find a local server
  if (strlen(LMS_IP_CFG) > 0) {
    IPAddress parsedIp;
    if (parsedIp.fromString(LMS_IP_CFG)) {
      lmsIP       = parsedIp;
      lmsHttpPort = LMS_PORT_CFG;
      snprintf(lmsName, sizeof(lmsName), "%s", LMS_IP_CFG);
      lmsFound    = true;
      uiNeedsSync = true;
      Serial.printf("[LMS] UDP discovery missed; using fallback LMS_IP=%s:%u\n", LMS_IP_CFG, lmsHttpPort);
      return true;
    } else {
      Serial.printf("[LMS] Invalid LMS_IP in 00-Settings.txt: '%s'\n", LMS_IP_CFG);
    }
  }
  return false;
}

// --- Slimproto Protocol Helpers (Port 3483) ---
void sendSlimPacket(const char* op4, const uint8_t* payload, uint32_t len) {
  if (!slimClient.connected()) return;
  uint8_t hdr[8];
  memcpy(hdr, op4, 4);
  hdr[4] = (len >> 24) & 0xFF;
  hdr[5] = (len >> 16) & 0xFF;
  hdr[6] = (len >> 8)  & 0xFF;
  hdr[7] = len & 0xFF;
  slimClient.write(hdr, 8);
  if (len > 0 && payload != nullptr) {
    slimClient.write(payload, len);
  }
}

void sendSlimSetdName() {
  uint32_t nameLen = strlen(PLAYER_NAME) + 1;
  uint8_t* buf = (uint8_t*)calloc(1, 1 + nameLen);
  if (!buf) return;
  buf[0] = 0x00; // 0x00 = Player Name
  memcpy(&buf[1], PLAYER_NAME, nameLen);
  sendSlimPacket("SETD", buf, 1 + nameLen);
  free(buf);
}

void sendSlimHelo() {
  uint8_t mac[6];
  WiFi.macAddress(mac);
  snprintf(playerId, sizeof(playerId), "%02x:%02x:%02x:%02x:%02x:%02x",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

  String caps = String("Model=squeezelite,ModelName=SqueezeLite,AccuratePlayPoints=0,HasDigitalOut=1,") +
                "MaxSampleRate=48000,aac,ogg,flc,mp3,pcm";

  uint32_t totalLen = 36 + caps.length();
  uint8_t* buf = (uint8_t*)calloc(1, totalLen);
  if (!buf) return;

  buf[0] = 12; // DeviceID = 12 (Squeezelite)
  buf[1] = 1;  // Revision = 1
  memcpy(&buf[2], mac, 6);
  buf[34] = 'E';
  buf[35] = 'N';
  memcpy(&buf[36], caps.c_str(), caps.length());

  sendSlimPacket("HELO", buf, totalLen);
  free(buf);
  sendSlimSetdName();
  Serial.printf("[SLIM] Sent HELO + SETD (%s, MAC=%s)\n", PLAYER_NAME, playerId);
}

void sendSlimStat(const char* eventCode4) {
  uint8_t stat[53] = {0};
  memcpy(&stat[0], eventCode4, 4);
  bool isEndEvent = (strcmp(eventCode4, "STMd") == 0 || strcmp(eventCode4, "STMu") == 0 || strcmp(eventCode4, "STMf") == 0);
  uint32_t elapsedMs  = (isPlaying || isEndEvent) ? (millis() - streamStartMs) : 0;
  uint32_t elapsedSec = elapsedMs / 1000;

  uint32_t bufSize = 131072;
  uint32_t bufFull = (!isEndEvent && isPlaying) ? 98304 : 0;
  stat[14] = (bufSize >> 24) & 0xFF; stat[15] = (bufSize >> 16) & 0xFF;
  stat[16] = (bufSize >> 8)  & 0xFF; stat[17] = bufSize & 0xFF;
  stat[18] = (bufFull >> 24) & 0xFF; stat[19] = (bufFull >> 16) & 0xFF;
  stat[20] = (bufFull >> 8)  & 0xFF; stat[21] = bufFull & 0xFF;

  // Report non-zero bytesReceived (64-bit at bytes 22..29) so Lyrion accepts STMd/STMu as valid end-of-stream
  uint64_t bytesRx = (uint64_t)max((uint32_t)1, elapsedSec) * 16000ULL;
  stat[26] = (bytesRx >> 24) & 0xFF; stat[27] = (bytesRx >> 16) & 0xFF;
  stat[28] = (bytesRx >> 8)  & 0xFF; stat[29] = bytesRx & 0xFF;

  stat[30] = (elapsedSec >> 24) & 0xFF; stat[31] = (elapsedSec >> 16) & 0xFF;
  stat[32] = (elapsedSec >> 8)  & 0xFF; stat[33] = elapsedSec & 0xFF;

  stat[41] = (elapsedMs >> 24) & 0xFF; stat[42] = (elapsedMs >> 16) & 0xFF;
  stat[43] = (elapsedMs >> 8)  & 0xFF; stat[44] = elapsedMs & 0xFF;

  sendSlimPacket("STAT", stat, sizeof(stat));
}

void handleSlimServerFrame() {
  while (slimClient.connected() && slimClient.available() >= 2) {
    uint8_t lenBuf[2];
    slimClient.readBytes(lenBuf, 2);
    uint16_t frameLen = ((uint16_t)lenBuf[0] << 8) | lenBuf[1];
    if (frameLen < 4 || frameLen > 2048) {
      slimClient.flush();
      return;
    }

    unsigned long t0 = millis();
    while (slimClient.available() < frameLen && millis() - t0 < 500) {
      delay(2);
    }
    if (slimClient.available() < frameLen) return;

    uint8_t* frame = (uint8_t*)malloc(frameLen);
    if (!frame) return;
    slimClient.readBytes(frame, frameLen);

    char cmd[5] = { (char)frame[0], (char)frame[1], (char)frame[2], (char)frame[3], 0 };

    if (strcmp(cmd, "setd") == 0 && frameLen >= 5) {
      if (frame[4] == 0x00) {
        sendSlimSetdName();
      }
    }
    else if (strcmp(cmd, "strm") == 0 && frameLen >= 28) {
      char sub = (char)frame[4];
      if (sub == 's') {
        uint16_t port = ((uint16_t)frame[22] << 8) | frame[23];
        if (port == 0) port = lmsHttpPort;
        uint32_t srvIpRaw = ((uint32_t)frame[24] << 24) | ((uint32_t)frame[25] << 16) |
                            ((uint32_t)frame[26] << 8)  | frame[27];
        IPAddress streamHost = (srvIpRaw != 0) ? IPAddress(frame[24], frame[25], frame[26], frame[27]) : lmsIP;

        String httpReq = "";
        for (uint16_t i = 28; i < frameLen; i++) {
          httpReq += (char)frame[i];
        }
        String streamPath = "/stream.mp3?player=" + String(playerId);
        int sp1 = httpReq.indexOf(' ');
        int sp2 = (sp1 >= 0) ? httpReq.indexOf(' ', sp1 + 1) : -1;
        if (sp1 >= 0 && sp2 > sp1) {
          streamPath = httpReq.substring(sp1 + 1, sp2);
        }

        // If Lyrion Net is streaming a local .m4a file back to this knob, play it directly via native CODEC_M4A
        bool playedDirectM4a = false;
        if (streamPath.startsWith("/sd/")) {
          int pPos = streamPath.indexOf("?p=");
          if (pPos >= 0) {
            String sdPath = urlDecodeStr(streamPath.substring(pPos + 3));
            if (!sdPath.startsWith("/")) sdPath = "/" + sdPath;
            String lowerSd = sdPath;
            lowerSd.toLowerCase();
            if (lowerSd.endsWith(".m4a")) {
              if (sdBusMutex) xSemaphoreTake(sdBusMutex, portMAX_DELAY);
              bool exists = SD_MMC.exists(sdPath.c_str());
              if (sdBusMutex) xSemaphoreGive(sdBusMutex);
              if (exists) {
                Serial.printf("[SLIM] Direct SD M4A: %s\n", sdPath.c_str());
                audio.stopSong();
                playingFromSd = false; // Keep Lyrion Net active for transport & EOF!
                sendSlimStat("STMc");
                if (sdBusMutex) xSemaphoreTake(sdBusMutex, portMAX_DELAY);
                audio.connecttoFS(SD_MMC, sdPath.c_str());
                if (sdBusMutex) xSemaphoreGive(sdBusMutex);
                playedDirectM4a = true;
              }
            }
          }
        }

        if (!playedDirectM4a) {
          String hostStr = (streamHost == WiFi.localIP()) ? String("127.0.0.1") : streamHost.toString();
          String streamUrl = "http://" + hostStr + ":" + String(port) + streamPath;
          Serial.printf("[SLIM] Stream URL: %s\n", streamUrl.c_str());
          audio.stopSong();
          playingFromSd = false;
          sendSlimStat("STMc");
          audio.connecttohost(streamUrl.c_str());
        }

        isPlaying = true;
        streamStartMs = millis();
        sendSlimStat("STMs");
        sendSlimStat("STMa");
        lastMetaMs = 0;
        uiNeedsSync = true;
      }
      else if (sub == 'q') {
        if (!playingFromSd) {
          audio.stopSong();
          isPlaying = false;
          sendSlimStat("STMf");
          uiNeedsSync = true;
        }
      }
      else if (sub == 'p') {
        if (!playingFromSd) {
          if (audio.isRunning()) audio.pauseResume();
          isPlaying = false;
          sendSlimStat("STMp");
          uiNeedsSync = true;
        }
      }
      else if (sub == 'u') {
        if (!playingFromSd) {
          if (!audio.isRunning()) audio.pauseResume();
          isPlaying = true;
          sendSlimStat("STMr");
          uiNeedsSync = true;
        }
      }
      else if (sub == 't') {
        sendSlimStat("STMt");
      }
    }
    else if (strcmp(cmd, "audg") == 0 && frameLen >= 18) {
      // Only sync local audg to curVolume when controlling self (not a remote player)
      if (!playingFromSd && activeTargetId[0] == '\0' && (millis() - lastVolSentMs > 600)) {
        uint32_t gain = ((uint32_t)frame[14] << 24) | ((uint32_t)frame[15] << 16) |
                        ((uint32_t)frame[16] << 8)  | frame[17];
        int pct = constrain((int)((gain * 100UL + 32768UL) / 65536UL), 0, 100);
        audio.setVolume(volumePctToI2sSteps(pct));
        uiNeedsSync = true;
      }
    }

    free(frame);
  }
}

// --- Touch Button Handlers (Execute Inside LVGL Task) ---
static void on_btn_play_clicked(lv_event_t* e) {
  if (usbMscActive) {
    pendingUsbToggle = true;
    return;
  }
  if (isViewingLocalSd()) {
    pendingSdToggle = true;
    return;
  }
  bool wasPlaying = isPlaying;
  isPlaying = !wasPlaying; // Instant UI icon feedback
  uiNeedsSync = true;
  pendingLmsTransport = wasPlaying ? 4 : 1; // 4 = Pause/Stop, 1 = Play
}

static void on_btn_prev_clicked(lv_event_t* e) {
  if (screenAsleep) { wakeScreenNow(); return; }
  if (isViewingLocalSd() && sdQueueCount > 0) {
    pendingSdStep = -1;
    return;
  }
  pendingLmsTransport = 2;
}

static void on_btn_next_clicked(lv_event_t* e) {
  if (screenAsleep) { wakeScreenNow(); return; }
  if (isViewingLocalSd() && sdQueueCount > 0) {
    pendingSdStep = 1;
    return;
  }
  pendingLmsTransport = 3;
}

void audio_eof_mp3(const char* info) {
  Serial.println("[EOF] Track finished");
  if (playingFromSd && sdQueueCount > 0) {
    pendingSdStep = 1;
  } else if (!playingFromSd) {
    pendingSlimEof = true;
  }
}

void audio_eof_stream(const char* info) {
  if (playingFromSd && sdQueueCount > 0) {
    pendingSdStep = 1;
  }
}

void audio_info(const char* info) {
  if (info != nullptr) Serial.printf("[AUDIO] %s\n", info);
  if (!playingFromSd || sdQueueCount <= 0 || info == nullptr) return;
  if (strstr(info, "End of file") != nullptr || strstr(info, "stream ready") == nullptr && strstr(info, "EOF") != nullptr) {
    pendingSdStep = 1;
  }
}

static lv_obj_t* menu_panel      = nullptr;
static lv_obj_t* lbl_menu_header = nullptr;
static lv_obj_t* arc_menu_scroll = nullptr;
static lv_obj_t* lbl_menu_count  = nullptr;
static lv_obj_t* menu_row_btns[5];
static lv_obj_t* menu_row_lbls[5];
static int renderedRowIdx[5] = { -1, -1, -1, -1, -1 };

volatile int     pendingMenuExec = -1;
volatile bool    pendingMenuBack = false;
volatile bool    pendingOpenMenu = false;

static void on_open_menu_clicked(lv_event_t* e) {
  if (screenAsleep) { wakeScreenNow(); return; }
  pendingOpenMenu = true;
}

static void on_menu_back_clicked(lv_event_t* e) {
  pendingMenuBack = true;
}

static bool menuDragActive = false;

static void on_menu_row_clicked(lv_event_t* e) {
  if (menuDragActive) return;
  int slot = (int)(intptr_t)lv_event_get_user_data(e);
  if (slot >= 0 && slot < 4) {
    int idx = renderedRowIdx[slot];
    if (idx >= 0 && idx < browseCount) {
      menuIndex = idx;
      pendingMenuExec = idx;
    }
  }
}

bool viewingBtMenu = false;
void setBluetoothSubmenu();

void pollBtBridgeUart() {
  static String rxLine = "";
  while (Serial1.available()) {
    char c = (char)Serial1.read();
    if (c == '\n') {
      rxLine.trim();
      if (rxLine.length() > 0) {
        Serial.printf("[BT-UART] %s\n", rxLine.c_str());
      }
    if (rxLine.startsWith("READY|")) {
      btConnected  = false;
      btActiveName = "";
      btStatusText = "Disconnected";
      if (viewingBtMenu) setBluetoothSubmenu();
    } else if (rxLine == "SCANNING|0") {
        if (!btConnected && btStatusText == "Scanning...") {
          btStatusText = (btFoundCount > 0) ? "Select Speaker" : "None found";
        }
        if (viewingBtMenu) {
          setBluetoothSubmenu();
        }
      } else if (rxLine.startsWith("DEV|")) {
        // DEV|<mac>|<name>|<rssi>
        int p1 = rxLine.indexOf('|', 4);
        int p2 = (p1 > 0) ? rxLine.indexOf('|', p1 + 1) : -1;
        String devName = (p1 > 0 && p2 > p1) ? rxLine.substring(p1 + 1, p2) : "";
        devName.trim();
        if (devName.length() > 0 && btFoundCount < 16) {
          bool dup = false;
          for (int i = 0; i < btFoundCount; i++) {
            if (btFoundNames[i] == devName) { dup = true; break; }
          }
          if (!dup) {
            btFoundNames[btFoundCount++] = devName;
            Serial.printf("[BT-S3] Discovered speaker: %s\n", devName.c_str());
            if (viewingBtMenu) {
              setBluetoothSubmenu();
            }
          }
        }
      } else if (rxLine.startsWith("SAVED|")) {
        // SAVED|<mac>|<name>
        int p1 = rxLine.indexOf('|', 6);
        String mac  = (p1 > 6) ? rxLine.substring(6, p1) : "";
        String name = (p1 > 6) ? rxLine.substring(p1 + 1) : "";
        mac.trim();
        name.trim();
        if (mac.length() == 17 && name.length() > 0) {
          int existing = -1;
          for (int i = 0; i < btSavedCount; i++) {
            if (btSavedMacs[i].equalsIgnoreCase(mac)) { existing = i; break; }
          }
          if (existing >= 0) {
            btSavedNames[existing] = name;
          } else if (btSavedCount < 6) {
            btSavedMacs[btSavedCount]  = mac;
            btSavedNames[btSavedCount] = name;
            btSavedCount++;
          }
          if (viewingBtMenu) setBluetoothSubmenu();
        }
      } else if (rxLine.startsWith("STATE|")) {
        // STATE|<CONNECTED|CONNECTING|DISCONNECTED>|<name>
        int p1 = rxLine.indexOf('|', 6);
        String st  = (p1 > 6) ? rxLine.substring(6, p1) : rxLine.substring(6);
        String nm  = (p1 > 6) ? rxLine.substring(p1 + 1) : "";
        nm.trim();
        if (st == "CONNECTED") {
          btConnected  = true;
          if (nm.length() > 0) btActiveName = nm;
          btStatusText = (btActiveName.length() > 0) ? ("Connected: " + btActiveName) : "Connected";
          btSendCmd("CMD|MUTE|1");
        } else if (st == "CONNECTING") {
          btConnected  = false;
          if (nm.length() > 0) btActiveName = nm;
          btStatusText = (btActiveName.length() > 0) ? ("Connecting: " + btActiveName) : "Connecting...";
        } else {
          btConnected  = false;
          btActiveName = "";
          btStatusText = "Disconnected";
          btSendCmd("CMD|MUTE|0");
        }
        Serial.printf("[BT-S3] %s\n", btStatusText.c_str());
        if (viewingBtMenu) {
          setBluetoothSubmenu();
        }
      }
      rxLine = "";
    } else if (c >= 32 && c < 127) {
      rxLine += c;
    }
  }
}

void setRootMenu();
void setMyMusicSubmenu();
void setSettingsSubmenu();
void fetchLmsBrowseList(const String& cmd, const String& itemId);
void loadSdDirectory(const String& dirPath);
void playSdTrackAtIndex(int idx);

void enableUsbMassStorage() {
  if (!sdMounted || usbMscActive) return;
  audio.stopSong();
  playingFromSd = false;
  isPlaying = false;

  // Temporarily switch SD_MMC to 4-bit 40 MHz mode for maximum USB transfer throughput
  SD_MMC.end();
  delay(30);
  SD_MMC.setPins(SD_CLK_PIN, SD_CMD_PIN, SD_D0_PIN, SD_D1_PIN, SD_D2_PIN, SD_D3_PIN);
  if (!SD_MMC.begin("/sdcard", false, false, 40000)) {
    // Fallback to 1-bit if 4-bit fails
    SD_MMC.begin("/sdcard", true, false, 20000);
  }

  uint32_t secCount = SD_MMC.numSectors();
  uint16_t secSize  = SD_MMC.sectorSize();
  if (secCount == 0 || secSize == 0) return;

  msc.vendorID("Waveshre");
  msc.productID("SqueezeKnob SD");
  msc.productRevision("1.0");
  msc.onRead(onMscRead);
  msc.onWrite(onMscWrite);
  msc.onStartStop(onMscStartStop);
  msc.mediaPresent(true);
  msc.begin(secCount, secSize);
  USB.begin();

  usbMscActive = true;
  trackTitle   = "USB Drive Active";
  trackArtist  = "Tap screen to eject";
  activeScreen = SCREEN_PLAYER;
  menuDirty    = true;
  uiNeedsSync  = true;
  Serial.printf("[USB] Mounted SD as 4-bit USB Mass Storage (%u sectors x %u B)\n", secCount, secSize);
}

void disableUsbMassStorage() {
  if (!usbMscActive) return;
  msc.mediaPresent(false);
  msc.end();
  usbMscActive = false;

  // Remount SD_MMC so newly copied music is immediately visible
  SD_MMC.end();
  delay(50);
  SD_MMC.setPins(SD_CLK_PIN, SD_CMD_PIN, SD_D0_PIN, SD_D1_PIN, SD_D2_PIN, SD_D3_PIN);
  sdMounted = SD_MMC.begin("/sdcard", true, false, 20000);
    if (sdMounted) {
    LMS_IP_CFG[0] = '\0';
    LMS_PORT_CFG  = 9000;
    loadOrCreateSdSettings();
    if (strlen(WIFI_SSID) > 0 && strcmp(WIFI_SSID, "YOUR_WIFI_SSID") != 0) {
      lmsFound = false;
      if (slimClient.connected()) slimClient.stop();
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASS);
    }
  }

  trackTitle  = String(PLAYER_NAME);
  trackArtist = sdMounted ? "SD Card Ready" : "SD Remount Failed";
  uiNeedsSync = true;
  Serial.println("[USB] Ejected USB Mass Storage & remounted SD_MMC");
}

void enterRomBootloader() {
  audio.stopSong();
  playingFromSd = false;
  isPlaying = false;

  // Hide menu overlay and show clear "Bootloader Flashing Mode" banner
  activeScreen = SCREEN_PLAYER;
  menuDirty    = true;
  trackTitle   = "BOOTLOADER MODE";
  trackArtist  = "Click Upload in IDE";
  lmsName[0]   = '\0';
  uiNeedsSync  = true;

  // Wait 350ms so LVGL timer renders the "BOOTLOADER MODE" screen before rebooting
  unsigned long t0 = millis();
  while (millis() - t0 < 350) {
    delay(10);
  }

  usb_persist_restart(RESTART_BOOTLOADER);
}


void fetchLmsPlayersList() {
  browseCount = 0;
  String resp = sendLmsJsonRpc("[\"players\",0,25]");
  int arrStart = findJsonArrayStart(resp, "\"players_loop\"");
  if (arrStart < 0) {
    setBrowseEntry(0, "No Players Found", "", "noop", false, false);
    browseCount = 1;
    menuIndex = 0;
    menuDirty = true;
    return;
  }

  int pos = arrStart + 1;
  while (pos < (int)resp.length() && browseCount < MAX_BROWSE_ITEMS) {
    int objStart = resp.indexOf('{', pos);
    if (objStart < 0) break;
    int depth = 0, objEnd = -1;
    for (int i = objStart; i < (int)resp.length(); i++) {
      if (resp.charAt(i) == '{') depth++;
      else if (resp.charAt(i) == '}') {
        depth--;
        if (depth == 0) { objEnd = i; break; }
      }
    }
    if (objEnd < 0) break;

    String itemJson = resp.substring(objStart, objEnd + 1);
    pos = objEnd + 1;

    String pName = extractJsonField(itemJson, "name");
    String pId   = extractJsonField(itemJson, "playerid");
    if (pName.length() > 0 && pId.length() > 0) {
      bool isCurrent = (pId == String(getTargetPlayerId()));
      String prefix = isCurrent ? (LV_SYMBOL_OK " ") : (LV_SYMBOL_AUDIO " ");
      // Store player name in cmd field and playerid in id field
      setBrowseEntry(browseCount++, prefix + pName, pId, "select_player", false, false);
    }
  }

  if (browseCount == 0) {
    setBrowseEntry(0, "No Players Found", "", "noop", false, false);
    browseCount = 1;
  }
  menuIndex = 0;
  menuDirty = true;
}


void handleMenuActionsInLoop() {
  if (pendingOpenMenu) {
    pendingOpenMenu = false;
    menuVelocity = 0.0f;
    setRootMenu();
    activeScreen = SCREEN_MENU;
    menuDirty = true;
  }

  if (pendingMenuBack) {
    pendingMenuBack = false;
    menuVelocity = 0.0f;
    if (browseDepth <= 0) {
      activeScreen = SCREEN_PLAYER;
      menuDirty = true;
    } else {
      browseDepth--;
      BrowseLevel prev = browseStack[browseDepth];
      if (prev.cmd == "root") setRootMenu();
      else if (prev.cmd == "root_mymusic") setMyMusicSubmenu();
      else if (prev.cmd == "root_settings") setSettingsSubmenu();
      else if (prev.cmd == "root_bt") setBluetoothSubmenu();
      else if (prev.cmd == "sd_dir") loadSdDirectory(prev.parentId);
      else fetchLmsBrowseList(prev.cmd, prev.parentId);

      if (prev.savedIndex >= 0 && prev.savedIndex < browseCount) {
        menuIndex = prev.savedIndex;
        menuDirty = true;
      }
    }
  }

  if (pendingMenuExec >= 0) {
    int idx = pendingMenuExec;
    pendingMenuExec = -1;
    menuVelocity = 0.0f;
    if (idx >= browseCount) return;

    String itemLabel    = browseItems[idx].label;
    String itemId       = browseItems[idx].id;
    String itemCmd      = browseItems[idx].cmd;
    bool   itemHasItems = browseItems[idx].hasItems;

    if (itemCmd == "root_mymusic") {
      if (browseDepth < 5) browseStack[browseDepth++] = { "Menu", "root", "", idx };
      setMyMusicSubmenu();
    }
    else if (itemCmd == "root_settings") {
      if (browseDepth < 5) browseStack[browseDepth++] = { "Menu", "root", "", idx };
      setSettingsSubmenu();
    }
    else if (itemCmd == "root_screen") {
      if (browseDepth < 6) {
        browseStack[browseDepth++] = { "Screen", "root_settings", "", idx };
      }
      setScreenSubmenu();
    } 
    else if (itemCmd == "root_bt") {
      if (browseDepth < 6) {
        browseStack[browseDepth++] = { "Bluetooth", "root_settings", "", idx };
      }
      btSavedCount = 0;
      btSendCmd("CMD|QUERY");
      setBluetoothSubmenu();
    }
    else if (itemCmd == "bt_conn") {
      btStatusText = "Connecting: " + itemId;
      btSendCmd("CMD|CONN|" + itemId);
      setBluetoothSubmenu();
    }
    else if (itemCmd == "bt_conn_saved") {
    // itemId = "<mac>|<name>"
    int sep = itemId.indexOf('|');
    String mac  = (sep > 0) ? itemId.substring(0, sep) : "";
    String name = (sep > 0) ? itemId.substring(sep + 1) : itemId;
    btActiveName = name;
    btStatusText = "Connecting: " + name;
    btSendCmd("CMD|CONN_MAC|" + mac + "|" + name);
    setBluetoothSubmenu();
    }
    else if (itemCmd == "bt_disc") {
      btConnected  = false;
      btActiveName = "";
      btStatusText = "Disconnected";
      btSendCmd("CMD|DISC");
      btSendCmd("CMD|MUTE|0");
      setBluetoothSubmenu();
    }
    else if (itemCmd == "bt_scan") {
      btFoundCount = 0;
      btStatusText = "Scanning...";
      btSendCmd("CMD|SCAN");
      setBluetoothSubmenu();
    }
    else if (itemCmd == "root_players") {
      if (browseDepth < 5) browseStack[browseDepth++] = { "Menu", "root", "", idx };
      fetchLmsPlayersList();
    }
    else if (itemCmd == "select_player") {
      int sp = itemLabel.indexOf(' ');
      String cleanName = (sp >= 0) ? itemLabel.substring(sp + 1) : itemLabel;
      cleanName.trim();

      bool isSelf = (itemId.length() == 0) ||
                    itemId.equalsIgnoreCase(String(playerId));
                    cleanName.equalsIgnoreCase(String(PLAYER_NAME));
      Serial.printf("[UI] select_player: label='%s' id='%s' playerId='%s' isSelf=%d playingFromSd=%d\n",
                    cleanName.c_str(), itemId.c_str(), playerId, isSelf ? 1 : 0, playingFromSd ? 1 : 0);

      if (isSelf) {
        activeTargetId[0]   = '\0';
        activeTargetName[0] = '\0';

        // Restore knob's own local volume if we saved it before switching away
        if (savedLocalVol >= 0) {
          curVolume = savedLocalVol;
          savedLocalVol = -1;
          lastVolSentMs = millis();
          audio.setVolume(volumePctToI2sSteps(curVolume));
        }

        if (playingFromSd && lastPlayedSdPath.length() > 0) {
          isPlaying     = audio.isRunning();
          int slash = lastPlayedSdPath.lastIndexOf('/');
          String fn = (slash >= 0) ? lastPlayedSdPath.substring(slash + 1) : lastPlayedSdPath;
          int dot = fn.lastIndexOf('.');
          if (dot > 0) fn = fn.substring(0, dot);
          trackTitle  = fn;
          trackArtist = extractArtistAlbumFromPath(lastPlayedSdPath);

          // Clear remote cover and reload SD cover art
          if (coverRgbBuf) {
            memset(coverRgbBuf, 0, 360 * 360 * sizeof(uint16_t));
            coverNeedsRedraw = true;
          }
          lastCoverKey   = "";
          lastCoverTryMs = 0;
          loadSdCoverArt(lastPlayedSdPath);

          saveSettingsToNvs();
          activeScreen = SCREEN_PLAYER;
          menuDirty    = true;
          uiNeedsSync  = true;
          return;
        }
      } else {
        // Save knob's local volume once before switching to a remote player
        if (activeTargetId[0] == '\0') {
          savedLocalVol = curVolume;
        }
        snprintf(activeTargetId,   sizeof(activeTargetId),   "%s", itemId.c_str());
        snprintf(activeTargetName, sizeof(activeTargetName), "%s", cleanName.c_str());
        Serial.printf("[UI] Switched target player -> %s (%s)\n", activeTargetName, activeTargetId);
      }

      // Viewing local Lyrion stream or a remote Lyrion player: clear SD cover and fetch Lyrion metadata
      trackTitle    = (activeTargetName[0] != '\0') ? String(activeTargetName) : String(PLAYER_NAME);
      trackArtist   = "Loading...";
      if (coverRgbBuf) {
        memset(coverRgbBuf, 0, 360 * 360 * sizeof(uint16_t));
        coverNeedsRedraw = true;
      }
      lastCoverKey   = "";
      lastCoverTryMs = 0;
      lastMetaMs     = 0; // Force immediate fetchLyrionNowPlaying() on next loop tick!
      saveSettingsToNvs();
      activeScreen   = SCREEN_PLAYER;
      menuDirty      = true;
      uiNeedsSync    = true;
    }
    else if (itemCmd == "set_bright") {
      lcdBrightnessPct += 25;
      if (lcdBrightnessPct > 100) lcdBrightnessPct = 25;
      uint8_t pwm = (uint8_t)((lcdBrightnessPct * 255) / 100);
      saveSettingsToNvs();
      setScreenSubmenu();
      menuIndex = 0;
      menuDirty = true;
    }
    else if (itemCmd == "set_dim") {
      coverDimPct += 20;
      if (coverDimPct > 85) coverDimPct = 25;
      lastCoverKey = "";
      lastMetaMs = 0;
      lastCoverTryMs = 0;
      saveSettingsToNvs();
      setScreenSubmenu();
      menuIndex = 1;
      menuDirty = true;
    }
    else if (itemCmd == "set_auto_sleep") {
      if (screenAutoSleepSec == 0)        screenAutoSleepSec = 60;
      else if (screenAutoSleepSec == 60)  screenAutoSleepSec = 300;
      else if (screenAutoSleepSec == 300) screenAutoSleepSec = 600;
      else                                screenAutoSleepSec = 0;
      saveSettingsToNvs();
      setScreenSubmenu();
      menuIndex = 2;
      menuDirty = true;
    }
    else if (itemCmd == "set_sd_mode") {
      sdShareViaLyrion = !sdShareViaLyrion;
      saveSettingsToNvs();
      setSettingsSubmenu();
      menuIndex = 2;
      menuDirty = true;
    }
    else if (itemCmd == "usb_msc") {
      enableUsbMassStorage();
    }
    else if (itemCmd == "sleep_screen") {
      activeScreen = SCREEN_PLAYER;
      menuDirty = true;
      sleepScreenNow();
    }
    else if (itemCmd == "set_sleep_timer") {
      if (sleepTimerEndMs == 0) {
        sleepTimerEndMs = millis() + 15UL * 60000UL;
      } else {
        long remMin = (long)((sleepTimerEndMs - millis() + 30000L) / 60000L);
        if (remMin < 20)      sleepTimerEndMs = millis() + 30UL * 60000UL;
        else if (remMin < 35) sleepTimerEndMs = millis() + 45UL * 60000UL;
        else if (remMin < 50) sleepTimerEndMs = millis() + 60UL * 60000UL;
        else                  sleepTimerEndMs = 0;
      }
      sleepTimerOrigVol = -1;
      uiNeedsSync = true;
      setSettingsSubmenu();
      menuIndex = 3;
      menuDirty = true;
    }
    else if (itemCmd == "boot_flash") {
      enterRomBootloader();
    }
    else if (itemCmd == "power_off") {
      sendLmsJsonRpc("[\"power\",0]");
      if (activeTargetId[0] == '\0') {
        audio.stopSong();
        isPlaying = false;
        setUpdutySubdivide(0);
      }
      activeScreen = SCREEN_PLAYER;
      menuDirty = true;
      uiNeedsSync = true;
      lastMetaMs = 0;
    }
    else if (itemCmd == "random_mix") {
      sendLmsJsonRpc("[\"randomplay\",\"tracks\"]");
      activeScreen = SCREEN_PLAYER;
      menuDirty = true;
      lastMetaMs = 0;
    }
    else if (itemCmd == "noop") {
      // Info row, do nothing
    }
    else if (itemCmd == "sd_dir") {
      if (browseDepth < 5) browseStack[browseDepth++] = { itemLabel, "sd_dir", currentSdDir, idx };
      loadSdDirectory(itemId);
    }
    else if (itemCmd == "sd_play_all" || itemCmd == "sd_shuffle_all") {
      sdQueueCount = 0;
      collectSdTracksRecursive(itemId);
      if (sdQueueCount > 0) {
        if (itemCmd == "sd_shuffle_all" && sdQueueCount > 1) {
          // Fisher-Yates shuffle using ESP32-S3 hardware RNG
          for (int i = sdQueueCount - 1; i > 0; i--) {
            int j = (int)(esp_random() % (uint32_t)(i + 1));
            char tmp[160];
            memcpy(tmp, sdQueue[i], 160);
            memcpy(sdQueue[i], sdQueue[j], 160);
            memcpy(sdQueue[j], tmp, 160);
          }
        }

        bool useLyrionNetwork = (activeTargetId[0] != '\0') || sdShareViaLyrion;
        if (useLyrionNetwork && lmsFound && WiFi.status() == WL_CONNECTED) {
          String firstPath = String(sdQueue[0]); // (use sdQueue[targetIdx] in sd_file)
          if (activeTargetId[0] == '\0') {
            audio.stopSong();
            playingFromSd = false;
            lastPlayedSdPath = firstPath;
          }
          int slash = firstPath.lastIndexOf('/');
          String firstTitle = (slash >= 0) ? firstPath.substring(slash + 1) : firstPath;
          int dot1 = firstTitle.lastIndexOf('.');
          if (dot1 > 0) firstTitle = firstTitle.substring(0, dot1);
          firstTitle.replace("\"", "'");
          sendLmsJsonRpc("[\"playlist\",\"play\",\"" + buildSdStreamUrl(firstPath) + "\",\"" + firstTitle + "\"]");

          for (int q = 1; q < sdQueueCount; q++) {
            String nextPath = String(sdQueue[q]);
            int s2 = nextPath.lastIndexOf('/');
            String nextTitle = (s2 >= 0) ? nextPath.substring(s2 + 1) : nextPath;
            int dot2 = nextTitle.lastIndexOf('.');
            if (dot2 > 0) nextTitle = nextTitle.substring(0, dot2);
            nextTitle.replace("\"", "'");
            sendLmsJsonRpc("[\"playlist\",\"add\",\"" + buildSdStreamUrl(nextPath) + "\",\"" + nextTitle + "\"]");
          }
        } else {
          playSdTrackAtIndex(0);
        }
        setUpdutySubdivide((uint8_t)((lcdBrightnessPct * 255) / 100));
        activeScreen = SCREEN_PLAYER;
        menuDirty = true;
        lastMetaMs = 0;
      }
    } else if (itemCmd == "sd_m3u") {
      if (loadM3uIntoQueue(itemId)) {
        bool useLyrionNetwork = (activeTargetId[0] != '\0') || sdShareViaLyrion;
        if (useLyrionNetwork && lmsFound && WiFi.status() == WL_CONNECTED) {
          String firstPath = String(sdQueue[0]);
          bool firstIsHttp = firstPath.startsWith("http://") || firstPath.startsWith("https://");
          if (activeTargetId[0] == '\0') {
            audio.stopSong();
            playingFromSd = false;
            lastPlayedSdPath = firstPath;
          }
          int slash = firstPath.lastIndexOf('/');
          String firstTitle = (slash >= 0) ? firstPath.substring(slash + 1) : firstPath;
          if (!firstIsHttp) {
            int dot1 = firstTitle.lastIndexOf('.');
            if (dot1 > 0) firstTitle = firstTitle.substring(0, dot1);
          }
          firstTitle.replace("\"", "'");
          String firstUrl = firstIsHttp ? firstPath : buildSdStreamUrl(firstPath);
          sendLmsJsonRpc("[\"playlist\",\"play\",\"" + firstUrl + "\",\"" + firstTitle + "\"]");

          for (int q = 1; q < sdQueueCount; q++) {
            String nextPath = String(sdQueue[q]);
            bool nextIsHttp = nextPath.startsWith("http://") || nextPath.startsWith("https://");
            int s2 = nextPath.lastIndexOf('/');
            String nextTitle = (s2 >= 0) ? nextPath.substring(s2 + 1) : nextPath;
            if (!nextIsHttp) {
              int dot2 = nextTitle.lastIndexOf('.');
              if (dot2 > 0) nextTitle = nextTitle.substring(0, dot2);
            }
            nextTitle.replace("\"", "'");
            String nextUrl = nextIsHttp ? nextPath : buildSdStreamUrl(nextPath);
            sendLmsJsonRpc("[\"playlist\",\"add\",\"" + nextUrl + "\",\"" + nextTitle + "\"]");
          }
        } else {
          playSdTrackAtIndex(0);
        }
        setUpdutySubdivide((uint8_t)((lcdBrightnessPct * 255) / 100));
        activeScreen = SCREEN_PLAYER;
        menuDirty = true;
        lastMetaMs = 0;
      }
    }

    else if (itemCmd == "sd_fav_add") {
      if (sdMounted && lastPlayedSdPath.length() > 0 && SD_MMC.exists(lastPlayedSdPath.c_str())) {
        if (!SD_MMC.exists("/00-Playlists")) SD_MMC.mkdir("/00-Playlists");
        const char* favPath = "/00-Playlists/Favorites.m3u";
        File f = SD_MMC.exists(favPath)
                   ? SD_MMC.open(favPath, FILE_APPEND)
                   : SD_MMC.open(favPath, FILE_WRITE);
        if (f) {
          f.println(lastPlayedSdPath);
          f.flush();
          f.close();
          Serial.printf("[M3U] Added to Favorites.m3u: %s\n", lastPlayedSdPath.c_str());
          trackArtist = "Saved to Favorites.m3u!";
          uiNeedsSync = true;
        } else {
          Serial.println("[M3U] Failed to open Favorites.m3u for writing");
        }
      } else {
        Serial.printf("[M3U] Nothing to save (lastPlayedSdPath='%s')\n", lastPlayedSdPath.c_str());
      }
      activeScreen = SCREEN_PLAYER;
      menuDirty = true;
    }
    else if (itemCmd == "sd_file") {
      int targetIdx = 0;
      for (int q = 0; q < sdQueueCount; q++) {
        if (itemId == sdQueue[q]) { targetIdx = q; break; }
      }

      bool useLyrionNetwork = (activeTargetId[0] != '\0') || sdShareViaLyrion;
      if (useLyrionNetwork && lmsFound && WiFi.status() == WL_CONNECTED) {
        // Load clicked track immediately, then append remaining tracks in folder so Lyrion auto-advances!
        String firstPath = String(sdQueue[targetIdx]);
        if (activeTargetId[0] == '\0') {
          audio.stopSong();
          playingFromSd = false;
          lastPlayedSdPath = firstPath;
        }
        int slash = firstPath.lastIndexOf('/');
        String firstTitle = (slash >= 0) ? firstPath.substring(slash + 1) : firstPath;
        int dot1 = firstTitle.lastIndexOf('.');
        if (dot1 > 0) firstTitle = firstTitle.substring(0, dot1);
        firstTitle.replace("\"", "'");
        sendLmsJsonRpc("[\"playlist\",\"play\",\"" + buildSdStreamUrl(firstPath) + "\",\"" + firstTitle + "\"]");

        for (int q = targetIdx + 1; q < sdQueueCount; q++) {
          String nextPath = String(sdQueue[q]);
          int s2 = nextPath.lastIndexOf('/');
          String nextTitle = (s2 >= 0) ? nextPath.substring(s2 + 1) : nextPath;
          int dot2 = nextTitle.lastIndexOf('.');
          if (dot2 > 0) nextTitle = nextTitle.substring(0, dot2);
          nextTitle.replace("\"", "'");
          sendLmsJsonRpc("[\"playlist\",\"add\",\"" + buildSdStreamUrl(nextPath) + "\",\"" + nextTitle + "\"]");
        }

        setUpdutySubdivide((uint8_t)((lcdBrightnessPct * 255) / 100));
        activeScreen = SCREEN_PLAYER;
        menuDirty = true;
        lastMetaMs = 0;
      } else {
        playSdTrackAtIndex(targetIdx);
        setUpdutySubdivide((uint8_t)((lcdBrightnessPct * 255) / 100));
        activeScreen = SCREEN_PLAYER;
        menuDirty = true;
      }
    }
    else if (itemHasItems && itemCmd != "playlists" && itemCmd != "albums") {
      if (browseDepth < 5) browseStack[browseDepth++] = { itemLabel, itemCmd, itemId, idx };
      fetchLmsBrowseList(itemCmd, itemId);
    }
    else {
      playingFromSd = false;
      if (itemCmd == "playlists") {
        sendLmsJsonRpc("[\"playlistcontrol\",\"cmd:load\",\"playlist_id:" + itemId + "\"]");
      } else if (itemCmd == "albums") {
        sendLmsJsonRpc("[\"playlistcontrol\",\"cmd:load\",\"album_id:" + itemId + "\"]");
      } else if (itemCmd == "favorites") {
        sendLmsJsonRpc("[\"favorites\",\"playlist\",\"play\",\"item_id:" + itemId + "\"]");
      } else {
        sendLmsJsonRpc("[\"" + itemCmd + "\",\"playlist\",\"play\",\"item_id:" + itemId + "\"]");
      }
      setUpdutySubdivide((uint8_t)((lcdBrightnessPct * 255) / 100));
      activeScreen = SCREEN_PLAYER;
      menuDirty = true;
      lastMetaMs = 0;
    }
  }
}

// --- Periodic LVGL UI Sync Timer (Runs Safely Inside Waveshare LVGL Task) ---
static void ui_refresh_timer_cb(lv_timer_t* timer) {
  // Smooth inertial coasting for fast knob spins & touch flicks
  if (activeScreen == SCREEN_MENU && browseCount > 1 && fabsf(menuVelocity) > 0.08f) {
    static float stepAccum = 0.0f;
    stepAccum += menuVelocity;
    int wholeSteps = (int)stepAccum;
    if (wholeSteps != 0) {
      stepAccum -= (float)wholeSteps;
      menuIndex = ((menuIndex + wholeSteps) % browseCount + browseCount) % browseCount;
      menuDirty = true;
    }
    menuVelocity *= 0.84f;
    if (fabsf(menuVelocity) <= 0.08f) {
      menuVelocity = 0.0f;
      stepAccum = 0.0f;
    }
  }

  if (coverNeedsRedraw && img_cover) {
    coverNeedsRedraw = false;
    lv_obj_invalidate(img_cover);
  }

  if (menuDirty && menu_panel) {
    menuDirty = false;
    if (activeScreen == SCREEN_MENU) {
      lv_obj_clear_flag(menu_panel, LV_OBJ_FLAG_HIDDEN);
      if (lbl_menu_header) {
        lv_label_set_text(lbl_menu_header, (browseDepth > 0) ? LV_SYMBOL_LEFT " BACK" : LV_SYMBOL_CLOSE " CLOSE");
      }

      if (arc_menu_scroll) {
        int pct = (browseCount > 1) ? ((menuIndex * 100) / (browseCount - 1)) : 100;
        lv_arc_set_value(arc_menu_scroll, pct);
      }
      if (lbl_menu_count) {
        if (browseCount > 0) {
          lv_label_set_text_fmt(lbl_menu_count, "%d / %d", menuIndex + 1, browseCount);
        } else {
          lv_label_set_text(lbl_menu_count, "");
        }
      }

      for (int r = 0; r < 4; r++) {
        int idx = menuIndex + (r - 1);
        if (idx >= 0 && idx < browseCount) {
          renderedRowIdx[r] = idx;
          lv_obj_clear_flag(menu_row_btns[r], LV_OBJ_FLAG_HIDDEN);
          lv_label_set_text(menu_row_lbls[r], browseItems[idx].label);
        } else {
          renderedRowIdx[r] = -1;
          lv_obj_add_flag(menu_row_btns[r], LV_OBJ_FLAG_HIDDEN);
        }
      }
    } else {
      lv_obj_add_flag(menu_panel, LV_OBJ_FLAG_HIDDEN);
    }
  }

  if (!screenAsleep && !usbMscActive && screenAutoSleepSec > 0) {
    uint32_t touchIdle = lv_disp_get_inactive_time(NULL);
    uint32_t knobIdle  = (uint32_t)(millis() - lastKnobActivityMs);
    uint32_t idleMs    = min(touchIdle, knobIdle);
    if (idleMs >= (uint32_t)screenAutoSleepSec * 1000UL) {
      sleepScreenNow();
    }
  }

  if (!uiNeedsSync) return;
  uiNeedsSync = false;

  if (arc_vol) lv_arc_set_value(arc_vol, curVolume);
  if (lbl_vol) lv_label_set_text_fmt(lbl_vol, "VOL %d%%", curVolume);
  if (lbl_server) {
    const char* targetLabel = (activeTargetName[0] != '\0') ? activeTargetName : PLAYER_NAME;
    String hdr = String(LV_SYMBOL_AUDIO " ") + String(targetLabel);
    if (sleepTimerEndMs != 0) {
      long remMs = (long)(sleepTimerEndMs - millis());
      int remMin = max(1, (int)((remMs + 59999L) / 60000L));
      hdr += "   •   Sleep in " + String(remMin) + "m";
    }
    lv_label_set_text(lbl_server, hdr.c_str());
  }

  if (lbl_title) lv_label_set_text(lbl_title, trackTitle.c_str());
  if (lbl_artist) lv_label_set_text(lbl_artist, trackArtist.c_str());
  if (lbl_play_icon) {
    lv_label_set_text(lbl_play_icon, isPlaying ? LV_SYMBOL_PAUSE : LV_SYMBOL_PLAY);
  }
}

void setBrowseEntry(int idx, const String& lbl, const String& id, const String& cmd, bool hasSub, bool play) {
  if (!browseItems || idx < 0 || idx >= MAX_BROWSE_ITEMS) return;
  snprintf(browseItems[idx].label, sizeof(browseItems[idx].label), "%s", lbl.c_str());
  snprintf(browseItems[idx].id,    sizeof(browseItems[idx].id),    "%s", id.c_str());
  snprintf(browseItems[idx].cmd,   sizeof(browseItems[idx].cmd),   "%s", cmd.c_str());
  browseItems[idx].hasItems   = hasSub;
  browseItems[idx].isPlayable = play;
}

void setRootMenu() {
  viewingBtMenu = false;
  browseDepth = 0;
  browseCount = 7;
  setBrowseEntry(0, LV_SYMBOL_PLUS      "  Save to Favorites.m3u", "", "sd_fav_add",    false, false);
  setBrowseEntry(1, LV_SYMBOL_AUDIO     "  My Music",              "", "root_mymusic",  true,  false);
  setBrowseEntry(2, LV_SYMBOL_VOLUME_MAX"  Players",               "", "root_players",  true,  false);
  setBrowseEntry(3, LV_SYMBOL_WIFI      "  Radio",                 "", "root_radio",    true,  false);
  setBrowseEntry(4, LV_SYMBOL_DIRECTORY "  Favorites",             "", "favorites",     true,  false);
  setBrowseEntry(5, LV_SYMBOL_SETTINGS  "  Settings",              "", "root_settings", true,  false);
  setBrowseEntry(6, LV_SYMBOL_POWER     "  Turn Off",              "", "power_off",     false, false);
  menuIndex = 1; // Opens centered on "My Music", with "+ Save to Favorites.m3u" 1 click up and "Players" 1 click down
  menuDirty = true;
}

void setMyMusicSubmenu() {
  browseCount = 6;
  setBrowseEntry(0, LV_SYMBOL_SD_CARD "  SD Card",      "/",             "sd_dir",     true,  false);
  setBrowseEntry(1, LV_SYMBOL_LIST    "  SD Playlists", "/00-Playlists", "sd_dir",     true,  false);
  setBrowseEntry(2, LV_SYMBOL_LIST    "  LMS Playlists","",              "playlists",  true,  false);
  setBrowseEntry(3, LV_SYMBOL_IMAGE   "  Albums",       "",              "albums",     true,  false);
  setBrowseEntry(4, LV_SYMBOL_AUDIO   "  Artists",      "",              "artists",    true,  false);
  setBrowseEntry(5, LV_SYMBOL_SHUFFLE "  Random Mix",   "",              "random_mix", false, true);
  menuIndex = 0;
  menuDirty = true;
}

void setSettingsSubmenu() {
  viewingBtMenu = false;
  browseCount = 6;
  setBrowseEntry(0, LV_SYMBOL_IMAGE    "  Screen",                   "", "root_screen",     true,  false);
  setBrowseEntry(1, LV_SYMBOL_BLUETOOTH"  Bluetooth Speaker",        "", "root_bt",         true,  false);
  setBrowseEntry(2, sdShareViaLyrion ? "SD Play: Lyrion Net" : "SD Play: Local DAC", "", "set_sd_mode", false, false);
  setBrowseEntry(3, LV_SYMBOL_BELL     "  " + formatSleepTimerLabel(), "", "set_sleep_timer", false, false);
  setBrowseEntry(4, LV_SYMBOL_USB      "  USB Drive Mode",           "", "usb_msc",         false, false);
  setBrowseEntry(5, LV_SYMBOL_REFRESH  "  Bootloader (Flash)",       "", "boot_flash",      false, false);
  menuIndex = 0;
  menuDirty = true;
}

void setBluetoothSubmenu() {
  viewingBtMenu = true;
  browseCount = 0;
  setBrowseEntry(browseCount++, LV_SYMBOL_REFRESH "  Scan Speakers (" + btStatusText + ")", "", "bt_scan", false, false);
  if (btConnected || btStatusText.startsWith("Connecting")) {
    String discLabel = (btActiveName.length() > 0)
      ? (LV_SYMBOL_CLOSE "  Disconnect (" + btActiveName + ")")
      : (LV_SYMBOL_CLOSE "  Disconnect");
    setBrowseEntry(browseCount++, discLabel, "", "bt_disc", false, false);
  }
  for (int i = 0; i < btSavedCount && browseCount < MAX_BROWSE_ITEMS; i++) {
    bool isAct = (btConnected && btActiveName.equalsIgnoreCase(btSavedNames[i]));
    String pfx = isAct ? (LV_SYMBOL_OK "  ") : (LV_SYMBOL_BLUETOOTH "  ");
    setBrowseEntry(browseCount++, pfx + btSavedNames[i], btSavedMacs[i] + "|" + btSavedNames[i], "bt_conn_saved", false, false);
  }
  for (int i = 0; i < btFoundCount && browseCount < MAX_BROWSE_ITEMS; i++) {
    bool alreadySaved = false;
    for (int s = 0; s < btSavedCount; s++) {
      if (btSavedNames[s].equalsIgnoreCase(btFoundNames[i])) { alreadySaved = true; break; }
    }
    if (alreadySaved) continue;
    bool isAct = (btConnected && btActiveName.equalsIgnoreCase(btFoundNames[i]));
    String pfx = isAct ? (LV_SYMBOL_OK "  ") : (LV_SYMBOL_AUDIO "  ");
    setBrowseEntry(browseCount++, pfx + btFoundNames[i], btFoundNames[i], "bt_conn", false, false);
  }
  if (btSavedCount == 0 && btFoundCount == 0) {
    setBrowseEntry(browseCount++, "Tap Scan to find speakers", "", "noop", false, false);
  }
  menuIndex = 0;
  menuDirty = true;
}

void setScreenSubmenu() {
  browseCount = 4;
  setBrowseEntry(0, "Brightness: " + String(lcdBrightnessPct) + "%", "", "set_bright",     false, false);
  setBrowseEntry(1, "Cover Dim: "  + String(coverDimPct)      + "%", "", "set_dim",        false, false);
  setBrowseEntry(2, formatAutoSleepLabel(),                          "", "set_auto_sleep", false, false);
  setBrowseEntry(3, LV_SYMBOL_EYE_CLOSE "  Sleep Screen",            "", "sleep_screen",   false, false);
  menuIndex = 0;
  menuDirty = true;
}

bool isSupportedAudioFile(const String& name) {
  String lower = name;
  lower.toLowerCase();
  return lower.endsWith(".mp3") || lower.endsWith(".flac") ||
         lower.endsWith(".ogg") || lower.endsWith(".wav")  ||
         lower.endsWith(".m4a") || lower.endsWith(".aac");
}

bool isM3uFile(const String& name) {
  String lower = name;
  lower.toLowerCase();
  return lower.endsWith(".m3u") || lower.endsWith(".m3u8");
}

String resolveM3uTrackPath(const String& m3uDir, String rawLine) {
  rawLine.trim();
  rawLine.replace("\\", "/");
  if (rawLine.startsWith("/")) return rawLine;

  String base = m3uDir;
  while (rawLine.startsWith("../")) {
    rawLine = rawLine.substring(3);
    int slash = base.lastIndexOf('/');
    base = (slash > 0) ? base.substring(0, slash) : "/";
  }
  if (rawLine.startsWith("./")) rawLine = rawLine.substring(2);
  return (base == "/") ? ("/" + rawLine) : (base + "/" + rawLine);
}

bool loadM3uIntoQueue(const String& m3uPath) {
  if (!sdMounted || !sdQueue || !SD_MMC.exists(m3uPath.c_str())) return false;
  File f = SD_MMC.open(m3uPath.c_str(), FILE_READ);
  if (!f) return false;

  int slash = m3uPath.lastIndexOf('/');
  String m3uDir = (slash > 0) ? m3uPath.substring(0, slash) : "/";

  sdQueueCount = 0;
  while (f.available() && sdQueueCount < MAX_BROWSE_ITEMS) {
    String line = f.readStringUntil('\n');
    line.trim();
    if (line.length() == 0 || line.startsWith("#")) continue;

    String lowerLine = line;
    lowerLine.toLowerCase();
    if (lowerLine.startsWith("http://") || lowerLine.startsWith("https://")) {
      snprintf(sdQueue[sdQueueCount++], 160, "%s", line.c_str());
    } else {
      String resolved = resolveM3uTrackPath(m3uDir, line);
      if (SD_MMC.exists(resolved.c_str())) {
        snprintf(sdQueue[sdQueueCount++], 160, "%s", resolved.c_str());
      }
    }
  }
  f.close();
  Serial.printf("[M3U] Loaded %d valid tracks/streams from %s\n", sdQueueCount, m3uPath.c_str());
  return sdQueueCount > 0;
}

void collectSdTracksRecursive(const String& dirPath) {
  if (sdQueueCount >= MAX_BROWSE_ITEMS) return;
  String vfsPath = (dirPath == "/") ? "/sdcard" : ("/sdcard" + dirPath);
  DIR* dir = opendir(vfsPath.c_str());
  if (!dir) return;

  // Collect local entries in a small temporary list so subfolders & files are sorted alphabetically
  std::vector<String> subDirs;
  std::vector<String> files;

  struct dirent* ent;
  while ((ent = readdir(dir)) != nullptr) {
    const char* dname = ent->d_name;
    if (dname[0] == '.') continue;
    String baseName(dname);
    String fullPath = (dirPath == "/") ? ("/" + baseName) : (dirPath + "/" + baseName);

    bool isDir = (ent->d_type == DT_DIR);
    if (ent->d_type == DT_UNKNOWN) {
      struct stat st;
      String fullVfs = vfsPath + "/" + baseName;
      if (stat(fullVfs.c_str(), &st) == 0 && S_ISDIR(st.st_mode)) isDir = true;
    }

    if (isDir) subDirs.push_back(fullPath);
    else if (isSupportedAudioFile(baseName)) files.push_back(fullPath);
  }
  closedir(dir);

  std::sort(subDirs.begin(), subDirs.end());
  std::sort(files.begin(), files.end());

  for (size_t i = 0; i < files.size() && sdQueueCount < MAX_BROWSE_ITEMS; i++) {
    snprintf(sdQueue[sdQueueCount++], 160, "%s", files[i].c_str());
  }
  for (size_t i = 0; i < subDirs.size() && sdQueueCount < MAX_BROWSE_ITEMS; i++) {
    collectSdTracksRecursive(subDirs[i]);
  }
}


void loadSdDirectory(const String& dirPath) {
  browseCount = 0;
  sdQueueCount = 0;
  currentSdDir = dirPath;

  if (!sdMounted) {
    setBrowseEntry(0, "No SD Card Found", "", "noop", false, false);
    browseCount = 1;
    menuIndex = 0;
    menuDirty = true;
    return;
  }

  unsigned long t0 = millis();
  String vfsPath = (dirPath == "/") ? "/sdcard" : ("/sdcard" + dirPath);
  DIR* dir = opendir(vfsPath.c_str());
  if (!dir) {
    delay(20);
    dir = opendir(vfsPath.c_str());
  }
  if (!dir) {
    Serial.printf("[SD] opendir failed for: %s\n", vfsPath.c_str());
    setBrowseEntry(0, "Empty / Invalid Dir", "", "noop", false, false);
    browseCount = 1;
    menuIndex = 0;
    menuDirty = true;
    return;
  }

  int sortStartIdx = 0;
  if (dirPath != "/") {
    setBrowseEntry(browseCount++, LV_SYMBOL_PLAY "  Play All", dirPath, "sd_play_all", false, true);
    setBrowseEntry(browseCount++, LV_SYMBOL_SHUFFLE "  Shuffle All", dirPath, "sd_shuffle_all", false, true);
    sortStartIdx = 2;
  }
  
  struct dirent* ent;
  while ((ent = readdir(dir)) != nullptr && browseCount < MAX_BROWSE_ITEMS) {
    const char* dname = ent->d_name;
    if (dname[0] == '.') continue;

    String baseName(dname);
    String fullPath = (dirPath == "/") ? ("/" + baseName) : (dirPath + "/" + baseName);

    bool isDir = (ent->d_type == DT_DIR);
    if (ent->d_type == DT_UNKNOWN) {
      if (dirPath == "/") {
        isDir = true;
      } else {
        struct stat st;
        String fullVfs = vfsPath + "/" + baseName;
        if (stat(fullVfs.c_str(), &st) == 0 && S_ISDIR(st.st_mode)) {
          isDir = true;
        }
      }
    }

    if (isDir) {
      setBrowseEntry(browseCount++, LV_SYMBOL_DIRECTORY " " + baseName, fullPath, "sd_dir", true, false);
    } else if (isSupportedAudioFile(baseName)) {
      setBrowseEntry(browseCount++, LV_SYMBOL_AUDIO " " + baseName, fullPath, "sd_file", false, true);
    } else if (isM3uFile(baseName)) {
      setBrowseEntry(browseCount++, LV_SYMBOL_LIST " " + baseName, fullPath, "sd_m3u", false, true);
    }
  }
  closedir(dir);

  std::sort(browseItems + sortStartIdx, browseItems + browseCount, [](const BrowseEntry& a, const BrowseEntry& b) {
    if (a.hasItems != b.hasItems) return a.hasItems && !b.hasItems;
    return strcmp(a.label, b.label) < 0;
  });

  for (int i = sortStartIdx; i < browseCount; i++) {
    if (!browseItems[i].hasItems && browseItems[i].isPlayable && sdQueue && sdQueueCount < MAX_BROWSE_ITEMS) {
      snprintf(sdQueue[sdQueueCount++], 160, "%s", browseItems[i].id);
    }
  }

  if (browseCount == 0) {
    setBrowseEntry(0, "(No audio files)", "", "noop", false, false);
    browseCount = 1;
  }

  Serial.printf("[SD] Listed %d items in %lu ms\n", browseCount, millis() - t0);
  menuIndex = 0;
  menuDirty = true;
}

// Extract "Artist • Album" from "/Artist/Album/song.mp3" or "Artist" from "/Artist/song.mp3"
String extractArtistAlbumFromPath(const String& fullPath) {
  int lastSlash = fullPath.lastIndexOf('/');
  if (lastSlash <= 0) return "SD Card";
  String dirOnly = fullPath.substring(0, lastSlash);
  int prevSlash = dirOnly.lastIndexOf('/');
  if (prevSlash > 0) {
    String artistPart = dirOnly.substring(0, prevSlash);
    int topSlash = artistPart.lastIndexOf('/');
    if (topSlash >= 0) artistPart = artistPart.substring(topSlash + 1);
    String albumPart = dirOnly.substring(prevSlash + 1);
    return artistPart + " • " + albumPart;
  }
  return dirOnly.substring(1);
}

// Decode a JPEG buffer into the 360x360 dimmed background cover
bool decodeCoverJpgBuffer(const uint8_t* jpgData, size_t jpgLen) {
  if (!coverJpgBuf || !coverRgbBuf || !jpgData || jpgLen < 128 || jpgLen >= 262144) return false;
  if (jpgData[0] != 0xFF || jpgData[1] != 0xD8) return false;

  uint8_t workBuf[4096];
  JDEC jdec;
  JpgMemCtx ctx = { jpgData, jpgLen, 0 };
  if (jd_prepare(&jdec, jpgInputCb, workBuf, sizeof(workBuf), &ctx) == JDR_OK) {
    if (jd_decomp(&jdec, jpgOutputCb, 0) == JDR_OK) {
      coverNeedsRedraw = true;
      return true;
    }
  }
  return false;
}

// Scan first 96 KB of MP3/FLAC file for embedded JPEG cover art (FF D8 ... FF D9)
bool extractEmbeddedCoverFromAudioFile(const String& trackPath) {
  File f = SD_MMC.open(trackPath.c_str(), FILE_READ);
  if (!f) return false;
  size_t toRead = min((size_t)f.size(), (size_t)98304);
  if (toRead < 256) { f.close(); return false; }

  size_t n = f.read(coverJpgBuf, toRead);
  f.close();

  int soi = -1;
  for (size_t i = 0; i + 3 < n; i++) {
    if (coverJpgBuf[i] == 0xFF && coverJpgBuf[i + 1] == 0xD8 && coverJpgBuf[i + 2] == 0xFF) {
      soi = (int)i;
      break;
    }
  }
  if (soi < 0) return false;

  int eoi = -1;
  for (size_t i = (size_t)soi + 16; i + 1 < n; i++) {
    if (coverJpgBuf[i] == 0xFF && coverJpgBuf[i + 1] == 0xD9) {
      eoi = (int)i + 2;
      break;
    }
  }
  if (eoi <= soi) return false;

  return decodeCoverJpgBuffer(coverJpgBuf + soi, (size_t)(eoi - soi));
}

void loadSdCoverArt(const String& trackPath) {
  if (!sdMounted || !coverJpgBuf || !coverRgbBuf) return;

  memset(coverRgbBuf, 0, 360 * 360 * sizeof(uint16_t));
  coverNeedsRedraw = true;

  // 1. Try embedded JPEG cover art inside the audio file first
  if (extractEmbeddedCoverFromAudioFile(trackPath)) {
    lastCoverKey = "SD_EMB|" + trackPath;
    return;
  }

  // 2. Fallback to folder.jpg / cover.jpg in the album directory
  int slash = trackPath.lastIndexOf('/');
  String folder = (slash > 0) ? trackPath.substring(0, slash) : "/";
  const char* names[4] = { "/folder.jpg", "/cover.jpg", "/Folder.jpg", "/Cover.jpg" };
  for (int i = 0; i < 4; i++) {
    String candidate = (folder == "/") ? String(names[i]) : (folder + String(names[i]));
    if (SD_MMC.exists(candidate)) {
      File f = SD_MMC.open(candidate.c_str(), FILE_READ);
      if (f) {
        size_t len = f.size();
        if (len > 0 && len < 262144) {
          size_t n = f.read(coverJpgBuf, len);
          if (n == len && decodeCoverJpgBuffer(coverJpgBuf, len)) {
            lastCoverKey = "SD_DIR|" + candidate;
            f.close();
            return;
          }
        }
        f.close();
      }
    }
  }
}

void playSdTrackAtIndex(int idx) {
  if (!sdMounted || !sdQueue || idx < 0 || idx >= sdQueueCount) return;
  sdQueueIdx = idx;
  String path = String(sdQueue[idx]);
  lastPlayedSdPath = path;

  audio.stopSong();
  if (slimClient.connected()) {
    sendSlimStat("STMf");
  }

  loadSdCoverArt(path);

  String lowerPath = path;
  lowerPath.toLowerCase();
  bool isWebStream = lowerPath.startsWith("http://") || lowerPath.startsWith("https://");

  if (!isWebStream) {
    loadSdCoverArt(path);
  }
  
  bool started = false;
  if (isWebStream) {
    started = audio.connecttohost(path.c_str());
  } else if (lowerPath.endsWith(".m4a")) {
    started = audio.connecttohost(buildSdStreamUrl(path).c_str());
  } else {
    started = audio.connecttoFS(SD_MMC, path.c_str());
  }

  if (started) {
    audio.setVolume(volumePctToI2sSteps(curVolume));
    sdTrackStartMs = millis();
    playingFromSd = true;
    isPlaying = true;
    int slash = path.lastIndexOf('/');
    String fileName = (slash >= 0) ? path.substring(slash + 1) : path;
    int dot = fileName.lastIndexOf('.');
    if (dot > 0) fileName = fileName.substring(0, dot);

    trackTitle  = fileName;
    trackArtist = extractArtistAlbumFromPath(path);
    uiNeedsSync = true;
  }
}

// Automatically receives ID3v2 / Vorbis tags from ESP32-audioI2S
void audio_id3data(const char* info) {
  if (!isViewingLocalSd() || info == nullptr) return;
  String line(info);
  if (line.startsWith("Title: ")) {
    String t = line.substring(7);
    t.trim();
    if (t.length() > 0) {
      trackTitle = t;
      uiNeedsSync = true;
    }
  } else if (line.startsWith("Artist: ")) {
    String a = line.substring(8);
    a.trim();
    if (a.length() > 0) {
      int sep = trackArtist.indexOf(" • ");
      if (sep > 0) {
        trackArtist = a + trackArtist.substring(sep);
      } else {
        trackArtist = a;
      }
      uiNeedsSync = true;
    }
  }
}

void loadSdFolderCover(const String& trackPath) {
  if (!sdMounted || !coverJpgBuf || !coverRgbBuf) return;
  int slash = trackPath.lastIndexOf('/');
  String folder = (slash > 0) ? trackPath.substring(0, slash) : "/";
  String coverKey = "SD|" + folder;
  if (coverKey == lastCoverKey) return;
  lastCoverKey = coverKey;

  const char* names[4] = { "/folder.jpg", "/cover.jpg", "/Folder.jpg", "/Cover.jpg" };
  String foundPath = "";
  for (int i = 0; i < 4; i++) {
    String candidate = (folder == "/") ? String(names[i]) : (folder + String(names[i]));
    if (SD_MMC.exists(candidate)) {
      foundPath = candidate;
      break;
    }
  }

  // Clear previous cover (e.g., SomaFM logo) if folder has no cover.jpg/folder.jpg
  memset(coverRgbBuf, 0, 360 * 360 * sizeof(uint16_t));
  coverNeedsRedraw = true;
  if (foundPath.length() == 0) return;

  File f = SD_MMC.open(foundPath, FILE_READ);
  if (!f) return;
  size_t len = f.size();
  if (len > 0 && len < 262144) {
    size_t n = f.read(coverJpgBuf, len);
    if (n == len && coverJpgBuf[0] == 0xFF && coverJpgBuf[1] == 0xD8) {
      uint8_t workBuf[4096];
      JDEC jdec;
      JpgMemCtx ctx = { coverJpgBuf, len, 0 };
      if (jd_prepare(&jdec, jpgInputCb, workBuf, sizeof(workBuf), &ctx) == JDR_OK) {
        if (jd_decomp(&jdec, jpgOutputCb, 0) == JDR_OK) {
          coverNeedsRedraw = true;
        }
      }
    }
  }
  f.close();
}

// Parse Lyrion JSON-RPC list responses (favorites_loop, radios_loop, albums_loop, etc.)
void parseLmsBrowseResponse(const String& json, const String& cmdType) {
  browseCount = 0;
  int arrStart = findJsonArrayStart(json, "_loop\"");
  if (arrStart < 0) return;

  int pos = arrStart + 1;
  while (pos < (int)json.length() && browseCount < MAX_BROWSE_ITEMS) {
    int objStart = json.indexOf('{', pos);
    if (objStart < 0) break;
    int depth = 0, objEnd = -1;
    for (int i = objStart; i < (int)json.length(); i++) {
      if (json.charAt(i) == '{') depth++;
      else if (json.charAt(i) == '}') {
        depth--;
        if (depth == 0) { objEnd = i; break; }
      }
    }
    if (objEnd < 0) break;

    String itemJson = json.substring(objStart, objEnd + 1);
    pos = objEnd + 1;

    String name = extractJsonField(itemJson, "name");
    if (name.length() == 0) name = extractJsonField(itemJson, "title");
    if (name.length() == 0) name = extractJsonField(itemJson, "album");
    if (name.length() == 0) name = extractJsonField(itemJson, "artist");
    if (name.length() == 0) name = extractJsonField(itemJson, "playlist");

    String id = extractJsonField(itemJson, "id");
    if (id.length() == 0) {
      int idPos = itemJson.indexOf("\"id\":");
      if (idPos >= 0) {
        int s = idPos + 5;
        while (s < (int)itemJson.length() && (itemJson.charAt(s) == ' ' || itemJson.charAt(s) == '\t')) s++;
        while (s < (int)itemJson.length() && isDigit(itemJson.charAt(s))) {
          id += itemJson.charAt(s++);
        }
      }
    }

    String itemCmd = extractJsonField(itemJson, "cmd");
    if (itemCmd.length() == 0) itemCmd = cmdType;

    String itemType = extractJsonField(itemJson, "type");
    bool hasSub = false;
    int hiPos = itemJson.indexOf("\"hasitems\":");
    if (hiPos >= 0) {
      int s = hiPos + 11;
      while (s < (int)itemJson.length() && (itemJson.charAt(s) == ' ' || itemJson.charAt(s) == '\t' || itemJson.charAt(s) == '"')) s++;
      if (s < (int)itemJson.length() && itemJson.charAt(s) == '1') hasSub = true;
    }
    if (!hasSub) {
      hasSub = (cmdType == "root_radio") ||
               (itemType == "xmlbrowser") ||
               (itemType == "folder") ||
               (cmdType == "albums") || (cmdType == "artists");
    }

    bool playable = !hasSub || (itemType == "audio") || (itemType == "track");

    if (name.length() > 0) {
      String prefix = hasSub ? (LV_SYMBOL_DIRECTORY " ") : (LV_SYMBOL_PLAY " ");
      setBrowseEntry(browseCount++, prefix + name, id, itemCmd, hasSub, playable);
    }
  }
  menuIndex = 0;
  menuDirty = true;
}

void fetchLmsBrowseList(const String& cmd, const String& itemId) {
  String rpc;
  if (cmd == "root_radio") {
    rpc = "[\"radios\",0,40]";
  } else if (cmd == "favorites") {
    rpc = (itemId.length() > 0)
            ? "[\"favorites\",\"items\",0,40,\"item_id:" + itemId + "\"]"
            : "[\"favorites\",\"items\",0,40]";
  } else if (cmd == "playlists") {
    rpc = "[\"playlists\",0,40]";
  } else if (cmd == "albums") {
    rpc = (itemId.length() > 0)
            ? "[\"albums\",0,40,\"artist_id:" + itemId + "\"]"
            : "[\"albums\",0,40]";
  } else if (cmd == "artists") {
    rpc = "[\"artists\",0,40]";
  } else {
    // Radio plugins (local, soma, etc.)
    rpc = (itemId.length() > 0)
            ? "[\"" + cmd + "\",\"items\",0,40,\"item_id:" + itemId + "\"]"
            : "[\"" + cmd + "\",\"items\",0,40]";
  }

  String resp = sendLmsJsonRpc(rpc);
  parseLmsBrowseResponse(resp, cmd);
}

static void on_screen_clicked(lv_event_t* e) {
  if (screenAsleep) return;
}

static void on_screen_gesture(lv_event_t* e) {
  if (screenAsleep || activeScreen != SCREEN_PLAYER || usbMscActive) return;
  lv_dir_t dir = lv_indev_get_gesture_dir(lv_indev_get_act());
  if (dir == LV_DIR_LEFT) {
    on_btn_next_clicked(NULL);
  } else if (dir == LV_DIR_RIGHT) {
    on_btn_prev_clicked(NULL);
  } else if (dir == LV_DIR_BOTTOM) {
    pendingOpenMenu = true;
  }
  // LV_DIR_TOP (swipe up) intentionally does nothing on the home screen
}

static void on_menu_touch_scroll(lv_event_t* e) {
  if (activeScreen != SCREEN_MENU || browseCount <= 0) return;
  lv_event_code_t code = lv_event_get_code(e);
  static lv_coord_t    lastDragY    = 0;
  static unsigned long lastMoveMs   = 0;
  static float         flickVel     = 0.0f;
  static bool          isTouching   = false;

  if (code == LV_EVENT_PRESSED) {
    lv_point_t p;
    lv_indev_get_point(lv_indev_get_act(), &p);
    lastDragY      = p.y;
    lastMoveMs     = millis();
    flickVel       = 0.0f;
    menuVelocity   = 0.0f; // Touching stops any active spin/flick coast immediately
    isTouching     = true;
    menuDragActive = false;
  } else if (code == LV_EVENT_PRESSING && isTouching) {
    lv_point_t p;
    lv_indev_get_point(lv_indev_get_act(), &p);
    unsigned long now = millis();
    lv_coord_t dy = p.y - lastDragY;

    if (abs(dy) >= 10) {
      menuDragActive = true;
    }

    int steps = 0;
    while (dy <= -18) {
      menuIndex = (menuIndex + 1) % browseCount;
      menuDirty = true;
      lastDragY -= 18;
      dy += 18;
      steps++;
    }
    while (dy >= 18) {
      menuIndex = (menuIndex - 1 + browseCount) % browseCount;
      menuDirty = true;
      lastDragY += 18;
      dy -= 18;
      steps--;
    }

    if (steps != 0) {
      unsigned long dt = max(1UL, now - lastMoveMs);
      float instVel = ((float)steps * 40.0f) / (float)dt; // items per 40ms frame
      flickVel = (flickVel * 0.4f) + (instVel * 0.6f);
      lastMoveMs = now;
    } else if (now - lastMoveMs > 90) {
      flickVel = 0.0f; // Finger paused before lifting -> no flick
    }
  } else if (code == LV_EVENT_RELEASED || code == LV_EVENT_PRESS_LOST) {
    isTouching = false;
    if (menuDragActive && browseCount > 6 && fabsf(flickVel) > 0.35f) {
      menuVelocity = constrain(flickVel, -5.5f, 5.5f);
    }
  }
}


static void on_screen_long_press(lv_event_t* e) {
  if (activeScreen != SCREEN_PLAYER || usbMscActive || screenAsleep) return;
  sleepScreenNow();
}

static void on_wake_overlay_clicked(lv_event_t* e) {
  wakeScreenNow();
}

static void on_lock_peek(lv_event_t* e) {
  if (!screenAsleep) return;
  if (lv_event_get_code(e) == LV_EVENT_PRESSED) {
    peekLockScreen();
  }
}

static void on_pill_drag(lv_event_t* e) {
  if (!screenAsleep || !pill_unlock) return;
  lv_event_code_t code = lv_event_get_code(e);
  static lv_coord_t touchStartX = 0;
  static lv_coord_t touchStartY = 0;
  static lv_coord_t pillStartX  = 4;
  static bool       dragging    = false;
  const lv_coord_t  minX        = 4;
  const lv_coord_t  maxX        = 190;

  if (code == LV_EVENT_PRESSED) {
    if (millis() - sleepEnteredMs < 500) return;
    lv_point_t p;
    lv_indev_get_point(lv_indev_get_act(), &p);

    lv_area_t area;
    lv_obj_get_coords(pill_unlock, &area);
    if (p.x < area.x1 - 12 || p.x > area.x2 + 12 ||
        p.y < area.y1 - 12 || p.y > area.y2 + 12) {
      dragging = false;
      return;
    }

    touchStartX = p.x;
    touchStartY = p.y;
    pillStartX  = lv_obj_get_x(pill_unlock);
    dragging    = true;
    peekLockScreen();
  } else if (code == LV_EVENT_PRESSING && dragging) {
    lv_point_t p;
    lv_indev_get_point(lv_indev_get_act(), &p);

    // Cancel drag if finger drifts more than 38 px vertically off the slider track
    if (abs(p.y - touchStartY) > 38) {
      dragging = false;
      lv_obj_set_x(pill_unlock, minX);
      if (lbl_lock_hint) lv_obj_set_style_text_opa(lbl_lock_hint, LV_OPA_COVER, 0);
      return;
    }

    lv_coord_t newX = constrain(pillStartX + (p.x - touchStartX), minX, maxX);
    lv_obj_set_x(pill_unlock, newX);

    int pct = ((newX - minX) * 100) / (maxX - minX);
    if (lbl_lock_hint) {
      lv_opa_t opa = (pct >= 70) ? LV_OPA_TRANSP : (lv_opa_t)(255 - (pct * 3));
      lv_obj_set_style_text_opa(lbl_lock_hint, opa, 0);
    }
    lockPeekUntilMs = millis() + 3500;

    if (pct >= 88) {
      dragging = false;
      wakeScreenNow();
    }
  } else if (code == LV_EVENT_RELEASED || code == LV_EVENT_PRESS_LOST) {
    dragging = false;
    if (screenAsleep) {
      lv_obj_set_x(pill_unlock, minX);
      if (lbl_lock_hint) lv_obj_set_style_text_opa(lbl_lock_hint, LV_OPA_COVER, 0);
    }
  }
}


void buildRoundSqueezeboxUI() {
  lv_obj_t* scr = lv_scr_act();
  lv_obj_set_style_bg_color(scr, lv_color_hex(0x0B1320), 0);
  lv_obj_clear_flag(scr, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_add_flag(scr, LV_OBJ_FLAG_CLICKABLE);
  lv_obj_add_event_cb(scr, on_screen_clicked, LV_EVENT_CLICKED, NULL);
  lv_obj_add_event_cb(scr, on_screen_gesture, LV_EVENT_GESTURE, NULL);
  lv_obj_add_event_cb(scr, on_screen_long_press, LV_EVENT_LONG_PRESSED, NULL);

  // Allocate 360x360 RGB565 buffer in OPI PSRAM
  if (!coverJpgBuf) coverJpgBuf = (uint8_t*)ps_malloc(262144);
  if (!coverRgbBuf) {
    coverRgbBuf = (uint16_t*)ps_malloc(360 * 360 * sizeof(uint16_t));
    if (coverRgbBuf) {
      memset(coverRgbBuf, 0, 360 * 360 * sizeof(uint16_t));
      memset(&coverImgDsc, 0, sizeof(coverImgDsc));
      coverImgDsc.header.cf = LV_IMG_CF_TRUE_COLOR;
      coverImgDsc.header.w  = 360;
      coverImgDsc.header.h  = 360;
      coverImgDsc.data_size = 360 * 360 * sizeof(uint16_t);
      coverImgDsc.data      = (const uint8_t*)coverRgbBuf;
    }
  }
  if (coverRgbBuf) {
    img_cover = lv_img_create(scr);
    lv_img_set_src(img_cover, &coverImgDsc);
    lv_obj_center(img_cover);
  }

  // Outer Circular Volume Arc (344x344 centered on 360x360 dial)
  arc_vol = lv_arc_create(scr);
  lv_obj_set_size(arc_vol, 344, 344);
  lv_obj_center(arc_vol);
  lv_arc_set_rotation(arc_vol, 135);
  lv_arc_set_bg_angles(arc_vol, 0, 270);
  lv_arc_set_range(arc_vol, 0, 100);
  lv_arc_set_value(arc_vol, curVolume);
  lv_obj_remove_style(arc_vol, NULL, LV_PART_KNOB);
  lv_obj_clear_flag(arc_vol, LV_OBJ_FLAG_CLICKABLE);
  lv_obj_set_style_arc_width(arc_vol, 10, LV_PART_MAIN);
  lv_obj_set_style_arc_color(arc_vol, lv_color_hex(0x1E2D42), LV_PART_MAIN);
  lv_obj_set_style_arc_width(arc_vol, 10, LV_PART_INDICATOR);
  lv_obj_set_style_arc_color(arc_vol, lv_color_hex(0x00D4FF), LV_PART_INDICATOR);

  // Top Server / Active Target Player Label (Shifted down to y = 84, circular scroll)
  lbl_server = lv_label_create(scr);
  lv_obj_set_width(lbl_server, 225);
  lv_obj_set_style_text_align(lbl_server, LV_TEXT_ALIGN_CENTER, 0);
  lv_label_set_long_mode(lbl_server, LV_LABEL_LONG_SCROLL_CIRCULAR);
  lv_obj_set_style_text_color(lbl_server, lv_color_hex(0x00D4FF), 0);
  String initHdr = String(LV_SYMBOL_AUDIO " ") + String(PLAYER_NAME);
  lv_label_set_text(lbl_server, initHdr.c_str());
  lv_obj_align(lbl_server, LV_ALIGN_TOP_MID, 0, 84);

  // Track Title (Shifted down to center - 24)
  lbl_title = lv_label_create(scr);
  lv_obj_set_width(lbl_title, 260);
  lv_label_set_long_mode(lbl_title, LV_LABEL_LONG_SCROLL_CIRCULAR);
  lv_obj_set_style_text_align(lbl_title, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_set_style_text_color(lbl_title, lv_color_hex(0xFFFFFF), 0);
  lv_obj_set_style_text_font(lbl_title, &lv_font_montserrat_14, 0);
  lv_label_set_text(lbl_title, trackTitle.c_str());
  lv_obj_align(lbl_title, LV_ALIGN_CENTER, 0, -24);

  // Artist Name (Shifted down to center + 4)
  lbl_artist = lv_label_create(scr);
  lv_obj_set_width(lbl_artist, 240);
  lv_label_set_long_mode(lbl_artist, LV_LABEL_LONG_DOT);
  lv_obj_set_style_text_align(lbl_artist, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_set_style_text_color(lbl_artist, lv_color_hex(0xA8B8D0), 0);
  lv_label_set_text(lbl_artist, trackArtist.c_str());
  lv_obj_align(lbl_artist, LV_ALIGN_CENTER, 0, 4);

  // Center Play/Pause Touch Button (Shifted down to center + 62)
  btn_play = lv_btn_create(scr);
  lv_obj_set_size(btn_play, 74, 74);
  lv_obj_set_style_radius(btn_play, LV_RADIUS_CIRCLE, 0);
  lv_obj_set_style_bg_color(btn_play, lv_color_hex(0x093A5D), 0);
  lv_obj_set_style_border_width(btn_play, 2, 0);
  lv_obj_set_style_border_color(btn_play, lv_color_hex(0x00D4FF), 0);
  lv_obj_align(btn_play, LV_ALIGN_CENTER, 0, 62);
  lv_obj_add_event_cb(btn_play, on_btn_play_clicked, LV_EVENT_CLICKED, NULL);

  lbl_play_icon = lv_label_create(btn_play);
  lv_label_set_text(lbl_play_icon, LV_SYMBOL_PLAY);
  lv_obj_set_style_text_font(lbl_play_icon, &lv_font_montserrat_14, 0);
  lv_obj_center(lbl_play_icon);

  // Previous Track Button (|<) (Shifted down to center + 62)
  lv_obj_t* btn_prev = lv_btn_create(scr);
  lv_obj_set_size(btn_prev, 54, 54);
  lv_obj_set_style_radius(btn_prev, LV_RADIUS_CIRCLE, 0);
  lv_obj_set_style_bg_color(btn_prev, lv_color_hex(0x162235), 0);
  lv_obj_align(btn_prev, LV_ALIGN_CENTER, -84, 62);
  lv_obj_add_event_cb(btn_prev, on_btn_prev_clicked, LV_EVENT_CLICKED, NULL);
  lv_obj_t* lbl_prev = lv_label_create(btn_prev);
  lv_label_set_text(lbl_prev, LV_SYMBOL_PREV);
  lv_obj_center(lbl_prev);

  // Next Track Button (>|) (Shifted down to center + 62)
  lv_obj_t* btn_next = lv_btn_create(scr);
  lv_obj_set_size(btn_next, 54, 54);
  lv_obj_set_style_radius(btn_next, LV_RADIUS_CIRCLE, 0);
  lv_obj_set_style_bg_color(btn_next, lv_color_hex(0x162235), 0);
  lv_obj_align(btn_next, LV_ALIGN_CENTER, 84, 62);
  lv_obj_add_event_cb(btn_next, on_btn_next_clicked, LV_EVENT_CLICKED, NULL);
  lv_obj_t* lbl_next = lv_label_create(btn_next);
  lv_label_set_text(lbl_next, LV_SYMBOL_NEXT);
  lv_obj_center(lbl_next);

  // Bottom Volume Readout (Untouched!)
  lbl_vol = lv_label_create(scr);
  lv_obj_set_style_text_color(lbl_vol, lv_color_hex(0x00D4FF), 0);
  lv_label_set_text_fmt(lbl_vol, "VOL %d%%", curVolume);
  lv_obj_align(lbl_vol, LV_ALIGN_BOTTOM_MID, 0, -24);

  // Sculpted Oval Top MENU Button (Clear inside the volume arc at y = 28)
  lv_obj_t* btn_menu = lv_btn_create(scr);
  lv_obj_set_size(btn_menu, 94, 48);
  lv_obj_set_style_radius(btn_menu, LV_RADIUS_CIRCLE, 0);
  lv_obj_set_style_bg_color(btn_menu, lv_color_hex(0x093A5D), 0);
  lv_obj_set_style_bg_opa(btn_menu, LV_OPA_70, 0);
  lv_obj_set_style_border_width(btn_menu, 1, 0);
  lv_obj_set_style_border_color(btn_menu, lv_color_hex(0x1E4D78), 0);
  lv_obj_set_style_shadow_width(btn_menu, 0, 0);
  lv_obj_align(btn_menu, LV_ALIGN_TOP_MID, 0, 28);
  lv_obj_add_event_cb(btn_menu, on_open_menu_clicked, LV_EVENT_CLICKED, NULL);
  lv_obj_t* lbl_menu_btn = lv_label_create(btn_menu);
  lv_label_set_text(lbl_menu_btn, LV_SYMBOL_LIST " MENU");
  lv_obj_center(lbl_menu_btn);

  // Full-Screen Round Wheel Menu Overlay (Initially Hidden)
  menu_panel = lv_obj_create(scr);
  lv_obj_set_size(menu_panel, 360, 360);
  lv_obj_center(menu_panel);
  lv_obj_set_style_radius(menu_panel, LV_RADIUS_CIRCLE, 0);
  lv_obj_set_style_bg_color(menu_panel, lv_color_hex(0x0B1320), 0);
  lv_obj_set_style_bg_opa(menu_panel, LV_OPA_90, 0);
  lv_obj_set_style_border_width(menu_panel, 0, 0);
  lv_obj_clear_flag(menu_panel, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_add_flag(menu_panel, LV_OBJ_FLAG_HIDDEN);
  lv_obj_add_event_cb(menu_panel, on_menu_touch_scroll, LV_EVENT_ALL, NULL);
  
  // Outer Circular Scroll-Position Arc (Matches home screen volume arc geometry)
  arc_menu_scroll = lv_arc_create(menu_panel);
  lv_obj_clear_flag(arc_menu_scroll, LV_OBJ_FLAG_CLICKABLE);
  lv_obj_add_flag(arc_menu_scroll, LV_OBJ_FLAG_GESTURE_BUBBLE);
  lv_obj_set_size(arc_menu_scroll, 344, 344);
  lv_obj_center(arc_menu_scroll);
  lv_arc_set_rotation(arc_menu_scroll, 135);
  lv_arc_set_bg_angles(arc_menu_scroll, 0, 270);
  lv_arc_set_range(arc_menu_scroll, 0, 100);
  lv_arc_set_value(arc_menu_scroll, 0);
  lv_obj_remove_style(arc_menu_scroll, NULL, LV_PART_KNOB);
  lv_obj_clear_flag(arc_menu_scroll, LV_OBJ_FLAG_CLICKABLE);
  lv_obj_set_style_arc_width(arc_menu_scroll, 6, LV_PART_MAIN);
  lv_obj_set_style_arc_color(arc_menu_scroll, lv_color_hex(0x162235), LV_PART_MAIN);
  lv_obj_set_style_arc_width(arc_menu_scroll, 6, LV_PART_INDICATOR);
  lv_obj_set_style_arc_color(arc_menu_scroll, lv_color_hex(0x00D4FF), LV_PART_INDICATOR);

  // Larger, Thumb-Friendly Top Back / Close Pill Button
  lv_obj_t* btn_back = lv_btn_create(menu_panel);
  lv_obj_set_size(btn_back, 136, 42);
  lv_obj_set_style_radius(btn_back, LV_RADIUS_CIRCLE, 0);
  lv_obj_set_style_bg_color(btn_back, lv_color_hex(0x162235), 0);
  lv_obj_set_style_border_width(btn_back, 1, 0);
  lv_obj_set_style_border_color(btn_back, lv_color_hex(0x2B4162), 0);
  lv_obj_align(btn_back, LV_ALIGN_TOP_MID, 0, 22);
  lv_obj_add_event_cb(btn_back, on_menu_back_clicked, LV_EVENT_CLICKED, NULL);
  lbl_menu_header = lv_label_create(btn_back);
  lv_label_set_text(lbl_menu_header, LV_SYMBOL_CLOSE " CLOSE");
  lv_obj_center(lbl_menu_header);

  // 4 Rotary-Wheel Slots: r=0 (above), r=1 (LARGE CENTER SELECTION), r=2,3 (below)
  // Top slot removed so there is generous touch separation below BACK/CLOSE!
  const int slotY[4] = { -58,   0,  58, 102 };
  const int slotW[4] = { 244, 296, 244, 196 };
  const int slotH[4] = {  36,  58,  36,  32 };

  for (int r = 0; r < 4; r++) {
    bool isCenter = (r == 1);
    menu_row_btns[r] = lv_btn_create(menu_panel);
    lv_obj_set_size(menu_row_btns[r], slotW[r], slotH[r]);
    lv_obj_set_style_radius(menu_row_btns[r], LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_shadow_width(menu_row_btns[r], 0, 0);
    lv_obj_align(menu_row_btns[r], LV_ALIGN_CENTER, 0, slotY[r]);
    lv_obj_add_flag(menu_row_btns[r], LV_OBJ_FLAG_GESTURE_BUBBLE);
    lv_obj_add_event_cb(menu_row_btns[r], on_menu_touch_scroll, LV_EVENT_ALL, NULL);
    lv_obj_add_event_cb(menu_row_btns[r], on_menu_row_clicked, LV_EVENT_CLICKED, (void*)(intptr_t)r);



    if (isCenter) {
      lv_obj_set_style_bg_color(menu_row_btns[r], lv_color_hex(0x162840), 0);
      lv_obj_set_style_bg_opa(menu_row_btns[r], LV_OPA_40, 0);
      lv_obj_set_style_border_width(menu_row_btns[r], 0, 0);
    } else {
      lv_obj_set_style_bg_opa(menu_row_btns[r], LV_OPA_TRANSP, 0);
      lv_obj_set_style_border_width(menu_row_btns[r], 0, 0);
    }

    lv_obj_align(menu_row_btns[r], LV_ALIGN_CENTER, 0, slotY[r]);
    lv_obj_add_event_cb(menu_row_btns[r], on_menu_row_clicked, LV_EVENT_CLICKED, (void*)(intptr_t)r);

    menu_row_lbls[r] = lv_label_create(menu_row_btns[r]);
    lv_obj_set_width(menu_row_lbls[r], slotW[r] - (isCenter ? 28 : 12));
    lv_obj_set_style_text_align(menu_row_lbls[r], LV_TEXT_ALIGN_CENTER, 0);
    if (isCenter) {
      lv_obj_set_style_text_color(menu_row_lbls[r], lv_color_hex(0xFFFFFF), 0);
      lv_label_set_long_mode(menu_row_lbls[r], LV_LABEL_LONG_SCROLL_CIRCULAR);
    } else {
      bool isOuterBottom = (r == 3);
      lv_obj_set_style_text_color(menu_row_lbls[r], lv_color_hex(isOuterBottom ? 0x5A6E87 : 0x9FB2C9), 0);
      lv_label_set_long_mode(menu_row_lbls[r], LV_LABEL_LONG_DOT);
    }
    lv_obj_center(menu_row_lbls[r]);
  }


  // Bottom Index Counter (e.g. "12 / 400")
  lbl_menu_count = lv_label_create(menu_panel);
  lv_obj_set_style_text_color(lbl_menu_count, lv_color_hex(0x5BC0EB), 0);
  lv_label_set_text(lbl_menu_count, "");
  lv_obj_align(lbl_menu_count, LV_ALIGN_BOTTOM_MID, 0, -22);

  // Full-Screen Lock Overlay with Draggable "Slide Pill to Unlock" Track
  lock_panel = lv_obj_create(scr);
  lv_obj_set_size(lock_panel, 360, 360);
  lv_obj_center(lock_panel);
  lv_obj_set_style_radius(lock_panel, LV_RADIUS_CIRCLE, 0);
  lv_obj_set_style_bg_color(lock_panel, lv_color_hex(0x060A12), 0);
  lv_obj_set_style_bg_opa(lock_panel, LV_OPA_COVER, 0);
  lv_obj_set_style_border_width(lock_panel, 1, 0);
  lv_obj_set_style_border_color(lock_panel, lv_color_hex(0x1E2D42), 0);
  lv_obj_clear_flag(lock_panel, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_add_flag(lock_panel, LV_OBJ_FLAG_HIDDEN);
  lv_obj_add_event_cb(lock_panel, on_lock_peek, LV_EVENT_PRESSED, NULL);

  lv_obj_t* lbl_lock_icon = lv_label_create(lock_panel);
  lv_label_set_text(lbl_lock_icon, LV_SYMBOL_EYE_CLOSE);
  lv_obj_set_style_text_color(lbl_lock_icon, lv_color_hex(0x00D4FF), 0);
  lv_obj_align(lbl_lock_icon, LV_ALIGN_CENTER, 0, -48);

  // Outer Rounded Pill Track (240 x 54 px)
  track_unlock = lv_obj_create(lock_panel);
  lv_obj_set_size(track_unlock, 240, 54);
  lv_obj_align(track_unlock, LV_ALIGN_CENTER, 0, 12);
  lv_obj_set_style_radius(track_unlock, LV_RADIUS_CIRCLE, 0);
  lv_obj_set_style_bg_color(track_unlock, lv_color_hex(0x111C2E), 0);
  lv_obj_set_style_border_width(track_unlock, 1, 0);
  lv_obj_set_style_border_color(track_unlock, lv_color_hex(0x283D5B), 0);
  lv_obj_set_style_pad_all(track_unlock, 0, 0);
  lv_obj_clear_flag(track_unlock, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_add_event_cb(track_unlock, on_lock_peek, LV_EVENT_PRESSED, NULL);

  lbl_lock_hint = lv_label_create(track_unlock);
  lv_label_set_text(lbl_lock_hint, "slide to unlock");
  lv_obj_set_style_text_color(lbl_lock_hint, lv_color_hex(0x7B93B2), 0);
  lv_obj_align(lbl_lock_hint, LV_ALIGN_CENTER, 18, 0);

  // Draggable Cyan Pill Knob (46 x 46 px)
  pill_unlock = lv_btn_create(track_unlock);
  lv_obj_set_size(pill_unlock, 46, 46);
  lv_obj_set_pos(pill_unlock, 4, 4);
  lv_obj_set_ext_click_area(pill_unlock, 12);
  lv_obj_set_style_radius(pill_unlock, LV_RADIUS_CIRCLE, 0);
  lv_obj_set_style_bg_color(pill_unlock, lv_color_hex(0x00D4FF), 0);
  lv_obj_set_style_shadow_width(pill_unlock, 0, 0);
  lv_obj_add_event_cb(pill_unlock, on_pill_drag, LV_EVENT_ALL, NULL);

  lv_obj_t* lbl_pill_arrow = lv_label_create(pill_unlock);
  lv_label_set_text(lbl_pill_arrow, LV_SYMBOL_RIGHT LV_SYMBOL_RIGHT);
  lv_obj_set_style_text_color(lbl_pill_arrow, lv_color_hex(0x060A12), 0);
  lv_obj_center(lbl_pill_arrow);


  // Register 100ms UI sync timer inside LVGL task
  lv_timer_create(ui_refresh_timer_cb, 40, NULL);
}

bool downloadAndDecodeCover(const String& coverUrl) {
  if (!coverJpgBuf || !coverRgbBuf || !lmsFound || WiFi.status() != WL_CONNECTED) return false;
  HTTPClient http;
  if (!http.begin(coverUrl)) return false;
  http.setTimeout(600);
  int code = http.GET();
  int len = http.getSize();
  bool ok = false;
  if (code == 200 && len > 0 && len < 262144) {
    WiFiClient* stream = http.getStreamPtr();
    int totalRead = 0;
    unsigned long t0 = millis();
    while (totalRead < len && millis() - t0 < 1000) {
      audio.loop();
      int avail = stream->available();
      if (avail > 0) {
        int r = stream->readBytes(coverJpgBuf + totalRead, min(avail, len - totalRead));
        totalRead += r;
      } else {
        delay(2);
      }
    }
    if (totalRead == len && coverJpgBuf[0] == 0xFF && coverJpgBuf[1] == 0xD8) {
      uint8_t workBuf[4096];
      JDEC jdec;
      JpgMemCtx ctx = { coverJpgBuf, (size_t)len, 0 };
      if (jd_prepare(&jdec, jpgInputCb, workBuf, sizeof(workBuf), &ctx) == JDR_OK) {
        if (isViewingLocalSd()) { http.end(); return false; }
        if (jd_decomp(&jdec, jpgOutputCb, 0) == JDR_OK) {
          coverNeedsRedraw = true;
          ok = true;
        }
      }
    }
  }
  http.end();
  return ok;
}

void fetchLyrionNowPlaying() {
  if (isViewingLocalSd()) return;
  String resp = sendLmsJsonRpc("[\"status\",\"-\",1,\"tags:alKu\"]");
  if (isViewingLocalSd() || resp.length() == 0) return;
    
  String mode = extractJsonField(resp, "mode");
  if (mode.length() > 0) {
    isPlaying = (mode == "play");
  }

  // Sync exact 0..100% volume from Lyrion status for BOTH self and remote players
  if (millis() - lastVolSentMs > 800) {
    int mvPos = resp.indexOf("\"mixer volume\":");
    if (mvPos >= 0) {
      int remoteVol = resp.substring(mvPos + 15).toInt();
      if (remoteVol >= 0 && remoteVol <= 100 && remoteVol != curVolume) {
        curVolume = remoteVol;
        if (activeTargetId[0] == '\0') {
          audio.setVolume(volumePctToI2sSteps(curVolume));
        }
      }
    }
  }

  // Guard against race condition if user switched back to local SD while HTTP request was in-flight
  if (isViewingLocalSd()) return;
  
  String title  = extractJsonField(resp, "title");
  String rTitle = extractJsonField(resp, "remote_title");
  String artist = extractJsonField(resp, "artist");

  if (title.length() > 0) {
    trackTitle = title;
  } else if (rTitle.length() > 0) {
    trackTitle = rTitle;
  } else {
    trackTitle = isPlaying ? "Streaming..." : "Ready to Play";
  }

  if (artist.length() > 0) {
    trackArtist = artist;
  } else if (rTitle.length() > 0 && title.length() > 0 && rTitle != title) {
    trackArtist = rTitle; // Radio station name (e.g. "SomaFM: Drone Zone")
  } else {
    trackArtist = (activeTargetName[0] != '\0') ? String(activeTargetName) : String(PLAYER_NAME);
  }

  String artUrl    = extractJsonField(resp, "artwork_url");
  String coverId   = extractJsonField(resp, "coverid");
  String streamUrl = extractJsonField(resp, "url");

  // If Lyrion is streaming a track from this knob's SD card (:8080/sd/...?p=...), extract clean title & artist from path
  int sdParamPos = streamUrl.indexOf(":8080/sd");
  int pArg = (sdParamPos >= 0) ? streamUrl.indexOf("?p=", sdParamPos) : -1;
  String decodedSdPath = "";
  if (pArg >= 0) {
    String encodedP = streamUrl.substring(pArg + 3);
    for (int i = 0; i < (int)encodedP.length(); i++) {
      if (encodedP.charAt(i) == '%' && i + 2 < (int)encodedP.length()) {
        char hex[3] = { encodedP.charAt(i + 1), encodedP.charAt(i + 2), 0 };
        decodedSdPath += (char)strtol(hex, nullptr, 16);
        i += 2;
      } else {
        decodedSdPath += encodedP.charAt(i);
      }
    }
    int slash = decodedSdPath.lastIndexOf('/');
    String fn = (slash >= 0) ? decodedSdPath.substring(slash + 1) : decodedSdPath;
    int dot = fn.lastIndexOf('.');
    if (dot > 0) fn = fn.substring(0, dot);
    if (fn.length() > 0) trackTitle = fn;
    String sdMeta = extractArtistAlbumFromPath(decodedSdPath);
    if (sdMeta.length() > 0) trackArtist = sdMeta;
  }

  // Strip query parameters from artUrl so dynamic cache-busters don't cause 5-second cover flicker!
  String cleanArt = artUrl;
  int qPos = cleanArt.indexOf('?');
  if (qPos > 0) cleanArt = cleanArt.substring(0, qPos);

  String coverKey = String(getTargetPlayerId()) + "|" + trackTitle + "|" + cleanArt + "|" + coverId;

  if (coverKey != lastCoverKey && (millis() - lastCoverTryMs >= 10000 || lastCoverTryMs == 0)) {
    lastCoverTryMs = millis();
    if (decodedSdPath.length() > 0 && sdMounted) {
      lastCoverKey = coverKey;
      loadSdCoverArt(decodedSdPath);
    } else if (isPlaying || title.length() > 0 || rTitle.length() > 0) {
      String url = "http://" + lmsIP.toString() + ":" + String(lmsHttpPort) +
                   "/music/current/cover_360x360_o.jpg?player=" + String(getTargetPlayerId()) +
                   "&t=" + String(millis());
      if (downloadAndDecodeCover(url)) {
        lastCoverKey = coverKey;
      }
    } else if (coverRgbBuf) {
      lastCoverKey = coverKey;
      memset(coverRgbBuf, 0, 360 * 360 * sizeof(uint16_t));
      coverNeedsRedraw = true;
    }
  }

  uiNeedsSync = true;
}



void loadOrCreateSdSettings() {
  if (!sdMounted) {
    Serial.println("[CFG] SD not mounted, using default settings");
    return;
  }

  if (!SD_MMC.exists("/00-Playlists")) {
    SD_MMC.mkdir("/00-Playlists");
    Serial.println("[CFG] Created /00-Playlists folder on SD card");
  }
  if (!SD_MMC.exists("/00-Playlists/Favorites.m3u")) {
    File pf = SD_MMC.open("/00-Playlists/Favorites.m3u", FILE_WRITE);
    if (pf) {
      pf.println("#EXTM3U");
      pf.close();
    }
  }
  
  const char* cfgPath = "/00-Settings.txt";
  if (!SD_MMC.exists(cfgPath)) {
    
    File f = SD_MMC.open(cfgPath, FILE_WRITE);
    if (f) {
      f.println("# Waveshare Lyrion Knob Configuration");
      f.println("# Eject USB Drive Mode after saving changes.");
      f.println("");
      f.println("# Enter your network details");
      f.println("WIFI_SSID=YOUR_WIFI_SSID");
      f.println("WIFI_PASS=YOUR_WIFI_PASSWORD");
      f.println("");
      f.println("# Your Lyrion Players name displayed in the network");
      f.println("PLAYER_NAME=Waveshare-Knob");
      f.println("");
      f.println("# Optional: set LMS_IP if UDP autodiscovery fails");
      f.println("LMS_IP=");
      f.println("LMS_PORT=9000");
      f.close();
      Serial.println("[CFG] Created default /00-Settings.txt on SD card");
    } else {
      Serial.println("[CFG] Failed to create /00-Settings.txt");
    }
    return;
  }

  File f = SD_MMC.open(cfgPath, FILE_READ);
  if (!f) return;

  while (f.available()) {
    String line = f.readStringUntil('\n');
    line.trim();
    if (line.length() == 0 || line.startsWith("#") || line.startsWith(";")) continue;

    int eq = line.indexOf('=');
    if (eq <= 0) continue;

    String key = line.substring(0, eq);
    String val = line.substring(eq + 1);
    key.trim();

    // Strip optional inline comment (e.g. "WIFI_SSID=mywifi # comment")
    int hashPos = val.indexOf(" #");
    if (hashPos >= 0) val = val.substring(0, hashPos);
    val.trim();

    // Strip optional surrounding quotes
    if (val.length() >= 2 && val.startsWith("\"") && val.endsWith("\"")) {
      val = val.substring(1, val.length() - 1);
    }

    if (key.equalsIgnoreCase("WIFI_SSID")) {
      snprintf(WIFI_SSID, sizeof(WIFI_SSID), "%s", val.c_str());
    } else if (key.equalsIgnoreCase("WIFI_PASS")) {
      snprintf(WIFI_PASS, sizeof(WIFI_PASS), "%s", val.c_str());
    } else if (key.equalsIgnoreCase("PLAYER_NAME") && val.length() > 0) {
      snprintf(PLAYER_NAME, sizeof(PLAYER_NAME), "%s", val.c_str());
    } else if (key.equalsIgnoreCase("PLAYER_NAME") && val.length() > 0) {
      snprintf(PLAYER_NAME, sizeof(PLAYER_NAME), "%s", val.c_str());
    } else if (key.equalsIgnoreCase("LMS_IP")) {
      snprintf(LMS_IP_CFG, sizeof(LMS_IP_CFG), "%s", val.c_str());
    } else if (key.equalsIgnoreCase("LMS_PORT") && val.toInt() > 0) {
      LMS_PORT_CFG = (uint16_t)val.toInt();
     }
  }
  f.close();
  Serial.printf("[CFG] Loaded /00-Settings.txt -> SSID='%s', PLAYER='%s', LMS_IP='%s:%u'\n",WIFI_SSID, PLAYER_NAME, LMS_IP_CFG, LMS_PORT_CFG);
}

String urlEncodePath(const String& str) {
  String encoded = "";
  char hex[4];
  for (size_t i = 0; i < str.length(); i++) {
    uint8_t c = (uint8_t)str.charAt(i);
    if (isalnum(c) || c == '-' || c == '_' || c == '.' || c == '~' || c == '/') {
      encoded += (char)c;
    } else {
      snprintf(hex, sizeof(hex), "%%%02X", c);
      encoded += hex;
    }
  }
  return encoded;
}

String getAudioMimeType(const String& path) {
  String p = path;
  p.toLowerCase();
  if (p.endsWith(".mp3"))  return "audio/mpeg";
  if (p.endsWith(".flac")) return "audio/flac";
  if (p.endsWith(".ogg"))  return "audio/ogg";
  if (p.endsWith(".m4a") || p.endsWith(".aac")) return "audio/mp4";
  if (p.endsWith(".wav"))  return "audio/wav";
  return "application/octet-stream";
}

uint8_t volumePctToI2sSteps(int pct) {
  return (uint8_t)constrain(pct, 0, 100);
}

void syncVolumeIfDirty() {
  unsigned long now = millis();
  if (volDirty && (now - lastVolSentMs >= 60)) {
    volDirty = false;
    lastVolSentMs = now;
    int v = curVolume;
    if (activeTargetId[0] == '\0') {
      audio.setVolume(volumePctToI2sSteps(v));
    }
    if (!isViewingLocalSd()) {
      sendLmsJsonRpc("[\"mixer\",\"volume\"," + String(v) + "]");
    }
    uiNeedsSync = true;
  }
}


void handleLmsTransportIfPending() {
  if (pendingLmsTransport == 0) return;
  int act = pendingLmsTransport;
  pendingLmsTransport = 0;

  if (act == 1) {
    Serial.println("[UI] Sending PLAY");
    sendLmsJsonRpc("[\"play\"]");
  } else if (act == 4) {
    Serial.println("[UI] Sending PAUSE/STOP");
    sendLmsJsonRpc("[\"pause\",1]");
  } else if (act == 2) {
    Serial.println("[UI] Sending PREV");
    sendLmsJsonRpc("[\"button\",\"jump_rew\"]");
  } else if (act == 3) {
    Serial.println("[UI] Sending NEXT");
    sendLmsJsonRpc("[\"button\",\"jump_fwd\"]");
  }
  lastMetaMs = millis() - 4500;
}

static uint8_t* m4aAdtsBuf      = nullptr;
static size_t   m4aAdtsLen      = 0;
static String   m4aCachedPath   = "";
bool            m4aStreamBusy = false;

uint32_t readBe32(File& f) {
  uint8_t b[4];
  if (f.read(b, 4) != 4) return 0;
  return ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) | ((uint32_t)b[2] << 8) | b[3];
}

uint32_t bufBe32(const uint8_t* p) {
  return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

uint64_t bufBe64(const uint8_t* p) {
  return ((uint64_t)bufBe32(p) << 32) | bufBe32(p + 4);
}

// Parses an .m4a (MP4 AAC) file into a pure ADTS .aac stream in OPI PSRAM (zero internal SRAM usage!)
bool prepareM4aAdtsInPsram(const String& m4aPath) {
  if (m4aStreamBusy) return false;
  if (m4aCachedPath == m4aPath && m4aAdtsBuf && m4aAdtsLen > 0) return true;

  if (m4aAdtsBuf) {
    free(m4aAdtsBuf);
    m4aAdtsBuf = nullptr;
    m4aAdtsLen = 0;
    m4aCachedPath = "";
  }

  File f = SD_MMC.open(m4aPath.c_str(), FILE_READ);
  if (!f || f.isDirectory()) {
    if (f) f.close();
    return false;
  }

  size_t fileSize = f.size();
  uint8_t* moovBuf = nullptr;
  size_t   moovLen = 0;

  // 1. Locate 'moov' box in top-level atoms
  size_t pos = 0;
  while (pos + 8 <= fileSize) {
    f.seek(pos);
    uint64_t boxSize = readBe32(f);
    uint32_t boxType = readBe32(f);
    size_t hdrLen = 8;
    if (boxSize == 1 && pos + 16 <= fileSize) {
      uint8_t ext[8];
      f.read(ext, 8);
      boxSize = bufBe64(ext);
      hdrLen = 16;
    } else if (boxSize == 0) {
      boxSize = fileSize - pos;
    }
    if (boxSize < hdrLen || pos + boxSize > fileSize) break;

    if (boxType == 0x6D6F6F76) { // 'moov'
      moovLen = (size_t)(boxSize - hdrLen);
      if (moovLen > 0 && moovLen < 2097152) {
        moovBuf = (uint8_t*)ps_malloc(moovLen);
        if (moovBuf) {
          f.seek(pos + hdrLen);
          f.read(moovBuf, moovLen);
        }
      }
      break;
    }
    pos += (size_t)boxSize;
  }

  if (!moovBuf) {
    f.close();
    return false;
  }

  // 2. Scan 'moov' in PSRAM for 'mp4a', 'esds' (AAC config), 'stsz', 'stsc', and 'stco'/'co64'
  bool     hasMp4a    = false;
  uint8_t  aacProfile = 1; // AAC-LC = 2 -> ADTS profile = 1
  uint8_t  srIndex    = 4; // 44100 Hz default
  uint8_t  chanCfg    = 2; // Stereo default

  const uint8_t* stszPtr = nullptr; uint32_t stszCount = 0; uint32_t stszFixed = 0;
  const uint8_t* stscPtr = nullptr; uint32_t stscCount = 0;
  const uint8_t* stcoPtr = nullptr; uint32_t stcoCount = 0; bool isCo64 = false;

  for (size_t i = 0; i + 8 <= moovLen; i++) {
    uint32_t sz = bufBe32(moovBuf + i);
    uint32_t tp = bufBe32(moovBuf + i + 4);
    if (sz < 12 || i + sz > moovLen) continue;

    if (tp == 0x6D703461) { // 'mp4a'
      hasMp4a = true;
    } else if (tp == 0x65736473 && sz >= 26) { // 'esds'
      // Locate DecoderSpecificInfo tag (0x05) followed by valid ISO length (1..16 bytes) and AAC AudioSpecificConfig
      for (size_t k = i + 12; k + 5 < i + sz; k++) {
        if (moovBuf[k] == 0x05) {
          size_t dPos = k + 1;
          uint32_t dLen = 0;
          int lenBytes = 0;
          while (dPos < i + sz && lenBytes < 4) {
            uint8_t b = moovBuf[dPos++];
            lenBytes++;
            dLen = (dLen << 7) | (b & 0x7F);
            if ((b & 0x80) == 0) break;
          }
          if (dLen >= 2 && dLen <= 16 && dPos + 1 < i + sz) {
            uint16_t asc = ((uint16_t)moovBuf[dPos] << 8) | moovBuf[dPos + 1];
            uint8_t objType = (asc >> 11) & 0x1F;
            uint8_t candSr  = (asc >> 7) & 0x0F;
            uint8_t candCh  = (asc >> 3) & 0x0F;
            if ((objType == 2 || objType == 5 || objType == 29) && candSr <= 11 && candCh >= 1 && candCh <= 6) {
              aacProfile = 1; // ADTS profile 1 = AAC-LC
              srIndex    = candSr;
              chanCfg    = candCh;
              break;
            }
          }
        }
      }
    } else if (tp == 0x7374737A && sz >= 20) { // 'stsz'
      stszFixed = bufBe32(moovBuf + i + 12);
      stszCount = bufBe32(moovBuf + i + 16);
      if (stszFixed == 0 && i + 20 + (size_t)stszCount * 4 <= i + sz) {
        stszPtr = moovBuf + i + 20;
      }
    } else if (tp == 0x73747363 && sz >= 16) { // 'stsc'
      stscCount = bufBe32(moovBuf + i + 12);
      if (i + 16 + (size_t)stscCount * 12 <= i + sz) {
        stscPtr = moovBuf + i + 16;
      }
    } else if ((tp == 0x7374636F || tp == 0x636F3634) && sz >= 16) { // 'stco' or 'co64'
      isCo64 = (tp == 0x636F3634);
      stcoCount = bufBe32(moovBuf + i + 12);
      size_t entrySz = isCo64 ? 8 : 4;
      if (i + 16 + (size_t)stcoCount * entrySz <= i + sz) {
        stcoPtr = moovBuf + i + 16;
      }
    }
  }

  if (!hasMp4a || stszCount == 0 || !stcoPtr || stcoCount == 0) {
    free(moovBuf);
    f.close();
    return false;
  }


  // 3. Calculate total ADTS output size (7 bytes ADTS header + raw frame size per sample)
  size_t totalAdts = 0;
  for (uint32_t s = 0; s < stszCount; s++) {
    uint32_t fsz = (stszFixed > 0) ? stszFixed : bufBe32(stszPtr + s * 4);
    totalAdts += (size_t)fsz + 7;
  }

  // Cap at 6.5 MB so we leave plenty of OPI PSRAM for LVGL & cover buffers
  if (totalAdts == 0 || totalAdts > 6815744) {
    free(moovBuf);
    f.close();
    return false;
  }

  uint8_t* outBuf = (uint8_t*)ps_malloc(totalAdts);
  if (!outBuf) {
    free(moovBuf);
    f.close();
    return false;
  }

  // 4. Walk chunks & samples, reading raw AAC frames from SD and prepending 7-byte ADTS headers
  size_t outPos = 0;
  uint32_t sampleIdx = 0;
  uint32_t stscIdx = 0;

  for (uint32_t c = 0; c < stcoCount && sampleIdx < stszCount; c++) {
    uint64_t chunkOff = isCo64 ? bufBe64(stcoPtr + c * 8) : bufBe32(stcoPtr + c * 4);
    uint32_t samplesInChunk = 1;
    if (stscPtr && stscCount > 0) {
      while (stscIdx + 1 < stscCount && (c + 1) >= bufBe32(stscPtr + (stscIdx + 1) * 12)) {
        stscIdx++;
      }
      samplesInChunk = bufBe32(stscPtr + stscIdx * 12 + 4);
    }

    f.seek((size_t)chunkOff);
    for (uint32_t k = 0; k < samplesInChunk && sampleIdx < stszCount; k++, sampleIdx++) {
      uint32_t fsz = (stszFixed > 0) ? stszFixed : bufBe32(stszPtr + sampleIdx * 4);
      if (fsz == 0 || outPos + fsz + 7 > totalAdts) break;

      uint16_t adtsFrameLen = (uint16_t)(fsz + 7);
      outBuf[outPos + 0] = 0xFF;
      outBuf[outPos + 1] = 0xF1; // MPEG-4, Layer 0, no CRC
      outBuf[outPos + 2] = (uint8_t)((aacProfile << 6) | (srIndex << 2) | ((chanCfg >> 2) & 0x01));
      outBuf[outPos + 3] = (uint8_t)(((chanCfg & 0x03) << 6) | ((adtsFrameLen >> 11) & 0x03));
      outBuf[outPos + 4] = (uint8_t)((adtsFrameLen >> 3) & 0xFF);
      outBuf[outPos + 5] = (uint8_t)(((adtsFrameLen & 0x07) << 5) | 0x1F);
      outBuf[outPos + 6] = 0xFC;
      outPos += 7;

      size_t r = f.read(outBuf + outPos, fsz);
      if (r != fsz) { outPos -= 7; break; }
      outPos += fsz;
    }
  }

  free(moovBuf);
  f.close();

  if (outPos < 128) {
    free(outBuf);
    return false;
  }

  m4aAdtsBuf    = outBuf;
  m4aAdtsLen    = outPos;
  m4aCachedPath = m4aPath;
  Serial.printf("[M4A] Extracted %u bytes ADTS AAC in PSRAM from %s\n", (unsigned)m4aAdtsLen, m4aPath.c_str());
  return true;
}


String buildSdStreamUrl(const String& sdPath) {
  String ext = ".mp3";
  int dot = sdPath.lastIndexOf('.');
  if (dot >= 0 && sdPath.length() - dot <= 6) {
    ext = sdPath.substring(dot);
    ext.toLowerCase();
  }
  if (ext == ".m4a") ext = ".aac"; // Serve .m4a as live ADTS .aac stream!
  return "http://" + WiFi.localIP().toString() + ":8080/sd/track" + ext + "?p=" + urlEncodePath(sdPath);
}


struct M4aCacheEntry {
  uint8_t* buf;
  size_t   len;
  String   path;
  int      refCount;
  uint32_t lastUsedMs;
};

#define MAX_M4A_CACHE 2
static M4aCacheEntry m4aCache[MAX_M4A_CACHE];


struct SdStreamSlot {
  bool       active;
  bool       isM4a;
  int        m4aCacheIdx;
  M4aStreamContext* m4aStream;
  WiFiClient client;
  File       file;
  size_t     offset;
  size_t     remaining;
};

#define MAX_SD_HTTP_SLOTS 3
static SdStreamSlot sdSlots[MAX_SD_HTTP_SLOTS];

String urlDecodeStr(const String& rawArg) {
  String out = "";
  out.reserve(rawArg.length());
  for (int i = 0; i < (int)rawArg.length(); i++) {
    if (rawArg.charAt(i) == '%' && i + 2 < (int)rawArg.length()) {
      char hex[3] = { rawArg.charAt(i + 1), rawArg.charAt(i + 2), 0 };
      out += (char)strtol(hex, nullptr, 16);
      i += 2;
    } else if (rawArg.charAt(i) == '+') {
      out += ' ';
    } else {
      out += rawArg.charAt(i);
    }
  }
  return out;
}

void closeSdSlot(int idx) {
  if (sdSlots[idx].file) {
    if (sdBusMutex) xSemaphoreTake(sdBusMutex, portMAX_DELAY);
    sdSlots[idx].file.close();
    if (sdBusMutex) xSemaphoreGive(sdBusMutex);
  }
  if (sdSlots[idx].m4aStream) {
    if (sdSlots[idx].m4aStream->moovBuf) {
      free(sdSlots[idx].m4aStream->moovBuf);
    }
    free(sdSlots[idx].m4aStream);
    sdSlots[idx].m4aStream = nullptr;
  }
  if (sdSlots[idx].isM4a && sdSlots[idx].m4aCacheIdx >= 0 && sdSlots[idx].m4aCacheIdx < MAX_M4A_CACHE) {
    int cIdx = sdSlots[idx].m4aCacheIdx;
    if (m4aCache[cIdx].refCount > 0) m4aCache[cIdx].refCount--;
    m4aCache[cIdx].lastUsedMs = millis();
  }
  if (sdSlots[idx].client) {
    sdSlots[idx].client.stop();
  }
  sdSlots[idx].active      = false;
  sdSlots[idx].isM4a       = false;
  sdSlots[idx].m4aCacheIdx = -1;
  sdSlots[idx].offset      = 0;
  sdSlots[idx].remaining   = 0;

  bool anyM4a = false;
  for (int i = 0; i < MAX_SD_HTTP_SLOTS; i++) {
    if (sdSlots[i].active && sdSlots[i].isM4a) { anyM4a = true; break; }
  }
  m4aStreamBusy = anyM4a;
}


M4aStreamContext* openStreamingM4aContext(const String& m4aPath, File& outFile, size_t& outTotalAdts) {
  outFile = SD_MMC.open(m4aPath.c_str(), FILE_READ);
  if (!outFile || outFile.isDirectory()) {
    if (outFile) outFile.close();
    return nullptr;
  }

  size_t fileSize = outFile.size();
  uint8_t* moovBuf = nullptr;
  size_t   moovLen = 0;

  size_t pos = 0;
  while (pos + 8 <= fileSize) {
    outFile.seek(pos);
    uint64_t boxSize = readBe32(outFile);
    uint32_t boxType = readBe32(outFile);
    size_t hdrLen = 8;
    if (boxSize == 1 && pos + 16 <= fileSize) {
      uint8_t ext[8];
      outFile.read(ext, 8);
      boxSize = bufBe64(ext);
      hdrLen = 16;
    } else if (boxSize == 0) {
      boxSize = fileSize - pos;
    }
    if (boxSize < hdrLen || pos + boxSize > fileSize) break;
    if (boxType == 0x6D6F6F76) { // 'moov'
      moovLen = (size_t)(boxSize - hdrLen);
      if (moovLen > 0 && moovLen < 3145728) {
        moovBuf = (uint8_t*)ps_malloc(moovLen);
        if (moovBuf) {
          outFile.seek(pos + hdrLen);
          outFile.read(moovBuf, moovLen);
        }
      }
      break;
    }
    pos += (size_t)boxSize;
  }

  if (!moovBuf) { outFile.close(); return nullptr; }

  M4aStreamContext* ctx = (M4aStreamContext*)ps_calloc(1, sizeof(M4aStreamContext));
  if (!ctx) { free(moovBuf); outFile.close(); return nullptr; }
  ctx->moovBuf    = moovBuf;
  ctx->aacProfile = 1;
  ctx->srIndex    = 4;
  ctx->chanCfg    = 2;

  bool hasMp4a = false;
  for (size_t i = 0; i + 8 <= moovLen; i++) {
    uint32_t sz = bufBe32(moovBuf + i);
    uint32_t tp = bufBe32(moovBuf + i + 4);
    if (sz < 12 || i + sz > moovLen) continue;

    if (tp == 0x6D703461) {
      hasMp4a = true;
    } else if (tp == 0x65736473 && sz >= 26) {
      for (size_t k = i + 12; k + 5 < i + sz; k++) {
        if (moovBuf[k] == 0x05) {
          size_t dPos = k + 1;
          uint32_t dLen = 0;
          int lenBytes = 0;
          while (dPos < i + sz && lenBytes < 4) {
            uint8_t b = moovBuf[dPos++];
            lenBytes++;
            dLen = (dLen << 7) | (b & 0x7F);
            if ((b & 0x80) == 0) break;
          }
          if (dLen >= 2 && dLen <= 16 && dPos + 1 < i + sz) {
            uint16_t asc = ((uint16_t)moovBuf[dPos] << 8) | moovBuf[dPos + 1];
            uint8_t objType = (asc >> 11) & 0x1F;
            uint8_t candSr  = (asc >> 7) & 0x0F;
            uint8_t candCh  = (asc >> 3) & 0x0F;
            if ((objType == 2 || objType == 5 || objType == 29) && candSr <= 11 && candCh >= 1 && candCh <= 6) {
              ctx->aacProfile = 1;
              ctx->srIndex    = candSr;
              ctx->chanCfg    = candCh;
              break;
            }
          }
        }
      }
    } else if (tp == 0x7374737A && sz >= 20) {
      ctx->stszFixed = bufBe32(moovBuf + i + 12);
      ctx->stszCount = bufBe32(moovBuf + i + 16);
      if (ctx->stszFixed == 0 && i + 20 + (size_t)ctx->stszCount * 4 <= i + sz) {
        ctx->stszPtr = moovBuf + i + 20;
      }
    } else if (tp == 0x73747363 && sz >= 16) {
      ctx->stscCount = bufBe32(moovBuf + i + 12);
      if (i + 16 + (size_t)ctx->stscCount * 12 <= i + sz) {
        ctx->stscPtr = moovBuf + i + 16;
      }
    } else if ((tp == 0x7374636F || tp == 0x636F3634) && sz >= 16) {
      ctx->isCo64 = (tp == 0x636F3634);
      ctx->stcoCount = bufBe32(moovBuf + i + 12);
      size_t entrySz = ctx->isCo64 ? 8 : 4;
      if (i + 16 + (size_t)ctx->stcoCount * entrySz <= i + sz) {
        ctx->stcoPtr = moovBuf + i + 16;
      }
    }
  }

  if (!hasMp4a || ctx->stszCount == 0 || !ctx->stcoPtr || ctx->stcoCount == 0) {
    free(moovBuf);
    free(ctx);
    outFile.close();
    return nullptr;
  }

  size_t totalAdts = 0;
  for (uint32_t s = 0; s < ctx->stszCount; s++) {
    uint32_t fsz = (ctx->stszFixed > 0) ? ctx->stszFixed : bufBe32(ctx->stszPtr + s * 4);
    totalAdts += (size_t)fsz + 7;
  }

  ctx->curFileOffset = ctx->isCo64 ? bufBe64(ctx->stcoPtr) : bufBe32(ctx->stcoPtr);
  outTotalAdts = totalAdts;
  Serial.printf("[M4A-STREAM] Opened streaming ADTS (%u bytes, %u frames) for %s\n",
                (unsigned)totalAdts, (unsigned)ctx->stszCount, m4aPath.c_str());
  return ctx;
}

bool fillNextAdtsFrame(M4aStreamContext* ctx, File& f) {
  if (!ctx || ctx->curSampleIdx >= ctx->stszCount || ctx->curChunk >= ctx->stcoCount) return false;

  uint32_t samplesInChunk = 1;
  if (ctx->stscPtr && ctx->stscCount > 0) {
    while (ctx->stscIdx + 1 < ctx->stscCount &&
           (ctx->curChunk + 1) >= bufBe32(ctx->stscPtr + (ctx->stscIdx + 1) * 12)) {
      ctx->stscIdx++;
    }
    samplesInChunk = bufBe32(ctx->stscPtr + ctx->stscIdx * 12 + 4);
  }

  if (ctx->curSampleInChunk >= samplesInChunk) {
    ctx->curChunk++;
    ctx->curSampleInChunk = 0;
    if (ctx->curChunk >= ctx->stcoCount) return false;
    ctx->curFileOffset = ctx->isCo64
      ? bufBe64(ctx->stcoPtr + ctx->curChunk * 8)
      : bufBe32(ctx->stcoPtr + ctx->curChunk * 4);
  }

  uint32_t fsz = (ctx->stszFixed > 0) ? ctx->stszFixed : bufBe32(ctx->stszPtr + ctx->curSampleIdx * 4);
  if (fsz == 0 || fsz + 7 > sizeof(ctx->frameBuf)) return false;

  uint16_t adtsLen = (uint16_t)(fsz + 7);
  ctx->frameBuf[0] = 0xFF;
  ctx->frameBuf[1] = 0xF1;
  ctx->frameBuf[2] = (uint8_t)((ctx->aacProfile << 6) | (ctx->srIndex << 2) | ((ctx->chanCfg >> 2) & 0x01));
  ctx->frameBuf[3] = (uint8_t)(((ctx->chanCfg & 0x03) << 6) | ((adtsLen >> 11) & 0x03));
  ctx->frameBuf[4] = (uint8_t)((adtsLen >> 3) & 0xFF);
  ctx->frameBuf[5] = (uint8_t)(((adtsLen & 0x07) << 5) | 0x1F);
  ctx->frameBuf[6] = 0xFC;

  f.seek((size_t)ctx->curFileOffset);
  if (f.read(ctx->frameBuf + 7, fsz) != fsz) return false;

  ctx->curFileOffset += fsz;
  ctx->curSampleInChunk++;
  ctx->curSampleIdx++;
  ctx->frameLen = adtsLen;
  ctx->framePos = 0;
  return true;
}


void acceptNewSdHttpClient(WiFiClient& client) {
  client.setNoDelay(true);
  client.setTimeout(1);

  unsigned long t0 = millis();
  while (!client.available() && client.connected() && millis() - t0 < 200) {
    vTaskDelay(pdMS_TO_TICKS(1));
  }
  if (!client.available()) { client.stop(); return; }

  String reqLine = client.readStringUntil('\n');
  reqLine.trim();

  String rangeHdr = "";
  t0 = millis();
  while (client.connected() && millis() - t0 < 200) {
    if (!client.available()) { vTaskDelay(pdMS_TO_TICKS(1)); continue; }
    String h = client.readStringUntil('\n');
    h.trim();
    if (h.length() == 0) break;
    if (h.startsWith("Range:") || h.startsWith("range:")) {
      rangeHdr = h.substring(6);
      rangeHdr.trim();
    }
  }

  bool isHead = reqLine.startsWith("HEAD ");
  bool isGet  = reqLine.startsWith("GET ");
  int sp1 = reqLine.indexOf(' ');
  int sp2 = (sp1 >= 0) ? reqLine.indexOf(' ', sp1 + 1) : -1;
  String uri = (sp1 >= 0 && sp2 > sp1) ? reqLine.substring(sp1 + 1, sp2) : "";

  if ((!isGet && !isHead) || !sdMounted || usbMscActive || !uri.startsWith("/sd")) {
    client.print("HTTP/1.1 404 Not Found\r\nConnection: close\r\nContent-Length: 0\r\n\r\n");
    client.stop();
    return;
  }

  int pPos = uri.indexOf("?p=");
  if (pPos < 0) pPos = uri.indexOf("&p=");
  if (pPos < 0) {
    client.print("HTTP/1.1 400 Bad Request\r\nConnection: close\r\nContent-Length: 0\r\n\r\n");
    client.stop();
    return;
  }
  String rawArg = uri.substring(pPos + 3);
  int amp = rawArg.indexOf('&');
  if (amp >= 0) rawArg = rawArg.substring(0, amp);

  String reqPath = urlDecodeStr(rawArg);
  if (!reqPath.startsWith("/")) reqPath = "/" + reqPath;

  if (sdBusMutex) xSemaphoreTake(sdBusMutex, portMAX_DELAY);
  bool exists = (reqPath.indexOf("..") < 0) && SD_MMC.exists(reqPath.c_str());
  if (sdBusMutex) xSemaphoreGive(sdBusMutex);

  if (!exists) {
    Serial.printf("[HTTP] 404 Not found: '%s'\n", reqPath.c_str());
    client.print("HTTP/1.1 404 Not Found\r\nConnection: close\r\nContent-Length: 0\r\n\r\n");
    client.stop();
    return;
  }

  // Reclaim any disconnected slots first
  for (int i = 0; i < MAX_SD_HTTP_SLOTS; i++) {
    if (sdSlots[i].active && !sdSlots[i].client.connected()) {
      closeSdSlot(i);
    }
  }

  int slotIdx = -1;
  for (int i = 0; i < MAX_SD_HTTP_SLOTS; i++) {
    if (!sdSlots[i].active) { slotIdx = i; break; }
  }
  if (slotIdx < 0) {
    client.print("HTTP/1.1 503 Service Unavailable\r\nRetry-After: 2\r\nConnection: close\r\nContent-Length: 0\r\n\r\n");
    client.stop();
    return;
  }

  String lowerReq = reqPath;
  lowerReq.toLowerCase();
  bool isM4a = lowerReq.endsWith(".m4a");

  size_t fileSize = 0;
  File   f;
  int    chosenCacheIdx = -1;
  M4aStreamContext* streamCtx      = nullptr;

  if (isM4a) {
    if (isHead) {
      client.print("HTTP/1.1 200 OK\r\nContent-Type: audio/aac\r\nAccept-Ranges: bytes\r\nConnection: close\r\n\r\n");
      client.stop();
      return;
    }

    // 1. Check if reqPath is already in either PSRAM cache slot
    for (int c = 0; c < MAX_M4A_CACHE; c++) {
      if (m4aCache[c].buf && m4aCache[c].path == reqPath && m4aCache[c].len > 0) {
        chosenCacheIdx = c;
        fileSize = m4aCache[c].len;
        m4aCache[c].lastUsedMs = millis();
        break;
      }
    }

    // 2. Cache miss: pick an unused (refCount == 0) cache slot to evict & extract into
    if (chosenCacheIdx < 0) {
      uint32_t oldestMs = UINT32_MAX;
      for (int c = 0; c < MAX_M4A_CACHE; c++) {
        if (m4aCache[c].refCount == 0 && m4aCache[c].lastUsedMs <= oldestMs) {
          oldestMs = m4aCache[c].lastUsedMs;
          chosenCacheIdx = c;
        }
      }

      if (chosenCacheIdx < 0) {
        // Both M4A cache slots are actively streaming right now; ask Lyrion lookahead to retry later
        client.print("HTTP/1.1 503 Service Unavailable\r\nRetry-After: 2\r\nConnection: close\r\nContent-Length: 0\r\n\r\n");
        client.stop();
        return;
      }

      if (sdBusMutex) xSemaphoreTake(sdBusMutex, portMAX_DELAY);
      if (m4aCache[chosenCacheIdx].buf) {
        free(m4aCache[chosenCacheIdx].buf);
        m4aCache[chosenCacheIdx].buf  = nullptr;
        m4aCache[chosenCacheIdx].len  = 0;
        m4aCache[chosenCacheIdx].path = "";
      }
      // Free any idle (refCount == 0) cache entry if free PSRAM is below 1.5 MB so LVGL QSPI buffers never starve
      if (ESP.getFreePsram() < 1500000) {
        for (int c = 0; c < MAX_M4A_CACHE; c++) {
          if (m4aCache[c].refCount == 0 && m4aCache[c].buf) {
            free(m4aCache[c].buf);
            m4aCache[c].buf  = nullptr;
            m4aCache[c].len  = 0;
            m4aCache[c].path = "";
          }
        }
      }
      if (m4aAdtsBuf) { free(m4aAdtsBuf); m4aAdtsBuf = nullptr; }
      m4aAdtsLen    = 0;
      m4aCachedPath = "";

      bool m4aOk = prepareM4aAdtsInPsram(reqPath);
      if (m4aOk && m4aAdtsBuf) {
        m4aCache[chosenCacheIdx].buf        = m4aAdtsBuf;
        m4aCache[chosenCacheIdx].len        = m4aAdtsLen;
        m4aCache[chosenCacheIdx].path       = reqPath;
        m4aCache[chosenCacheIdx].lastUsedMs = millis();
        fileSize                            = m4aAdtsLen;
        m4aAdtsBuf                          = nullptr; // Ownership transferred to m4aCache[chosenCacheIdx]
        m4aAdtsLen                          = 0;
        m4aCachedPath                       = "";
      } else {
        // Large file (>6.5 MB): parse only the 'moov' table into PSRAM and stream ADTS frames from SD_MMC
        chosenCacheIdx = -1;
        streamCtx = openStreamingM4aContext(reqPath, f, fileSize);
      }
      if (sdBusMutex) xSemaphoreGive(sdBusMutex);
      
      if ((!m4aOk || (chosenCacheIdx >= 0 && !m4aCache[chosenCacheIdx].buf)) && !streamCtx) {
        client.print("HTTP/1.1 500 Internal Server Error\r\nConnection: close\r\nContent-Length: 0\r\n\r\n");
        client.stop();
        return;
      }
    }
    m4aStreamBusy = true;
  } else {
    if (sdBusMutex) xSemaphoreTake(sdBusMutex, portMAX_DELAY);
    f = SD_MMC.open(reqPath.c_str(), FILE_READ);
    if (f && !f.isDirectory()) fileSize = f.size();
    else if (f) f.close();
    if (sdBusMutex) xSemaphoreGive(sdBusMutex);

    if (!f) {
      client.print("HTTP/1.1 404 Not Found\r\nConnection: close\r\nContent-Length: 0\r\n\r\n");
      client.stop();
      return;
    }
  }

  size_t rangeStart = 0;
  size_t rangeEnd   = (fileSize > 0) ? (fileSize - 1) : 0;
  bool   isPartial  = false;
  if (rangeHdr.startsWith("bytes=")) {
    int dash = rangeHdr.indexOf('-', 6);
    if (dash > 6) {
      rangeStart = (size_t)rangeHdr.substring(6, dash).toInt();
      String endStr = rangeHdr.substring(dash + 1);
      endStr.trim();
      if (endStr.length() > 0) rangeEnd = min((size_t)endStr.toInt(), fileSize - 1);
      if (rangeStart <= rangeEnd && rangeStart < fileSize) isPartial = true;
    }
  }

  size_t bytesToSend = (fileSize > 0) ? (rangeEnd - rangeStart + 1) : 0;
  String mime = isM4a ? String("audio/aac") : getAudioMimeType(reqPath);

  if (isPartial) {
    if (!isM4a) {
      if (sdBusMutex) xSemaphoreTake(sdBusMutex, portMAX_DELAY);
      f.seek(rangeStart);
      if (sdBusMutex) xSemaphoreGive(sdBusMutex);
    }
    char hdr[256];
    snprintf(hdr, sizeof(hdr),
             "HTTP/1.1 206 Partial Content\r\nContent-Type: %s\r\nAccept-Ranges: bytes\r\n"
             "Content-Range: bytes %u-%u/%u\r\nContent-Length: %u\r\nConnection: close\r\n\r\n",
             mime.c_str(), (unsigned)rangeStart, (unsigned)rangeEnd, (unsigned)fileSize, (unsigned)bytesToSend);
    client.print(hdr);
  } else {
    char hdr[220];
    snprintf(hdr, sizeof(hdr),
             "HTTP/1.1 200 OK\r\nContent-Type: %s\r\nAccept-Ranges: bytes\r\n"
             "Content-Length: %u\r\nConnection: close\r\n\r\n",
             mime.c_str(), (unsigned)bytesToSend);
    client.print(hdr);
  }

  if (isHead || bytesToSend == 0) {
    if (f) {
      if (sdBusMutex) xSemaphoreTake(sdBusMutex, portMAX_DELAY);
      f.close();
      if (sdBusMutex) xSemaphoreGive(sdBusMutex);
    }
    client.stop();
    return;
  }

  if (activeTargetId[0] == '\0') {
    lastPlayedSdPath = reqPath;
  }

  sdSlots[slotIdx].active    = true;
  sdSlots[slotIdx].isM4a     = isM4a;
  sdSlots[slotIdx].m4aCacheIdx = chosenCacheIdx;
  sdSlots[slotIdx].m4aStream   = streamCtx;
  sdSlots[slotIdx].client    = client;
  sdSlots[slotIdx].file      = f;
  sdSlots[slotIdx].offset    = rangeStart;
  sdSlots[slotIdx].remaining = bytesToSend;
}

void sdHttpTask(void* param) {
  static uint8_t chunkBuf[4096];
  for (;;) {
    if (usbMscActive) {
      for (int i = 0; i < MAX_SD_HTTP_SLOTS; i++) {
        if (sdSlots[i].active) closeSdSlot(i);
      }
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }

    WiFiClient incoming = sdHttpServer.accept();
    if (incoming) {
      acceptNewSdHttpClient(incoming);
    }

    bool didWork = false;
    for (int i = 0; i < MAX_SD_HTTP_SLOTS; i++) {
      if (!sdSlots[i].active) continue;
      if (!sdSlots[i].client.connected() || sdSlots[i].remaining == 0) {
        closeSdSlot(i);
        continue;
      }

      size_t toSend = min(sizeof(chunkBuf), sdSlots[i].remaining);
      if (sdSlots[i].isM4a) {
        if (sdSlots[i].m4aStream) {
          M4aStreamContext* ctx = sdSlots[i].m4aStream;
          if (ctx->framePos >= ctx->frameLen) {
            if (sdBusMutex) xSemaphoreTake(sdBusMutex, portMAX_DELAY);
            bool ok = fillNextAdtsFrame(ctx, sdSlots[i].file);
            if (sdBusMutex) xSemaphoreGive(sdBusMutex);
            if (!ok) { closeSdSlot(i); continue; }
          }
          size_t availInFrame = ctx->frameLen - ctx->framePos;
          size_t w = sdSlots[i].client.write(ctx->frameBuf + ctx->framePos, availInFrame);
          if (w > 0) {
            ctx->framePos        += (uint16_t)w;
            sdSlots[i].offset    += w;
            sdSlots[i].remaining -= w;
            didWork = true;
          }
        } else {
          int cIdx = sdSlots[i].m4aCacheIdx;
          if (cIdx < 0 || cIdx >= MAX_M4A_CACHE || !m4aCache[cIdx].buf || sdSlots[i].offset + toSend > m4aCache[cIdx].len) {
            closeSdSlot(i);
            continue;
          }
          size_t w = sdSlots[i].client.write(m4aCache[cIdx].buf + sdSlots[i].offset, toSend);
          if (w > 0) {
            sdSlots[i].offset    += w;
            sdSlots[i].remaining -= w;
            didWork = true;
          }
        }
      } else {
        if (sdBusMutex) xSemaphoreTake(sdBusMutex, portMAX_DELAY);
        sdSlots[i].file.seek(sdSlots[i].offset);
        size_t n = sdSlots[i].file.read(chunkBuf, toSend);
        if (sdBusMutex) xSemaphoreGive(sdBusMutex);

        if (n == 0) {
          closeSdSlot(i);
          continue;
        }
        size_t w = sdSlots[i].client.write(chunkBuf, n);
        if (w > 0) {
          sdSlots[i].offset    += w;
          sdSlots[i].remaining -= w;
          didWork = true;
        }
      }

      if (sdSlots[i].remaining == 0) {
        closeSdSlot(i);
      }
    }

    vTaskDelay(pdMS_TO_TICKS(didWork ? 1 : 3));
  }
}


void setup() {
  Serial.begin(115200);

  browseItems = (BrowseEntry*)ps_calloc(MAX_BROWSE_ITEMS, sizeof(BrowseEntry));
  sdQueue     = (char (*)[160])ps_calloc(MAX_BROWSE_ITEMS, 160);
  Serial.printf("[MEM] Free internal DMA RAM: %u bytes\n", heap_caps_get_free_size(MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));


  // 1. Route PCM5100A Stereo DAC to ESP32-S3 (GPIO 0 = HIGH) & Configure I2S
  pinMode(I2S_SWITCH_PIN, OUTPUT);
  digitalWrite(I2S_SWITCH_PIN, HIGH);

    // 1. Initialize I2S pins
    audio.setPinout(I2S_BCLK_PIN, I2S_WS_PIN, I2S_DOUT_PIN);

    // 2. Override the default steep cubic volume curve with linear gain (Option 2)
    audio.setVolumeSteps(100);
    audio.setVolumeCurve([](float t) {
        return -42.0f * (1.0f - t); // -42 dB at 1% (quiet background) -> 0 dB at 100% (full blast)
    });

    Audio::audio_info_callback = [](Audio::msg_t m) {
      if (m.msg != nullptr &&
          strstr(m.msg, "syncword found") == nullptr &&
          strstr(m.msg, "framesize is 0") == nullptr) {
        Serial.printf("[AUDIO:%s] %s\n", Audio::eventStr[m.e], m.msg);
      }
      if (m.e == Audio::evt_id3data && m.msg != nullptr) {
        audio_id3data(m.msg);
      } else if (m.e == Audio::evt_eof) {
        audio_eof_mp3(m.msg);
      } else if (m.e == Audio::evt_info && m.msg != nullptr) {
        audio_info(m.msg);
      }
    };

    // 3. Set initial volume (now uses your linear curve immediately)
    audio.setVolume(30);

    
    // 4. Initialize 2 Mbps internal UART link to secondary ESP32 Classic BT co-processor
    Serial1.setTxBufferSize(16384);
    Serial1.begin(BT_UART_BAUD, SERIAL_8N1, BT_UART_RX_PIN, BT_UART_TX_PIN);

  SD_MMC.setPins(SD_CLK_PIN, SD_CMD_PIN, SD_D0_PIN, SD_D1_PIN, SD_D2_PIN, SD_D3_PIN);
  if (SD_MMC.begin("/sdcard", true, false, 20000)) { // true = 1-bit SDMMC (avoids GPIO 42 JTAG contention & AudioBuffer corruption!)
    sdMounted = true;
    Serial.printf("[SD] Mounted FAT32 card 1-bit (%llu MB)\n", SD_MMC.cardSize() / (1024ULL * 1024ULL));
    loadOrCreateSdSettings();
  } else {
    Serial.println("[SD] Mount failed or no card");
  }

  loadSettingsFromNvs();

  // 2. Initialize Touch, SH8601 360x360 QSPI Display, Backlight & LVGL UI
  Touch_Init();
  lcd_lvgl_Init();
  lcd_bl_pwm_bsp_init(LCD_PWM_MODE_255);
  delay(80);
  setUpdutySubdivide((uint8_t)((lcdBrightnessPct * 255) / 100));
  buildRoundSqueezeboxUI();

  // 3. Initialize Rotary Encoder (GPIO 8 / GPIO 7)
  knob_config_t kcfg = {
    .gpio_encoder_a = ENCODER_A_PIN,
    .gpio_encoder_b = ENCODER_B_PIN,
  };
  s_knob = iot_knob_create(&kcfg);
  if (s_knob != nullptr) {
    iot_knob_register_cb(s_knob, KNOB_LEFT, on_knob_left, NULL);
    iot_knob_register_cb(s_knob, KNOB_RIGHT, on_knob_right, NULL);
  }

  // 4. Connect to Wi-Fi
  WiFi.mode(WIFI_STA);
  delay(50);
  uint8_t mac[6];
  WiFi.macAddress(mac);
  snprintf(playerId, sizeof(playerId), "%02x:%02x:%02x:%02x:%02x:%02x",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
           
  sdBusMutex = xSemaphoreCreateMutex();
  sdHttpServer.begin();
  xTaskCreatePinnedToCore(sdHttpTask, "sd_http", 8192, nullptr, 1, nullptr, 0);
  
  if (strlen(WIFI_SSID) > 0 && strcmp(WIFI_SSID, "YOUR_WIFI_SSID") != 0) {
    trackTitle  = String(PLAYER_NAME);
    trackArtist = "Connecting Wi-Fi...";
    WiFi.begin(WIFI_SSID, WIFI_PASS);
  } else {
    trackTitle  = "Go to: Menu - Settings - USB Drive Mode";
    trackArtist = "Edit 00-Settings.txt";
  }
}

void loop() {
  if (pendingWakeScreen) {
    pendingWakeScreen = false;
    peekLockScreen(); // Knob bump shows dimmed lock prompt; requires swipe to unlock!
  }
  if (screenAsleep && lockPeekUntilMs != 0 && millis() > lockPeekUntilMs) {
    lockPeekUntilMs = 0;
    setUpdutySubdivide(0); // Return to full black sleep if user didn't swipe to unlock
  }
  if (sleepTimerEndMs != 0) {
    long remMs = (long)(sleepTimerEndMs - millis());
    if (remMs <= 0) {
      // Timer expired: pause playback, restore original volume for next session, and sleep screen
      sleepTimerEndMs = 0;
      if (playingFromSd && audio.isRunning()) {
        audio.pauseResume();
      }
      isPlaying = false;
      if (lmsFound && WiFi.status() == WL_CONNECTED) {
        sendLmsJsonRpc("[\"pause\",1]");
      }
      if (sleepTimerOrigVol >= 0) {
        curVolume = sleepTimerOrigVol;
        sleepTimerOrigVol = -1;
        volDirty = true;
      }
      uiNeedsSync = true;
      activeScreen = SCREEN_PLAYER;
      menuDirty = true;
      sleepScreenNow();
    } else if (remMs <= 10000L) {
      // Gentle 10-second linear volume fade-out before stopping
      if (sleepTimerOrigVol < 0) {
        sleepTimerOrigVol = curVolume;
      }
      int fadedVol = (int)((sleepTimerOrigVol * remMs) / 10000L);
      if (fadedVol != curVolume) {
        curVolume = fadedVol;
        volDirty = true;
        uiNeedsSync = true;
      }
    } else {
      // Refresh top-pill minute countdown once every 15 seconds
      static unsigned long lastTimerUiMs = 0;
      if (millis() - lastTimerUiMs >= 15000) {
        lastTimerUiMs = millis();
        uiNeedsSync = true;
      }
    }
  }
  if (pendingUsbToggle) {
    pendingUsbToggle = false;
    if (usbMscActive) disableUsbMassStorage();
    else enableUsbMassStorage();
  }
  if (usbMscActive) {
    delay(5);
    return;
  }
  audio.loop();
  pollBtBridgeUart();
  unsigned long now = millis();

  static bool lastDacUnmuted = false;
  bool wantDacUnmuted = (isPlaying && !btConnected);
  if (wantDacUnmuted != lastDacUnmuted) {
    lastDacUnmuted = wantDacUnmuted;
    btSendCmd(wantDacUnmuted ? "CMD|MUTE|0" : "CMD|MUTE|1");
  }

  // Always handle Menu, Settings, USB Drive Mode & SD Card controls BEFORE checking Wi-Fi!
  handleMenuActionsInLoop();

  if (pendingSdToggle) {
    pendingSdToggle = false;
    audio.pauseResume();
    isPlaying = audio.isRunning();
    uiNeedsSync = true;
  }

  handleLmsTransportIfPending();
  syncVolumeIfDirty();
  
  if (pendingSdStep != 0 && playingFromSd && sdQueueCount > 0) {
    int step = pendingSdStep;
    pendingSdStep = 0;
    int nextIdx = (sdQueueIdx + step + sdQueueCount) % sdQueueCount;
    playSdTrackAtIndex(nextIdx);
  }
  // Automatically advance to next track in folder whenever current track finishes naturally
  if (playingFromSd && isPlaying && !audio.isRunning() && sdQueueCount > 0) {
    int nextIdx = (sdQueueIdx + 1) % sdQueueCount;
    playSdTrackAtIndex(nextIdx);
  }
  
  if (WiFi.status() != WL_CONNECTED) {
    delay(20);
    return;
  }


  // 1. Auto-discover Lyrion Music Server via UDP port 3483
  if (!lmsFound) {
    if (now - lastDiscoverMs >= 3000 || lastDiscoverMs == 0) {
      lastDiscoverMs = now;
      trackArtist = "Scanning for LMS...";
      uiNeedsSync = true;
      discoverLyrionServer();
    }
    delay(15);
    return;
  }

  // 2. Maintain Slimproto TCP Connection (Port 3483)
  if (!slimClient.connected()) {
    if (slimClient.connect(lmsIP, 3483)) {
      sendSlimHelo();
      sendSlimStat("STAT");
      lastMetaMs = 0;
      uiNeedsSync = true;
    } else {
      lmsFound = false;
      delay(500);
      return;
    }
  }

  handleSlimServerFrame();

  if (pendingSlimEof) {
    pendingSlimEof = false;
    if (!playingFromSd && slimClient.connected()) {
      isPlaying = false;
      Serial.println("[SLIM] Sending STMd + STMu on EOF");
      sendSlimStat("STMd");
      sendSlimStat("STMu");
    }
  }

  // 4. Periodic Slimproto Heartbeat (5s) & Now-Playing Metadata Refresh (5s)
  if (now - lastStatMs >= 5000) {
    lastStatMs = now;
    sendSlimStat("STMt");
  }
  if (!isViewingLocalSd() && (now - lastMetaMs >= 5000)) {
    lastMetaMs = now;
    fetchLyrionNowPlaying();
  }
}
