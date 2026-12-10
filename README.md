
/*
 * ============================================================================
 *  VISIONX AI - PROFESSIONAL ESP32 GESTURE CONTROLLER FIRMWARE
 * ============================================================================
 *  Hardware Target : ESP32 DevKit V1 (ESP32-WROOM-32)
 *  Core Target     : ESP32 Arduino Core 3.x (3.3.12+ verified)
 *  Safety Notice   : Designed for supervised low-voltage LED demonstration.
 *  Primary Link    : BLE GATT Server (compatible with Web Bluetooth HTTPS UI)
 *  Secondary Link  : Wi-Fi AP / STA / AP+STA Local HTTP REST API & Dashboard
 * ============================================================================
 */

// ============================================================================
// BUILD PROFILE SWITCHES (READ BEFORE COMPILING)
// ============================================================================
// Set to 0 for Connect Robo IDE (1.3 MB default partition limit, BLE primary).
// Set to 1 if using Arduino IDE with Partition Scheme = "Huge APP (3MB)"
// OR if USE_NIMBLE_ARDUINO is set to 1.
#define ENABLE_WIFI_WEBSERVER       0

// Set to 1 ONLY if "NimBLE-Arduino" (v1.4.x or v2.x) is installed to save ~500 KB flash.
// Leave 0 to use ESP32 Core 3.x built-in BLE library.
#define USE_NIMBLE_ARDUINO          0

#include <Arduino.h>
#include <Preferences.h>
#include <esp_system.h>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <cctype>

#if ENABLE_WIFI_WEBSERVER
  #include <WiFi.h>
  #include <WebServer.h>
#endif

#if USE_NIMBLE_ARDUINO
  #include <NimBLEDevice.h>
  #if __has_include(<NimBLEConnInfo.h>)
    #define VX_NIMBLE_V2 1
  #else
    #define VX_NIMBLE_V2 0
  #endif
#else
  #include <RTOS.h>          // Forces built-in ESP32 Core BLE library over legacy ESP32_BLE_Arduino 1.0.1
  #include <BLEDevice.h>
  #include <BLEServer.h>
  #include <BLEUtils.h>
  #include <BLE2902.h>
#endif

// ============================================================================
// FIRMWARE METADATA & HARDWARE PIN CONFIGURATION
// ============================================================================
#define FIRMWARE_NAME               "VisionX-ESP32"
#define FIRMWARE_VERSION            "3.0.2"

// Centralized GPIO Mapping (ESP32-WROOM-32 DevKit V1 - zero strapping conflicts)
#define RELAY_COUNT                 4
#define PIN_RELAY_1                 16
#define PIN_RELAY_2                 17
#define PIN_RELAY_3                 18
#define PIN_RELAY_4                 19
#define PIN_ACTIVE_BUZZER           25

// Default Relay Polarity: true = ACTIVE_LOW (common opto-isolated relay boards)
//                         false = ACTIVE_HIGH (direct transistor / LED demo)
#define DEFAULT_RELAY_ACTIVE_LOW    true

// BLE GATT Server Configuration (EXACT UUIDs & Name)
#define BLE_DEVICE_NAME             "VisionX-ESP32"
#define BLE_SERVICE_UUID            "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define BLE_CMD_CHAR_UUID           "beb5483e-36e1-4688-b7f5-ea07361b26a8"
#define BLE_STATUS_CHAR_UUID        "1c95d5e3-d8f7-413a-bf3d-7a2e5d7be87e"

// Default Wi-Fi AP Configuration
#define DEFAULT_AP_SSID             "VisionX-ESP32"
#define DEFAULT_AP_PASSWORD         "visionx123"
#define DEFAULT_AP_IP_0             192
#define DEFAULT_AP_IP_1             168
#define DEFAULT_AP_IP_2             4
#define DEFAULT_AP_IP_3             1

// Timing & Queue Constants
#define BLE_CMD_QUEUE_SIZE          8
#define CMD_MAX_LEN                 64
#define BLE_ADV_RESTART_DELAY_MS    200UL
#define WIFI_STA_RETRY_INTERVAL_MS  15000UL
#define STATUS_HEARTBEAT_MS         5000UL
#define WEB_SERVER_PORT             80

// ============================================================================
// TYPE DEFINITIONS (Declared before functions for Arduino preprocessor safety)
// ============================================================================
enum OperatingMode : uint8_t {
  MODE_MANUAL = 0,
  MODE_AUTO   = 1
};

enum WifiModeConfig : uint8_t {
  VX_WIFI_AP     = 0,
  VX_WIFI_STA    = 1,
  VX_WIFI_AP_STA = 2
};

enum CommandSource : uint8_t {
  SRC_BLE  = 0,
  SRC_HTTP = 1,
  SRC_SYS  = 2
};

enum CommandResult : uint8_t {
  CMD_OK        = 0,
  CMD_DUPLICATE = 1,
  CMD_INVALID   = 2
};

enum BuzzerPattern : uint8_t {
  BUZZ_NONE = 0,
  BUZZ_SYSTEM_READY,
  BUZZ_BLE_CONNECTED,
  BUZZ_BLE_DISCONNECTED,
  BUZZ_RELAY_ON,
  BUZZ_RELAY_OFF,
  BUZZ_ALL_OFF,
  BUZZ_EMERGENCY,
  BUZZ_INVALID_CMD,
  BUZZ_WIFI_CONNECTED
};

struct RelayChannel {
  uint8_t gpio;
  const char* label;
  bool state;
};

struct BuzzerStep {
  bool active;
  uint16_t durationMs;
};

struct SystemSettings {
  bool relayActiveLow;
  bool buzzerEnabled;
  uint8_t wifiMode;
  char apSsid[33];
  char apPassword[65];
  char staSsid[33];
  char staPassword[65];
};

struct SystemTelemetry {
  OperatingMode mode;
  char lastCommand[32];
  unsigned long lastCommandMs;
  char lastScene[24];
  uint32_t commandCount;
  uint32_t duplicateCount;
  uint32_t invalidCommandCount;
  uint32_t emergencyCount;
  uint32_t errorCount;
  uint32_t bleConnectCount;
  uint32_t staReconnectCount;
  bool bleInitialized;
  bool webInitialized;
  bool wifiApActive;
  bool wifiStaConnected;
};

struct BleCommandQueue {
  char items[BLE_CMD_QUEUE_SIZE][CMD_MAX_LEN];
  volatile uint8_t head;
  volatile uint8_t tail;
  volatile uint8_t count;
};

// ============================================================================
// GLOBAL STATE
// ============================================================================
RelayChannel g_relays[RELAY_COUNT] = {
  { PIN_RELAY_1, "R1", false },
  { PIN_RELAY_2, "R2", false },
  { PIN_RELAY_3, "R3", false },
  { PIN_RELAY_4, "R4", false }
};

SystemSettings g_settings = {
  DEFAULT_RELAY_ACTIVE_LOW,
  true,
  VX_WIFI_AP_STA,
  DEFAULT_AP_SSID,
  DEFAULT_AP_PASSWORD,
  "",
  ""
};

SystemTelemetry g_telemetry = {
  MODE_MANUAL,
  "NONE",
  0,
  "ALL_OFF",
  0,
  0,
  0,
  0,
  0,
  0,
  0,
  false,
  false,
  false,
  false
};

Preferences g_prefs;

#if ENABLE_WIFI_WEBSERVER
WebServer g_server(WEB_SERVER_PORT);
volatile bool g_wifiStaGotIpPending = false;
volatile bool g_wifiStaLostPending = false;
unsigned long g_lastStaRetryMs = 0;
#endif

#if USE_NIMBLE_ARDUINO
NimBLEServer* g_bleServer = nullptr;
NimBLECharacteristic* g_bleCmdChar = nullptr;
NimBLECharacteristic* g_bleStatusChar = nullptr;
#else
BLEServer* g_bleServer = nullptr;
BLECharacteristic* g_bleCmdChar = nullptr;
BLECharacteristic* g_bleStatusChar = nullptr;
#endif

volatile bool g_bleConnected = false;
volatile bool g_bleJustConnected = false;
volatile bool g_bleJustDisconnected = false;
volatile unsigned long g_bleDisconnectMs = 0;
bool g_bleAdvertisingActive = false;
unsigned long g_lastHeartbeatMs = 0;

BleCommandQueue g_bleQueue = { {}, 0, 0, 0 };
portMUX_TYPE g_bleQueueMux = portMUX_INITIALIZER_UNLOCKED;

// Non-Blocking Buzzer State
const BuzzerStep* g_buzzSteps = nullptr;
uint8_t g_buzzStepCount = 0;
uint8_t g_buzzStepIndex = 0;
unsigned long g_buzzStepStartMs = 0;
bool g_buzzRunning = false;

// Buzzer Pattern Definitions
static const BuzzerStep PAT_SYSTEM_READY[]     = { {true, 90}, {false, 70}, {true, 110} };
static const BuzzerStep PAT_BLE_CONNECTED[]    = { {true, 70}, {false, 60}, {true, 120} };
static const BuzzerStep PAT_BLE_DISCONNECTED[] = { {true, 220} };
static const BuzzerStep PAT_RELAY_ON[]         = { {true, 55} };
static const BuzzerStep PAT_RELAY_OFF[]        = { {true, 35} };
static const BuzzerStep PAT_ALL_OFF[]          = { {true, 50}, {false, 50}, {true, 50} };
static const BuzzerStep PAT_EMERGENCY[]        = { {true, 130}, {false, 65}, {true, 130}, {false, 65}, {true, 220} };
static const BuzzerStep PAT_INVALID_CMD[]      = { {true, 40}, {false, 45}, {true, 150} };
static const BuzzerStep PAT_WIFI_CONNECTED[]   = { {true, 50}, {false, 50}, {true, 90} };

#if ENABLE_WIFI_WEBSERVER
// ============================================================================
// EMBEDDED DASHBOARD HTML (PROGMEM - ZERO RAM OVERHEAD)
// ============================================================================
static const char DASHBOARD_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>VisionX AI - ESP32 Controller</title>
<style>
  :root{--bg:#0b1120;--card:#111827;--bd:#1f2937;--fg:#e5e7eb;--muted:#9ca3af;--acc:#38bdf8;--ok:#22c55e;--err:#ef4444}
  *{box-sizing:border-box;font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif}
  body{margin:0;padding:16px;background:var(--bg);color:var(--fg)}
  .wrap{max-width:760px;margin:0 auto}
  h1{font-size:1.35rem;margin:0 0 4px;color:var(--acc)}
  .sub{font-size:.85rem;color:var(--muted);margin-bottom:16px}
  .grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:10px;margin-bottom:14px}
  .card{background:var(--card);border:1px solid var(--bd);border-radius:12px;padding:14px;margin-bottom:14px}
  .btn{width:100%;padding:12px 10px;border-radius:10px;border:1px solid var(--bd);background:#1e293b;color:var(--fg);font-weight:600;cursor:pointer;font-size:.9rem}
  .btn:active{transform:scale(.98)}
  .btn.on{background:#14532d;border-color:var(--ok);color:#dcfce7}
  .btn.emg{background:#7f1d1d;border-color:var(--err);color:#fee2e2}
  .btn.pri{background:#0369a1;border-color:var(--acc)}
  .row{display:flex;justify-content:space-between;gap:8px;padding:5px 0;border-bottom:1px solid var(--bd);font-size:.86rem}
  .row:last-child{border-bottom:none}
  .badge{display:inline-block;padding:2px 8px;border-radius:999px;font-size:.75rem;font-weight:600;background:#1f2937}
  .ok{background:#14532d;color:#bbf7d0}
</style>
</head>
<body>
<div class="wrap">
  <h1>VisionX AI &ndash; ESP32 Gesture Controller</h1>
  <div class="sub">Local AP/STA Control Console &bull; Primary Link: BLE GATT</div>
  <div class="card">
    <div class="grid">
      <button id="b0" class="btn" onclick="tog(1)">R1: OFF</button>
      <button id="b1" class="btn" onclick="tog(2)">R2: OFF</button>
      <button id="b2" class="btn" onclick="tog(3)">R3: OFF</button>
      <button id="b3" class="btn" onclick="tog(4)">R4: OFF</button>
    </div>
    <div class="grid">
      <button class="btn pri" onclick="cmd('R1_R2:ON')">R1 + R2 ON</button>
      <button class="btn" onclick="cmd('ALL:OFF')">ALL OFF</button>
      <button id="bm" class="btn" onclick="togMode()">MODE: MANUAL</button>
      <button class="btn emg" onclick="cmd('EMERGENCY:OFF')">EMERGENCY OFF</button>
    </div>
  </div>
  <div class="card">
    <div class="row"><span>BLE Status</span><span id="sBle" class="badge">--</span></div>
    <div class="row"><span>Wi-Fi AP / STA</span><span id="sWifi">--</span></div>
    <div class="row"><span>Operating Mode</span><span id="sMode">--</span></div>
    <div class="row"><span>Last Command</span><span id="sCmd">--</span></div>
    <div class="row"><span>Uptime / Free Heap</span><span id="sSys">--</span></div>
    <div class="row"><span>Errors / Health</span><span id="sHealth">--</span></div>
  </div>
</div>
<script>
let st={relays:[false,false,false,false],mode:"MANUAL"};
async function cmd(c){try{await fetch('/api/cmd?c='+encodeURIComponent(c));refresh();}catch(e){}}
function tog(ch){cmd('R'+ch+':'+(st.relays[ch-1]?'OFF':'ON'));}
function togMode(){cmd('MODE:'+(st.mode==='MANUAL'?'AUTO':'MANUAL'));}
async function refresh(){
  try{
    const r=await fetch('/api/status');
    const d=await r.json();
    st=d;
    for(let i=0;i<4;i++){
      const el=document.getElementById('b'+i);
      const on=!!d.relays[i];
      el.textContent='R'+(i+1)+': '+(on?'ON':'OFF');
      el.className='btn'+(on?' on':'');
    }
    document.getElementById('bm').textContent='MODE: '+d.mode;
    const sb=document.getElementById('sBle');
    sb.textContent=d.bleConnected?'CONNECTED':'ADVERTISING';
    sb.className='badge '+(d.bleConnected?'ok':'');
    document.getElementById('sWifi').textContent=d.wifi.apIp+' / '+(d.wifi.staConnected?d.wifi.staIp:'STA offline');
    document.getElementById('sMode').textContent=d.mode;
    document.getElementById('sCmd').textContent=d.lastCommand;
    document.getElementById('sSys').textContent=d.uptimeSec+'s / '+d.freeHeap+' B';
    document.getElementById('sHealth').textContent=d.errorCount+' / '+d.health;
  }catch(e){}
}
refresh();setInterval(refresh,2000);
</script>
</body>
</html>
)rawliteral";
#endif

// ============================================================================
// FORWARD DECLARATIONS
// ============================================================================
void initializeGPIO();
void initializeWiFi();
void initializeBLE();
void initializeWebServer();
CommandResult processCommand(const char* rawCmd, CommandSource source, char* outReason, size_t outReasonLen);
CommandResult updateRelay(uint8_t channelIndex, bool targetState, bool playFeedback);
CommandResult allRelaysOff(bool isEmergency, bool playFeedback);
void updateBuzzer();
void updateStatus();
void handleBLECommand();
void handleWebCommand();
void handleDiagnostics();
void monitorConnections();
void systemTask();

void loadSettings();
void saveSettings();
void applyRelayPolarity();
void triggerBuzzer(BuzzerPattern pattern);
void enqueueBLECommand(const char* data, size_t len);
#if ENABLE_WIFI_WEBSERVER
void onWiFiEvent(WiFiEvent_t event, WiFiEventInfo_t info);
#endif

// ============================================================================
// UTILITY HELPERS (NO DYNAMIC MEMORY ABUSE)
// ============================================================================
static inline uint8_t relayLogicLevel(bool on) {
  if (g_settings.relayActiveLow) {
    return on ? LOW : HIGH;
  }
  return on ? HIGH : LOW;
}

static void trimCommand(const char* src, char* dst, size_t dstSize) {
  if (!src || !dst || dstSize == 0) {
    if (dst && dstSize > 0) dst[0] = '\0';
    return;
  }
  size_t len = strlen(src);
  size_t start = 0;
  while (start < len && (src[start] == ' ' || src[start] == '\t' || src[start] == '\r' || src[start] == '\n')) {
    start++;
  }
  size_t end = len;
  while (end > start && (src[end - 1] == ' ' || src[end - 1] == '\t' || src[end - 1] == '\r' || src[end - 1] == '\n')) {
    end--;
  }
  size_t copyLen = end - start;
  if (copyLen >= dstSize) {
    copyLen = dstSize - 1;
  }
  if (copyLen > 0) {
    memcpy(dst, src + start, copyLen);
  }
  dst[copyLen] = '\0';
}

static const char* modeToString(OperatingMode m) {
  return (m == MODE_AUTO) ? "AUTO" : "MANUAL";
}

static void jsonEscapeCopy(const char* src, char* dst, size_t dstSize) {
  size_t j = 0;
  for (size_t i = 0; src && src[i] != '\0' && j + 2 < dstSize; i++) {
    char c = src[i];
    if (c == '"' || c == '\\') {
      dst[j++] = '\\';
      dst[j++] = c;
    } else if (static_cast<uint8_t>(c) >= 0x20) {
      dst[j++] = c;
    }
  }
  dst[j] = '\0';
}

static const char* resetReasonToString(esp_reset_reason_t reason) {
  switch (reason) {
    case ESP_RST_POWERON:   return "POWERON";
    case ESP_RST_EXT:       return "EXTERNAL";
    case ESP_RST_SW:        return "SOFTWARE";
    case ESP_RST_PANIC:     return "PANIC";
    case ESP_RST_INT_WDT:   return "INT_WDT";
    case ESP_RST_TASK_WDT:  return "TASK_WDT";
    case ESP_RST_WDT:       return "OTHER_WDT";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_BROWNOUT:  return "BROWNOUT";
    case ESP_RST_SDIO:      return "SDIO";
    default:                return "UNKNOWN";
  }
}

static const char* systemHealthString() {
  uint32_t freeHeap = ESP.getFreeHeap();
  if (!g_telemetry.bleInitialized || freeHeap < 20000) {
    return "DEGRADED";
  }
  if (g_telemetry.errorCount > 10) {
    return "WARNING";
  }
  return "HEALTHY";
}

#if ENABLE_WIFI_WEBSERVER
static const char* wifiModeToString(uint8_t m) {
  switch (m) {
    case VX_WIFI_AP:     return "AP";
    case VX_WIFI_STA:    return "STA";
    case VX_WIFI_AP_STA: return "AP_STA";
    default:             return "AP_STA";
  }
}

static const char* findJsonKeyValue(const char* json, const char* key) {
  if (!json || !key) return nullptr;
  char pattern[48];
  snprintf(pattern, sizeof(pattern), "\"%s\"", key);
  const char* p = json;
  while ((p = strstr(p, pattern)) != nullptr) {
    const char* afterKey = p + strlen(pattern);
    while (*afterKey == ' ' || *afterKey == '\t' || *afterKey == '\r' || *afterKey == '\n') {
      afterKey++;
    }
    if (*afterKey == ':') {
      afterKey++;
      while (*afterKey == ' ' || *afterKey == '\t' || *afterKey == '\r' || *afterKey == '\n') {
        afterKey++;
      }
      return afterKey;
    }
    p = afterKey;
  }
  return nullptr;
}

static bool extractJsonString(const char* json, const char* key, char* out, size_t outSize) {
  if (!out || outSize == 0) return false;
  const char* val = findJsonKeyValue(json, key);
  if (!val || *val != '"') return false;
  val++;
  size_t i = 0;
  while (*val != '\0' && *val != '"' && i + 1 < outSize) {
    if (*val == '\\' && *(val + 1) != '\0') {
      val++;
    }
    out[i++] = *val++;
  }
  if (*val != '"') return false;
  out[i] = '\0';
  return true;
}

static bool extractJsonBool(const char* json, const char* key, bool* out) {
  if (!out) return false;
  const char* val = findJsonKeyValue(json, key);
  if (!val) return false;
  if (strncmp(val, "true", 4) == 0) {
    *out = true;
    return true;
  }
  if (strncmp(val, "false", 5) == 0) {
    *out = false;
    return true;
  }
  if (*val == '1') {
    *out = true;
    return true;
  }
  if (*val == '0') {
    *out = false;
    return true;
  }
  return false;
}

static bool extractJsonBoolArray4(const char* json, const char* key, bool out[RELAY_COUNT]) {
  const char* val = findJsonKeyValue(json, key);
  if (!val || *val != '[') return false;
  val++;
  for (uint8_t idx = 0; idx < RELAY_COUNT; idx++) {
    while (*val == ' ' || *val == '\t' || *val == '\r' || *val == '\n' || *val == ',') {
      val++;
    }
    if (strncmp(val, "true", 4) == 0) {
      out[idx] = true;
      val += 4;
    } else if (strncmp(val, "false", 5) == 0) {
      out[idx] = false;
      val += 5;
    } else if (*val == '1') {
      out[idx] = true;
      val++;
    } else if (*val == '0') {
      out[idx] = false;
      val++;
    } else {
      return false;
    }
  }
  return true;
}
#endif

// ============================================================================
// PERSISTENT SETTINGS (NVS PREFERENCES)
// ============================================================================
void loadSettings() {
  if (!g_prefs.begin("visionx", true)) {
    g_telemetry.errorCount++;
    return;
  }
  g_settings.relayActiveLow = g_prefs.getBool("rActiveLow", DEFAULT_RELAY_ACTIVE_LOW);
  g_settings.buzzerEnabled  = g_prefs.getBool("buzzEn", true);
  g_settings.wifiMode       = g_prefs.getUChar("wMode", VX_WIFI_AP_STA);
  if (g_settings.wifiMode > VX_WIFI_AP_STA) {
    g_settings.wifiMode = VX_WIFI_AP_STA;
  }

  String apSsid  = g_prefs.getString("apSsid", DEFAULT_AP_SSID);
  String apPass  = g_prefs.getString("apPass", DEFAULT_AP_PASSWORD);
  String staSsid = g_prefs.getString("staSsid", "");
  String staPass = g_prefs.getString("staPass", "");

  if (apSsid.length() > 0 && apSsid.length() <= 32) {
    strlcpy(g_settings.apSsid, apSsid.c_str(), sizeof(g_settings.apSsid));
  }
  if (apPass.length() == 0 || (apPass.length() >= 8 && apPass.length() <= 64)) {
    strlcpy(g_settings.apPassword, apPass.c_str(), sizeof(g_settings.apPassword));
  }
  if (staSsid.length() <= 32) {
    strlcpy(g_settings.staSsid, staSsid.c_str(), sizeof(g_settings.staSsid));
  }
  if (staPass.length() <= 64) {
    strlcpy(g_settings.staPassword, staPass.c_str(), sizeof(g_settings.staPassword));
  }
  g_prefs.end();
}

void saveSettings() {
  if (!g_prefs.begin("visionx", false)) {
    g_telemetry.errorCount++;
    return;
  }
  g_prefs.putBool("rActiveLow", g_settings.relayActiveLow);
  g_prefs.putBool("buzzEn", g_settings.buzzerEnabled);
  g_prefs.putUChar("wMode", g_settings.wifiMode);
  g_prefs.putString("apSsid", g_settings.apSsid);
  g_prefs.putString("apPass", g_settings.apPassword);
  g_prefs.putString("staSsid", g_settings.staSsid);
  g_prefs.putString("staPass", g_settings.staPassword);
  g_prefs.end();
}

// ============================================================================
// GPIO & RELAY MANAGEMENT
// ============================================================================
void initializeGPIO() {
  const uint8_t offLevel = relayLogicLevel(false);
  for (uint8_t i = 0; i < RELAY_COUNT; i++) {
    g_relays[i].state = false;
    digitalWrite(g_relays[i].gpio, offLevel);
    pinMode(g_relays[i].gpio, OUTPUT);
    digitalWrite(g_relays[i].gpio, offLevel);
  }

  digitalWrite(PIN_ACTIVE_BUZZER, LOW);
  pinMode(PIN_ACTIVE_BUZZER, OUTPUT);
  digitalWrite(PIN_ACTIVE_BUZZER, LOW);
}

void applyRelayPolarity() {
  for (uint8_t i = 0; i < RELAY_COUNT; i++) {
    digitalWrite(g_relays[i].gpio, relayLogicLevel(g_relays[i].state));
  }
}

static void syncSceneLabel() {
  bool r0 = g_relays[0].state;
  bool r1 = g_relays[1].state;
  bool r2 = g_relays[2].state;
  bool r3 = g_relays[3].state;

  if (!r0 && !r1 && !r2 && !r3) {
    strlcpy(g_telemetry.lastScene, "ALL_OFF", sizeof(g_telemetry.lastScene));
  } else if (r0 && r1 && r2 && r3) {
    strlcpy(g_telemetry.lastScene, "ALL_ON", sizeof(g_telemetry.lastScene));
  } else if (r0 && r1 && !r2 && !r3) {
    strlcpy(g_telemetry.lastScene, "R1_R2", sizeof(g_telemetry.lastScene));
  } else {
    strlcpy(g_telemetry.lastScene, "CUSTOM", sizeof(g_telemetry.lastScene));
  }
}

CommandResult updateRelay(uint8_t channelIndex, bool targetState, bool playFeedback) {
  if (channelIndex >= RELAY_COUNT) {
    g_telemetry.errorCount++;
    return CMD_INVALID;
  }
  if (g_relays[channelIndex].state == targetState) {
    return CMD_DUPLICATE;
  }

  g_relays[channelIndex].state = targetState;
  digitalWrite(g_relays[channelIndex].gpio, relayLogicLevel(targetState));
  syncSceneLabel();

  if (playFeedback) {
    triggerBuzzer(targetState ? BUZZ_RELAY_ON : BUZZ_RELAY_OFF);
  }
  return CMD_OK;
}

CommandResult allRelaysOff(bool isEmergency, bool playFeedback) {
  bool anyChanged = false;
  for (uint8_t i = 0; i < RELAY_COUNT; i++) {
    if (g_relays[i].state) {
      g_relays[i].state = false;
      anyChanged = true;
    }
    digitalWrite(g_relays[i].gpio, relayLogicLevel(false));
  }

  if (isEmergency) {
    g_telemetry.mode = MODE_MANUAL;
    g_telemetry.emergencyCount++;
    strlcpy(g_telemetry.lastScene, "EMERGENCY_OFF", sizeof(g_telemetry.lastScene));
    if (playFeedback) {
      triggerBuzzer(BUZZ_EMERGENCY);
    }
    return CMD_OK;
  }

  syncSceneLabel();
  if (!anyChanged) {
    return CMD_DUPLICATE;
  }
  if (playFeedback) {
    triggerBuzzer(BUZZ_ALL_OFF);
  }
  return CMD_OK;
}

// ============================================================================
// NON-BLOCKING BUZZER ENGINE
// ============================================================================
void triggerBuzzer(BuzzerPattern pattern) {
  if (!g_settings.buzzerEnabled) {
    digitalWrite(PIN_ACTIVE_BUZZER, LOW);
    g_buzzRunning = false;
    return;
  }

  switch (pattern) {
    case BUZZ_SYSTEM_READY:
      g_buzzSteps = PAT_SYSTEM_READY;
      g_buzzStepCount = sizeof(PAT_SYSTEM_READY) / sizeof(BuzzerStep);
      break;
    case BUZZ_BLE_CONNECTED:
      g_buzzSteps = PAT_BLE_CONNECTED;
      g_buzzStepCount = sizeof(PAT_BLE_CONNECTED) / sizeof(BuzzerStep);
      break;
    case BUZZ_BLE_DISCONNECTED:
      g_buzzSteps = PAT_BLE_DISCONNECTED;
      g_buzzStepCount = sizeof(PAT_BLE_DISCONNECTED) / sizeof(BuzzerStep);
      break;
    case BUZZ_RELAY_ON:
      g_buzzSteps = PAT_RELAY_ON;
      g_buzzStepCount = sizeof(PAT_RELAY_ON) / sizeof(BuzzerStep);
      break;
    case BUZZ_RELAY_OFF:
      g_buzzSteps = PAT_RELAY_OFF;
      g_buzzStepCount = sizeof(PAT_RELAY_OFF) / sizeof(BuzzerStep);
      break;
    case BUZZ_ALL_OFF:
      g_buzzSteps = PAT_ALL_OFF;
      g_buzzStepCount = sizeof(PAT_ALL_OFF) / sizeof(BuzzerStep);
      break;
    case BUZZ_EMERGENCY:
      g_buzzSteps = PAT_EMERGENCY;
      g_buzzStepCount = sizeof(PAT_EMERGENCY) / sizeof(BuzzerStep);
      break;
    case BUZZ_INVALID_CMD:
      g_buzzSteps = PAT_INVALID_CMD;
      g_buzzStepCount = sizeof(PAT_INVALID_CMD) / sizeof(BuzzerStep);
      break;
    case BUZZ_WIFI_CONNECTED:
      g_buzzSteps = PAT_WIFI_CONNECTED;
      g_buzzStepCount = sizeof(PAT_WIFI_CONNECTED) / sizeof(BuzzerStep);
      break;
    default:
      digitalWrite(PIN_ACTIVE_BUZZER, LOW);
      g_buzzRunning = false;
      return;
  }

  g_buzzStepIndex = 0;
  g_buzzStepStartMs = millis();
  g_buzzRunning = true;
  digitalWrite(PIN_ACTIVE_BUZZER, g_buzzSteps[0].active ? HIGH : LOW);
}

void updateBuzzer() {
  if (!g_buzzRunning || g_buzzSteps == nullptr) {
    return;
  }
  if (!g_settings.buzzerEnabled) {
    digitalWrite(PIN_ACTIVE_BUZZER, LOW);
    g_buzzRunning = false;
    return;
  }

  unsigned long now = millis();
  if (now - g_buzzStepStartMs >= g_buzzSteps[g_buzzStepIndex].durationMs) {
    g_buzzStepIndex++;
    if (g_buzzStepIndex >= g_buzzStepCount) {
      digitalWrite(PIN_ACTIVE_BUZZER, LOW);
      g_buzzRunning = false;
      g_buzzSteps = nullptr;
      return;
    }
    g_buzzStepStartMs = now;
    digitalWrite(PIN_ACTIVE_BUZZER, g_buzzSteps[g_buzzStepIndex].active ? HIGH : LOW);
  }
}

// ============================================================================
// EXACT COMMAND PROCESSOR
// ============================================================================
CommandResult processCommand(const char* rawCmd, CommandSource source, char* outReason, size_t outReasonLen) {
  char cmd[CMD_MAX_LEN];
  trimCommand(rawCmd, cmd, sizeof(cmd));

  if (cmd[0] == '\0') {
    g_telemetry.invalidCommandCount++;
    g_telemetry.errorCount++;
    triggerBuzzer(BUZZ_INVALID_CMD);
    if (outReason && outReasonLen > 0) strlcpy(outReason, "Empty command", outReasonLen);
    return CMD_INVALID;
  }

  CommandResult res = CMD_INVALID;

  if (strcmp(cmd, "R1:ON") == 0) {
    res = updateRelay(0, true, true);
  } else if (strcmp(cmd, "R1:OFF") == 0) {
    res = updateRelay(0, false, true);
  } else if (strcmp(cmd, "R2:ON") == 0) {
    res = updateRelay(1, true, true);
  } else if (strcmp(cmd, "R2:OFF") == 0) {
    res = updateRelay(1, false, true);
  } else if (strcmp(cmd, "R3:ON") == 0) {
    res = updateRelay(2, true, true);
  } else if (strcmp(cmd, "R3:OFF") == 0) {
    res = updateRelay(2, false, true);
  } else if (strcmp(cmd, "R4:ON") == 0) {
    res = updateRelay(3, true, true);
  } else if (strcmp(cmd, "R4:OFF") == 0) {
    res = updateRelay(3, false, true);
  } else if (strcmp(cmd, "R1_R2:ON") == 0) {
    CommandResult r1 = updateRelay(0, true, false);
    CommandResult r2 = updateRelay(1, true, false);
    if (r1 == CMD_OK || r2 == CMD_OK) {
      res = CMD_OK;
      triggerBuzzer(BUZZ_RELAY_ON);
    } else {
      res = CMD_DUPLICATE;
    }
  } else if (strcmp(cmd, "ALL:OFF") == 0) {
    res = allRelaysOff(false, true);
  } else if (strcmp(cmd, "MODE:AUTO") == 0) {
    if (g_telemetry.mode == MODE_AUTO) {
      res = CMD_DUPLICATE;
    } else {
      g_telemetry.mode = MODE_AUTO;
      res = CMD_OK;
      triggerBuzzer(BUZZ_RELAY_ON);
    }
  } else if (strcmp(cmd, "MODE:MANUAL") == 0) {
    if (g_telemetry.mode == MODE_MANUAL) {
      res = CMD_DUPLICATE;
    } else {
      g_telemetry.mode = MODE_MANUAL;
      res = CMD_OK;
      triggerBuzzer(BUZZ_RELAY_OFF);
    }
  } else if (strcmp(cmd, "EMERGENCY:OFF") == 0) {
    res = allRelaysOff(true, true);
  } else {
    g_telemetry.invalidCommandCount++;
    g_telemetry.errorCount++;
    triggerBuzzer(BUZZ_INVALID_CMD);
    if (outReason && outReasonLen > 0) strlcpy(outReason, "Unsupported command", outReasonLen);
    return CMD_INVALID;
  }

  g_telemetry.commandCount++;
  strlcpy(g_telemetry.lastCommand, cmd, sizeof(g_telemetry.lastCommand));
  g_telemetry.lastCommandMs = millis();

  if (res == CMD_DUPLICATE) {
    g_telemetry.duplicateCount++;
    if (outReason && outReasonLen > 0) strlcpy(outReason, "Duplicate state ignored", outReasonLen);
  } else {
    if (outReason && outReasonLen > 0) {
      strlcpy(outReason, (source == SRC_BLE) ? "Executed via BLE" : "Executed via HTTP", outReasonLen);
    }
  }

  updateStatus();
  return res;
}

// ============================================================================
// BLE GATT SERVER SYSTEM (CORE 3.x BLUEDROID & OPTIONAL NIMBLE SUPPORT)
// ============================================================================
void enqueueBLECommand(const char* data, size_t len) {
  if (!data || len == 0 || len >= CMD_MAX_LEN) {
    portENTER_CRITICAL(&g_bleQueueMux);
    if (g_bleQueue.count < BLE_CMD_QUEUE_SIZE) {
      g_bleQueue.items[g_bleQueue.head][0] = '\0';
      g_bleQueue.head = (g_bleQueue.head + 1) % BLE_CMD_QUEUE_SIZE;
      g_bleQueue.count++;
    }
    portEXIT_CRITICAL(&g_bleQueueMux);
    return;
  }

  portENTER_CRITICAL(&g_bleQueueMux);
  if (g_bleQueue.count < BLE_CMD_QUEUE_SIZE) {
    memcpy(g_bleQueue.items[g_bleQueue.head], data, len);
    g_bleQueue.items[g_bleQueue.head][len] = '\0';
    g_bleQueue.head = (g_bleQueue.head + 1) % BLE_CMD_QUEUE_SIZE;
    g_bleQueue.count++;
  }
  portEXIT_CRITICAL(&g_bleQueueMux);
}

#if USE_NIMBLE_ARDUINO

class VisionXServerCallbacks : public NimBLEServerCallbacks {
#if VX_NIMBLE_V2
  void onConnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo) override {
    (void)pServer;
    (void)connInfo;
    g_bleConnected = true;
    g_bleJustConnected = true;
    g_bleAdvertisingActive = false;
    g_telemetry.bleConnectCount++;
  }

  void onDisconnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo, int reason) override {
    (void)pServer;
    (void)connInfo;
    (void)reason;
    g_bleConnected = false;
    g_bleJustDisconnected = true;
    g_bleDisconnectMs = millis();
  }
#else
  void onConnect(NimBLEServer* pServer) override {
    (void)pServer;
    g_bleConnected = true;
    g_bleJustConnected = true;
    g_bleAdvertisingActive = false;
    g_telemetry.bleConnectCount++;
  }

  void onDisconnect(NimBLEServer* pServer) override {
    (void)pServer;
    g_bleConnected = false;
    g_bleJustDisconnected = true;
    g_bleDisconnectMs = millis();
  }
#endif
};

class VisionXCommandCallbacks : public NimBLECharacteristicCallbacks {
#if VX_NIMBLE_V2
  void onWrite(NimBLECharacteristic* pCharacteristic, NimBLEConnInfo& connInfo) override {
    (void)connInfo;
    auto val = pCharacteristic->getValue();
    enqueueBLECommand(val.c_str(), val.length());
  }
#else
  void onWrite(NimBLECharacteristic* pCharacteristic) override {
    auto val = pCharacteristic->getValue();
    enqueueBLECommand(val.c_str(), val.length());
  }
#endif
};

void initializeBLE() {
  if (g_telemetry.bleInitialized) {
    return;
  }

  NimBLEDevice::init(BLE_DEVICE_NAME);
  g_bleServer = NimBLEDevice::createServer();
  if (!g_bleServer) {
    g_telemetry.errorCount++;
    g_telemetry.bleInitialized = false;
    return;
  }
  g_bleServer->setCallbacks(new VisionXServerCallbacks());

  NimBLEService* pService = g_bleServer->createService(BLE_SERVICE_UUID);
  if (!pService) {
    g_telemetry.errorCount++;
    g_telemetry.bleInitialized = false;
    return;
  }

  g_bleCmdChar = pService->createCharacteristic(
    BLE_CMD_CHAR_UUID,
    NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR
  );
  if (!g_bleCmdChar) {
    g_telemetry.errorCount++;
    g_telemetry.bleInitialized = false;
    return;
  }
  g_bleCmdChar->setCallbacks(new VisionXCommandCallbacks());

  g_bleStatusChar = pService->createCharacteristic(
    BLE_STATUS_CHAR_UUID,
    NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY
  );
  if (!g_bleStatusChar) {
    g_telemetry.errorCount++;
    g_telemetry.bleInitialized = false;
    return;
  }

  pService->start();

  NimBLEAdvertising* pAdvertising = NimBLEDevice::getAdvertising();
  if (pAdvertising) {
#if VX_NIMBLE_V2
    pAdvertising->setName(BLE_DEVICE_NAME);
    pAdvertising->addServiceUUID(BLE_SERVICE_UUID);
    pAdvertising->enableScanResponse(true);
    pAdvertising->setPreferredParams(0x06, 0x12);
#else
    pAdvertising->addServiceUUID(BLE_SERVICE_UUID);
    pAdvertising->setScanResponse(true);
    pAdvertising->setMinPreferred(0x06);
    pAdvertising->setMinPreferred(0x12);
#endif
    NimBLEDevice::startAdvertising();
    g_bleAdvertisingActive = true;
  }

  g_telemetry.bleInitialized = true;
  updateStatus();
}

#else

class VisionXServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* pServer) override {
    (void)pServer;
    g_bleConnected = true;
    g_bleJustConnected = true;
    g_bleAdvertisingActive = false;
    g_telemetry.bleConnectCount++;
  }

  void onDisconnect(BLEServer* pServer) override {
    (void)pServer;
    g_bleConnected = false;
    g_bleJustDisconnected = true;
    g_bleDisconnectMs = millis();
  }
};

class VisionXCommandCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* pCharacteristic) override {
    auto val = pCharacteristic->getValue();
    enqueueBLECommand(val.c_str(), val.length());
  }
};

void initializeBLE() {
  if (g_telemetry.bleInitialized) {
    return;
  }

  BLEDevice::init(BLE_DEVICE_NAME);
  g_bleServer = BLEDevice::createServer();
  if (!g_bleServer) {
    g_telemetry.errorCount++;
    g_telemetry.bleInitialized = false;
    return;
  }
  g_bleServer->setCallbacks(new VisionXServerCallbacks());

  BLEService* pService = g_bleServer->createService(BLE_SERVICE_UUID);
  if (!pService) {
    g_telemetry.errorCount++;
    g_telemetry.bleInitialized = false;
    return;
  }

  g_bleCmdChar = pService->createCharacteristic(
    BLE_CMD_CHAR_UUID,
    BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR
  );
  if (!g_bleCmdChar) {
    g_telemetry.errorCount++;
    g_telemetry.bleInitialized = false;
    return;
  }
  g_bleCmdChar->setCallbacks(new VisionXCommandCallbacks());

  g_bleStatusChar = pService->createCharacteristic(
    BLE_STATUS_CHAR_UUID,
    BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
  );
  if (!g_bleStatusChar) {
    g_telemetry.errorCount++;
    g_telemetry.bleInitialized = false;
    return;
  }
  g_bleStatusChar->addDescriptor(new BLE2902());

  pService->start();

  BLEAdvertising* pAdvertising = BLEDevice::getAdvertising();
  if (pAdvertising) {
    pAdvertising->addServiceUUID(BLE_SERVICE_UUID);
    pAdvertising->setScanResponse(true);
    pAdvertising->setMinPreferred(0x06);
    pAdvertising->setMinPreferred(0x12);
    BLEDevice::startAdvertising();
    g_bleAdvertisingActive = true;
  }

  g_telemetry.bleInitialized = true;
  updateStatus();
}

#endif

void handleBLECommand() {
  char cmdBuf[CMD_MAX_LEN];
  bool hasItem = false;

  while (true) {
    portENTER_CRITICAL(&g_bleQueueMux);
    if (g_bleQueue.count > 0) {
      strlcpy(cmdBuf, g_bleQueue.items[g_bleQueue.tail], sizeof(cmdBuf));
      g_bleQueue.tail = (g_bleQueue.tail + 1) % BLE_CMD_QUEUE_SIZE;
      g_bleQueue.count--;
      hasItem = true;
    } else {
      hasItem = false;
    }
    portEXIT_CRITICAL(&g_bleQueueMux);

    if (!hasItem) {
      break;
    }

    char reason[48];
    processCommand(cmdBuf, SRC_BLE, reason, sizeof(reason));
  }
}

void updateStatus() {
  if (!g_telemetry.bleInitialized || !g_bleStatusChar) {
    return;
  }

  char escapedCmd[48];
  jsonEscapeCopy(g_telemetry.lastCommand, escapedCmd, sizeof(escapedCmd));

  char payload[180];
  int len = snprintf(
    payload,
    sizeof(payload),
    "{\"r\":[%d,%d,%d,%d],\"mode\":\"%s\",\"cmd\":\"%s\",\"ble\":%s,\"wifi\":%s,\"up\":%lu,\"err\":%lu}",
    g_relays[0].state ? 1 : 0,
    g_relays[1].state ? 1 : 0,
    g_relays[2].state ? 1 : 0,
    g_relays[3].state ? 1 : 0,
    modeToString(g_telemetry.mode),
    escapedCmd,
    g_bleConnected ? "true" : "false",
    g_telemetry.wifiStaConnected ? "true" : "false",
    millis() / 1000UL,
    static_cast<unsigned long>(g_telemetry.errorCount)
  );

  if (len > 0 && static_cast<size_t>(len) < sizeof(payload)) {
    g_bleStatusChar->setValue(reinterpret_cast<uint8_t*>(payload), static_cast<size_t>(len));
    if (g_bleConnected) {
      g_bleStatusChar->notify();
    }
  }
}

// ============================================================================
// WI-FI SYSTEM (AP / STA / AP+STA)
// ============================================================================
#if ENABLE_WIFI_WEBSERVER

void onWiFiEvent(WiFiEvent_t event, WiFiEventInfo_t info) {
  (void)info;
  switch (event) {
    case ARDUINO_EVENT_WIFI_STA_GOT_IP:
      g_telemetry.wifiStaConnected = true;
      g_wifiStaGotIpPending = true;
      break;
    case ARDUINO_EVENT_WIFI_STA_DISCONNECTED:
    case ARDUINO_EVENT_WIFI_STA_LOST_IP:
      if (g_telemetry.wifiStaConnected) {
        g_wifiStaLostPending = true;
      }
      g_telemetry.wifiStaConnected = false;
      break;
    case ARDUINO_EVENT_WIFI_AP_START:
      g_telemetry.wifiApActive = true;
      break;
    case ARDUINO_EVENT_WIFI_AP_STOP:
      g_telemetry.wifiApActive = false;
      break;
    default:
      break;
  }
}

void initializeWiFi() {
  static bool eventRegistered = false;
  if (!eventRegistered) {
    WiFi.onEvent(onWiFiEvent);
    eventRegistered = true;
  }

  WiFi.persistent(false);
  WiFi.setAutoReconnect(false);
  WiFi.disconnect(false, false);

  bool wantAp  = (g_settings.wifiMode == VX_WIFI_AP || g_settings.wifiMode == VX_WIFI_AP_STA);
  bool wantSta = (g_settings.wifiMode == VX_WIFI_STA || g_settings.wifiMode == VX_WIFI_AP_STA);
  bool hasStaSsid = (strlen(g_settings.staSsid) > 0);

  if (wantSta && !hasStaSsid && !wantAp) {
    wantAp = true;
  }

  if (wantAp && wantSta) {
    WiFi.mode(WIFI_AP_STA);
  } else if (wantAp) {
    WiFi.mode(WIFI_AP);
  } else {
    WiFi.mode(WIFI_STA);
  }

  if (wantAp) {
    IPAddress apIP(DEFAULT_AP_IP_0, DEFAULT_AP_IP_1, DEFAULT_AP_IP_2, DEFAULT_AP_IP_3);
    IPAddress subnet(255, 255, 255, 0);
    WiFi.softAPConfig(apIP, apIP, subnet);
    bool apOk = WiFi.softAP(
      g_settings.apSsid,
      (strlen(g_settings.apPassword) >= 8) ? g_settings.apPassword : nullptr
    );
    g_telemetry.wifiApActive = apOk;
    if (!apOk) {
      g_telemetry.errorCount++;
    }
  } else {
    WiFi.softAPdisconnect(true);
    g_telemetry.wifiApActive = false;
  }

  g_telemetry.wifiStaConnected = false;
  if (wantSta && hasStaSsid) {
    WiFi.begin(g_settings.staSsid, g_settings.staPassword);
    g_lastStaRetryMs = millis();
  }
}

#else

void initializeWiFi() {
  g_telemetry.wifiApActive = false;
  g_telemetry.wifiStaConnected = false;
}

#endif

void monitorConnections() {
  unsigned long now = millis();

  if (g_bleJustConnected) {
    g_bleJustConnected = false;
    triggerBuzzer(BUZZ_BLE_CONNECTED);
    updateStatus();
  }

  if (g_bleJustDisconnected) {
    if (now - g_bleDisconnectMs >= BLE_ADV_RESTART_DELAY_MS) {
      g_bleJustDisconnected = false;
      triggerBuzzer(BUZZ_BLE_DISCONNECTED);
      if (g_telemetry.bleInitialized && !g_bleConnected) {
#if USE_NIMBLE_ARDUINO
        NimBLEDevice::startAdvertising();
#else
        BLEDevice::startAdvertising();
#endif
        g_bleAdvertisingActive = true;
      }
    }
  }

#if ENABLE_WIFI_WEBSERVER
  if (g_wifiStaGotIpPending) {
    g_wifiStaGotIpPending = false;
    triggerBuzzer(BUZZ_WIFI_CONNECTED);
    updateStatus();
  }
  if (g_wifiStaLostPending) {
    g_wifiStaLostPending = false;
    updateStatus();
  }

  bool wantSta = (g_settings.wifiMode == VX_WIFI_STA || g_settings.wifiMode == VX_WIFI_AP_STA);
  if (wantSta && strlen(g_settings.staSsid) > 0 && WiFi.status() != WL_CONNECTED) {
    g_telemetry.wifiStaConnected = false;
    if (now - g_lastStaRetryMs >= WIFI_STA_RETRY_INTERVAL_MS) {
      g_lastStaRetryMs = now;
      g_telemetry.staReconnectCount++;
      WiFi.disconnect(false, false);
      WiFi.begin(g_settings.staSsid, g_settings.staPassword);
    }
  }
#endif

  if (g_bleConnected && (now - g_lastHeartbeatMs >= STATUS_HEARTBEAT_MS)) {
    g_lastHeartbeatMs = now;
    updateStatus();
  }
}

// ============================================================================
// HTTP REST API & WEB SERVER
// ============================================================================
#if ENABLE_WIFI_WEBSERVER

static void sendCorsHeaders() {
  g_server.sendHeader("Access-Control-Allow-Origin", "*");
  g_server.sendHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
  g_server.sendHeader("Access-Control-Allow-Headers", "Content-Type, Authorization");
}

static void sendJsonResponse(int httpCode, const char* json) {
  sendCorsHeaders();
  g_server.send(httpCode, "application/json", json);
}

static void sendJsonError(int httpCode, const char* errCode, const char* msg) {
  char escErr[40];
  char escMsg[120];
  jsonEscapeCopy(errCode, escErr, sizeof(escErr));
  jsonEscapeCopy(msg, escMsg, sizeof(escMsg));

  char buf[220];
  snprintf(buf, sizeof(buf), "{\"ok\":false,\"error\":\"%s\",\"message\":\"%s\"}", escErr, escMsg);
  sendJsonResponse(httpCode, buf);
}

static void handleRoot() {
  sendCorsHeaders();
  g_server.send_P(200, "text/html", DASHBOARD_HTML);
}

static void handleApiStatus() {
  char escCmd[48];
  char escScene[32];
  char escApSsid[48];
  char escStaSsid[48];
  jsonEscapeCopy(g_telemetry.lastCommand, escCmd, sizeof(escCmd));
  jsonEscapeCopy(g_telemetry.lastScene, escScene, sizeof(escScene));
  jsonEscapeCopy(g_settings.apSsid, escApSsid, sizeof(escApSsid));
  jsonEscapeCopy(g_settings.staSsid, escStaSsid, sizeof(escStaSsid));

  IPAddress apIp = WiFi.softAPIP();
  IPAddress staIp = WiFi.localIP();
  int rssi = g_telemetry.wifiStaConnected ? WiFi.RSSI() : 0;

  char buf[720];
  snprintf(
    buf,
    sizeof(buf),
    "{\"ok\":true,\"device\":\"%s\",\"firmwareVersion\":\"%s\","
    "\"relays\":[%s,%s,%s,%s],\"mode\":\"%s\",\"scene\":\"%s\","
    "\"lastCommand\":\"%s\",\"lastCommandMs\":%lu,"
    "\"bleConnected\":%s,\"bleAdvertising\":%s,"
    "\"wifi\":{\"mode\":\"%s\",\"apActive\":%s,\"apSsid\":\"%s\",\"apIp\":\"%u.%u.%u.%u\","
    "\"staConnected\":%s,\"staSsid\":\"%s\",\"staIp\":\"%u.%u.%u.%u\",\"rssi\":%d},"
    "\"uptimeSec\":%lu,\"freeHeap\":%lu,\"errorCount\":%lu,\"health\":\"%s\"}",
    FIRMWARE_NAME,
    FIRMWARE_VERSION,
    g_relays[0].state ? "true" : "false",
    g_relays[1].state ? "true" : "false",
    g_relays[2].state ? "true" : "false",
    g_relays[3].state ? "true" : "false",
    modeToString(g_telemetry.mode),
    escScene,
    escCmd,
    g_telemetry.lastCommandMs,
    g_bleConnected ? "true" : "false",
    g_bleAdvertisingActive ? "true" : "false",
    wifiModeToString(g_settings.wifiMode),
    g_telemetry.wifiApActive ? "true" : "false",
    escApSsid,
    apIp[0], apIp[1], apIp[2], apIp[3],
    g_telemetry.wifiStaConnected ? "true" : "false",
    escStaSsid,
    staIp[0], staIp[1], staIp[2], staIp[3],
    rssi,
    millis() / 1000UL,
    static_cast<unsigned long>(ESP.getFreeHeap()),
    static_cast<unsigned long>(g_telemetry.errorCount),
    systemHealthString()
  );

  sendJsonResponse(200, buf);
}

static void handleApiConfig() {
  char escApSsid[48];
  char escStaSsid[48];
  jsonEscapeCopy(g_settings.apSsid, escApSsid, sizeof(escApSsid));
  jsonEscapeCopy(g_settings.staSsid, escStaSsid, sizeof(escStaSsid));

  char buf[540];
  snprintf(
    buf,
    sizeof(buf),
    "{\"ok\":true,\"deviceName\":\"%s\",\"firmwareVersion\":\"%s\","
    "\"relayActiveLow\":%s,\"buzzerEnabled\":%s,"
    "\"gpio\":{\"r1\":%u,\"r2\":%u,\"r3\":%u,\"r4\":%u,\"buzzer\":%u},"
    "\"ble\":{\"serviceUuid\":\"%s\",\"cmdUuid\":\"%s\",\"statusUuid\":\"%s\"},"
    "\"wifi\":{\"mode\":\"%s\",\"apSsid\":\"%s\",\"apPasswordSet\":%s,\"staSsid\":\"%s\",\"staPasswordSet\":%s}}",
    BLE_DEVICE_NAME,
    FIRMWARE_VERSION,
    g_settings.relayActiveLow ? "true" : "false",
    g_settings.buzzerEnabled ? "true" : "false",
    PIN_RELAY_1, PIN_RELAY_2, PIN_RELAY_3, PIN_RELAY_4, PIN_ACTIVE_BUZZER,
    BLE_SERVICE_UUID,
    BLE_CMD_CHAR_UUID,
    BLE_STATUS_CHAR_UUID,
    wifiModeToString(g_settings.wifiMode),
    escApSsid,
    (strlen(g_settings.apPassword) > 0) ? "true" : "false",
    escStaSsid,
    (strlen(g_settings.staPassword) > 0) ? "true" : "false"
  );

  sendJsonResponse(200, buf);
}

void handleDiagnostics() {
  char escCmd[48];
  jsonEscapeCopy(g_telemetry.lastCommand, escCmd, sizeof(escCmd));
  int rssi = g_telemetry.wifiStaConnected ? WiFi.RSSI() : 0;

  char buf[680];
  snprintf(
    buf,
    sizeof(buf),
    "{\"ok\":true,\"firmwareVersion\":\"%s\",\"health\":\"%s\",\"resetReason\":\"%s\","
    "\"uptimeMs\":%lu,\"uptimeSec\":%lu,"
    "\"heap\":{\"free\":%lu,\"minFree\":%lu,\"total\":%lu,\"maxAlloc\":%lu},"
    "\"ble\":{\"initialized\":%s,\"connected\":%s,\"advertising\":%s,\"connectCount\":%lu},"
    "\"wifi\":{\"apActive\":%s,\"apClients\":%u,\"staConnected\":%s,\"rssi\":%d,\"staReconnectCount\":%lu},"
    "\"commands\":{\"total\":%lu,\"duplicates\":%lu,\"invalid\":%lu,\"emergency\":%lu,\"last\":\"%s\",\"lastMs\":%lu},"
    "\"relays\":[%d,%d,%d,%d],\"mode\":\"%s\",\"errorCount\":%lu}",
    FIRMWARE_VERSION,
    systemHealthString(),
    resetReasonToString(esp_reset_reason()),
    millis(),
    millis() / 1000UL,
    static_cast<unsigned long>(ESP.getFreeHeap()),
    static_cast<unsigned long>(ESP.getMinFreeHeap()),
    static_cast<unsigned long>(ESP.getHeapSize()),
    static_cast<unsigned long>(ESP.getMaxAllocHeap()),
    g_telemetry.bleInitialized ? "true" : "false",
    g_bleConnected ? "true" : "false",
    g_bleAdvertisingActive ? "true" : "false",
    static_cast<unsigned long>(g_telemetry.bleConnectCount),
    g_telemetry.wifiApActive ? "true" : "false",
    static_cast<unsigned int>(WiFi.softAPgetStationNum()),
    g_telemetry.wifiStaConnected ? "true" : "false",
    rssi,
    static_cast<unsigned long>(g_telemetry.staReconnectCount),
    static_cast<unsigned long>(g_telemetry.commandCount),
    static_cast<unsigned long>(g_telemetry.duplicateCount),
    static_cast<unsigned long>(g_telemetry.invalidCommandCount),
    static_cast<unsigned long>(g_telemetry.emergencyCount),
    escCmd,
    g_telemetry.lastCommandMs,
    g_relays[0].state ? 1 : 0,
    g_relays[1].state ? 1 : 0,
    g_relays[2].state ? 1 : 0,
    g_relays[3].state ? 1 : 0,
    modeToString(g_telemetry.mode),
    static_cast<unsigned long>(g_telemetry.errorCount)
  );

  sendJsonResponse(200, buf);
}

void handleWebCommand() {
  char cmdInput[CMD_MAX_LEN] = "";

  if (g_server.method() == HTTP_GET) {
    if (!g_server.hasArg("c")) {
      g_telemetry.errorCount++;
      sendJsonError(400, "MISSING_PARAM", "Query parameter 'c' is required");
      return;
    }
    strlcpy(cmdInput, g_server.arg("c").c_str(), sizeof(cmdInput));
  } else {
    if (g_server.hasArg("command")) {
      strlcpy(cmdInput, g_server.arg("command").c_str(), sizeof(cmdInput));
    } else if (g_server.hasArg("c")) {
      strlcpy(cmdInput, g_server.arg("c").c_str(), sizeof(cmdInput));
    } else if (g_server.hasArg("plain")) {
      String body = g_server.arg("plain");
      const char* bodyPtr = body.c_str();
      if (!extractJsonString(bodyPtr, "command", cmdInput, sizeof(cmdInput)) &&
          !extractJsonString(bodyPtr, "cmd", cmdInput, sizeof(cmdInput)) &&
          !extractJsonString(bodyPtr, "c", cmdInput, sizeof(cmdInput))) {
        char trimmed[CMD_MAX_LEN];
        trimCommand(bodyPtr, trimmed, sizeof(trimmed));
        if (trimmed[0] != '{' && trimmed[0] != '\0') {
          strlcpy(cmdInput, trimmed, sizeof(cmdInput));
        }
      }
    }
  }

  if (cmdInput[0] == '\0') {
    g_telemetry.errorCount++;
    sendJsonError(400, "INVALID_REQUEST", "Command payload missing or malformed");
    return;
  }

  char reason[64];
  CommandResult res = processCommand(cmdInput, SRC_HTTP, reason, sizeof(reason));
  if (res == CMD_INVALID) {
    sendJsonError(400, "INVALID_COMMAND", reason);
    return;
  }

  char escCmd[48];
  char escReason[72];
  jsonEscapeCopy(g_telemetry.lastCommand, escCmd, sizeof(escCmd));
  jsonEscapeCopy(reason, escReason, sizeof(escReason));

  char buf[260];
  snprintf(
    buf,
    sizeof(buf),
    "{\"ok\":true,\"command\":\"%s\",\"duplicate\":%s,\"message\":\"%s\","
    "\"relays\":[%s,%s,%s,%s],\"mode\":\"%s\"}",
    escCmd,
    (res == CMD_DUPLICATE) ? "true" : "false",
    escReason,
    g_relays[0].state ? "true" : "false",
    g_relays[1].state ? "true" : "false",
    g_relays[2].state ? "true" : "false",
    g_relays[3].state ? "true" : "false",
    modeToString(g_telemetry.mode)
  );
  sendJsonResponse(200, buf);
}

static void handleApiSceneGet() {
  char escScene[32];
  jsonEscapeCopy(g_telemetry.lastScene, escScene, sizeof(escScene));

  char buf[260];
  snprintf(
    buf,
    sizeof(buf),
    "{\"ok\":true,\"scene\":\"%s\",\"relays\":[%s,%s,%s,%s],"
    "\"availableScenes\":[\"ALL_OFF\",\"ALL_ON\",\"R1_R2\",\"R1\",\"R2\",\"R3\",\"R4\"]}",
    escScene,
    g_relays[0].state ? "true" : "false",
    g_relays[1].state ? "true" : "false",
    g_relays[2].state ? "true" : "false",
    g_relays[3].state ? "true" : "false"
  );
  sendJsonResponse(200, buf);
}

static void handleApiScenePost() {
  if (!g_server.hasArg("plain")) {
    g_telemetry.errorCount++;
    sendJsonError(400, "MISSING_BODY", "JSON body required");
    return;
  }

  String body = g_server.arg("plain");
  const char* json = body.c_str();
  char sceneName[32] = "";
  bool relayArr[RELAY_COUNT] = { false, false, false, false };

  if (extractJsonString(json, "scene", sceneName, sizeof(sceneName))) {
    if (strcmp(sceneName, "ALL_OFF") == 0) {
      allRelaysOff(false, true);
    } else if (strcmp(sceneName, "ALL_ON") == 0) {
      bool changed = false;
      for (uint8_t i = 0; i < RELAY_COUNT; i++) {
        if (updateRelay(i, true, false) == CMD_OK) changed = true;
      }
      if (changed) triggerBuzzer(BUZZ_RELAY_ON);
    } else if (strcmp(sceneName, "R1_R2") == 0) {
      bool changed = false;
      if (updateRelay(0, true, false) == CMD_OK) changed = true;
      if (updateRelay(1, true, false) == CMD_OK) changed = true;
      if (updateRelay(2, false, false) == CMD_OK) changed = true;
      if (updateRelay(3, false, false) == CMD_OK) changed = true;
      if (changed) triggerBuzzer(BUZZ_RELAY_ON);
    } else if (strcmp(sceneName, "R1") == 0 || strcmp(sceneName, "R2") == 0 ||
               strcmp(sceneName, "R3") == 0 || strcmp(sceneName, "R4") == 0) {
      uint8_t target = static_cast<uint8_t>(sceneName[1] - '1');
      bool changed = false;
      for (uint8_t i = 0; i < RELAY_COUNT; i++) {
        if (updateRelay(i, i == target, false) == CMD_OK) changed = true;
      }
      if (changed) triggerBuzzer(BUZZ_RELAY_ON);
    } else {
      g_telemetry.errorCount++;
      sendJsonError(400, "INVALID_SCENE", "Unsupported scene name");
      return;
    }
    strlcpy(g_telemetry.lastScene, sceneName, sizeof(g_telemetry.lastScene));
  } else if (extractJsonBoolArray4(json, "relays", relayArr)) {
    bool changed = false;
    for (uint8_t i = 0; i < RELAY_COUNT; i++) {
      if (updateRelay(i, relayArr[i], false) == CMD_OK) changed = true;
    }
    if (changed) triggerBuzzer(BUZZ_RELAY_ON);
    syncSceneLabel();
  } else {
    g_telemetry.errorCount++;
    sendJsonError(400, "INVALID_BODY", "Expected 'scene' string or 'relays' 4-element array");
    return;
  }

  g_telemetry.commandCount++;
  strlcpy(g_telemetry.lastCommand, "SCENE_APPLY", sizeof(g_telemetry.lastCommand));
  g_telemetry.lastCommandMs = millis();
  updateStatus();

  handleApiSceneGet();
}

static void handleApiNetwork() {
  char escApSsid[48];
  char escStaSsid[48];
  jsonEscapeCopy(g_settings.apSsid, escApSsid, sizeof(escApSsid));
  jsonEscapeCopy(g_settings.staSsid, escStaSsid, sizeof(escStaSsid));

  IPAddress apIp = WiFi.softAPIP();
  IPAddress staIp = WiFi.localIP();
  int rssi = g_telemetry.wifiStaConnected ? WiFi.RSSI() : 0;

  char buf[520];
  snprintf(
    buf,
    sizeof(buf),
    "{\"ok\":true,\"wifiMode\":\"%s\","
    "\"ap\":{\"active\":%s,\"ssid\":\"%s\",\"ip\":\"%u.%u.%u.%u\",\"clients\":%u,\"mac\":\"%s\"},"
    "\"sta\":{\"configured\":%s,\"connected\":%s,\"ssid\":\"%s\",\"ip\":\"%u.%u.%u.%u\",\"rssi\":%d,\"mac\":\"%s\"},"
    "\"ble\":{\"name\":\"%s\",\"connected\":%s,\"advertising\":%s}}",
    wifiModeToString(g_settings.wifiMode),
    g_telemetry.wifiApActive ? "true" : "false",
    escApSsid,
    apIp[0], apIp[1], apIp[2], apIp[3],
    static_cast<unsigned int>(WiFi.softAPgetStationNum()),
    WiFi.softAPmacAddress().c_str(),
    (strlen(g_settings.staSsid) > 0) ? "true" : "false",
    g_telemetry.wifiStaConnected ? "true" : "false",
    escStaSsid,
    staIp[0], staIp[1], staIp[2], staIp[3],
    rssi,
    WiFi.macAddress().c_str(),
    BLE_DEVICE_NAME,
    g_bleConnected ? "true" : "false",
    g_bleAdvertisingActive ? "true" : "false"
  );
  sendJsonResponse(200, buf);
}

static void handleApiNeoPixel() {
  sendJsonResponse(
    501,
    "{\"ok\":false,\"supported\":false,\"error\":\"NOT_IMPLEMENTED\","
    "\"message\":\"NeoPixel hardware is not fitted on this ESP32 DevKit V1 configuration\"}"
  );
}

static void handleApiAudioPost() {
  if (!g_server.hasArg("plain")) {
    g_telemetry.errorCount++;
    sendJsonError(400, "MISSING_BODY", "JSON body required");
    return;
  }

  String body = g_server.arg("plain");
  const char* json = body.c_str();
  bool updated = false;
  bool bVal = false;
  char patternName[24] = "";

  if (extractJsonBool(json, "enabled", &bVal)) {
    g_settings.buzzerEnabled = bVal;
    if (!bVal) {
      digitalWrite(PIN_ACTIVE_BUZZER, LOW);
      g_buzzRunning = false;
    }
    saveSettings();
    updated = true;
  } else if (extractJsonBool(json, "mute", &bVal)) {
    g_settings.buzzerEnabled = !bVal;
    if (bVal) {
      digitalWrite(PIN_ACTIVE_BUZZER, LOW);
      g_buzzRunning = false;
    }
    saveSettings();
    updated = true;
  }

  if (extractJsonString(json, "pattern", patternName, sizeof(patternName)) ||
      extractJsonString(json, "tone", patternName, sizeof(patternName))) {
    if (strcmp(patternName, "ready") == 0) {
      triggerBuzzer(BUZZ_SYSTEM_READY);
    } else if (strcmp(patternName, "beep") == 0 || strcmp(patternName, "on") == 0) {
      triggerBuzzer(BUZZ_RELAY_ON);
    } else if (strcmp(patternName, "off") == 0) {
      triggerBuzzer(BUZZ_RELAY_OFF);
    } else if (strcmp(patternName, "emergency") == 0) {
      triggerBuzzer(BUZZ_EMERGENCY);
    } else if (strcmp(patternName, "error") == 0) {
      triggerBuzzer(BUZZ_INVALID_CMD);
    } else {
      g_telemetry.errorCount++;
      sendJsonError(400, "INVALID_PATTERN", "Unknown buzzer pattern");
      return;
    }
    updated = true;
  }

  if (!updated) {
    g_telemetry.errorCount++;
    sendJsonError(400, "INVALID_BODY", "Expected 'enabled', 'mute', or 'pattern'");
    return;
  }

  char buf[120];
  snprintf(buf, sizeof(buf), "{\"ok\":true,\"buzzerEnabled\":%s}", g_settings.buzzerEnabled ? "true" : "false");
  sendJsonResponse(200, buf);
}

static void handleApiSettingsPost() {
  if (!g_server.hasArg("plain")) {
    g_telemetry.errorCount++;
    sendJsonError(400, "MISSING_BODY", "JSON body required");
    return;
  }

  String body = g_server.arg("plain");
  const char* json = body.c_str();
  bool anyChanged = false;
  bool wifiChanged = false;
  bool polarityChanged = false;

  bool bVal = false;
  if (extractJsonBool(json, "relayActiveLow", &bVal)) {
    if (g_settings.relayActiveLow != bVal) {
      g_settings.relayActiveLow = bVal;
      polarityChanged = true;
    }
    anyChanged = true;
  }

  if (extractJsonBool(json, "buzzerEnabled", &bVal)) {
    g_settings.buzzerEnabled = bVal;
    if (!bVal) {
      digitalWrite(PIN_ACTIVE_BUZZER, LOW);
      g_buzzRunning = false;
    }
    anyChanged = true;
  }

  char strBuf[65] = "";
  if (extractJsonString(json, "wifiMode", strBuf, sizeof(strBuf))) {
    if (strcmp(strBuf, "AP") == 0) {
      g_settings.wifiMode = VX_WIFI_AP;
    } else if (strcmp(strBuf, "STA") == 0) {
      g_settings.wifiMode = VX_WIFI_STA;
    } else if (strcmp(strBuf, "AP_STA") == 0) {
      g_settings.wifiMode = VX_WIFI_AP_STA;
    } else {
      g_telemetry.errorCount++;
      sendJsonError(400, "INVALID_WIFI_MODE", "wifiMode must be AP, STA, or AP_STA");
      return;
    }
    wifiChanged = true;
    anyChanged = true;
  }

  if (extractJsonString(json, "apSsid", strBuf, sizeof(strBuf))) {
    size_t len = strlen(strBuf);
    if (len == 0 || len > 32) {
      g_telemetry.errorCount++;
      sendJsonError(400, "INVALID_AP_SSID", "apSsid must be 1 to 32 characters");
      return;
    }
    strlcpy(g_settings.apSsid, strBuf, sizeof(g_settings.apSsid));
    wifiChanged = true;
    anyChanged = true;
  }

  if (extractJsonString(json, "apPassword", strBuf, sizeof(strBuf))) {
    size_t len = strlen(strBuf);
    if (len != 0 && (len < 8 || len > 63)) {
      g_telemetry.errorCount++;
      sendJsonError(400, "INVALID_AP_PASSWORD", "apPassword must be empty or 8 to 63 characters");
      return;
    }
    strlcpy(g_settings.apPassword, strBuf, sizeof(g_settings.apPassword));
    wifiChanged = true;
    anyChanged = true;
  }

  if (extractJsonString(json, "staSsid", strBuf, sizeof(strBuf))) {
    if (strlen(strBuf) > 32) {
      g_telemetry.errorCount++;
      sendJsonError(400, "INVALID_STA_SSID", "staSsid max length is 32 characters");
      return;
    }
    strlcpy(g_settings.staSsid, strBuf, sizeof(g_settings.staSsid));
    wifiChanged = true;
    anyChanged = true;
  }

  if (extractJsonString(json, "staPassword", strBuf, sizeof(strBuf))) {
    if (strlen(strBuf) > 63) {
      g_telemetry.errorCount++;
      sendJsonError(400, "INVALID_STA_PASSWORD", "staPassword max length is 63 characters");
      return;
    }
    strlcpy(g_settings.staPassword, strBuf, sizeof(g_settings.staPassword));
    wifiChanged = true;
    anyChanged = true;
  }

  if (!anyChanged) {
    g_telemetry.errorCount++;
    sendJsonError(400, "NO_VALID_FIELDS", "No recognized settings fields provided");
    return;
  }

  saveSettings();
  if (polarityChanged) {
    applyRelayPolarity();
  }

  sendJsonResponse(
    200,
    "{\"ok\":true,\"message\":\"Settings saved\",\"wifiReconfiguring\":true}"
  );

  if (wifiChanged) {
    initializeWiFi();
  }
}

static void handleNotFound() {
  if (g_server.method() == HTTP_OPTIONS) {
    sendCorsHeaders();
    g_server.send(204, "text/plain", "");
    return;
  }
  sendJsonError(404, "NOT_FOUND", "Endpoint not found");
}

void initializeWebServer() {
  g_server.on("/", HTTP_GET, handleRoot);
  g_server.on("/api/status", HTTP_GET, handleApiStatus);
  g_server.on("/api/config", HTTP_GET, handleApiConfig);
  g_server.on("/api/diagnostics", HTTP_GET, handleDiagnostics);
  g_server.on("/api/cmd", HTTP_GET, handleWebCommand);
  g_server.on("/api/scene", HTTP_GET, handleApiSceneGet);
  g_server.on("/api/network", HTTP_GET, handleApiNetwork);
  g_server.on("/api/neopixel", HTTP_GET, handleApiNeoPixel);

  g_server.on("/api/command", HTTP_POST, handleWebCommand);
  g_server.on("/api/settings", HTTP_POST, handleApiSettingsPost);
  g_server.on("/api/audio", HTTP_POST, handleApiAudioPost);
  g_server.on("/api/scene", HTTP_POST, handleApiScenePost);

  g_server.onNotFound(handleNotFound);
  g_server.begin();
  g_telemetry.webInitialized = true;
}

#else

void handleDiagnostics() {
  Serial.printf(
    "[VisionX] v%s | Health:%s | Reset:%s | Heap:%lu | BLE:%s | Mode:%s | Cmd:%s | Err:%lu\n",
    FIRMWARE_VERSION,
    systemHealthString(),
    resetReasonToString(esp_reset_reason()),
    static_cast<unsigned long>(ESP.getFreeHeap()),
    g_bleConnected ? "CONNECTED" : "ADV",
    modeToString(g_telemetry.mode),
    g_telemetry.lastCommand,
    static_cast<unsigned long>(g_telemetry.errorCount)
  );
}

void handleWebCommand() {
  // HTTP WebServer disabled in 1.3 MB BLE-only build profile.
}

void initializeWebServer() {
  g_telemetry.webInitialized = false;
}

#endif

// ============================================================================
// MAIN SYSTEM TASK & ARDUINO ENTRY POINTS
// ============================================================================
void systemTask() {
#if ENABLE_WIFI_WEBSERVER
  if (g_telemetry.webInitialized) {
    g_server.handleClient();
  }
#endif
  handleBLECommand();
  updateBuzzer();
  monitorConnections();
}

void setup() {
  Serial.begin(115200);
  loadSettings();
  initializeGPIO();
  initializeWiFi();
  initializeBLE();
  initializeWebServer();
  triggerBuzzer(BUZZ_SYSTEM_READY);
}

void loop() {
  systemTask();
  delay(2);
}
