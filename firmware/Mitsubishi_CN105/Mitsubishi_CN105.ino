/*
 * ============================================================================
 * Mitsubishi Electric Split (CN105) <-> SmartThings Edge Driver LAN
 * ============================================================================
 * Board       : Seeed Studio XIAO ESP32-C6 (arduino-esp32 4.0.0 / ESP-IDF 6.x)
 * Partition   : Default 4MB with spiffs (1.2MB APP / 1.5MB SPIFFS — OTA OK)
 * USB CDC     : Tools -> USB CDC On Boot -> ENABLED (obrigatorio p/ D6/D7!)
 * Driver      : CN105 nativo nao-bloqueante (2400 bps 8E1, zero libs externas)
 * Reference   : https://github.com/MitsubishiCN105ESPHome/MitsubishiCN105ESPHome
 * Pinagem     : D7 (GPIO17) = RX <- LV2/HV2 <- CN105 Pino 4 (Amarelo)
 *               D6 (GPIO16) = TX -> LV1/HV1 -> CN105 Pino 5 (Laranja)
 * Endpoints   : GET  /state
 *               POST /cmd?power=ON&mode=COOL&temp=23&fan=1&vane=SWING
 *               POST /subscribe?ip=192.168.1.X&port=39555
 *               GET/POST /update  (Web OTA + botao Reboot)
 *               POST /reboot      (reinicio remoto seguro)
 * ============================================================================
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <HTTPClient.h>
#include <Update.h>
#include <Preferences.h>
#include <esp_system.h>
#include <esp_task_wdt.h>
#include <esp_wifi.h>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#if defined(ARDUINO_USB_CDC_ON_BOOT) && (ARDUINO_USB_CDC_ON_BOOT == 0)
  #error "Ative Tools -> USB CDC On Boot: Enabled na Arduino IDE para liberar D6/D7."
#endif

// ============================================================================
// 1. CONFIGURACAO (CREDENCIAIS EM secrets.h, IGNORADO PELO GIT)
// ============================================================================
#define FW_VERSION   "4.1.0-lan"
#define DEBUG_LOGS   false

#if !__has_include("secrets.h")
  #error "Copie secrets.example.h para secrets.h e preencha WIFI_SSID, WIFI_PASS, OTA_PASS e API_TOKEN."
#endif
#include "secrets.h"
static_assert(sizeof(OTA_PASS) > 1,  "Defina OTA_PASS em secrets.h (protege /update e /reboot).");
static_assert(sizeof(API_TOKEN) > 1, "Defina API_TOKEN em secrets.h (protege /cmd e /subscribe).");

#define LOG_WARN(fmt, ...)  Serial.printf("[WARN ] " fmt "\n", ##__VA_ARGS__)
#define LOG_INFO(fmt, ...)  Serial.printf("[INFO ] " fmt "\n", ##__VA_ARGS__)
#if DEBUG_LOGS
  #define LOG_DBG(fmt, ...) Serial.printf("[DEBUG] " fmt "\n", ##__VA_ARGS__)
#else
  #define LOG_DBG(fmt, ...) ((void)0)
#endif

// ============================================================================
// 2. HARDWARE, PROTOCOLO CN105 E PARAMETROS
// ============================================================================
namespace Hardware {
  constexpr int PIN_RF_SWITCH_EN = 3;   // Active-LOW habilita RF switch XIAO C6
  constexpr int PIN_RF_ANT_SEL   = 14;  // LOW = antena ceramica interna
  constexpr int PIN_STATUS_LED   = 15;  // Active-LOW (LED amarelo onboard)
  constexpr int PIN_CN105_RX     = 17;  // D7 <- LV2 <- HV2 <- CN105 Pino 4 (Amarelo)
  constexpr int PIN_CN105_TX     = 16;  // D6 -> LV1 -> HV1 -> CN105 Pino 5 (Laranja)
}

namespace Cn105Proto {
  constexpr uint8_t START_BYTE        = 0xFC;
  constexpr uint8_t HEADER_BYTE_2     = 0x01;
  constexpr uint8_t HEADER_BYTE_3     = 0x30;

  constexpr uint8_t PKT_CONNECT_REQ   = 0x5A;
  constexpr uint8_t PKT_CONNECT_ACK   = 0x7A;
  constexpr uint8_t PKT_SET_REQ       = 0x41;
  constexpr uint8_t PKT_SET_ACK       = 0x61;
  constexpr uint8_t PKT_GET_REQ       = 0x42;
  constexpr uint8_t PKT_GET_RESP      = 0x62;

  constexpr uint8_t SUB_SET_SETTINGS  = 0x01;
  constexpr uint8_t SUB_GET_SETTINGS  = 0x02;
  constexpr uint8_t SUB_GET_ROOM_TEMP = 0x03;
  constexpr uint8_t SUB_GET_STATUS    = 0x06;

  constexpr uint8_t CTRL_POWER        = 0x01;
  constexpr uint8_t CTRL_MODE         = 0x02;
  constexpr uint8_t CTRL_TEMP         = 0x04;
  constexpr uint8_t CTRL_FAN          = 0x08;
  constexpr uint8_t CTRL_VANE         = 0x10;

  constexpr uint8_t MODE_HEAT         = 0x01;
  constexpr uint8_t MODE_DRY          = 0x02;
  constexpr uint8_t MODE_COOL         = 0x03;
  constexpr uint8_t MODE_FAN          = 0x07;
  constexpr uint8_t MODE_AUTO         = 0x08;

  constexpr uint8_t FAN_AUTO          = 0x00;
  constexpr uint8_t FAN_QUIET         = 0x01;
  constexpr uint8_t FAN_1             = 0x02;
  constexpr uint8_t FAN_2             = 0x03;
  constexpr uint8_t FAN_3             = 0x05;  // 0x04 nao utilizado no protocolo Mitsubishi
  constexpr uint8_t FAN_4             = 0x06;

  constexpr uint8_t VANE_AUTO         = 0x00;
  constexpr uint8_t VANE_1            = 0x01;
  constexpr uint8_t VANE_2            = 0x02;
  constexpr uint8_t VANE_3            = 0x03;
  constexpr uint8_t VANE_4            = 0x04;
  constexpr uint8_t VANE_5            = 0x05;
  constexpr uint8_t VANE_SWING        = 0x07;  // 0x06 nao utilizado no protocolo Mitsubishi

  constexpr uint8_t MAX_DATA_LEN      = 16;
  constexpr uint8_t POLL_SUBTYPES[3]  = {SUB_GET_SETTINGS, SUB_GET_ROOM_TEMP, SUB_GET_STATUS};
  constexpr uint8_t POLL_COUNT        = 3;
}

namespace Config {
  constexpr const char   *WIFI_HOSTNAME_PREFIX    = "mitsubishi-ac";
  constexpr wifi_power_t  WIFI_TX_POWER           = WIFI_POWER_15dBm;
  constexpr size_t        JSON_BUF_SIZE           = 448;

  constexpr int      AC_MIN_C                     = 16;
  constexpr int      AC_MAX_C                     = 31;
  constexpr int      AC_DEFAULT_TEMP_C            = 24;
  constexpr float    VALID_AC_TEMP_MIN_C          = 15.0f;
  constexpr float    VALID_AC_TEMP_MAX_C          = 32.0f;
  constexpr float    VALID_ROOM_TEMP_MIN_C        = 5.0f;
  constexpr float    VALID_ROOM_TEMP_MAX_C        = 45.0f;

  // Histerese Schmitt + throttle 60 s: impede spam de push na rede Wi-Fi
  constexpr double   ROOM_HYSTERESIS_C            = 0.55;
  constexpr double   ROOM_FAST_JUMP_C             = 1.00;
  constexpr uint32_t ROOM_MIN_REPORT_MS           = 60000UL;

  // Push local ao Hub SmartThings (connect+read = 2400 ms < 2500 ms do Hub) + anti-zumbi
  constexpr uint32_t PUSH_DEBOUNCE_MS             = 120UL;
  constexpr uint32_t PUSH_HEARTBEAT_MS            = 180000UL;
  constexpr uint32_t PUSH_BACKOFF_MIN_MS          = 10000UL;
  constexpr uint32_t PUSH_BACKOFF_MAX_MS          = 60000UL;
  constexpr uint16_t HTTP_PUSH_CONNECT_TO_MS      = 1600U;
  constexpr uint16_t HTTP_PUSH_TIMEOUT_MS         = 800U;
  constexpr uint8_t  PUSH_ZOMBIE_RECONN_FAILS     = 4;
  constexpr uint8_t  PUSH_ZOMBIE_REBOOT_FAILS     = 12;
  constexpr uint32_t NET_IDLE_ZOMBIE_MS           = 120000UL;

  // LED blackout operacional: aceso fixo por 60 s apos link estavel, depois apaga
  constexpr uint32_t LED_STABLE_ON_MS             = 60000UL;

  constexpr uint32_t OTA_STALL_TIMEOUT_MS         = 15000UL;
  constexpr uint32_t SOFT_REBOOT_DELAY_MS         = 600UL;
  constexpr uint32_t TASK_WDT_TIMEOUT_MS          = 30000UL;
  constexpr uint32_t SERIAL_BOOT_WAIT_MS          = 1200UL;
  constexpr uint32_t WIFI_INIT_TIMEOUT_MS         = 15000UL;
  constexpr uint32_t WIFI_CONNECT_TIMEOUT_MS      = 20000UL;
  constexpr uint32_t WIFI_BACKOFF_MIN_MS          = 5000UL;
  constexpr uint32_t WIFI_BACKOFF_MAX_MS          = 60000UL;
  constexpr uint32_t WIFI_JITTER_MAX_MS           = 2000UL;
  constexpr uint32_t WIFI_OFFLINE_REBOOT_MS       = 900000UL; // 15 min offline -> reboot limpo RF/LWIP

  constexpr uint32_t CN105_FIRST_TRY_DELAY_MS     = 2000UL;
  constexpr uint32_t CN105_FAST_RETRY_MS          = 8000UL;
  constexpr uint32_t CN105_SLOW_RETRY_MS          = 60000UL;
  constexpr uint8_t  CN105_FAST_RETRY_LIMIT       = 4;
  constexpr uint32_t CN105_IDLE_GAP_MS            = 250UL;
  constexpr uint32_t CN105_POLL_CYCLE_MS          = 4000UL;
  constexpr uint32_t CN105_REPLY_TIMEOUT_MS       = 2000UL;
  constexpr uint32_t CN105_FRAME_BYTE_TO_MS       = 500UL;
  constexpr uint32_t CN105_WATCHDOG_TIMEOUT_MS    = 30000UL;
  constexpr uint8_t  CN105_MAX_WRITE_RETRIES      = 2;
  constexpr uint8_t  CN105_MAX_CONSEC_TIMEOUTS    = 4;
  constexpr uint8_t  CN105_STATUS_POLL_MAX_FAIL   = 3;
  constexpr uint32_t ECHO_LOCK_OK_MS              = 2500UL;

  constexpr int      CN105_BAUDS[3]               = {2400, 2400, 9600};
  constexpr uint8_t  CN105_BAUDS_COUNT            = 3;
}

// ============================================================================
// 3. TIPOS E ESTADO GLOBAL
// ============================================================================
enum class WifiLinkState : uint8_t { CONNECTING = 0, CONNECTED, WAITING_RETRY };
enum class Cn105State    : uint8_t { DISCONNECTED = 0, WAIT_CONNECT_ACK, IDLE, WAIT_WRITE_ACK, WAIT_POLL_REPLY };

struct Cn105WriteReq {
  bool    valid      = false;
  bool    setPower   = false;
  bool    powerOn    = false;
  bool    setMode    = false;
  uint8_t modeCode   = Cn105Proto::MODE_COOL;
  char    modeStr[8] = "COOL";
  bool    setTemp    = false;
  int     tempC      = Config::AC_DEFAULT_TEMP_C;
  bool    setFan     = false;
  uint8_t fanCode    = Cn105Proto::FAN_AUTO;
  char    fanStr[8]  = "AUTO";
  bool    setVane    = false;
  uint8_t vaneCode   = Cn105Proto::VANE_AUTO;
  char    vaneStr[8] = "AUTO";
  uint8_t retries    = 0;
};

struct AcRuntimeState {
  char     power[8]          = "OFF";
  char     mode[8]           = "COOL";
  int      targetTempC       = Config::AC_DEFAULT_TEMP_C;
  char     fan[8]            = "AUTO";
  char     vane[8]           = "AUTO";
  double   lastReportedRoomC = 22.0;
  double   lastRawRoomC      = 22.0;
  uint32_t lastRoomReportMs  = 0;
  bool     hasRealRoomTemp   = false;
  bool     operating         = false;
  uint8_t  compressorFreqHz  = 0;
};

struct Cn105DriverState {
  Cn105State    state               = Cn105State::DISCONNECTED;
  bool          serialStarted       = false;
  bool          hasSettingsPkt      = false;
  bool          useExtendedTemp     = false;
  bool          statusPollSupported = true;
  uint8_t       statusPollFails     = 0;
  uint8_t       baudIndex           = 0;
  uint8_t       attemptCount        = 0;
  int           activeBaud          = 0;

  uint8_t       pollStep            = 0;
  bool          pollCycleActive     = false;
  uint8_t       consecutiveTimeouts = 0;

  uint32_t      lastAttemptMs       = 0;
  uint32_t      lastValidRxMs       = 0;
  uint32_t      nextTxAllowedMs     = 0;
  uint32_t      nextPollCycleMs     = 0;
  uint32_t      replyDeadlineMs     = 0;
  bool          echoLockActive      = false;
  uint32_t      echoLockUntilMs     = 0;
  bool          needPostLockSync    = false;

  uint8_t       rxBuf[24]           = {0};
  uint8_t       rxPos               = 0;
  uint8_t       rxExpectedLen       = 0;
  uint32_t      rxFrameStartMs      = 0;

  Cn105WriteReq activeWrite;
  Cn105WriteReq queuedWrite;

  uint32_t      rxValidCount        = 0;
  uint32_t      txPacketCount       = 0;
  uint32_t      txWriteOkCount      = 0;
  uint32_t      rxChecksumErrors    = 0;
  uint32_t      timeoutErrors       = 0;
};

struct HubPushState {
  char     hubIp[40]          = "";
  uint16_t hubPort            = 0;
  bool     dirty              = false;
  uint32_t dueMs              = 0;
  uint32_t lastPushOkMs       = 0;
  bool     retryPending       = false;
  uint32_t retryNotBeforeMs   = 0;
  uint32_t backoffMs          = Config::PUSH_BACKOFF_MIN_MS;
  uint8_t  consecFails        = 0;
  uint8_t  nextZombieReconnAt = Config::PUSH_ZOMBIE_RECONN_FAILS;
  int      lastErrCode        = 0;
  uint32_t pushOkCount        = 0;
  uint32_t pushFailCount      = 0;
};

static WebServer          server(80);
static Preferences        prefs;
static AcRuntimeState     g_ac;
static Cn105DriverState   g_cn105;
static HubPushState       g_push;

static char               g_hostname[32]        = "mitsubishi-ac";
static volatile bool      g_wifiEvtGotIp        = false;
static volatile bool      g_wifiEvtDisconnected = false;
static WifiLinkState      g_wifiState           = WifiLinkState::CONNECTING;
static uint32_t           g_wifiConnectStartMs  = 0;
static uint32_t           g_wifiBackoffMs       = Config::WIFI_BACKOFF_MIN_MS;
static uint32_t           g_wifiNextRetryMs     = 0;
static uint32_t           g_wifiOfflineSinceMs  = 0;
static uint32_t           g_lastNetOkMs         = 0;
static uint32_t           g_wifiDrops           = 0;
static uint32_t           g_wifiReconn          = 0;

static bool               g_twdtActive          = false;
static bool               g_otaInProgress       = false;
static bool               g_otaSucceeded        = false;
static uint32_t           g_otaLastActivityMs   = 0;
static bool               g_pendingReboot       = false;
static uint32_t           g_pendingRebootAtMs   = 0;
static uint32_t           g_lastLedToggleMs     = 0;
static uint32_t           g_ledStableSinceMs    = 0;
static bool               g_ledBlackoutActive   = false;
static bool               g_ledOn               = false;
static esp_reset_reason_t g_bootResetReason     = ESP_RST_UNKNOWN;

static void enterWifiBackoff(uint32_t nowMs);

// ============================================================================
// 4. UTILITARIOS, MAPEAMENTOS CN105 E WATCHDOG
// ============================================================================
static inline bool timeBefore(uint32_t nowMs, uint32_t deadlineMs) {
  return static_cast<int32_t>(nowMs - deadlineMs) < 0;
}

static inline bool hasWifiLink() {
  return (WiFi.status() == WL_CONNECTED) && (WiFi.localIP() != IPAddress(0, 0, 0, 0));
}

static inline bool isCn105Linked() {
  return g_cn105.state != Cn105State::DISCONNECTED &&
         g_cn105.state != Cn105State::WAIT_CONNECT_ACK;
}

static inline bool isStateSynced() {
  return g_cn105.hasSettingsPkt;
}

static inline void markNetAlive() {
  g_lastNetOkMs             = millis();
  g_push.consecFails        = 0;
  g_push.nextZombieReconnAt = Config::PUSH_ZOMBIE_RECONN_FAILS;
}

static inline void scheduleSoftReboot(uint32_t delayMs = Config::SOFT_REBOOT_DELAY_MS) {
  g_pendingReboot     = true;
  g_pendingRebootAtMs = millis() + delayMs;
}

static inline void resumeCn105AfterOtaAbort() {
  g_otaSucceeded        = false;
  g_otaInProgress       = false;
  g_cn105.lastValidRxMs = millis();
}

static inline uint8_t activePollCount() {
  return g_cn105.statusPollSupported ? Cn105Proto::POLL_COUNT : 2;
}

static inline void copyStr(char *dst, size_t dstSize, const char *src) {
  if (dstSize == 0) return;
  if (src == nullptr) { dst[0] = '\0'; return; }
  strncpy(dst, src, dstSize - 1);
  dst[dstSize - 1] = '\0';
}

static inline int clampTemp(int t) {
  if (t < Config::AC_MIN_C) return Config::AC_MIN_C;
  if (t > Config::AC_MAX_C) return Config::AC_MAX_C;
  return t;
}

static inline void setStatusLed(bool on) {
  g_ledOn = on;
  digitalWrite(Hardware::PIN_STATUS_LED, on ? LOW : HIGH);
}

static void initTaskWatchdog() {
  esp_task_wdt_config_t cfg = {};
  cfg.timeout_ms     = Config::TASK_WDT_TIMEOUT_MS;
  cfg.idle_core_mask = 0;
  cfg.trigger_panic  = true;

  esp_err_t err = esp_task_wdt_reconfigure(&cfg);
  if (err == ESP_ERR_INVALID_STATE) err = esp_task_wdt_init(&cfg);
  if (err != ESP_OK) return;

  TaskHandle_t selfTask = xTaskGetCurrentTaskHandle();
  if (esp_task_wdt_status(selfTask) != ESP_OK) {
    if (esp_task_wdt_add(selfTask) != ESP_OK) return;
  }
  g_twdtActive = true;
}

static inline void feedTaskWatchdog() {
  if (g_twdtActive) esp_task_wdt_reset();
}

static void applyWifiRadioPolicy() {
  WiFi.setSleep(false);
  esp_wifi_set_ps(WIFI_PS_NONE);
  WiFi.setTxPower(Config::WIFI_TX_POWER);
}

static void scheduleHubPush(uint32_t delayMs = Config::PUSH_DEBOUNCE_MS) {
  if (g_push.hubIp[0] == '\0' || g_push.hubPort == 0) return;
  uint32_t targetMs = millis() + delayMs;
  if (!g_push.dirty || timeBefore(targetMs, g_push.dueMs)) {
    g_push.dueMs = targetMs;
  }
  g_push.dirty = true;
}

static const char *modeCodeToStr(uint8_t c) {
  switch (c) {
    case Cn105Proto::MODE_HEAT: return "HEAT";
    case Cn105Proto::MODE_DRY:  return "DRY";
    case Cn105Proto::MODE_COOL: return "COOL";
    case Cn105Proto::MODE_FAN:  return "FAN";
    case Cn105Proto::MODE_AUTO: return "AUTO";
    default:                    return "COOL";
  }
}

static bool parseModeStr(const char *s, uint8_t &codeOut, const char *&canonOut) {
  if (s == nullptr) return false;
  if (strcasecmp(s, "HEAT") == 0)                                     { codeOut = Cn105Proto::MODE_HEAT; canonOut = "HEAT"; return true; }
  if (strcasecmp(s, "DRY") == 0 || strcasecmp(s, "DRYAIR") == 0)      { codeOut = Cn105Proto::MODE_DRY;  canonOut = "DRY";  return true; }
  if (strcasecmp(s, "COOL") == 0)                                     { codeOut = Cn105Proto::MODE_COOL; canonOut = "COOL"; return true; }
  if (strcasecmp(s, "FAN") == 0 || strcasecmp(s, "WIND") == 0 ||
      strcasecmp(s, "FANONLY") == 0)                                  { codeOut = Cn105Proto::MODE_FAN;  canonOut = "FAN";  return true; }
  if (strcasecmp(s, "AUTO") == 0)                                     { codeOut = Cn105Proto::MODE_AUTO; canonOut = "AUTO"; return true; }
  return false;
}

static const char *fanCodeToStr(uint8_t c) {
  switch (c) {
    case Cn105Proto::FAN_AUTO:  return "AUTO";
    case Cn105Proto::FAN_QUIET: return "QUIET";
    case Cn105Proto::FAN_1:     return "1";
    case Cn105Proto::FAN_2:     return "2";
    case Cn105Proto::FAN_3:     return "3";
    case Cn105Proto::FAN_4:     return "4";
    default:                    return "AUTO";
  }
}

static bool parseFanStr(const char *s, uint8_t &codeOut, const char *&canonOut) {
  if (s == nullptr) return false;
  if (strcasecmp(s, "AUTO") == 0)                                     { codeOut = Cn105Proto::FAN_AUTO;  canonOut = "AUTO";  return true; }
  if (strcasecmp(s, "QUIET") == 0 || strcasecmp(s, "SLEEP") == 0)     { codeOut = Cn105Proto::FAN_QUIET; canonOut = "QUIET"; return true; }
  if (strcmp(s, "1") == 0 || strcasecmp(s, "LOW") == 0)               { codeOut = Cn105Proto::FAN_1;     canonOut = "1";     return true; }
  if (strcmp(s, "2") == 0 || strcasecmp(s, "MEDIUM") == 0)            { codeOut = Cn105Proto::FAN_2;     canonOut = "2";     return true; }
  if (strcmp(s, "3") == 0 || strcasecmp(s, "HIGH") == 0)              { codeOut = Cn105Proto::FAN_3;     canonOut = "3";     return true; }
  if (strcmp(s, "4") == 0 || strcasecmp(s, "TURBO") == 0)             { codeOut = Cn105Proto::FAN_4;     canonOut = "4";     return true; }
  return false;
}

static const char *vaneCodeToStr(uint8_t c) {
  switch (c) {
    case Cn105Proto::VANE_AUTO:  return "AUTO";
    case Cn105Proto::VANE_1:     return "1";
    case Cn105Proto::VANE_2:     return "2";
    case Cn105Proto::VANE_3:     return "3";
    case Cn105Proto::VANE_4:     return "4";
    case Cn105Proto::VANE_5:     return "5";
    case Cn105Proto::VANE_SWING: return "SWING";
    default:                     return "AUTO";
  }
}

static bool parseVaneStr(const char *s, uint8_t &codeOut, const char *&canonOut) {
  if (s == nullptr) return false;
  if (strcasecmp(s, "AUTO") == 0)  { codeOut = Cn105Proto::VANE_AUTO;  canonOut = "AUTO";  return true; }
  if (strcmp(s, "1") == 0)         { codeOut = Cn105Proto::VANE_1;     canonOut = "1";     return true; }
  if (strcmp(s, "2") == 0)         { codeOut = Cn105Proto::VANE_2;     canonOut = "2";     return true; }
  if (strcmp(s, "3") == 0)         { codeOut = Cn105Proto::VANE_3;     canonOut = "3";     return true; }
  if (strcmp(s, "4") == 0)         { codeOut = Cn105Proto::VANE_4;     canonOut = "4";     return true; }
  if (strcmp(s, "5") == 0)         { codeOut = Cn105Proto::VANE_5;     canonOut = "5";     return true; }
  if (strcasecmp(s, "SWING") == 0) { codeOut = Cn105Proto::VANE_SWING; canonOut = "SWING"; return true; }
  return false;
}

static bool parseTempStr(const char *s, int &tempOut) {
  if (s == nullptr || *s == '\0') return false;
  char *endPtr = nullptr;
  float val = strtof(s, &endPtr);
  if (endPtr == s || !isfinite(val) || val < 10.0f || val > 35.0f) return false;
  tempOut = clampTemp(static_cast<int>(lround(val)));
  return true;
}

static size_t buildStateJson(char *buf, size_t bufSize) {
  int n = snprintf(
      buf, bufSize,
      "{\"host\":\"%s\",\"power\":\"%s\",\"mode\":\"%s\",\"temp\":%d,\"room\":%.1f,"
      "\"fan\":\"%s\",\"vane\":\"%s\",\"operating\":%s,\"freq\":%u,"
      "\"cn105\":%s,\"synced\":%s,\"has_room\":%s,\"rssi\":%d,\"uptime\":%lu,"
      "\"rst\":%d,\"wdrop\":%lu,\"pfail\":%lu,\"perr\":%d,\"heap\":%lu,\"cto\":%lu,\"crc\":%lu,\"fw\":\"%s\"}",
      g_hostname,
      g_ac.power,
      g_ac.mode,
      g_ac.targetTempC,
      g_ac.lastReportedRoomC,
      g_ac.fan,
      g_ac.vane,
      g_ac.operating ? "true" : "false",
      static_cast<unsigned>(g_ac.compressorFreqHz),
      isCn105Linked() ? "true" : "false",
      isStateSynced() ? "true" : "false",
      g_ac.hasRealRoomTemp ? "true" : "false",
      hasWifiLink() ? WiFi.RSSI() : 0,
      static_cast<unsigned long>(millis() / 1000UL),
      static_cast<int>(g_bootResetReason),
      static_cast<unsigned long>(g_wifiDrops),
      static_cast<unsigned long>(g_push.pushFailCount),
      g_push.lastErrCode,
      static_cast<unsigned long>(ESP.getFreeHeap()),
      static_cast<unsigned long>(g_cn105.timeoutErrors),
      static_cast<unsigned long>(g_cn105.rxChecksumErrors),
      FW_VERSION);
  if (n < 0) return 0;
  return (static_cast<size_t>(n) >= bufSize) ? (bufSize - 1) : static_cast<size_t>(n);
}

// ============================================================================
// 5. PERSISTENCIA NVS DO HUB (SO ESCREVE QUANDO IP/PORTA MUDAM)
// ============================================================================
static void loadHubCallbackFromNvs() {
  if (!prefs.begin("st_hub", true)) return;
  String ip = prefs.getString("ip", "");
  uint16_t port = prefs.getUShort("port", 0);
  prefs.end();

  IPAddress checkIp;
  if (ip.length() > 0 && ip.length() < sizeof(g_push.hubIp) && checkIp.fromString(ip) && port > 0) {
    copyStr(g_push.hubIp, sizeof(g_push.hubIp), ip.c_str());
    g_push.hubPort = port;
    LOG_INFO("Hub SmartThings carregado da NVS: %s:%u", g_push.hubIp, static_cast<unsigned>(g_push.hubPort));
  }
}

static void saveHubCallback(const char *ip, uint16_t port) {
  bool changed = (strcmp(g_push.hubIp, ip) != 0) || (g_push.hubPort != port);
  copyStr(g_push.hubIp, sizeof(g_push.hubIp), ip);
  g_push.hubPort          = port;
  g_push.backoffMs        = Config::PUSH_BACKOFF_MIN_MS;
  g_push.retryPending     = false;
  g_push.retryNotBeforeMs = 0;
  g_push.dirty            = false;
  g_push.lastPushOkMs     = millis();

  if (changed && prefs.begin("st_hub", false)) {
    prefs.putString("ip", g_push.hubIp);
    prefs.putUShort("port", g_push.hubPort);
    prefs.end();
    LOG_INFO("Hub SmartThings atualizado na NVS: %s:%u", g_push.hubIp, static_cast<unsigned>(g_push.hubPort));
  }
}

// ============================================================================
// 6. DRIVER CN105 NATIVO NAO-BLOQUEANTE (2400 BPS 8E1)
// ============================================================================
static uint8_t cn105Checksum(const uint8_t *buf, size_t len) {
  uint8_t sum = 0;
  for (size_t i = 0; i < len; ++i) sum = static_cast<uint8_t>(sum + buf[i]);
  return static_cast<uint8_t>(0xFCU - sum);
}

static void cn105LogHex(const char *tag, const uint8_t *buf, size_t len) {
#if DEBUG_LOGS
  Serial.printf("[DEBUG] CN105 %s (%u B):", tag, static_cast<unsigned>(len));
  for (size_t i = 0; i < len; ++i) Serial.printf(" %02X", buf[i]);
  Serial.println();
#else
  (void)tag; (void)buf; (void)len;
#endif
}

static void parkUartPinsSafe() {
  if (g_cn105.serialStarted) {
    Serial1.end();
    g_cn105.serialStarted = false;
  }
  pinMode(Hardware::PIN_CN105_RX, INPUT_PULLUP);
  pinMode(Hardware::PIN_CN105_TX, OUTPUT);
  digitalWrite(Hardware::PIN_CN105_TX, HIGH);
}

static void cn105WriteRaw(const uint8_t *pkt, size_t len) {
  cn105LogHex("TX", pkt, len);
  Serial1.write(pkt, len);
  g_cn105.txPacketCount++;
}

static void cn105SendConnect() {
  static constexpr uint8_t PKT[8] = {0xFC, 0x5A, 0x01, 0x30, 0x02, 0xCA, 0x01, 0xA8};
  cn105WriteRaw(PKT, sizeof(PKT));
}

static void cn105SendGet(uint8_t subtype) {
  uint8_t pkt[22] = {0};
  pkt[0]  = Cn105Proto::START_BYTE;
  pkt[1]  = Cn105Proto::PKT_GET_REQ;
  pkt[2]  = Cn105Proto::HEADER_BYTE_2;
  pkt[3]  = Cn105Proto::HEADER_BYTE_3;
  pkt[4]  = Cn105Proto::MAX_DATA_LEN;
  pkt[5]  = subtype;
  pkt[21] = cn105Checksum(pkt, 21);
  cn105WriteRaw(pkt, sizeof(pkt));
}

static void cn105SendSet(const Cn105WriteReq &req) {
  uint8_t pkt[22] = {0};
  pkt[0] = Cn105Proto::START_BYTE;
  pkt[1] = Cn105Proto::PKT_SET_REQ;
  pkt[2] = Cn105Proto::HEADER_BYTE_2;
  pkt[3] = Cn105Proto::HEADER_BYTE_3;
  pkt[4] = Cn105Proto::MAX_DATA_LEN;
  pkt[5] = Cn105Proto::SUB_SET_SETTINGS;

  uint8_t mask = 0;
  if (req.setPower) {
    mask  |= Cn105Proto::CTRL_POWER;
    pkt[8] = req.powerOn ? 0x01 : 0x00;
  }
  if (req.setMode) {
    mask  |= Cn105Proto::CTRL_MODE;
    pkt[9] = req.modeCode;
  }
  if (req.setTemp) {
    mask |= Cn105Proto::CTRL_TEMP;
    int t = clampTemp(req.tempC);
    if (g_cn105.useExtendedTemp) {
      pkt[19] = static_cast<uint8_t>(t * 2 + 128);
    } else {
      pkt[10] = static_cast<uint8_t>(31 - t);
    }
  }
  if (req.setFan) {
    mask   |= Cn105Proto::CTRL_FAN;
    pkt[11] = req.fanCode;
  }
  if (req.setVane) {
    mask   |= Cn105Proto::CTRL_VANE;
    pkt[12] = req.vaneCode;
  }

  pkt[6]  = mask;
  pkt[7]  = 0x00;  // WideVane nao alterado (manual no MSZ-GC)
  pkt[21] = cn105Checksum(pkt, 21);
  cn105WriteRaw(pkt, sizeof(pkt));
}

static void resetCn105Link(uint32_t nowMs, const char *reason) {
  LOG_WARN("CN105 %s. Reinicializando Serial1...", reason);
  parkUartPinsSafe();
  bool wasLinked              = isCn105Linked();
  g_cn105.state               = Cn105State::DISCONNECTED;
  g_cn105.hasSettingsPkt      = false;
  g_cn105.pollCycleActive     = false;
  g_cn105.pollStep            = 0;
  g_cn105.consecutiveTimeouts = 0;
  g_cn105.statusPollSupported = true;
  g_cn105.statusPollFails     = 0;
  g_cn105.rxPos               = 0;
  g_cn105.rxExpectedLen       = 0;
  g_cn105.activeWrite.valid   = false;
  g_cn105.queuedWrite.valid   = false;
  g_cn105.echoLockActive      = false;
  g_cn105.needPostLockSync    = false;
  g_cn105.activeBaud          = 0;
  g_cn105.attemptCount        = 0;
  g_cn105.baudIndex           = (g_cn105.baudIndex + 1) % Config::CN105_BAUDS_COUNT;
  g_cn105.lastAttemptMs       = nowMs;
  if (wasLinked) scheduleHubPush();
}

static void handleRoomTempUpdate(float roomTempC, uint32_t nowMs) {
  if (roomTempC < Config::VALID_ROOM_TEMP_MIN_C || roomTempC > Config::VALID_ROOM_TEMP_MAX_C) return;

  double rawRoom    = static_cast<double>(roomTempC);
  g_ac.lastRawRoomC = rawRoom;

  if (g_ac.hasRealRoomTemp) {
    double delta = fabs(rawRoom - g_ac.lastReportedRoomC);
    if (delta < Config::ROOM_HYSTERESIS_C) return;
    bool elapsed = (nowMs - g_ac.lastRoomReportMs) >= Config::ROOM_MIN_REPORT_MS;
    if (!elapsed && delta < Config::ROOM_FAST_JUMP_C) return;
  }

  double rounded = round(rawRoom * 2.0) / 2.0;
  if (g_ac.hasRealRoomTemp && fabs(rounded - g_ac.lastReportedRoomC) < 0.25) return;

  g_ac.hasRealRoomTemp   = true;
  g_ac.lastReportedRoomC = rounded;
  g_ac.lastRoomReportMs  = nowMs;
  LOG_INFO("CN105 RoomTemp=%.1f C (raw %.1f C)", rounded, rawRoom);
  scheduleHubPush();
}

static void cn105ProcessGetResponse(const uint8_t *data, uint8_t dataLen, uint32_t nowMs) {
  if (dataLen < 12) return;

  if (data[0] == Cn105Proto::SUB_GET_SETTINGS) {
    const char *newPower = (data[3] != 0x00) ? "ON" : "OFF";
    uint8_t rawMode      = data[4];
    if (rawMode > Cn105Proto::MODE_AUTO) rawMode = static_cast<uint8_t>(rawMode - 0x08);
    const char *newMode  = modeCodeToStr(rawMode);

    float rawTempC;
    if (data[11] >= 0x94 && data[11] <= 0xC0) {
      g_cn105.useExtendedTemp = true;
      rawTempC = static_cast<float>(static_cast<int>(data[11]) - 128) / 2.0f;
    } else {
      g_cn105.useExtendedTemp = false;
      rawTempC = static_cast<float>(31 - static_cast<int>(data[5] & 0x0F));
    }

    const char *newFan  = fanCodeToStr(data[6]);
    const char *newVane = vaneCodeToStr(data[7]);

    bool firstSettings     = !g_cn105.hasSettingsPkt;
    g_cn105.hasSettingsPkt = true;

    if (g_cn105.echoLockActive && !timeBefore(nowMs, g_cn105.echoLockUntilMs)) {
      g_cn105.echoLockActive = false;
    }

    bool writeBusy = g_cn105.activeWrite.valid || g_cn105.queuedWrite.valid;
    if (!writeBusy && (firstSettings || !g_cn105.echoLockActive)) {
      int newTempC = g_ac.targetTempC;
      if (strcmp(newMode, "FAN") != 0 &&
          rawTempC >= Config::VALID_AC_TEMP_MIN_C &&
          rawTempC <= Config::VALID_AC_TEMP_MAX_C) {
        newTempC = clampTemp(static_cast<int>(lround(rawTempC)));
      }

      bool changed = firstSettings ||
                     (strcmp(g_ac.power, newPower) != 0) ||
                     (strcmp(g_ac.mode, newMode) != 0) ||
                     (g_ac.targetTempC != newTempC) ||
                     (strcmp(g_ac.fan, newFan) != 0) ||
                     (strcmp(g_ac.vane, newVane) != 0);

      copyStr(g_ac.power, sizeof(g_ac.power), newPower);
      copyStr(g_ac.mode,  sizeof(g_ac.mode),  newMode);
      g_ac.targetTempC = newTempC;
      copyStr(g_ac.fan,   sizeof(g_ac.fan),   newFan);
      copyStr(g_ac.vane,  sizeof(g_ac.vane),  newVane);

      if (changed) {
        LOG_INFO("CN105->Hub | Pwr=%s Mode=%s Temp=%d C Fan=%s Vane=%s",
                 g_ac.power, g_ac.mode, g_ac.targetTempC, g_ac.fan, g_ac.vane);
        scheduleHubPush();
      }
    }
  } else if (data[0] == Cn105Proto::SUB_GET_ROOM_TEMP) {
    float roomC = -100.0f;
    if (data[6] >= 0x8A && data[6] <= 0xDA) {
      roomC = static_cast<float>(static_cast<int>(data[6]) - 128) / 2.0f;
    } else if (data[3] <= 31) {
      roomC = static_cast<float>(data[3]) + 10.0f;
    }
    handleRoomTempUpdate(roomC, nowMs);
  } else if (data[0] == Cn105Proto::SUB_GET_STATUS) {
    g_cn105.statusPollFails = 0;
    g_ac.compressorFreqHz   = data[3];
    g_ac.operating          = (data[4] != 0x00);
  }
}

static bool cn105PollRxFrame(uint32_t nowMs, uint8_t &outType, uint8_t &outDataLen) {
  if (g_cn105.rxPos > 0 && (nowMs - g_cn105.rxFrameStartMs > Config::CN105_FRAME_BYTE_TO_MS)) {
    g_cn105.rxPos         = 0;
    g_cn105.rxExpectedLen = 0;
  }

  while (Serial1.available() > 0) {
    uint8_t b = static_cast<uint8_t>(Serial1.read());
    if (g_cn105.rxPos == 0) {
      if (b == Cn105Proto::START_BYTE) {
        g_cn105.rxBuf[0]       = b;
        g_cn105.rxPos          = 1;
        g_cn105.rxFrameStartMs = nowMs;
      }
    } else if (g_cn105.rxPos == 1) {
      if (b == Cn105Proto::START_BYTE) {
        g_cn105.rxBuf[0]       = b;
        g_cn105.rxFrameStartMs = nowMs;
      } else {
        g_cn105.rxBuf[1] = b;
        g_cn105.rxPos    = 2;
      }
    } else if (g_cn105.rxPos == 2) {
      if (b == Cn105Proto::HEADER_BYTE_2) {
        g_cn105.rxBuf[2] = b;
        g_cn105.rxPos    = 3;
      } else if (b == Cn105Proto::START_BYTE) {
        g_cn105.rxBuf[0]       = b;
        g_cn105.rxPos          = 1;
        g_cn105.rxFrameStartMs = nowMs;
      } else {
        g_cn105.rxPos = 0;
      }
    } else if (g_cn105.rxPos == 3) {
      if (b == Cn105Proto::HEADER_BYTE_3) {
        g_cn105.rxBuf[3] = b;
        g_cn105.rxPos    = 4;
      } else if (b == Cn105Proto::START_BYTE) {
        g_cn105.rxBuf[0]       = b;
        g_cn105.rxPos          = 1;
        g_cn105.rxFrameStartMs = nowMs;
      } else {
        g_cn105.rxPos = 0;
      }
    } else if (g_cn105.rxPos == 4) {
      if (b <= Cn105Proto::MAX_DATA_LEN) {
        g_cn105.rxBuf[4]      = b;
        g_cn105.rxExpectedLen = static_cast<uint8_t>(b + 6);
        g_cn105.rxPos         = 5;
      } else {
        g_cn105.rxPos         = 0;
        g_cn105.rxExpectedLen = 0;
      }
    } else {
      g_cn105.rxBuf[g_cn105.rxPos++] = b;
      if (g_cn105.rxPos >= g_cn105.rxExpectedLen) {
        uint8_t totalLen      = g_cn105.rxExpectedLen;
        uint8_t calcCrc       = cn105Checksum(g_cn105.rxBuf, totalLen - 1);
        uint8_t recvCrc       = g_cn105.rxBuf[totalLen - 1];
        g_cn105.rxPos         = 0;
        g_cn105.rxExpectedLen = 0;

        if (calcCrc == recvCrc) {
          g_cn105.rxValidCount++;
          g_cn105.lastValidRxMs = nowMs;
          cn105LogHex("RX", g_cn105.rxBuf, totalLen);
          outType    = g_cn105.rxBuf[1];
          outDataLen = g_cn105.rxBuf[4];
          return true;
        }
        g_cn105.rxChecksumErrors++;
      }
    }
  }
  return false;
}

static void handleCn105StateMachine() {
  if (g_otaInProgress || g_pendingReboot) return;
  uint32_t nowMs = millis();

  if (g_cn105.state == Cn105State::DISCONNECTED) {
    uint32_t waitMs = Config::CN105_FIRST_TRY_DELAY_MS;
    if (g_cn105.attemptCount > 0) {
      waitMs = (g_cn105.attemptCount < Config::CN105_FAST_RETRY_LIMIT)
                   ? Config::CN105_FAST_RETRY_MS
                   : Config::CN105_SLOW_RETRY_MS;
    }
    if (nowMs - g_cn105.lastAttemptMs < waitMs) return;

    g_cn105.lastAttemptMs = nowMs;
    if (g_cn105.attemptCount < 255) g_cn105.attemptCount++;

    int baud = Config::CN105_BAUDS[g_cn105.baudIndex];
    LOG_INFO("CN105 handshake em %d bps (8E1, RX=D7/17 TX=D6/16)...", baud);

    if (g_cn105.serialStarted) parkUartPinsSafe();
    Serial1.begin(baud, SERIAL_8E1, Hardware::PIN_CN105_RX, Hardware::PIN_CN105_TX);
    while (Serial1.available() > 0) Serial1.read();

    g_cn105.serialStarted   = true;
    g_cn105.activeBaud      = baud;
    g_cn105.rxPos           = 0;
    g_cn105.rxExpectedLen   = 0;
    cn105SendConnect();
    g_cn105.replyDeadlineMs = nowMs + Config::CN105_REPLY_TIMEOUT_MS;
    g_cn105.state           = Cn105State::WAIT_CONNECT_ACK;
    return;
  }

  uint8_t rxType = 0, rxDataLen = 0;
  while (cn105PollRxFrame(nowMs, rxType, rxDataLen)) {
    if (g_cn105.state == Cn105State::WAIT_CONNECT_ACK && rxType == Cn105Proto::PKT_CONNECT_ACK) {
      g_cn105.state               = Cn105State::IDLE;
      g_cn105.attemptCount        = 0;
      g_cn105.consecutiveTimeouts = 0;
      g_cn105.statusPollSupported = true;
      g_cn105.statusPollFails     = 0;
      g_cn105.hasSettingsPkt      = false;
      g_cn105.pollStep            = 0;
      g_cn105.pollCycleActive     = true;
      g_cn105.nextTxAllowedMs     = nowMs + Config::CN105_IDLE_GAP_MS;
      g_cn105.nextPollCycleMs     = nowMs + Config::CN105_IDLE_GAP_MS;
      LOG_INFO("CN105 conectado em %d bps (ACK 0x7A)!", g_cn105.activeBaud);
    } else if (g_cn105.state == Cn105State::WAIT_WRITE_ACK && rxType == Cn105Proto::PKT_SET_ACK) {
      g_cn105.consecutiveTimeouts = 0;
      g_cn105.txWriteOkCount++;

      if (g_cn105.activeWrite.setPower) copyStr(g_ac.power, sizeof(g_ac.power), g_cn105.activeWrite.powerOn ? "ON" : "OFF");
      if (g_cn105.activeWrite.setMode)  copyStr(g_ac.mode,  sizeof(g_ac.mode),  g_cn105.activeWrite.modeStr);
      if (g_cn105.activeWrite.setTemp)  g_ac.targetTempC = g_cn105.activeWrite.tempC;
      if (g_cn105.activeWrite.setFan)   copyStr(g_ac.fan,   sizeof(g_ac.fan),   g_cn105.activeWrite.fanStr);
      if (g_cn105.activeWrite.setVane)  copyStr(g_ac.vane,  sizeof(g_ac.vane),  g_cn105.activeWrite.vaneStr);

      LOG_INFO("Hub->CN105 OK | Pwr=%s Mode=%s Temp=%d C Fan=%s Vane=%s",
               g_ac.power, g_ac.mode, g_ac.targetTempC, g_ac.fan, g_ac.vane);

      g_cn105.activeWrite.valid = false;
      g_cn105.echoLockUntilMs   = nowMs + Config::ECHO_LOCK_OK_MS;
      g_cn105.echoLockActive    = true;
      g_cn105.needPostLockSync  = true;
      g_cn105.nextTxAllowedMs   = nowMs + Config::CN105_IDLE_GAP_MS;
      g_cn105.state             = Cn105State::IDLE;
      scheduleHubPush();
    } else if (rxType == Cn105Proto::PKT_GET_RESP) {
      cn105ProcessGetResponse(&g_cn105.rxBuf[5], rxDataLen, nowMs);
      if (g_cn105.state == Cn105State::WAIT_POLL_REPLY) {
        g_cn105.consecutiveTimeouts = 0;
        g_cn105.nextTxAllowedMs     = nowMs + Config::CN105_IDLE_GAP_MS;
        g_cn105.pollStep++;
        if (g_cn105.pollStep >= activePollCount()) {
          g_cn105.pollStep        = 0;
          g_cn105.pollCycleActive = false;
          g_cn105.nextPollCycleMs = nowMs + Config::CN105_POLL_CYCLE_MS;
        }
        g_cn105.state = Cn105State::IDLE;
      }
    }
  }

  if (g_cn105.state == Cn105State::WAIT_CONNECT_ACK) {
    if (!timeBefore(nowMs, g_cn105.replyDeadlineMs)) {
      g_cn105.timeoutErrors++;
      parkUartPinsSafe();
      g_cn105.state      = Cn105State::DISCONNECTED;
      g_cn105.activeBaud = 0;
      g_cn105.baudIndex  = (g_cn105.baudIndex + 1) % Config::CN105_BAUDS_COUNT;
    }
    return;
  }

  if (g_cn105.state == Cn105State::WAIT_WRITE_ACK) {
    if (!timeBefore(nowMs, g_cn105.replyDeadlineMs)) {
      g_cn105.timeoutErrors++;
      g_cn105.consecutiveTimeouts++;
      if (g_cn105.activeWrite.retries < Config::CN105_MAX_WRITE_RETRIES) {
        g_cn105.activeWrite.retries++;
        cn105SendSet(g_cn105.activeWrite);
        g_cn105.replyDeadlineMs = nowMs + Config::CN105_REPLY_TIMEOUT_MS;
      } else {
        LOG_WARN("CN105 escrita falhou apos retries; revertendo estado no Hub.");
        g_cn105.activeWrite.valid = false;
        g_cn105.state             = Cn105State::IDLE;
        g_cn105.nextTxAllowedMs   = nowMs + Config::CN105_IDLE_GAP_MS;
        g_cn105.pollStep          = 0;
        g_cn105.pollCycleActive   = true;
        scheduleHubPush();
      }
      if (g_cn105.consecutiveTimeouts >= Config::CN105_MAX_CONSEC_TIMEOUTS) {
        resetCn105Link(nowMs, "timeouts consecutivos na escrita");
      }
    }
    return;
  }

  if (g_cn105.state == Cn105State::WAIT_POLL_REPLY) {
    if (!timeBefore(nowMs, g_cn105.replyDeadlineMs)) {
      g_cn105.timeoutErrors++;
      uint8_t timedOutSubtype = Cn105Proto::POLL_SUBTYPES[g_cn105.pollStep];

      // Auto-desativa subtipo 0x06 se a placa nao responder enquanto 0x02/0x03 funcionam
      if (timedOutSubtype == Cn105Proto::SUB_GET_STATUS && g_cn105.hasSettingsPkt) {
        g_cn105.statusPollFails++;
        if (g_cn105.statusPollFails >= Config::CN105_STATUS_POLL_MAX_FAIL) {
          g_cn105.statusPollSupported = false;
          LOG_INFO("CN105: subtipo 0x06 sem resposta; desativado automaticamente.");
        }
      } else {
        g_cn105.consecutiveTimeouts++;
      }

      if (g_cn105.consecutiveTimeouts >= Config::CN105_MAX_CONSEC_TIMEOUTS) {
        resetCn105Link(nowMs, "timeouts consecutivos no polling");
        return;
      }
      g_cn105.pollStep = static_cast<uint8_t>((g_cn105.pollStep + 1) % activePollCount());
      if (g_cn105.pollStep == 0) {
        g_cn105.pollCycleActive = false;
        g_cn105.nextPollCycleMs = nowMs + Config::CN105_POLL_CYCLE_MS;
      }
      g_cn105.nextTxAllowedMs = nowMs + Config::CN105_IDLE_GAP_MS;
      g_cn105.state           = Cn105State::IDLE;
    }
    return;
  }

  if (nowMs - g_cn105.lastValidRxMs > Config::CN105_WATCHDOG_TIMEOUT_MS) {
    resetCn105Link(nowMs, "watchdog >30 s sem RX");
    return;
  }

  if (g_cn105.echoLockActive && !timeBefore(nowMs, g_cn105.echoLockUntilMs)) {
    g_cn105.echoLockActive = false;
  }

  if (g_cn105.needPostLockSync && !g_cn105.queuedWrite.valid && !g_cn105.echoLockActive) {
    g_cn105.needPostLockSync = false;
    g_cn105.pollStep         = 0;
    g_cn105.pollCycleActive  = true;
  }

  if (timeBefore(nowMs, g_cn105.nextTxAllowedMs)) return;

  if (g_cn105.queuedWrite.valid && g_cn105.hasSettingsPkt) {
    g_cn105.activeWrite         = g_cn105.queuedWrite;
    g_cn105.activeWrite.retries = 0;
    g_cn105.queuedWrite.valid   = false;
    cn105SendSet(g_cn105.activeWrite);
    g_cn105.replyDeadlineMs     = nowMs + Config::CN105_REPLY_TIMEOUT_MS;
    g_cn105.state               = Cn105State::WAIT_WRITE_ACK;
    return;
  }

  if (!g_cn105.pollCycleActive && !timeBefore(nowMs, g_cn105.nextPollCycleMs)) {
    g_cn105.pollCycleActive = true;
    g_cn105.pollStep        = 0;
  }

  if (g_cn105.pollCycleActive) {
    cn105SendGet(Cn105Proto::POLL_SUBTYPES[g_cn105.pollStep]);
    g_cn105.replyDeadlineMs = nowMs + Config::CN105_REPLY_TIMEOUT_MS;
    g_cn105.state           = Cn105State::WAIT_POLL_REPLY;
  }
}

// ============================================================================
// 7. SERVIDOR HTTP LOCAL (API + PUSH AO HUB + WEB OTA + REBOOT REMOTO)
// ============================================================================
static void sendHttpResp(int code, const char *contentType, const char *body) {
  server.sendHeader("Connection", "close");
  server.send(code, contentType, body);
}

static void handleHttpNotFound() {
  sendHttpResp(404, "text/plain", "Not Found");
}

// Header (e nao query string) p/ o token nao aparecer em logs de URL
static bool checkApiToken() {
  if (server.header("X-Api-Token") == API_TOKEN) return true;
  sendHttpResp(401, "application/json", "{\"error\":\"invalid token\"}");
  return false;
}

static bool checkOtaAuth() {
  if (server.authenticate(OTA_USER, OTA_PASS)) return true;
  server.requestAuthentication();
  return false;
}

static void handleHttpState() {
  markNetAlive();
  char json[Config::JSON_BUF_SIZE];
  buildStateJson(json, sizeof(json));
  sendHttpResp(200, "application/json", json);
}

static void handleHttpSubscribe() {
  markNetAlive();
  if (!checkApiToken()) return;
  if (!server.hasArg("ip") || !server.hasArg("port")) {
    sendHttpResp(400, "application/json", "{\"error\":\"missing ip or port\"}");
    return;
  }
  String ipStr = server.arg("ip");
  int portInt  = server.arg("port").toInt();
  IPAddress parsedIp;
  if (!parsedIp.fromString(ipStr) || ipStr.length() >= sizeof(g_push.hubIp) || portInt <= 0 || portInt > 65535) {
    sendHttpResp(400, "application/json", "{\"error\":\"invalid ip or port\"}");
    return;
  }
  saveHubCallback(ipStr.c_str(), static_cast<uint16_t>(portInt));
  char json[Config::JSON_BUF_SIZE];
  buildStateJson(json, sizeof(json));
  sendHttpResp(200, "application/json", json);
}

static void handleHttpCmd() {
  markNetAlive();
  if (!checkApiToken()) return;
  if (!isCn105Linked() || !isStateSynced()) {
    sendHttpResp(503, "application/json", "{\"error\":\"cn105 syncing\"}");
    return;
  }

  // Staging atomico: parametros invalidos nunca corrompem um comando ja enfileirado
  Cn105WriteReq nextQ = g_cn105.queuedWrite.valid ? g_cn105.queuedWrite : Cn105WriteReq{};

  bool anyArg            = false;
  bool reqHasPower       = server.hasArg("power");
  bool reqHasMode        = server.hasArg("mode");
  bool explicitModeValid = false;
  bool reqPowerOn        = true;

  if (reqHasPower) {
    String p      = server.arg("power");
    reqPowerOn    = (p.equalsIgnoreCase("ON") || p == "1" || p.equalsIgnoreCase("true"));
    nextQ.setPower = true;
    nextQ.powerOn  = reqPowerOn;
    if (!reqPowerOn) {
      nextQ.setMode = false;
      nextQ.setTemp = false;
      nextQ.setFan  = false;
      nextQ.setVane = false;
    }
    anyArg = true;
  } else if (nextQ.valid && nextQ.setPower && !nextQ.powerOn) {
    // Evita mesclar ajuste novo (fan/vane/mode/temp) sobre um power=OFF ainda nao enviado
    nextQ.setPower = false;
  }

  if (reqHasMode && reqPowerOn) {
    uint8_t mCode = 0;
    const char *mCanon = nullptr;
    if (parseModeStr(server.arg("mode").c_str(), mCode, mCanon)) {
      nextQ.setMode     = true;
      nextQ.modeCode    = mCode;
      explicitModeValid = true;
      copyStr(nextQ.modeStr, sizeof(nextQ.modeStr), mCanon);
      if (mCode == Cn105Proto::MODE_FAN || mCode == Cn105Proto::MODE_DRY) {
        nextQ.setTemp = false;
      }
      if (!reqHasPower) { nextQ.setPower = true; nextQ.powerOn = true; }
      anyArg = true;
    }
  }

  if (server.hasArg("temp") && reqPowerOn) {
    const char *effMode = nextQ.setMode ? nextQ.modeStr : g_ac.mode;
    bool skipTempForExplicitMode = explicitModeValid && (strcmp(effMode, "FAN") == 0 || strcmp(effMode, "DRY") == 0);
    int parsedTemp = Config::AC_DEFAULT_TEMP_C;
    if (!skipTempForExplicitMode && parseTempStr(server.arg("temp").c_str(), parsedTemp)) {
      nextQ.setTemp = true;
      nextQ.tempC   = parsedTemp;
      if (!reqHasPower) { nextQ.setPower = true; nextQ.powerOn = true; }

      if (!explicitModeValid && (strcmp(effMode, "FAN") == 0 || strcmp(effMode, "DRY") == 0)) {
        nextQ.setMode  = true;
        nextQ.modeCode = Cn105Proto::MODE_COOL;
        copyStr(nextQ.modeStr, sizeof(nextQ.modeStr), "COOL");
      }
      anyArg = true;
    }
  }

  if (server.hasArg("fan") && reqPowerOn) {
    uint8_t fCode = 0;
    const char *fCanon = nullptr;
    if (parseFanStr(server.arg("fan").c_str(), fCode, fCanon)) {
      nextQ.setFan  = true;
      nextQ.fanCode = fCode;
      copyStr(nextQ.fanStr, sizeof(nextQ.fanStr), fCanon);
      anyArg = true;
    }
  }

  if (server.hasArg("vane") && reqPowerOn) {
    uint8_t vCode = 0;
    const char *vCanon = nullptr;
    if (parseVaneStr(server.arg("vane").c_str(), vCode, vCanon)) {
      nextQ.setVane  = true;
      nextQ.vaneCode = vCode;
      copyStr(nextQ.vaneStr, sizeof(nextQ.vaneStr), vCanon);
      anyArg = true;
    }
  }

  if (!anyArg) {
    sendHttpResp(400, "application/json", "{\"error\":\"no valid params\"}");
    return;
  }

  nextQ.valid             = true;
  g_cn105.queuedWrite     = nextQ;
  g_push.dirty            = false;
  g_push.retryPending     = false;
  g_push.retryNotBeforeMs = 0;
  g_push.backoffMs        = Config::PUSH_BACKOFF_MIN_MS;
  sendHttpResp(200, "application/json", "{\"ok\":true}");
}

static void handleHttpReboot() {
  markNetAlive();
  if (!checkOtaAuth()) return;
  if (g_otaInProgress || g_pendingReboot) {
    sendHttpResp(409, "application/json", "{\"error\":\"busy\"}");
    return;
  }
  LOG_WARN("Reiniciando via HTTP POST /reboot...");
  sendHttpResp(200, "text/plain", "Reiniciando ESP32...");
  scheduleSoftReboot();
}

static void handleOtaPage() {
  markNetAlive();
  if (!checkOtaAuth()) return;
  char html[768];
  snprintf(
      html, sizeof(html),
      "<!doctype html><html><body style='font-family:sans-serif;max-width:440px;margin:40px auto'>"
      "<h3>Mitsubishi CN105 OTA (%s)</h3>"
      "<p>Host: <b>%s</b> | RSSI: %d dBm | CN105: %s | Heap: %lu B</p>"
      "<form method='POST' action='/update' enctype='multipart/form-data'>"
      "<input type='file' name='fw' accept='.bin' required><br><br>"
      "<button type='submit'>Enviar Firmware (.bin)</button></form>"
      "<hr style='margin:24px 0'>"
      "<form method='POST' action='/reboot' onsubmit=\"return confirm('Reiniciar ESP32 agora?')\">"
      "<button type='submit'>Reiniciar ESP32</button></form></body></html>",
      FW_VERSION,
      g_hostname,
      hasWifiLink() ? WiFi.RSSI() : 0,
      isCn105Linked() ? "OK" : "OFF",
      static_cast<unsigned long>(ESP.getFreeHeap()));
  sendHttpResp(200, "text/html", html);
}

static void handleOtaUpload() {
  HTTPUpload &up = server.upload();
  feedTaskWatchdog();
  g_otaLastActivityMs = millis();

  if (up.status == UPLOAD_FILE_START) {
    // Checar aqui, nao em handleOtaDone: o upload roda antes dele e Update.end(true)
    // ja marca a imagem como bootavel. Sem auth, g_otaInProgress fica false e o resto e ignorado.
    if (!server.authenticate(OTA_USER, OTA_PASS)) {
      LOG_WARN("OTA recusada: credenciais invalidas.");
      return;
    }
    g_otaSucceeded  = false;
    g_otaInProgress = true;
    LOG_WARN("OTA iniciada: %s", up.filename.c_str());
    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
      Update.printError(Serial);
      resumeCn105AfterOtaAbort();
    }
  } else if (up.status == UPLOAD_FILE_WRITE) {
    if (!g_otaInProgress) return;
    if (Update.write(up.buf, up.currentSize) != up.currentSize) {
      Update.printError(Serial);
      Update.abort();
      resumeCn105AfterOtaAbort();
    }
  } else if (up.status == UPLOAD_FILE_END) {
    if (!g_otaInProgress) return;
    if (up.totalSize > 0 && Update.end(true)) {
      g_otaSucceeded = true;
      LOG_INFO("OTA concluida (%u bytes). Reiniciando...", static_cast<unsigned>(up.totalSize));
    } else {
      Update.abort();
      Update.printError(Serial);
      resumeCn105AfterOtaAbort();
    }
  } else if (up.status == UPLOAD_FILE_ABORTED) {
    if (g_otaInProgress) Update.abort();
    resumeCn105AfterOtaAbort();
    LOG_WARN("OTA abortada.");
  }
}

static void handleOtaDone() {
  if (!checkOtaAuth()) return;
  bool ok = g_otaSucceeded && !Update.hasError();
  g_otaSucceeded = false;
  if (!ok) resumeCn105AfterOtaAbort();
  sendHttpResp(ok ? 200 : 500, "text/plain", ok ? "OTA OK - Reiniciando..." : "OTA FALHOU");
  if (ok) scheduleSoftReboot();
}

static void handleOtaGuard() {
  if (g_otaInProgress && !g_pendingReboot &&
      (millis() - g_otaLastActivityMs >= Config::OTA_STALL_TIMEOUT_MS)) {
    LOG_WARN("OTA timeout de inatividade; abortando e retomando CN105.");
    Update.abort();
    resumeCn105AfterOtaAbort();
  }
}

static void handlePendingReboot() {
  if (g_pendingReboot && !timeBefore(millis(), g_pendingRebootAtMs)) {
    ESP.restart();
  }
}

static void handleHubPush() {
  if (g_otaInProgress || g_pendingReboot || !hasWifiLink()) return;
  if (g_push.hubIp[0] == '\0' || g_push.hubPort == 0) return;

  // Segura push enquanto ha comando ou transacao/RX CN105 em curso (evita timeout serial)
  if (g_cn105.activeWrite.valid || g_cn105.queuedWrite.valid) return;
  bool cn105Busy = (g_cn105.state != Cn105State::IDLE && g_cn105.state != Cn105State::DISCONNECTED) ||
                   (g_cn105.rxPos > 0);
  if (cn105Busy) return;

  uint32_t nowMs = millis();
  if (!g_push.dirty && (nowMs - g_push.lastPushOkMs >= Config::PUSH_HEARTBEAT_MS)) {
    g_push.dirty = true;
    g_push.dueMs = nowMs;
  }
  if (!g_push.dirty) return;
  if (timeBefore(nowMs, g_push.dueMs)) return;

  if (g_push.retryPending) {
    if (timeBefore(nowMs, g_push.retryNotBeforeMs)) return;
    g_push.retryPending = false;
  }

  char url[96];
  snprintf(url, sizeof(url), "http://%s:%u/event", g_push.hubIp, static_cast<unsigned>(g_push.hubPort));
  char payload[Config::JSON_BUF_SIZE];
  size_t len = buildStateJson(payload, sizeof(payload));

  WiFiClient client;
  client.setNoDelay(true);
  HTTPClient http;
  http.setConnectTimeout(Config::HTTP_PUSH_CONNECT_TO_MS);
  http.setTimeout(Config::HTTP_PUSH_TIMEOUT_MS);
  http.setReuse(false);

  feedTaskWatchdog();
  bool ok  = false;
  int code = -99;
  if (http.begin(client, url)) {
    http.addHeader("Content-Type", "application/json");
    code = http.POST(reinterpret_cast<uint8_t *>(payload), len);
    ok   = (code >= 200 && code < 300);
    http.end();
  }
  feedTaskWatchdog();

  if (ok) {
    g_push.dirty        = false;
    g_push.retryPending = false;
    g_push.lastPushOkMs = millis();
    g_push.backoffMs    = Config::PUSH_BACKOFF_MIN_MS;
    g_push.pushOkCount++;
    markNetAlive();
    LOG_DBG("Push->Hub OK (%s)", url);
  } else {
    g_push.pushFailCount++;
    g_push.lastErrCode = code;
    if (g_push.consecFails < 255) g_push.consecFails++;

    uint32_t waitMs         = g_push.backoffMs;
    uint32_t nowFailMs      = millis();
    g_push.retryNotBeforeMs = nowFailMs + waitMs;
    g_push.retryPending     = true;
    if (g_push.backoffMs < Config::PUSH_BACKOFF_MAX_MS) {
      uint32_t d       = g_push.backoffMs * 2UL;
      g_push.backoffMs = (d > Config::PUSH_BACKOFF_MAX_MS) ? Config::PUSH_BACKOFF_MAX_MS : d;
    }
    LOG_WARN("Push->Hub falhou (%s) | code=%d | consec=%u | retry em %lu s",
             url, code, static_cast<unsigned>(g_push.consecFails),
             static_cast<unsigned long>(waitMs / 1000UL));

    bool netSilent = (nowFailMs - g_lastNetOkMs) >= Config::NET_IDLE_ZOMBIE_MS;
    if (netSilent && g_push.consecFails >= Config::PUSH_ZOMBIE_REBOOT_FAILS) {
      LOG_WARN("Link zumbi persistente (%u falhas); reiniciando ESP32...",
               static_cast<unsigned>(g_push.consecFails));
      delay(100);
      ESP.restart();
    } else if (netSilent && g_push.consecFails >= g_push.nextZombieReconnAt) {
      g_push.nextZombieReconnAt = (g_push.consecFails <= static_cast<uint8_t>(255U - Config::PUSH_ZOMBIE_RECONN_FAILS))
                                      ? static_cast<uint8_t>(g_push.consecFails + Config::PUSH_ZOMBIE_RECONN_FAILS)
                                      : 255U;
      LOG_WARN("Suspeita de link zumbi (%u falhas); forcando reconexao Wi-Fi...",
               static_cast<unsigned>(g_push.consecFails));
      g_wifiDrops++;
      WiFi.disconnect(false, false);
      enterWifiBackoff(nowFailMs);
    }
  }
}

// ============================================================================
// 8. WI-FI (802.11b/g/n 20 MHz + BACKOFF + FAILSAFE 15 MIN), LED E CLI
// ============================================================================
static void enterWifiBackoff(uint32_t nowMs) {
  uint32_t jitter   = esp_random() % Config::WIFI_JITTER_MAX_MS;
  g_wifiNextRetryMs = nowMs + g_wifiBackoffMs + jitter;
  g_wifiState       = WifiLinkState::WAITING_RETRY;
  if (g_wifiBackoffMs < Config::WIFI_BACKOFF_MAX_MS) {
    uint32_t d      = g_wifiBackoffMs * 2UL;
    g_wifiBackoffMs = (d > Config::WIFI_BACKOFF_MAX_MS) ? Config::WIFI_BACKOFF_MAX_MS : d;
  }
}

static void onWifiEvent(arduino_event_id_t event) {
  if (event == ARDUINO_EVENT_WIFI_STA_GOT_IP)       g_wifiEvtGotIp        = true;
  if (event == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) g_wifiEvtDisconnected = true;
}

static void onWifiConnectedActions() {
  g_wifiState          = WifiLinkState::CONNECTED;
  g_wifiBackoffMs      = Config::WIFI_BACKOFF_MIN_MS;
  g_wifiOfflineSinceMs = 0;
  g_push.retryPending  = false;
  g_push.backoffMs     = Config::PUSH_BACKOFF_MIN_MS;
  applyWifiRadioPolicy();
  LOG_INFO("Wi-Fi %s | IP=%s | RSSI=%d dBm", g_hostname, WiFi.localIP().toString().c_str(), WiFi.RSSI());
  scheduleHubPush(250);
}

static void handleWifi() {
  uint32_t nowMs = millis();
  bool hasLink   = hasWifiLink();

  if (hasLink) {
    g_wifiOfflineSinceMs = 0;
  } else {
    if (g_wifiOfflineSinceMs == 0) g_wifiOfflineSinceMs = (nowMs == 0) ? 1UL : nowMs;
    if (!g_otaInProgress && !g_pendingReboot &&
        (nowMs - g_wifiOfflineSinceMs >= Config::WIFI_OFFLINE_REBOOT_MS)) {
      LOG_WARN("Wi-Fi offline >15 min; reiniciando pilha RF/LWIP...");
      delay(100);
      ESP.restart();
    }
  }

  if (g_wifiEvtGotIp) {
    g_wifiEvtGotIp = false;
    onWifiConnectedActions();
  }
  if (g_wifiEvtDisconnected) {
    g_wifiEvtDisconnected = false;
    if (g_wifiState != WifiLinkState::WAITING_RETRY) {
      if (g_wifiState == WifiLinkState::CONNECTED) g_wifiDrops++;
      enterWifiBackoff(nowMs);
      LOG_WARN("Wi-Fi desconectado (backoff).");
    }
  }

  if (g_wifiState == WifiLinkState::CONNECTED && !hasLink) {
    g_wifiDrops++;
    WiFi.disconnect(false, false);
    enterWifiBackoff(nowMs);
  } else if (g_wifiState == WifiLinkState::CONNECTING) {
    if (hasLink) {
      onWifiConnectedActions();
    } else if (nowMs - g_wifiConnectStartMs >= Config::WIFI_CONNECT_TIMEOUT_MS) {
      WiFi.disconnect(false, false);
      enterWifiBackoff(nowMs);
    }
  } else if (g_wifiState == WifiLinkState::WAITING_RETRY && !timeBefore(nowMs, g_wifiNextRetryMs)) {
    g_wifiReconn++;
    g_wifiEvtGotIp        = false;
    g_wifiEvtDisconnected = false;
    g_wifiState           = WifiLinkState::CONNECTING;
    g_wifiConnectStartMs  = nowMs;
    applyWifiRadioPolicy();
    WiFi.begin(WIFI_SSID, WIFI_PASS);
  }
}

static void handleStatusLed() {
  uint32_t nowMs = millis();
  if (!hasWifiLink()) {
    g_ledStableSinceMs  = 0;
    g_ledBlackoutActive = false;
    if (nowMs - g_lastLedToggleMs >= 200UL) { g_lastLedToggleMs = nowMs; setStatusLed(!g_ledOn); }
    return;
  }
  if (!isCn105Linked()) {
    g_ledStableSinceMs  = 0;
    g_ledBlackoutActive = false;
    if (nowMs - g_lastLedToggleMs >= 1000UL) { g_lastLedToggleMs = nowMs; setStatusLed(!g_ledOn); }
    return;
  }

  if (!g_ledBlackoutActive) {
    if (g_ledStableSinceMs == 0) {
      g_ledStableSinceMs = (nowMs == 0) ? 1UL : nowMs;
      setStatusLed(true);
    } else if (nowMs - g_ledStableSinceMs >= Config::LED_STABLE_ON_MS) {
      g_ledBlackoutActive = true;
      setStatusLed(false);
    } else if (!g_ledOn) {
      setStatusLed(true);
    }
  } else if (g_ledOn) {
    setStatusLed(false);
  }
}

static void printDiagnostics() {
  char json[Config::JSON_BUF_SIZE];
  buildStateJson(json, sizeof(json));
  Serial.printf("\n[STATUS] Host=%s | IP=%s | Hub=%s:%u | PushOK=%lu Fail=%lu Err=%d | WiFiDrop=%lu | Heap=%lu | CN105 rx=%lu tx=%lu crc=%lu to=%lu st06=%s\n",
                g_hostname,
                WiFi.localIP().toString().c_str(),
                g_push.hubIp[0] ? g_push.hubIp : "-",
                static_cast<unsigned>(g_push.hubPort),
                static_cast<unsigned long>(g_push.pushOkCount),
                static_cast<unsigned long>(g_push.pushFailCount),
                g_push.lastErrCode,
                static_cast<unsigned long>(g_wifiDrops),
                static_cast<unsigned long>(ESP.getFreeHeap()),
                static_cast<unsigned long>(g_cn105.rxValidCount),
                static_cast<unsigned long>(g_cn105.txPacketCount),
                static_cast<unsigned long>(g_cn105.rxChecksumErrors),
                static_cast<unsigned long>(g_cn105.timeoutErrors),
                g_cn105.statusPollSupported ? "ON" : "OFF");
  Serial.printf("[JSON  ] %s\n\n", json);
}

static void handleSerialCli() {
  static char   cmdBuf[16];
  static size_t cmdLen = 0;

  while (Serial.available() > 0) {
    char c = static_cast<char>(Serial.read());
    if (c == '\r' || c == '\n') {
      if (cmdLen > 0) {
        cmdBuf[cmdLen] = '\0';
        if (strcmp(cmdBuf, "s") == 0 || strcmp(cmdBuf, "status") == 0) {
          printDiagnostics();
        } else if (strcmp(cmdBuf, "r") == 0 || strcmp(cmdBuf, "reboot") == 0) {
          LOG_WARN("Reiniciando via CLI...");
          delay(200);
          ESP.restart();
        } else {
          Serial.println(F("[CLI] Comandos: s (status) | r (reboot)"));
        }
        cmdLen = 0;
      }
    } else if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = c;
    }
  }
}

// ============================================================================
// 9. SETUP E LOOP
// ============================================================================
void setup() {
  parkUartPinsSafe();

  pinMode(Hardware::PIN_RF_SWITCH_EN, OUTPUT);
  digitalWrite(Hardware::PIN_RF_SWITCH_EN, LOW);
  pinMode(Hardware::PIN_RF_ANT_SEL, OUTPUT);
  digitalWrite(Hardware::PIN_RF_ANT_SEL, LOW);
  pinMode(Hardware::PIN_STATUS_LED, OUTPUT);
  setStatusLed(false);

  Serial.begin(115200);
  uint32_t sStart = millis();
  while (!Serial && (millis() - sStart < Config::SERIAL_BOOT_WAIT_MS)) delay(10);

  g_bootResetReason = esp_reset_reason();
  Serial.printf("\n[BOOT] Mitsubishi CN105 LAN Bridge v%s (Reset=%d | CLI: s/r)\n",
                FW_VERSION, static_cast<int>(g_bootResetReason));

  loadHubCallbackFromNvs();

  WiFi.onEvent(onWifiEvent);
  WiFi.persistent(false);
  WiFi.setAutoReconnect(false);
  WiFi.mode(WIFI_STA);

  // Desativa 802.11ax (Wi-Fi 6 / TWT) e fixa 20 MHz no modulo p/ eliminar link zumbi
  esp_err_t errProto = esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N);
  if (errProto != ESP_OK) LOG_WARN("esp_wifi_set_protocol falhou (err=%d)", static_cast<int>(errProto));
  esp_err_t errBw = esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW20);
  if (errBw != ESP_OK) LOG_WARN("esp_wifi_set_bandwidth falhou (err=%d)", static_cast<int>(errBw));

  uint8_t mac[6] = {0};
  WiFi.macAddress(mac);
  snprintf(g_hostname, sizeof(g_hostname), "%s-%02X%02X", Config::WIFI_HOSTNAME_PREFIX, mac[4], mac[5]);
  WiFi.setHostname(g_hostname);

  applyWifiRadioPolicy();
  g_wifiState          = WifiLinkState::CONNECTING;
  g_wifiConnectStartMs = millis();
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  uint32_t wStart = millis();
  while (!hasWifiLink() && (millis() - wStart < Config::WIFI_INIT_TIMEOUT_MS)) {
    delay(250);
    setStatusLed(!g_ledOn);
  }
  g_lastNetOkMs = millis();

  if (hasWifiLink()) {
    g_wifiState           = WifiLinkState::CONNECTED;
    g_wifiEvtGotIp        = false;
    g_wifiEvtDisconnected = false;
    g_wifiOfflineSinceMs  = 0;
    applyWifiRadioPolicy();
    LOG_INFO("Wi-Fi conectado | Host=%s | IP=%s | OTA: http://%s/update",
             g_hostname,
             WiFi.localIP().toString().c_str(),
             WiFi.localIP().toString().c_str());
    scheduleHubPush(500);
  } else {
    WiFi.disconnect(false, false);
    g_wifiEvtDisconnected = false;
    g_wifiOfflineSinceMs  = (millis() == 0) ? 1UL : millis();
    enterWifiBackoff(millis());
  }

  // Sem rotas GET em /cmd e /subscribe: um simples <img src> numa pagina web as acionaria
  static const char *kCollectHeaders[] = {"X-Api-Token"};
  server.collectHeaders(kCollectHeaders, 1);
  server.on("/state",     HTTP_GET,  handleHttpState);
  server.on("/cmd",       HTTP_POST, handleHttpCmd);
  server.on("/subscribe", HTTP_POST, handleHttpSubscribe);
  server.on("/update",    HTTP_GET,  handleOtaPage);
  server.on("/update",    HTTP_POST, handleOtaDone, handleOtaUpload);
  server.on("/reboot",    HTTP_POST, handleHttpReboot);
  server.onNotFound(handleHttpNotFound);
  server.begin();

  initTaskWatchdog();
}

void loop() {
  feedTaskWatchdog();
  handleWifi();
  handleOtaGuard();
  server.handleClient();
  handlePendingReboot();
  handleCn105StateMachine();
  handleHubPush();
  handleStatusLed();
  handleSerialCli();
  delay(5);
}
