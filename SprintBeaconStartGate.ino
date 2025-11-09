/* 
  Sprint Beacon – Gate (ESP32-S3 Mini/Zero)
  ESP-NOW peer-to-peer + optional OTA on-demand (STA only)
  No BLE / No LiDAR / No LASER

  Debug mode switch:
    - Set DEBUG_MODE = 1 to enable test path:
        On beam break, also send our STA MAC (MacBeacon 0x99 + 6 bytes)
        to the helper ESP32 at DEBUG_PEER_MAC.
    - Set DEBUG_MODE = 0 for normal operation.

  NEW (diagnostics that keep normal behavior intact):
    - DIAG_BCAST_HEARTBEAT: also broadcast the 7-byte heartbeat each tick
    - DIAG_BCAST_START: also broadcast 1–2 Start frames on beam-break

  EXTRA (robustness):
    - Auto-heal peer if NOT_FOUND, then retry send once
    - WHOAMI unicast probe to PEER at boot (+ single broadcast marker)
*/

#include <WiFi.h>
#include <esp_now.h>          // IDF v5.x ESPNOW
#include <ArduinoOTA.h>
#include <FastLED.h>
#include "esp_wifi.h"
#include "esp_system.h"
#include "secrets.h"          // const char* WIFI_SSID; const char* WIFI_PASS;

// =================== Switches ===================
#define DIAG_VISUAL_ONLY       1     // 1 = no Serial required; LED-only error reporting
#define DEBUG_MODE             0     // <— flip to 0 when done testing helper
#define DIAG_BCAST_HEARTBEAT   1     // <— ALSO broadcast 7B heartbeat each tick
#define DIAG_BCAST_START       1     // <— ALSO broadcast 1–2 Start frames on edge

// EXTRA diag toggles
#define SEND_WHOAMI_PROBE      1     // <— send 0xB6 unicast to PEER at boot (+ one broadcast)
#define RETRY_ON_NOT_FOUND     1     // <— auto-heal peer & retry once on NOT_FOUND

// ===== Pins / LED =====
static const uint8_t PIN_IR_INPUT  = 12;
static const uint8_t PIN_WS2812    = 7;
static const uint8_t PIN_OTA_BTN   = 8;     // momentary to GND (for OTA only)

#define NUM_LEDS 1
CRGB leds[NUM_LEDS];

// ===== Runtime =====
static bool     prevBeamIntact   = false;
static uint32_t tBoot            = 0;
static uint32_t tBeamIntactStart = 0, tBeamBrokenStart = 0;
static bool     otaMode          = false;
static bool     espNowStarted    = false;
static bool     debugMode        = (DEBUG_MODE != 0);  // compile-time switch

// ===== Radio / ESP-NOW pacing =====
#define ESPNOW_TX_INTERVAL_MS   200     // ~5 Hz heartbeat
#undef  WIFI_TX_POWER_QDBM
#define WIFI_TX_POWER_QDBM      44      // 44 ≈ 11 dBm

// START-burst for reliability
#define START_BURST_COUNT       6
#define START_BURST_SPACING_MS  15

// LED feedback timers
static uint32_t rxBlinkUntil    = 0;    // short tick on any ESP-NOW RX
static uint32_t startBlinkUntil = 0;    // longer flash when START is sent

// ===== ESP-NOW =====
static const uint8_t ESPNOW_CHANNEL = 1;
static const uint8_t BCAST[6] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};

// NORMAL FINISH GATE MAC (peer) — MUST be the other board's **STA** MAC
uint8_t PEER_MAC[6] = {0x50, 0x78, 0x7D, 0x18, 0x97, 0x50}; // verified

// DEBUG peer (your helper ESP32)
uint8_t DEBUG_PEER_MAC[6] = {0x94, 0xA9, 0x90, 0x39, 0x41, 0xC4};

// Heartbeat/status frame (packed 7 bytes)
typedef struct __attribute__((packed)) {
  uint32_t uptime_ms;
  uint8_t  beam_intact;   // 1=INTACT, 0=BROKEN
  int16_t  rssi;
} BeaconMsg;

// Start event frame (packed 5 bytes)
typedef struct __attribute__((packed)) {
  uint8_t  msg_type;      // 2 = START
  uint32_t start_ms;
} StartMsg;

// MacBeacon (send our STA MAC to debug peer)
typedef struct __attribute__((packed)) {
  uint8_t  tag;           // 0x99
  uint8_t  mac[6];        // our STA MAC
} MacBeacon;

static_assert(sizeof(BeaconMsg) == 7, "BeaconMsg must be 7 bytes");
static_assert(sizeof(StartMsg)  == 5, "StartMsg must be 5 bytes");
static_assert(sizeof(MacBeacon) == 7, "MacBeacon must be 7 bytes");

// Our STA MAC (filled at start)
static uint8_t MY_STA_MAC[6] = {0};

// ===== Helpers =====
inline void setPix(const CRGB& c) {
  static CRGB last = CRGB::Black;
  if (last != c) { leds[0] = c; FastLED.show(); last = c; }
}

#if !DIAG_VISUAL_ONLY
  #define DBG(...)  Serial.printf(__VA_ARGS__)
#else
  #define DBG(...)
#endif

// >>> Re-add Finish peer helper
static void add_or_readd_finish_peer(){
  esp_now_peer_info_t peer{};
  memcpy(peer.peer_addr, PEER_MAC, 6);
  peer.channel = ESPNOW_CHANNEL;
  peer.ifidx   = WIFI_IF_STA;
  peer.encrypt = false;
  // remove first (ignore result), then add
  esp_now_del_peer(PEER_MAC);
  esp_now_add_peer(&peer);
}

// >>> Safe send wrapper with LED error cues + auto-heal on NOT_FOUND
inline void espnow_send_checked(const uint8_t* dest, const uint8_t* data, size_t len) {
  static esp_err_t last_err = ESP_OK;

  esp_err_t se = esp_now_send(dest, data, len);
#if RETRY_ON_NOT_FOUND
  if (se == ESP_ERR_ESPNOW_NOT_FOUND && dest && memcmp(dest, PEER_MAC, 6) == 0) {
    // The peer table lost our Finish — re-add and retry once
    add_or_readd_finish_peer();
    delay(4);
    se = esp_now_send(dest, data, len);
  }
#endif

  if (se != ESP_OK && se != last_err) {
    last_err = se;
    if (se == ESP_ERR_ESPNOW_NOT_FOUND)      { setPix(CRGB(255,0,255)); delay(150); }  // magenta
    else if (se == ESP_ERR_ESPNOW_NOT_INIT)  { setPix(CRGB(255,128,0)); delay(150); }  // orange
    else                                     { setPix(CRGB::Red);       delay(150); }  // red
  }
}

// ===== Callbacks (IDF v4/v5 compatible) =====
#if ESP_IDF_VERSION_MAJOR >= 5
void onEspNowSent(const wifi_tx_info_t* info, esp_now_send_status_t status) { (void)info; (void)status; }
void onEspNowRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) { (void)info; (void)len; (void)data; rxBlinkUntil = millis() + 120; }
#else
void onEspNowSent(const uint8_t* mac, esp_now_send_status_t status) { (void)mac; (void)status; }
void onEspNowRecv(const uint8_t* mac, const uint8_t* data, int len) { (void)mac; (void)len; (void)data; rxBlinkUntil = millis() + 120; }
#endif

// Boot-time visual self-test cues
static void selfTestCue_OK()        { setPix(CRGB::Green);  delay(200); }
static void selfTestCue_InitFail()  { setPix(CRGB::Red);    delay(600); }
static void selfTestCue_PeerFail()  { setPix(CRGB(255,0,255)); delay(600); } // magenta

// Start ESP-NOW on a fixed channel, with robust radio settings
bool startEspNow(uint8_t channel) {
  WiFi.mode(WIFI_STA);
  WiFi.persistent(false);
  WiFi.setSleep(false);
  ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
  ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(WIFI_TX_POWER_QDBM));

  wifi_country_t c = { "US", 1, 11, WIFI_COUNTRY_POLICY_MANUAL };
  esp_wifi_set_country(&c);

  // Cache our STA MAC for Debug Mode beacons
  esp_wifi_get_mac(WIFI_IF_STA, MY_STA_MAC);

  // Force the channel BEFORE esp_now_init
  esp_err_t ce = esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);
  if (ce != ESP_OK) { selfTestCue_InitFail(); return false; }

  esp_err_t e = esp_now_init();
  if (e != ESP_OK) { selfTestCue_InitFail(); return false; }

  esp_now_register_send_cb(onEspNowSent);
  esp_now_register_recv_cb(onEspNowRecv);

  // Unicast peer (finish)
  add_or_readd_finish_peer();  // >>> use helper

  // Debug peer (helper)
  esp_now_peer_info_t dpeer{};
  memcpy(dpeer.peer_addr, DEBUG_PEER_MAC, 6);
  dpeer.channel = channel; dpeer.ifidx = WIFI_IF_STA; dpeer.encrypt = false;
  esp_now_add_peer(&dpeer); // ignore error

  // Broadcast peer (helps some IDF v5 builds)
  esp_now_peer_info_t bpeer{};
  memcpy(bpeer.peer_addr, BCAST, 6);
  bpeer.channel = channel; bpeer.ifidx = WIFI_IF_STA; bpeer.encrypt = false;
  esp_now_add_peer(&bpeer); // ignore error

  espNowStarted = true;
  selfTestCue_OK();
  return true;
}

// ===== OTA (STA-only; no AP fallback) =====
static const char* OTA_HOSTNAME = "beacon-start";
static const char* OTA_PASSWORD = "U";

void startWiFiAndOTA_STAonly() {
  if (espNowStarted) { esp_now_deinit(); espNowStarted = false; }
  WiFi.mode(WIFI_STA);
  WiFi.persistent(false);
  WiFi.setSleep(true);
  esp_wifi_set_max_tx_power(WIFI_TX_POWER_QDBM);
  esp_wifi_set_ps(WIFI_PS_MIN_MODEM);

  WiFi.begin(WIFI_SSID, WIFI_PASS);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 8000) delay(100);

  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword(OTA_PASSWORD);
  ArduinoOTA.onStart([](){ setPix(CRGB::Blue); });
  ArduinoOTA.begin();

  otaMode = true;
  setPix(CRGB::Blue);
}

static void initSerial115200() {
#if !DIAG_VISUAL_ONLY
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 1500) { delay(10); }
  for (int i=0;i<3;i++){ Serial.println(); delay(50); }
  Serial.println("Serial ready @115200");
#endif
}

// ===== Setup / Loop =====
void setup() {
  initSerial115200();
  delay(10);

  // OTA button still supported (short hold 0.25–1.5s)
  pinMode(PIN_OTA_BTN, INPUT_PULLUP);
  bool bootOta = false;
  int64_t us0 = esp_timer_get_time();
  while ((esp_timer_get_time() - us0) < 250000) { if (digitalRead(PIN_OTA_BTN) == HIGH) break; }
  if (digitalRead(PIN_OTA_BTN) == LOW) bootOta = true;

  pinMode(PIN_IR_INPUT, INPUT_PULLUP);

  FastLED.addLeds<WS2812B, PIN_WS2812, GRB>(leds, NUM_LEDS).setCorrection(TypicalLEDStrip);
  FastLED.setBrightness(24);

  if (bootOta) {
    startWiFiAndOTA_STAonly();
  } else {
    setPix(debugMode ? CRGB::Cyan : CRGB::Yellow);  // Cyan = DEBUG, Yellow = normal boot
    if (!startEspNow(ESPNOW_CHANNEL)) setPix(CRGB::OrangeRed);
  }

  // Init beam state (don’t overwrite blue if OTA)
  tBoot = millis();
  bool beamIntact = (digitalRead(PIN_IR_INPUT) == HIGH);
  prevBeamIntact = beamIntact;
  if (!otaMode && !debugMode) setPix(beamIntact ? CRGB::Green : CRGB::Red);
  if (beamIntact) { tBeamIntactStart = tBoot; tBeamBrokenStart = 0; }
  else            { tBeamBrokenStart = tBoot; tBeamIntactStart = 0; }

  if (debugMode && !otaMode) setPix(CRGB::Cyan);

  // >>> WHOAMI probe at boot (unicast to PEER + one broadcast marker)
#if SEND_WHOAMI_PROBE
  if (!otaMode && espNowStarted) {
    uint8_t who = 0xB6;
    for (int i=0;i<3;i++){ espnow_send_checked(PEER_MAC, &who, 1); delay(10); }
    espnow_send_checked(BCAST, &who, 1); // single broadcast marker
    // tiny visible cue
    setPix(CRGB::White); delay(100);
    if (!debugMode) setPix(beamIntact ? CRGB::Green : CRGB::Red);
  }
#endif
}

void loop() {
  uint32_t now = millis();

  if (otaMode) { ArduinoOTA.handle(); delay(2); return; }

  // Beam state → status LED + edge detect
  bool beamIntact = (digitalRead(PIN_IR_INPUT) == HIGH);
  if (beamIntact != prevBeamIntact) {
    if (beamIntact) {
      tBeamIntactStart = now; 
      tBeamBrokenStart = 0; 
    } else {
      tBeamBrokenStart = now; 
      tBeamIntactStart = 0; 

      if (espNowStarted) {
        // DEBUG path: send our STA MAC to the helper peer
        if (debugMode) {
          MacBeacon mb; mb.tag = 0x99; memcpy(mb.mac, MY_STA_MAC, 6);
          for (int i = 0; i < 4; ++i) { espnow_send_checked(DEBUG_PEER_MAC, (const uint8_t*)&mb, sizeof(mb)); delay(8); }
          setPix(CRGB::White); delay(120);
        }

        // Normal START burst (unicast to Finish)
        StartMsg s; s.msg_type = 2; s.start_ms = now;
        for (int i = 0; i < START_BURST_COUNT; ++i) { 
          espnow_send_checked(PEER_MAC, (const uint8_t*)&s, sizeof(s)); 
          delay(START_BURST_SPACING_MS); 
        }

        // DIAG: also broadcast one or two START frames (lets Finish prove it can see any START)
        #if DIAG_BCAST_START
          delay(4);
          espnow_send_checked(BCAST, (const uint8_t*)&s, sizeof(s));
          delay(6);
          espnow_send_checked(BCAST, (const uint8_t*)&s, sizeof(s));
        #endif

        startBlinkUntil = now + 500;
      }
    }
    prevBeamIntact = beamIntact;
  }

  // LED priorities
  if (millis() < startBlinkUntil) {
    setPix(CRGB::White);
  } else if (millis() < rxBlinkUntil) {
    static bool flip = false; flip = !flip; setPix(flip ? CRGB::White : CRGB::Black);
  } else {
    if (debugMode) setPix(CRGB::Cyan);
    else           setPix(beamIntact ? CRGB::Green : CRGB::Red);
  }

  // Heartbeat
  static uint32_t lastTx = 0;
  if (espNowStarted && (now - lastTx) >= ESPNOW_TX_INTERVAL_MS) {
    lastTx = now;
    BeaconMsg m; m.uptime_ms = now; m.beam_intact = beamIntact ? 1 : 0; m.rssi = 0;

    // Unicast heartbeat to Finish (normal)
    espnow_send_checked(PEER_MAC, (const uint8_t*)&m, sizeof(m));
    delay(2);

    // DIAG: also broadcast the same heartbeat so Finish can prove channel+parsing
    #if DIAG_BCAST_HEARTBEAT
      espnow_send_checked(BCAST, (const uint8_t*)&m, sizeof(m));
      delay(1);
    #endif

    // Tiny 0xA5 broadcast ping (handy for sniffers/LED ticks)
    uint8_t ping = 0xA5;
    espnow_send_checked(BCAST, &ping, 1);
  }

  delay(2);
}
