/*
  wifi_retry.cpp - reconnect to the configured WiFi network after a fallback

  Fork addition, self-contained: no ESP3D file needs to change.

  When the configured network cannot be joined (at boot, or after the
  connection was lost) ESP3D falls back to its own access point in setup mode
  and never tries the network again. After a power outage the router comes up
  long after the board gave up, and the board stays unreachable until it is
  power cycled.

  While that fallback access point is up, this module looks for the network
  in the background. Once it is visible, ESP3D is made to restart its network
  from the settings, which connects to it again.

  - a scan every 30 s, every 5 min while a client uses the access point (a
    scan briefly takes the radio off the access point channel)
  - each failed attempt (network visible but cannot be joined, e.g. wrong
    password) doubles the delay before the next one, up to 10 min, so the
    access point stays usable to fix the settings
  - the restart runs in ESP3D's main loop: ESP3D restarts its network when it
    gets a "lost IP" event (NetConfig::onWiFiEvent), so this module posts one
  - runs in its own task: settings are read straight from NVS, which is
    thread safe (ESP3DSettings and the EEPROM class are not), and nothing is
    logged (the telnet log is not thread safe either)
*/
#include "../../include/esp3d_config.h"

#if defined(ARDUINO_ARCH_ESP32) && defined(WIFI_FEATURE)
#include <Preferences.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <nvs.h>

#include "../../core/esp3d_settings.h"
#include "../../core/esp3d_string.h"
#include "../network/netconfig.h"

namespace {

constexpr uint32_t kTickMs = 1000;
constexpr uint32_t kScanIntervalMs = 30000;       // nobody on the AP
constexpr uint32_t kScanIntervalBusyMs = 300000;  // clients on the AP
constexpr uint32_t kScanTimeoutMs = 20000;        // a scan takes ~5 s
constexpr uint32_t kMinBackoffMs = 30000;
constexpr uint32_t kMaxBackoffMs = 600000;
constexpr size_t kMaxSsid = 32;

bool time_reached(uint32_t deadline) {
  return (int32_t)(millis() - deadline) >= 0;
}

// The framework reports a scan as running until its "done" event, which may
// never come if the scan was cut short (WiFi switched off meanwhile)
struct ScanState : public WiFiGenericClass {
  static void drop() {
    esp_wifi_scan_stop();
    clearStatusBits(WIFI_SCANNING_BIT);
    WiFi.scanDelete();
  }
};

struct StaSettings {
  uint8_t radio_mode = ESP_NO_NETWORK;
  char ssid[kMaxSsid + 1] = {0};
};

// Same bytes as ESP3DSettings::readByte/readString, without their shared
// buffers
bool read_sta_settings(StaSettings& s) {
#if ESP_SAVE_SETTINGS == SETTINGS_IN_EEPROM
  // the EEPROM class keeps the whole area as one NVS blob
  nvs_handle_t handle;
  if (nvs_open("eeprom", NVS_READONLY, &handle) != ESP_OK) {
    return false;
  }
  size_t size = 0;
  uint8_t* data = nullptr;
  bool ok = nvs_get_blob(handle, "eeprom", nullptr, &size) == ESP_OK &&
            size > ESP_STA_SSID + kMaxSsid &&
            (data = (uint8_t*)malloc(size)) != nullptr &&
            nvs_get_blob(handle, "eeprom", data, &size) == ESP_OK;
  nvs_close(handle);
  if (ok) {
    s.radio_mode = data[ESP_RADIO_MODE];
    size_t i = 0;
    for (; i < kMaxSsid; i++) {
      const char c = (char)data[ESP_STA_SSID + i];
      if (c == 0 || !esp3d_string::isPrintableChar(c)) {
        break;
      }
      s.ssid[i] = c;
    }
    s.ssid[i] = 0;
  }
  free(data);
  return ok;
#elif ESP_SAVE_SETTINGS == SETTINGS_IN_PREFERENCES
  Preferences prefs;
  if (!prefs.begin("ESP3D", true)) {
    return false;
  }
  const String mode_key = "P_" + String(ESP_RADIO_MODE);
  const String ssid_key = "P_" + String(ESP_STA_SSID);
  s.radio_mode =
      prefs.isKey(mode_key.c_str())
          ? (uint8_t)prefs.getChar(mode_key.c_str())
          : ESP3DSettings::getDefaultByteSetting(ESP_RADIO_MODE);
  const String ssid =
      prefs.isKey(ssid_key.c_str())
          ? prefs.getString(ssid_key.c_str())
          : String(ESP3DSettings::getDefaultStringSetting(ESP_STA_SSID));
  prefs.end();
  strlcpy(s.ssid, ssid.c_str(), sizeof(s.ssid));
  return true;
#else
  return false;
#endif
}

class WiFiRetry {
 public:
  WiFiRetry() {
    xTaskCreatePinnedToCore(&WiFiRetry::task, "WiFiRetry", 4096, this, 1,
                            nullptr, 0);
  }

 private:
  static void task(void* arg) {
    auto* self = static_cast<WiFiRetry*>(arg);
    for (;;) {
      vTaskDelay(pdMS_TO_TICKS(kTickMs));
      self->tick();
    }
  }

  void tick() {
    const bool ap_setup =
        NetConfig::started() && NetConfig::getMode() == ESP_AP_SETUP;
    if (!ap_setup) {
      if (_scan_started) {
        ScanState::drop();
        _scan_started = false;
      }
      if (NetConfig::started() && NetConfig::getMode() == ESP_WIFI_STA) {
        _backoff_ms = kMinBackoffMs;  // connected
      }
      _in_ap = false;
      return;
    }
    if (!_in_ap) {
      // access point (re)started: at boot, after a failed attempt, or set up
      // that way (then the settings say so and nothing is done)
      _in_ap = true;
      _next_scan_ms = millis() + kScanIntervalMs;
      _next_attempt_ms = millis() + _backoff_ms;
      _backoff_ms = _backoff_ms * 2 > kMaxBackoffMs ? kMaxBackoffMs
                                                     : _backoff_ms * 2;
    }
    if (_scan_started) {
      check_scan();
    } else if (time_reached(_next_scan_ms)) {
      start_scan();
    }
  }

  void start_scan() {
    const bool ap_in_use = WiFi.softAPgetStationNum() > 0;
    _next_scan_ms =
        millis() + (ap_in_use ? kScanIntervalBusyMs : kScanIntervalMs);
    StaSettings settings;
    if (!read_sta_settings(settings) || settings.radio_mode != ESP_WIFI_STA ||
        settings.ssid[0] == 0) {
      return;  // not a fallback: the access point is the configured mode
    }
    memcpy(_ssid, settings.ssid, sizeof(_ssid));
    // asynchronous, probing for the configured network only (hidden too)
    _scan_started = WiFi.scanNetworks(true, true, false, 300, 0, _ssid) ==
                    WIFI_SCAN_RUNNING;
    _scan_start_ms = millis();
  }

  void check_scan() {
    const int16_t count = WiFi.scanComplete();
    if (count == WIFI_SCAN_RUNNING) {
      if (millis() - _scan_start_ms > kScanTimeoutMs) {
        ScanState::drop();
        _scan_started = false;
      }
      return;
    }
    _scan_started = false;
    bool found = false;
    for (int16_t i = 0; i < count && !found; i++) {
      found = WiFi.SSID(i) == _ssid;
    }
    WiFi.scanDelete();
    if (!found || !time_reached(_next_attempt_ms)) {
      return;
    }
    // in case the event is not acted upon, do not repeat it at once
    _next_attempt_ms = millis() + _backoff_ms;
    arduino_event_t event = {};
    event.event_id = ARDUINO_EVENT_WIFI_STA_LOST_IP;
    Network.postEvent(&event);
  }

  bool _in_ap = false;
  bool _scan_started = false;
  uint32_t _scan_start_ms = 0;
  uint32_t _next_scan_ms = 0;
  uint32_t _next_attempt_ms = 0;
  uint32_t _backoff_ms = kMinBackoffMs;
  char _ssid[kMaxSsid + 1] = {0};
} wifi_retry;

}  // namespace

#endif  // ARDUINO_ARCH_ESP32 && WIFI_FEATURE
