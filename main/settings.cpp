#include "settings.h"

#include <cstdio>
#include <cstring>

#include "esp_log.h"
#include "esp_mac.h"
#include "noise.h"
#include "nvs.h"

#if __has_include("migrate_secrets.h")
#include "migrate_secrets.h"
#define CAMPROXY_MIGRATE 1
#endif

static const char *TAG = "settings";
static const char *NS = "camproxy";

namespace settings {

std::string mac_suffix() {
  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_WIFI_STA);
  char b[7];
  snprintf(b, sizeof(b), "%02x%02x%02x", mac[3], mac[4], mac[5]);
  return b;
}

static std::string get_str(nvs_handle_t h, const char *key) {
  size_t len = 0;
  if (nvs_get_str(h, key, nullptr, &len) != ESP_OK || len == 0) return "";
  std::string v(len, '\0');
  if (nvs_get_str(h, key, &v[0], &len) != ESP_OK) return "";
  v.resize(len - 1);
  return v;
}

void load(Settings &s) {
  s = Settings{};
  nvs_handle_t h;
  if (nvs_open(NS, NVS_READONLY, &h) == ESP_OK) {
    s.wifi_ssid = get_str(h, "ssid");
    s.wifi_password = get_str(h, "pass");
    s.node_name = get_str(h, "name");
    s.friendly_name = get_str(h, "fname");
    s.ota_password = get_str(h, "otapw");
    size_t len = sizeof(s.api_key);
    s.has_api_key = nvs_get_blob(h, "apikey", s.api_key, &len) == ESP_OK && len == sizeof(s.api_key);
    nvs_close(h);
  }
  std::string sfx = mac_suffix();
  if (s.node_name.empty()) s.node_name = "camproxy-" + sfx;
  if (s.friendly_name.empty()) s.friendly_name = "CamProxy " + sfx;
}

bool provisioned(const Settings &s) { return !s.wifi_ssid.empty(); }

template <typename F> static bool with_rw(F f) {
  nvs_handle_t h;
  if (nvs_open(NS, NVS_READWRITE, &h) != ESP_OK) return false;
  bool ok = f(h) && nvs_commit(h) == ESP_OK;
  nvs_close(h);
  return ok;
}

bool save_wifi(const std::string &ssid, const std::string &password) {
  return with_rw([&](nvs_handle_t h) {
    return nvs_set_str(h, "ssid", ssid.c_str()) == ESP_OK && nvs_set_str(h, "pass", password.c_str()) == ESP_OK;
  });
}

bool save_names(const std::string &n, const std::string &f) {
  return with_rw([&](nvs_handle_t h) {
    return nvs_set_str(h, "name", n.c_str()) == ESP_OK && nvs_set_str(h, "fname", f.c_str()) == ESP_OK;
  });
}

bool save_ota_password(const std::string &pw) {
  return with_rw([&](nvs_handle_t h) { return nvs_set_str(h, "otapw", pw.c_str()) == ESP_OK; });
}

bool save_api_key(const uint8_t key[32]) {
  return with_rw([&](nvs_handle_t h) { return nvs_set_blob(h, "apikey", key, 32) == ESP_OK; });
}

bool forget_wifi() {
  return with_rw([&](nvs_handle_t h) {
    nvs_erase_key(h, "ssid");
    nvs_erase_key(h, "pass");
    return true;
  });
}

void migrate_from_build() {
#ifdef CAMPROXY_MIGRATE
  Settings cur;
  load(cur);
  if (provisioned(cur)) return;  // already migrated or provisioned
  bool ok = save_wifi(MIGRATE_WIFI_SSID, MIGRATE_WIFI_PASSWORD);
#ifdef MIGRATE_NODE_NAME
  ok = ok && save_names(MIGRATE_NODE_NAME, MIGRATE_FRIENDLY_NAME);
#endif
#ifdef MIGRATE_OTA_PASSWORD
  ok = ok && save_ota_password(MIGRATE_OTA_PASSWORD);
#endif
#ifdef MIGRATE_API_KEY_B64
  uint8_t k[32];
  if (strlen(MIGRATE_API_KEY_B64) && noise::base64_decode_key(MIGRATE_API_KEY_B64, k)) ok = ok && save_api_key(k);
#endif
  ESP_LOGW(TAG, "migrated build-time settings into NVS: %s", ok ? "ok" : "FAILED");
#endif
}

}  // namespace settings
