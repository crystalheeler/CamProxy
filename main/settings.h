// Runtime settings kept in NVS (namespace "camproxy"). Nothing secret is compiled in.
#pragma once
#include <cstdint>
#include <string>

namespace settings {

struct Settings {
  std::string wifi_ssid;
  std::string wifi_password;
  std::string node_name;      // mDNS / HA device name
  std::string friendly_name;  // shown in HA
  std::string ota_password;   // protects OTA (port 3232) and web update/reboot
  bool has_api_key = false;
  uint8_t api_key[32] = {0};  // set by Home Assistant over the API
};

// Loads settings; fills default names from the MAC when unset.
void load(Settings &s);
bool provisioned(const Settings &s);  // WiFi configured
bool save_wifi(const std::string &ssid, const std::string &password);
bool save_names(const std::string &node_name, const std::string &friendly_name);
bool save_ota_password(const std::string &pw);
bool save_api_key(const uint8_t key[32]);
bool forget_wifi();
// One-time migration from a local, never-published build (see migrate_secrets.h.example).
void migrate_from_build();
std::string mac_suffix();  // last 3 MAC bytes, lowercase hex

}  // namespace settings
