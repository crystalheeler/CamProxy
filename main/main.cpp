// camproxy: ESP32-CAM firmware that is both an RTSP/MJPEG camera and a Home Assistant
// Bluetooth proxy (ESPHome native API compatible), without ESPHome.
#include <cstring>
#include <string>

#include "api_server.h"
#include "ble_proxy.h"
#include "camera.h"
#include "esp_app_desc.h"
#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_ota_ops.h"
#include "esp_random.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "logbuf.h"
#include "crashlog.h"
#include "hangwatch.h"
#include "mdns.h"
#include "noise.h"
#include "nvs_flash.h"
#include "ota.h"
#include "provision.h"
#include "settings.h"
#include "status.h"
#include "streams.h"
#include "web.h"

static const char *TAG = "main";

#define FW_VERSION "1.1.4"
static settings::Settings g_set;  // loaded from NVS at boot
#define NODE_NAME (g_set.node_name.c_str())
#define FRIENDLY_NAME (g_set.friendly_name.c_str())
#define ESPHOME_COMPAT_VERSION "2026.11.2"

void noise::random_bytes(uint8_t *buf, size_t len) { esp_fill_random(buf, len); }

static uint32_t millis() { return static_cast<uint32_t>(esp_timer_get_time() / 1000); }

static volatile bool g_wifi_up = false;
static volatile uint32_t g_wifi_down_since = 0;
static volatile uint32_t g_wifi_disconnects = 0;
static char g_ip[16] = "";
static std::string g_mac;
static api::Server *g_api = nullptr;
static bool g_valid = false;
static esp_ota_img_states_t g_ota_state = ESP_OTA_IMG_UNDEFINED;  // read once at boot, before the camera starts
static bool g_mdns_started = false;

// ---------------- API backend ----------------

class Backend : public api::Backend {
 public:
  void ble_subscribed(bool on) override { ble::on_subscribed(on); }
  void ble_device_request(uint64_t a, uint32_t t, bool h, uint32_t at) override { ble::device_request(a, t, h, at); }
  void ble_get_services(uint64_t a) override { ble::get_services(a); }
  void ble_read(uint64_t a, uint16_t h) override { ble::read(a, h); }
  void ble_write(uint64_t a, uint16_t h, bool r, const std::string &d) override { ble::write(a, h, r, d); }
  void ble_read_descr(uint64_t a, uint16_t h) override { ble::read_descr(a, h); }
  void ble_write_descr(uint64_t a, uint16_t h, const std::string &d) override { ble::write_descr(a, h, d); }
  void ble_notify(uint64_t a, uint16_t h, bool e) override { ble::notify(a, h, e); }
  void ble_set_scanner_mode(bool active) override { ble::set_scanner_mode(active); }
  void ble_connections_free(pb::Writer &w) override { ble::connections_free(w); }
  void ble_scanner_state(pb::Writer &w) override { ble::scanner_state(w); }
  std::shared_ptr<const std::string> camera_frame(uint32_t after, uint32_t *seq) override {
    return cam::ok() ? cam::frame(after, seq, 0) : nullptr;
  }
  void camera_demand() override { cam::demand(); }
  void button_press(uint32_t key) override {
    if (key == api::Server::RESTART_KEY) {
      ESP_LOGW(TAG, "restart requested from Home Assistant");
      ota::schedule_restart();
    }
  }
  bool save_api_key(const uint8_t *key) override {
    cam::suspend();  // NVS write: keep camera DMA off while the flash cache is disabled
    bool ok = settings::save_api_key(key);
    cam::resume();
    if (ok) {
      g_set.has_api_key = true;
      memcpy(g_set.api_key, key, 32);
      if (g_mdns_started) {
        mdns_service_txt_item_remove("_esphomelib", "_tcp", "api_encryption_supported");
        mdns_service_txt_item_set("_esphomelib", "_tcp", "api_encryption", "Noise_NNpsk0_25519_ChaChaPoly_SHA256");
      }
    }
    return ok;
  }
  uint32_t millis() override { return ::millis(); }
};

// ---------------- status ----------------

namespace status {
std::string name() { return NODE_NAME; }
std::string friendly_name() { return FRIENDLY_NAME; }
std::string json() {
  wifi_ap_record_t ap = {};
  int rssi = esp_wifi_sta_get_ap_info(&ap) == ESP_OK ? ap.rssi : 0;
  esp_ota_img_states_t st = g_ota_state;
  char buf[512];
  snprintf(buf, sizeof(buf),
           "{\"name\":\"%s\",\"version\":\"%s\",\"build\":\"%s %s\",\"uptime_s\":%u,\"reset_reason\":%d,"
           "\"ota_state\":%d,\"valid\":%s,\"partition\":\"%s\",\"ip\":\"%s\",\"mac\":\"%s\",\"wifi_rssi\":%d,"
           "\"wifi_disconnects\":%u,\"heap_internal\":%u,\"heap_internal_min\":%u,\"heap_psram\":%u,"
           "\"api_clients\":%u,\"api_hellos\":%u,\"crash_recorded\":%s,",
           NODE_NAME, FW_VERSION, __DATE__, __TIME__, (unsigned) (millis() / 1000), (int) esp_reset_reason(),
           (int) st, g_valid ? "true" : "false", esp_ota_get_running_partition()->label, g_ip, g_mac.c_str(), rssi,
           (unsigned) g_wifi_disconnects, (unsigned) heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
           (unsigned) heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
           (unsigned) heap_caps_get_free_size(MALLOC_CAP_SPIRAM), (unsigned) (g_api ? g_api->client_count() : 0),
           (unsigned) (g_api ? g_api->hellos() : 0), crashlog::report().empty() ? "false" : "true");
  std::string s = buf;
  s += "\"ble\":" + ble::status_json() + ",\"camera\":" + cam::status_json() + ",\"streams\":" +
       streams::status_json() + "}";
  return s;
}
}  // namespace status

// ---------------- WiFi ----------------

static void wifi_event(void *, esp_event_base_t base, int32_t id, void *data) {
  if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
    esp_wifi_connect();
  } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
    if (g_wifi_up) {
      g_wifi_disconnects++;
      g_wifi_down_since = millis();
    }
    g_wifi_up = false;
    auto *d = static_cast<wifi_event_sta_disconnected_t *>(data);
    ESP_LOGW(TAG, "wifi disconnected, reason %d", d->reason);
    vTaskDelay(pdMS_TO_TICKS(500));
    esp_wifi_connect();
  } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
    auto *e = static_cast<ip_event_got_ip_t *>(data);
    snprintf(g_ip, sizeof(g_ip), IPSTR, IP2STR(&e->ip_info.ip));
    ESP_LOGI(TAG, "wifi connected, ip %s", g_ip);
    g_wifi_up = true;
  }
}

static esp_netif_t *g_sta_netif = nullptr;

static void wifi_init() {
  ESP_ERROR_CHECK(esp_netif_init());
  ESP_ERROR_CHECK(esp_event_loop_create_default());
  g_sta_netif = esp_netif_create_default_wifi_sta();
  wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(esp_wifi_init(&cfg));
  ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
}

static void wifi_start() {
  esp_netif_set_hostname(g_sta_netif, NODE_NAME);
  esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event, nullptr);
  esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event, nullptr);
  wifi_config_t wc = {};
  strncpy(reinterpret_cast<char *>(wc.sta.ssid), g_set.wifi_ssid.c_str(), sizeof(wc.sta.ssid));
  strncpy(reinterpret_cast<char *>(wc.sta.password), g_set.wifi_password.c_str(), sizeof(wc.sta.password));
  wc.sta.threshold.authmode = g_set.wifi_password.empty() ? WIFI_AUTH_OPEN : WIFI_AUTH_WPA2_PSK;
  wc.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
  wc.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
  wc.sta.pmf_cfg.capable = true;
  ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
  ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wc));
  ESP_ERROR_CHECK(esp_wifi_start());
  esp_wifi_set_ps(WIFI_PS_MIN_MODEM);  // required for WiFi/BLE coexistence
}

static void mdns_start() {
  if (mdns_init() != ESP_OK) return;
  mdns_hostname_set(NODE_NAME);
  mdns_instance_name_set(FRIENDLY_NAME);
  std::string mac_plain;
  for (char c : g_mac)
    if (c != ':') mac_plain.push_back(static_cast<char>(tolower(static_cast<unsigned char>(c))));
  mdns_txt_item_t txt[] = {
      {"friendly_name", FRIENDLY_NAME},
      {"version", ESPHOME_COMPAT_VERSION},
      {"mac", mac_plain.c_str()},
      {"platform", "ESP32"},
      {"board", "esp32cam"},
      {"network", "wifi"},
      {g_set.has_api_key ? "api_encryption" : "api_encryption_supported", "Noise_NNpsk0_25519_ChaChaPoly_SHA256"},
      {"project_name", "camproxy.esp32cam"},
      {"project_version", FW_VERSION},
  };
  mdns_service_add(FRIENDLY_NAME, "_esphomelib", "_tcp", 6053, txt, sizeof(txt) / sizeof(txt[0]));
  mdns_service_add(FRIENDLY_NAME, "_http", "_tcp", 80, nullptr, 0);
  mdns_txt_item_t rtsp_txt[] = {{"path", "/mjpeg/1"}};
  mdns_service_add(FRIENDLY_NAME, "_rtsp", "_tcp", 554, rtsp_txt, 1);
  g_mdns_started = true;
  ESP_LOGI(TAG, "mdns started as %s.local", NODE_NAME);
}

// ---------------- main loop ----------------

static void check_health(uint32_t now) {
  static uint32_t no_api_since = 0;
  // Use the state read once at boot: reading otadata maps flash, which briefly disables the cache, and the
  // camera DMA interrupt can then fault ("Cache error" panic). 1.1.1 did this twice a second.
  esp_ota_img_states_t st = g_ota_state;
  bool pending = (st == ESP_OTA_IMG_PENDING_VERIFY);
  if (!g_valid) {
    // New image: confirm it only once WiFi works and Home Assistant has completed an API handshake
    // (or WiFi has been up for 5 minutes). Otherwise restart, and the bootloader rolls back.
    bool ok = g_wifi_up && (g_api->hellos() > 0 || now > 300000);
    if (ok) {
      if (pending) {
        cam::suspend();  // otadata write: keep camera DMA off while the flash cache is disabled
        if (esp_ota_mark_app_valid_cancel_rollback() == ESP_OK) g_ota_state = ESP_OTA_IMG_VALID;
        cam::resume();
      }
      g_valid = true;
      ESP_LOGI(TAG, "firmware marked valid (ota state was %d)", (int) st);
    } else if (pending && now > 420000) {
      ESP_LOGE(TAG, "new firmware never became healthy, restarting to roll back");
      esp_restart();
    } else if (!pending && now > 600000 && !g_wifi_up) {
      g_valid = true;  // not a fresh OTA image; keep trying WiFi below
    }
  }
  // WiFi reboot timeout (like ESPHome's 15 min default)
  if (!g_wifi_up && g_wifi_down_since && now - g_wifi_down_since > 15 * 60000) {
    ESP_LOGE(TAG, "wifi down for 15 minutes, restarting");
    esp_restart();
  }
  // API reboot timeout: nobody connected for 15 minutes while WiFi is up
  if (g_api->client_count() > 0 || !g_wifi_up) {
    no_api_since = now;
  } else if (now - no_api_since > 15 * 60000) {
    ESP_LOGE(TAG, "no API client for 15 minutes, restarting");
    esp_restart();
  }
}

extern "C" void app_main(void) {
  logbuf::install();
  const esp_app_desc_t *desc = esp_app_get_description();
  ESP_LOGI(TAG, "camproxy %s (%s %s), idf %s", FW_VERSION, desc->date, desc->time, desc->idf_ver);

  esp_err_t err = nvs_flash_init();
  if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    nvs_flash_erase();
    nvs_flash_init();
  }

  crashlog::boot();
  esp_ota_get_state_partition(esp_ota_get_running_partition(), &g_ota_state);
  settings::migrate_from_build();
  settings::load(g_set);
  ESP_LOGI(TAG, "device %s, wifi %s, api key %s, update password %s", g_set.node_name.c_str(),
           settings::provisioned(g_set) ? "configured" : "NOT configured", g_set.has_api_key ? "set" : "not set (HA will provision)",
           g_set.ota_password.empty() ? "NOT set" : "set");
  if (!settings::provisioned(g_set)) {
    wifi_init();
    provision::run();  // never returns
  }

  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_WIFI_STA);
  char macs[18];
  snprintf(macs, sizeof(macs), "%02X:%02X:%02X:%02X:%02X:%02X", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  g_mac = macs;

  // Camera first, while internal DMA-capable memory is plentiful.
  cam::start();
  wifi_init();
  wifi_start();

  api::Config cfg;
  cfg.name = NODE_NAME;
  cfg.friendly_name = FRIENDLY_NAME;
  cfg.mac = g_mac;
  uint8_t btmac[6];
  esp_read_mac(btmac, ESP_MAC_BT);
  char bts[18];
  snprintf(bts, sizeof(bts), "%02X:%02X:%02X:%02X:%02X:%02X", btmac[0], btmac[1], btmac[2], btmac[3], btmac[4],
           btmac[5]);
  cfg.bt_mac = bts;
  cfg.esphome_version = ESPHOME_COMPAT_VERSION;
  cfg.compilation_time = std::string(desc->date) + ", " + desc->time;
  cfg.model = "esp32cam";
  cfg.manufacturer = "Espressif";
  cfg.project_name = "camproxy.esp32cam";
  cfg.project_version = FW_VERSION;
  cfg.server_info = std::string("camproxy ") + FW_VERSION;
  cfg.has_camera = cam::ok();
  cfg.use_noise = g_set.has_api_key;
  if (g_set.has_api_key) memcpy(cfg.psk, g_set.api_key, 32);
  cfg.ble_feature_flags = api::FEATURE_PASSIVE_SCAN | api::FEATURE_ACTIVE_CONNECTIONS |
                          api::FEATURE_REMOTE_CACHING | api::FEATURE_CACHE_CLEARING |
                          api::FEATURE_RAW_ADVERTISEMENTS | api::FEATURE_STATE_AND_MODE;
  static Backend backend;
  static api::Server server(cfg, &backend);
  g_api = &server;

  bool bt_ok = ble::start(&server);
  if (!bt_ok) {
    ESP_LOGE(TAG, "bluetooth failed to start");
  }
  logbuf::attach(&server);

  // OTA first: it is the way to recover from anything else going wrong.
  ota::set_password(g_set.ota_password);
  ota::start();
  web::start();
  streams::start(g_set.friendly_name.c_str());

  uint32_t last_tick = 0;
  bool api_started = false;
  hangwatch::start();
  for (;;) {
    uint32_t now = millis();
    if (!api_started) {
      hangwatch::beat("api start");
      api_started = server.start();
      if (!api_started) vTaskDelay(pdMS_TO_TICKS(500));
    }
    if (g_wifi_up && !g_mdns_started) {
      hangwatch::beat("mdns start");
      mdns_start();
    }
    hangwatch::beat("api loop");
    server.loop_once(20);
    if (now - last_tick >= 500) {
      last_tick = now;
      hangwatch::beat("ble tick");
      ble::tick(now);
      hangwatch::beat("health check");
      check_health(now);
    }
  }
}
