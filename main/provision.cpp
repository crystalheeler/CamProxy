#include "provision.h"

#include <cstring>
#include <string>

#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
#include "settings.h"

static const char *TAG = "provision";

namespace provision {

static std::string html_escape(const std::string &in) {
  std::string o;
  for (char c : in) {
    switch (c) {
      case '&': o += "&amp;"; break;
      case '<': o += "&lt;"; break;
      case '>': o += "&gt;"; break;
      case '"': o += "&quot;"; break;
      default: o += c;
    }
  }
  return o;
}

static std::string url_decode(const std::string &in) {
  std::string o;
  for (size_t i = 0; i < in.size(); i++) {
    if (in[i] == '+') {
      o += ' ';
    } else if (in[i] == '%' && i + 2 < in.size()) {
      o += static_cast<char>(strtol(in.substr(i + 1, 2).c_str(), nullptr, 16));
      i += 2;
    } else {
      o += in[i];
    }
  }
  return o;
}

static std::string form_field(const std::string &body, const char *name) {
  std::string key = std::string(name) + "=";
  size_t p = 0;
  while ((p = body.find(key, p)) != std::string::npos) {
    if (p == 0 || body[p - 1] == '&') {
      size_t e = body.find('&', p);
      return url_decode(body.substr(p + key.size(), e == std::string::npos ? std::string::npos : e - p - key.size()));
    }
    p += key.size();
  }
  return "";
}

static std::string g_networks;  // <option> list from the last scan

static void scan() {
  wifi_scan_config_t sc = {};
  if (esp_wifi_scan_start(&sc, true) != ESP_OK) return;
  uint16_t n = 20;
  wifi_ap_record_t recs[20];
  esp_wifi_scan_get_ap_records(&n, recs);
  g_networks.clear();
  for (int i = 0; i < n; i++) {
    std::string ssid(reinterpret_cast<char *>(recs[i].ssid));
    if (ssid.empty() || g_networks.find("\"" + html_escape(ssid) + "\"") != std::string::npos) continue;
    g_networks += "<option value=\"" + html_escape(ssid) + "\">" + html_escape(ssid) + " (" +
                  std::to_string(recs[i].rssi) + " dBm)</option>";
  }
}

static const char *STYLE =
    "<style>body{font-family:sans-serif;max-width:420px;margin:24px auto;padding:0 12px}"
    "label{display:block;margin-top:12px}input,select{width:100%;padding:8px;box-sizing:border-box}"
    "button{margin-top:18px;padding:10px;width:100%}.n{color:#666;font-size:.9em}</style>";

static esp_err_t h_root(httpd_req_t *req) {
  settings::Settings s;
  settings::load(s);
  std::string p = "<!DOCTYPE html><html><head><meta name=viewport content='width=device-width'>"
                  "<title>CamProxy setup</title>";
  p += STYLE;
  p += "</head><body><h2>CamProxy setup</h2><form method=post action=/save>"
       "<label>WiFi network<select name=ssid_sel><option value=''>(type below)</option>" +
       g_networks +
       "</select></label><label>or network name<input name=ssid maxlength=32></label>"
       "<label>WiFi password<input name=pass type=password maxlength=64></label>"
       "<label>Device name<input name=name maxlength=31 value=\"" +
       html_escape(s.node_name) +
       "\"></label><label>Friendly name<input name=fname maxlength=63 value=\"" + html_escape(s.friendly_name) +
       "\"></label><label>Update password (min 12 chars)<input name=otapw type=password minlength=12 "
       "maxlength=64 required></label>"
       "<p class=n>The update password protects firmware updates and reboots. Home Assistant sets the API "
       "encryption key itself when it adopts the device.</p><button>Save and restart</button></form></body></html>";
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, p.data(), p.size());
}

static void restart_task(void *) {
  vTaskDelay(pdMS_TO_TICKS(1500));
  esp_restart();
}

static bool valid_name(const std::string &n) {
  if (n.empty() || n.size() > 31) return false;
  for (char c : n)
    if (!(isalnum(static_cast<unsigned char>(c)) || c == '-')) return false;
  return true;
}

static esp_err_t h_save(httpd_req_t *req) {
  if (req->content_len > 2048) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "too large");
  std::string body(req->content_len, '\0');
  size_t got = 0;
  while (got < body.size()) {
    int r = httpd_req_recv(req, &body[got], body.size() - got);
    if (r <= 0) return ESP_FAIL;
    got += r;
  }
  std::string ssid = form_field(body, "ssid");
  if (ssid.empty()) ssid = form_field(body, "ssid_sel");
  std::string pass = form_field(body, "pass");
  std::string name = form_field(body, "name");
  std::string fname = form_field(body, "fname");
  std::string otapw = form_field(body, "otapw");
  const char *err = nullptr;
  if (ssid.empty() || ssid.size() > 32) err = "Network name is required.";
  else if (pass.size() > 64 || (!pass.empty() && pass.size() < 8)) err = "WiFi password must be 8-64 characters.";
  else if (!valid_name(name)) err = "Device name: letters, digits and dashes only.";
  else if (fname.empty() || fname.size() > 63) err = "Friendly name is required.";
  else if (otapw.size() < 12 || otapw.size() > 64) err = "Update password must be 12-64 characters.";
  if (err) {
    std::string p = std::string("<!DOCTYPE html><html><body><p>") + err + "</p><a href=/>Back</a></body></html>";
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, p.data(), p.size());
  }
  bool ok = settings::save_names(name, fname) && settings::save_ota_password(otapw) && settings::save_wifi(ssid, pass);
  const char *msg = ok ? "<!DOCTYPE html><html><body><p>Saved. CamProxy is restarting and will join your "
                         "network. This hotspot will disappear.</p></body></html>"
                       : "<!DOCTYPE html><html><body><p>Saving failed.</p></body></html>";
  httpd_resp_set_type(req, "text/html");
  httpd_resp_send(req, msg, HTTPD_RESP_USE_STRLEN);
  if (ok) {
    ESP_LOGW(TAG, "settings saved, restarting");
    xTaskCreate(restart_task, "restart", 2048, nullptr, 5, nullptr);
  }
  return ESP_OK;
}

static esp_err_t h_redirect(httpd_req_t *req, httpd_err_code_t) {
  httpd_resp_set_status(req, "302 Found");
  httpd_resp_set_hdr(req, "Location", "http://192.168.4.1/");
  return httpd_resp_send(req, nullptr, 0);
}

// Answers every DNS A query with 192.168.4.1 so phones open the setup page.
static void dns_task(void *) {
  int fd = socket(AF_INET, SOCK_DGRAM, 0);
  sockaddr_in a = {};
  a.sin_family = AF_INET;
  a.sin_port = htons(53);
  bind(fd, reinterpret_cast<sockaddr *>(&a), sizeof(a));
  uint8_t buf[512];
  for (;;) {
    sockaddr_in from;
    socklen_t fl = sizeof(from);
    int n = recvfrom(fd, buf, sizeof(buf) - 16, 0, reinterpret_cast<sockaddr *>(&from), &fl);
    if (n < 12) continue;
    buf[2] = 0x81;  // response, recursion desired
    buf[3] = 0x80;  // recursion available, no error
    buf[6] = 0; buf[7] = 1;  // one answer
    buf[8] = buf[9] = buf[10] = buf[11] = 0;
    const uint8_t ans[] = {0xC0, 0x0C, 0, 1, 0, 1, 0, 0, 0, 60, 0, 4, 192, 168, 4, 1};
    memcpy(buf + n, ans, sizeof(ans));
    sendto(fd, buf, n + sizeof(ans), 0, reinterpret_cast<sockaddr *>(&from), fl);
  }
}

void run() {
  std::string ap = "CamProxy-" + settings::mac_suffix();
  ESP_LOGW(TAG, "no WiFi configured: starting setup hotspot %s", ap.c_str());
  esp_netif_create_default_wifi_ap();
  esp_wifi_set_mode(WIFI_MODE_APSTA);
  wifi_config_t wc = {};
  memcpy(wc.ap.ssid, ap.c_str(), ap.size());
  wc.ap.ssid_len = ap.size();
  wc.ap.channel = 1;
  wc.ap.max_connection = 2;
  wc.ap.authmode = WIFI_AUTH_OPEN;
  esp_wifi_set_config(WIFI_IF_AP, &wc);
  esp_wifi_start();
  scan();

  httpd_handle_t srv = nullptr;
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  if (httpd_start(&srv, &cfg) == ESP_OK) {
    httpd_uri_t root = {"/", HTTP_GET, h_root, nullptr};
    httpd_uri_t save = {"/save", HTTP_POST, h_save, nullptr};
    httpd_register_uri_handler(srv, &root);
    httpd_register_uri_handler(srv, &save);
    httpd_register_err_handler(srv, HTTPD_404_NOT_FOUND, h_redirect);
  }
  xTaskCreate(dns_task, "dns", 3072, nullptr, 5, nullptr);
  // Rescan now and then so the list stays fresh; never leave this mode without a restart.
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(60000));
    scan();
  }
}

}  // namespace provision
