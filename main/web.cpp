// Port 80: status page, JSON status, logs, snapshot, firmware upload, reboot.
#include "web.h"

#include <cstring>
#include <string>

#include "camera.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "logbuf.h"
#include "crashlog.h"
#include "hangwatch.h"
#include "ota.h"
#include "status.h"
#include "mbedtls/base64.h"

static const char *TAG = "web";

namespace web {

// HTTP Basic auth against the update password (any user name).
static bool authorized(httpd_req_t *req) {
  char hdr[160];
  if (httpd_req_get_hdr_value_str(req, "Authorization", hdr, sizeof(hdr)) == ESP_OK && strncmp(hdr, "Basic ", 6) == 0) {
    unsigned char dec[120];
    size_t n = 0;
    if (mbedtls_base64_decode(dec, sizeof(dec) - 1, &n, reinterpret_cast<unsigned char *>(hdr + 6), strlen(hdr + 6)) == 0) {
      dec[n] = 0;
      const char *colon = strchr(reinterpret_cast<char *>(dec), ':');
      if (colon && ota::check_password(colon + 1)) return true;
    }
  }
  httpd_resp_set_status(req, "401 Unauthorized");
  httpd_resp_set_hdr(req, "WWW-Authenticate", "Basic realm=\"CamProxy\"");
  httpd_resp_sendstr(req, "update password required\n");
  return false;
}

static esp_err_t h_root(httpd_req_t *req) {
  std::string html =
      "<!doctype html><html><head><meta name=viewport content='width=device-width'><title>" + status::name() +
      "</title><style>body{font-family:sans-serif;margin:16px;max-width:900px}pre{background:#f4f4f4;padding:8px;"
      "white-space:pre-wrap}img{max-width:100%}</style></head><body><h2>" +
      status::friendly_name() +
      "</h2><p>RTSP: <code>rtsp://<span class=h></span>:554/mjpeg/1</code><br>MJPEG: <a class=m "
      "href=''>http://<span class=h></span>:81/stream</a><br>Snapshot: <a href='/capture'>/capture</a> | "
      "<a href='/status'>/status</a> | <a href='/logs'>/logs</a></p><img id=v><pre id=s></pre><script>"
      "var h=location.hostname;document.querySelectorAll('.h').forEach(e=>e.textContent=h);"
      "document.querySelector('.m').href='http://'+h+':81/stream';document.getElementById('v').src='http://'+h+"
      "':81/stream';fetch('/status').then(r=>r.json()).then(j=>{document.getElementById('s').textContent="
      "JSON.stringify(j,null,1)});</script></body></html>";
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, html.data(), html.size());
}

static esp_err_t h_status(httpd_req_t *req) {
  std::string j = status::json();
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, j.data(), j.size());
}

static esp_err_t h_crash(httpd_req_t *req) {
  if (!authorized(req)) return ESP_OK;
  std::string t = crashlog::report();
  if (t.empty()) t = "no crash recorded\n";
  httpd_resp_set_type(req, "text/plain; charset=utf-8");
  return httpd_resp_send(req, t.data(), t.size());
}

static esp_err_t h_logs(httpd_req_t *req) {
  if (!authorized(req)) return ESP_OK;
  std::string t = logbuf::dump();
  httpd_resp_set_type(req, "text/plain; charset=utf-8");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, t.data(), t.size());
}

static esp_err_t h_capture(httpd_req_t *req) {
  uint32_t seq;
  auto img = cam::frame(0, &seq, 3000);
  if (!img) {
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no frame");
    return ESP_OK;
  }
  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, img->data(), img->size());
}

static esp_err_t h_update(httpd_req_t *req) {
  if (!authorized(req)) return ESP_OK;
  ota::Writer w;
  if (!w.begin(req->content_len)) {
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, w.error());
    return ESP_OK;
  }
  static uint8_t buf[2048];
  size_t left = req->content_len;
  while (left) {
    int r = httpd_req_recv(req, reinterpret_cast<char *>(buf), left < sizeof(buf) ? left : sizeof(buf));
    if (r == HTTPD_SOCK_ERR_TIMEOUT) continue;
    if (r <= 0) {
      w.abort();
      return ESP_FAIL;
    }
    if (!w.write(buf, r)) {
      httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, w.error());
      return ESP_OK;
    }
    left -= r;
  }
  if (!w.finish()) {
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, w.error());
    return ESP_OK;
  }
  httpd_resp_sendstr(req, "OK, restarting\n");
  ota::schedule_restart();
  return ESP_OK;
}

static esp_err_t h_reboot(httpd_req_t *req) {
  if (!authorized(req)) return ESP_OK;
  httpd_resp_sendstr(req, "restarting\n");
  ota::schedule_restart();
  return ESP_OK;
}

// Testing the hang watchdog: POST /testhang (main loop) or /testhang?net (network task). The board
// freezes on purpose and the watchdog should restart it within about 1.5 minutes.
static esp_err_t h_testhang(httpd_req_t *req) {
  if (!authorized(req)) return ESP_OK;
  char q[16] = {0};
  bool net = httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK && strncmp(q, "net", 3) == 0;
  httpd_resp_sendstr(req, net ? "blocking the network task\n" : "blocking the main loop\n");
  hangwatch::test_hang(net);
  return ESP_OK;
}

void start() {
  httpd_handle_t srv = nullptr;
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port = 80;
  cfg.ctrl_port = 32768;
  cfg.max_uri_handlers = 12;
  cfg.stack_size = 6144;
  cfg.lru_purge_enable = true;
  cfg.recv_wait_timeout = 10;
  cfg.max_open_sockets = 4;
  if (httpd_start(&srv, &cfg) != ESP_OK) {
    ESP_LOGE(TAG, "httpd start failed");
    return;
  }
  const httpd_uri_t uris[] = {
      {"/", HTTP_GET, h_root, nullptr},
      {"/status", HTTP_GET, h_status, nullptr},
      {"/logs", HTTP_GET, h_logs, nullptr},
      {"/crash", HTTP_GET, h_crash, nullptr},
      {"/capture", HTTP_GET, h_capture, nullptr},
      {"/snapshot.jpg", HTTP_GET, h_capture, nullptr},
      {"/jpg", HTTP_GET, h_capture, nullptr},
      {"/update", HTTP_POST, h_update, nullptr},
      {"/reboot", HTTP_POST, h_reboot, nullptr},
      {"/testhang", HTTP_POST, h_testhang, nullptr},
  };
  for (auto &u : uris) httpd_register_uri_handler(srv, &u);
  ESP_LOGI(TAG, "web server on 80");
}

}  // namespace web
