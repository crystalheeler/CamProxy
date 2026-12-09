// Firmware updates:
//  - ESPHome OTA protocol (v2) on TCP 3232, so ESPHome Builder / `esphome upload` can flash this device
//    (that is also the way back to ESPHome firmware).
//  - Raw image POST on http://<ip>/update (handled in web.cpp through ota::Writer).
#include "ota.h"
#include "camera.h"

#include <cerrno>
#include <cstring>

#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>

#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mbedtls/md5.h"
#include "mbedtls/sha256.h"
#include "esp_random.h"
#include <string>

static const char *TAG = "ota";

namespace ota {

volatile bool g_in_progress = false;

bool Writer::begin(size_t size) {
  part_ = esp_ota_get_next_update_partition(nullptr);
  if (!part_) {
    error_ = "no update partition";
    return false;
  }
  if (size && size > part_->size) {
    error_ = "image larger than partition";
    return false;
  }
  cam::suspend();  // camera DMA + flash writes don't mix
  esp_err_t err = esp_ota_begin(part_, size ? size : OTA_SIZE_UNKNOWN, &handle_);
  if (err != ESP_OK) {
    error_ = esp_err_to_name(err);
    return false;
  }
  g_in_progress = true;
  active_ = true;
  written_ = 0;
  return true;
}

bool Writer::write(const uint8_t *data, size_t len) {
  if (!active_) return false;
  if (written_ == 0 && len && data[0] != 0xE9) {
    error_ = "not an ESP32 app image";
    abort();
    return false;
  }
  esp_err_t err = esp_ota_write(handle_, data, len);
  if (err != ESP_OK) {
    error_ = esp_err_to_name(err);
    abort();
    return false;
  }
  written_ += len;
  return true;
}

bool Writer::finish() {
  if (!active_) return false;
  active_ = false;
  esp_err_t err = esp_ota_end(handle_);
  if (err == ESP_OK) err = esp_ota_set_boot_partition(part_);
  g_in_progress = false;
  if (err != ESP_OK) {
    error_ = esp_err_to_name(err);
    schedule_restart();  // bring the camera back
    return false;
  }
  ESP_LOGI(TAG, "update written to %s (%u bytes)", part_->label, (unsigned) written_);
  return true;
}

void Writer::abort() {
  if (active_) {
    esp_ota_abort(handle_);
    ESP_LOGW(TAG, "update aborted; restarting to bring the camera back");
    schedule_restart();
  }
  active_ = false;
  g_in_progress = false;
}

Writer::~Writer() { abort(); }

static void restart_task(void *) {
  vTaskDelay(pdMS_TO_TICKS(1500));
  esp_restart();
}

void schedule_restart() { xTaskCreate(restart_task, "restart", 2048, nullptr, 10, nullptr); }

// ---------------- ESPHome OTA protocol ----------------

static bool read_exact(int fd, uint8_t *buf, size_t n) {
  while (n) {
    ssize_t r = recv(fd, buf, n, 0);
    if (r <= 0) return false;
    buf += r;
    n -= r;
  }
  return true;
}

static bool send_byte(int fd, uint8_t b) { return send(fd, &b, 1, 0) == 1; }

static std::string g_password;
void set_password(const std::string &pw) { g_password = pw; }
bool check_password(const std::string &pw) {
  if (g_password.empty() || pw.size() != g_password.size()) return false;
  uint8_t d = 0;
  for (size_t i = 0; i < pw.size(); i++) d |= static_cast<uint8_t>(pw[i] ^ g_password[i]);
  return d == 0;
}

static void sha256_hex(const std::string &in, char out[65]) {
  uint8_t h[32];
  mbedtls_sha256(reinterpret_cast<const uint8_t *>(in.data()), in.size(), h, 0);
  for (int i = 0; i < 32; i++) snprintf(out + i * 2, 3, "%02x", h[i]);
}

// ESPHome SHA256 challenge auth. Returns true when the client proved it knows the password.
static bool authenticate(int fd, uint8_t features) {
  if (!(features & 0x02)) {
    ESP_LOGW(TAG, "OTA client does not support SHA256 auth");
    send_byte(fd, 0x82);
    return false;
  }
  uint8_t rnd[16];
  esp_fill_random(rnd, sizeof(rnd));
  char nonce[65];
  sha256_hex(std::string(reinterpret_cast<char *>(rnd), sizeof(rnd)), nonce);
  uint8_t out[65];
  out[0] = 0x02;
  memcpy(out + 1, nonce, 64);
  if (send(fd, out, sizeof(out), 0) != static_cast<ssize_t>(sizeof(out))) return false;
  char in[128];
  if (!read_exact(fd, reinterpret_cast<uint8_t *>(in), sizeof(in))) return false;
  char expect[65];
  sha256_hex(g_password + std::string(nonce, 64) + std::string(in, 64), expect);
  uint8_t d = 0;
  for (int i = 0; i < 64; i++) d |= static_cast<uint8_t>(tolower(static_cast<unsigned char>(in[64 + i])) ^ expect[i]);
  if (d != 0) {
    ESP_LOGW(TAG, "OTA password mismatch");
    send_byte(fd, 0x82);
    return false;
  }
  return true;
}

static void handle_client(int fd) {
  timeval tv{20, 0};
  setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
  setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
  int one = 1;
  setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));

  static const uint8_t MAGIC[5] = {0x6C, 0x26, 0xF7, 0x5C, 0x45};
  uint8_t buf[1460];
  if (!read_exact(fd, buf, 5)) return;
  if (memcmp(buf, MAGIC, 5) != 0) {
    send_byte(fd, 0x80);
    return;
  }
  uint8_t ver[2] = {0x00, 0x02};
  send(fd, ver, 2, 0);
  uint8_t features;
  if (!read_exact(fd, &features, 1)) return;
  bool extended = features & 0x04;
  if (extended) {
    uint8_t ff[2] = {0x48, 0x00};  // feature flags: none (no compression, no encryption)
    send(fd, ff, 2, 0);
  } else {
    send_byte(fd, 0x40);  // header ok
  }
  if (g_password.empty()) {
    ESP_LOGW(TAG, "OTA refused: no update password set");
    send_byte(fd, 0x82);
    return;
  }
  if (!authenticate(fd, features)) return;
  send_byte(fd, 0x41);  // auth ok
  if (extended) {
    uint8_t type;
    if (!read_exact(fd, &type, 1)) return;
    if (type != 0) {
      send_byte(fd, 0x8E);
      return;
    }
  }
  uint8_t sz[4];
  if (!read_exact(fd, sz, 4)) return;
  size_t size = (sz[0] << 24) | (sz[1] << 16) | (sz[2] << 8) | sz[3];
  ESP_LOGI(TAG, "ESPHome OTA: receiving %u bytes", (unsigned) size);
  Writer w;
  if (!w.begin(size)) {
    ESP_LOGE(TAG, "begin failed: %s", w.error());
    send_byte(fd, 0x81);
    return;
  }
  send_byte(fd, 0x42);
  char md5hex[33] = {0};
  if (!read_exact(fd, reinterpret_cast<uint8_t *>(md5hex), 32)) return;
  send_byte(fd, 0x43);

  mbedtls_md5_context md5;
  mbedtls_md5_init(&md5);
  mbedtls_md5_starts(&md5);
  size_t total = 0, acked = 0;
  while (total < size) {
    size_t want = size - total;
    if (want > sizeof(buf)) want = sizeof(buf);
    ssize_t r = recv(fd, buf, want, 0);
    if (r <= 0) {
      ESP_LOGE(TAG, "connection lost at %u/%u", (unsigned) total, (unsigned) size);
      mbedtls_md5_free(&md5);
      return;
    }
    if (!w.write(buf, r)) {
      ESP_LOGE(TAG, "write failed: %s", w.error());
      send_byte(fd, 0x83);
      mbedtls_md5_free(&md5);
      return;
    }
    mbedtls_md5_update(&md5, buf, r);
    total += r;
    while (acked + 8192 <= total || (total == size && acked < size)) {
      send_byte(fd, 0x47);  // chunk ok (v2)
      acked += 8192;
    }
  }
  uint8_t digest[16];
  mbedtls_md5_finish(&md5, digest);
  mbedtls_md5_free(&md5);
  char hex[33];
  for (int i = 0; i < 16; i++) sprintf(hex + 2 * i, "%02x", digest[i]);
  send_byte(fd, 0x44);  // receive ok
  if (strncasecmp(hex, md5hex, 32) != 0) {
    ESP_LOGE(TAG, "md5 mismatch");
    send_byte(fd, 0x8B);
    return;
  }
  if (!w.finish()) {
    ESP_LOGE(TAG, "finish failed: %s", w.error());
    send_byte(fd, 0x84);
    return;
  }
  send_byte(fd, 0x45);  // update end ok
  uint8_t ack;
  timeval t2{2, 0};
  setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &t2, sizeof(t2));
  recv(fd, &ack, 1, 0);
  ESP_LOGI(TAG, "ESPHome OTA complete, restarting");
  schedule_restart();
}

static void server_task(void *) {
  int lfd = socket(AF_INET, SOCK_STREAM, 0);
  int one = 1;
  setsockopt(lfd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
  sockaddr_in a{};
  a.sin_family = AF_INET;
  a.sin_port = htons(3232);
  a.sin_addr.s_addr = htonl(INADDR_ANY);
  if (bind(lfd, reinterpret_cast<sockaddr *>(&a), sizeof(a)) != 0 || listen(lfd, 1) != 0) {
    ESP_LOGE(TAG, "listen 3232 failed");
    vTaskDelete(nullptr);
  }
  ESP_LOGI(TAG, "ESPHome OTA listening on 3232");
  for (;;) {
    int fd = accept(lfd, nullptr, nullptr);
    if (fd < 0) {
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }
    handle_client(fd);
    close(fd);
  }
}

void start() { xTaskCreate(server_task, "ota", 6144, nullptr, 6, nullptr); }

}  // namespace ota
