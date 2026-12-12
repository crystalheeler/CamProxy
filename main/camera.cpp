// OV2640 capture loop for the AI-Thinker ESP32-CAM. A single task owns the driver and
// publishes the newest JPEG; RTSP, MJPEG, snapshots and the native API all read from it.
#include "camera.h"

#include <condition_variable>
#include <cstring>
#include <mutex>

#include "esp_camera.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "cam";

namespace cam {

static std::mutex g_mu;
static std::condition_variable g_cv;
static std::shared_ptr<const std::string> g_frame;
static uint32_t g_seq = 0;
static volatile int64_t g_demand_until = 0;
static bool g_ok = false;
static uint16_t g_w = 0, g_h = 0;
static uint32_t g_frames = 0, g_errors = 0;
static float g_fps = 0;
static volatile bool g_suspend_req = false;
static volatile bool g_suspended = false;
static volatile bool g_resume_req = false;
static camera_config_t g_cfg = {};

static int64_t now_us() { return esp_timer_get_time(); }

void demand() { g_demand_until = now_us() + 4000000; }

bool ok() { return g_ok; }

void suspend() {
  if (!g_ok || g_suspended) return;
  g_suspend_req = true;
  for (int i = 0; i < 40 && !g_suspended; i++) vTaskDelay(pdMS_TO_TICKS(50));
}

void resume() {
  if (!g_suspended) return;
  g_resume_req = true;
  for (int i = 0; i < 60 && g_suspended; i++) vTaskDelay(pdMS_TO_TICKS(50));
}
uint16_t width() { return g_w; }
uint16_t height() { return g_h; }

static void task(void *) {
  int64_t fps_t0 = now_us();
  uint32_t fps_n = 0;
  for (;;) {
    if (g_suspend_req) {
      // Stop the sensor and its DMA before flash writes (OTA): camera DMA into PSRAM while
      // the flash cache is disabled can trip the interrupt watchdog. Restart restores it.
      esp_camera_deinit();
      g_ok = false;
      g_suspend_req = false;
      g_suspended = true;
      ESP_LOGW(TAG, "camera stopped for a flash write");
      while (!g_resume_req) vTaskDelay(pdMS_TO_TICKS(20));
      g_resume_req = false;
      esp_err_t err = esp_camera_init(&g_cfg);
      g_ok = err == ESP_OK;
      g_suspended = false;
      ESP_LOGW(TAG, "camera restarted: %s", esp_err_to_name(err));
      continue;
    }
    if (now_us() > g_demand_until) {
      vTaskDelay(pdMS_TO_TICKS(50));
      continue;
    }
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
      g_errors++;
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }
    if (fb->format == PIXFORMAT_JPEG && fb->len > 100) {
      auto s = std::make_shared<std::string>(reinterpret_cast<const char *>(fb->buf), fb->len);
      g_w = fb->width;
      g_h = fb->height;
      {
        std::lock_guard<std::mutex> lk(g_mu);
        g_frame = s;
        g_seq++;
      }
      g_cv.notify_all();
      g_frames++;
      fps_n++;
    }
    esp_camera_fb_return(fb);
    int64_t t = now_us();
    if (t - fps_t0 > 5000000) {
      g_fps = fps_n * 1e6f / (t - fps_t0);
      fps_t0 = t;
      fps_n = 0;
    }
    vTaskDelay(1);  // let lower priority work run
  }
}

std::shared_ptr<const std::string> frame(uint32_t after_seq, uint32_t *seq, uint32_t wait_ms) {
  demand();
  std::unique_lock<std::mutex> lk(g_mu);
  if (!g_cv.wait_for(lk, std::chrono::milliseconds(wait_ms), [&] { return g_frame && g_seq != after_seq; }))
    return nullptr;
  *seq = g_seq;
  return g_frame;
}

bool start() {
  camera_config_t c = {};
  c.pin_pwdn = 32;
  c.pin_reset = -1;
  c.pin_xclk = 0;
  c.pin_sccb_sda = 26;
  c.pin_sccb_scl = 27;
  c.pin_d7 = 35;
  c.pin_d6 = 34;
  c.pin_d5 = 39;
  c.pin_d4 = 36;
  c.pin_d3 = 21;
  c.pin_d2 = 19;
  c.pin_d1 = 18;
  c.pin_d0 = 5;
  c.pin_vsync = 25;
  c.pin_href = 23;
  c.pin_pclk = 22;
  c.xclk_freq_hz = 20000000;
  c.ledc_timer = LEDC_TIMER_0;
  c.ledc_channel = LEDC_CHANNEL_0;
  c.pixel_format = PIXFORMAT_JPEG;
  c.frame_size = FRAMESIZE_SVGA;
  c.jpeg_quality = 12;
  c.fb_count = 2;
  c.fb_location = CAMERA_FB_IN_PSRAM;
  c.grab_mode = CAMERA_GRAB_LATEST;
  g_cfg = c;
  esp_err_t err = esp_camera_init(&c);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "camera init failed: %s", esp_err_to_name(err));
    return false;
  }
  sensor_t *s = esp_camera_sensor_get();
  if (s) ESP_LOGI(TAG, "sensor PID 0x%02x", s->id.PID);
  g_ok = true;
  xTaskCreatePinnedToCore(task, "cam", 4096, nullptr, 5, nullptr, 1);
  return true;
}

std::string status_json() {
  char buf[160];
  snprintf(buf, sizeof(buf), "{\"ok\":%s,\"width\":%u,\"height\":%u,\"frames\":%u,\"errors\":%u,\"fps\":%.1f}",
           g_ok ? "true" : "false", g_w, g_h, (unsigned) g_frames, (unsigned) g_errors, g_fps);
  return buf;
}

}  // namespace cam
