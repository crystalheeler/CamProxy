#include "crashlog.h"

#include <cstdio>
#include <cstring>

#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_debug_helpers.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_private/panic_internal.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "logbuf.h"
#include "nvs.h"
#include "xtensa_context.h"
#if CONFIG_SPIRAM
#include "esp_private/esp_psram_extram.h"
#endif

static const char *TAG = "crash";
static constexpr uint32_t MAGIC = 0xC4A5F00Du;
static constexpr int DEPTH = 24;

struct Record {
  uint32_t magic;
  uint32_t core;
  uint32_t exception;
  uint32_t pc, excvaddr, exccause;
  uint32_t uptime_s;
  uint32_t n;
  uint32_t bt[DEPTH];
  char reason[96];
  char task[16];
  uint32_t magic2;
};
static RTC_NOINIT_ATTR Record g_rec;
static std::string g_report;

extern "C" char *g_panic_abort_details;
extern "C" void __real_esp_panic_handler(panic_info_t *info);
static inline uint32_t fix_pc(uint32_t pc) {
  return (pc & 0x80000000) ? ((pc & 0x3fffffff) | 0x40000000) : pc;
}

extern "C" IRAM_ATTR void __wrap_esp_panic_handler(panic_info_t *info) {
  Record &r = g_rec;
  r.magic = 0;
  r.core = info->core;
  r.exception = info->exception;
  r.uptime_s = static_cast<uint32_t>(esp_timer_get_time() / 1000000);
  r.reason[0] = 0;
  // abort()/esp_system_abort() (the hang watchdog) arrive as "IllegalInstruction"; their text is in the details.
  const char *why = g_panic_abort_details ? g_panic_abort_details : info->reason;
  if (why) {
    size_t i = 0;
    for (; i < sizeof(r.reason) - 1 && why[i]; i++) r.reason[i] = why[i];
    r.reason[i] = 0;
  }
  const char *tn = pcTaskGetName(nullptr);
  r.task[0] = 0;
  if (tn) {
    size_t i = 0;
    for (; i < sizeof(r.task) - 1 && tn[i]; i++) r.task[i] = tn[i];
    r.task[i] = 0;
  }
  r.n = 0;
  r.pc = r.excvaddr = r.exccause = 0;
  const XtExcFrame *f = static_cast<const XtExcFrame *>(info->frame);
  if (f) {
    r.pc = f->pc;
    r.excvaddr = f->excvaddr;
    r.exccause = f->exccause;
    esp_backtrace_frame_t fr = {static_cast<uint32_t>(f->pc), static_cast<uint32_t>(f->a1),
                                static_cast<uint32_t>(f->a0), f};
    r.bt[r.n++] = fix_pc(fr.pc);
    while (r.n < DEPTH && fr.next_pc && esp_backtrace_get_next_frame(&fr)) r.bt[r.n++] = fix_pc(fr.pc);
  }
  r.magic = MAGIC;
  r.magic2 = MAGIC;
#if CONFIG_SPIRAM && CONFIG_IDF_TARGET_ESP32
  esp_psram_extram_writeback_cache();  // push the log ring out to PSRAM before the reset
#endif
  __real_esp_panic_handler(info);
}

namespace crashlog {

static const char *reset_name(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_PANIC: return "panic";
    case ESP_RST_INT_WDT: return "interrupt watchdog";
    case ESP_RST_TASK_WDT: return "task watchdog";
    case ESP_RST_WDT: return "RTC watchdog or RST button";
    case ESP_RST_BROWNOUT: return "brownout";
    default: return "other";
  }
}

void boot() {
  esp_reset_reason_t rr = esp_reset_reason();
  bool crashed = rr == ESP_RST_PANIC || rr == ESP_RST_INT_WDT || rr == ESP_RST_TASK_WDT || rr == ESP_RST_WDT ||
                 rr == ESP_RST_BROWNOUT;
  bool have_rec = g_rec.magic == MAGIC && g_rec.magic2 == MAGIC && g_rec.n <= DEPTH;
  g_rec.magic = 0;
  if (crashed) {
    std::string s;
    char b[320];
    snprintf(b, sizeof(b), "reset reason: %s (%d)\n", reset_name(rr), (int) rr);
    s += b;
    if (have_rec) {
      snprintf(b, sizeof(b), "panic: \"%s\" on core %u in task \"%s\" after %u s up\npc 0x%08x excvaddr 0x%08x exccause %u\nbacktrace:",
               g_rec.reason, (unsigned) g_rec.core, g_rec.task, (unsigned) g_rec.uptime_s, (unsigned) g_rec.pc,
               (unsigned) g_rec.excvaddr, (unsigned) g_rec.exccause);
      s += b;
      for (uint32_t i = 0; i < g_rec.n; i++) {
        snprintf(b, sizeof(b), " 0x%08x", (unsigned) g_rec.bt[i]);
        s += b;
      }
      s += "\n";
    }
    std::string prev = logbuf::previous();
    if (prev.size() > 7000) prev = prev.substr(prev.size() - 7000);  // room for a hang watchdog task dump
    s += "--- last log lines before the crash ---\n" + prev;
    nvs_handle_t h;
    if (nvs_open("camproxy", NVS_READWRITE, &h) == ESP_OK) {
      nvs_erase_key(h, "lastcrash");  // up to 1.1.2 this was a string (max 4000 bytes); now a blob
      nvs_set_blob(h, "lastcrash", s.data(), s.size());
      nvs_commit(h);
      nvs_close(h);
    }
    ESP_LOGE(TAG, "previous run crashed: %s%s%s", reset_name(rr), have_rec ? ", reason: " : "",
             have_rec ? g_rec.reason : "");
  }
  nvs_handle_t h;
  if (nvs_open("camproxy", NVS_READONLY, &h) == ESP_OK) {
    size_t len = 0;
    if (nvs_get_blob(h, "lastcrash", nullptr, &len) == ESP_OK && len > 0) {
      g_report.resize(len);
      nvs_get_blob(h, "lastcrash", &g_report[0], &len);
    } else if (nvs_get_str(h, "lastcrash", nullptr, &len) == ESP_OK && len > 1) {
      g_report.resize(len);
      nvs_get_str(h, "lastcrash", &g_report[0], &len);
      g_report.resize(len - 1);
    }
    nvs_close(h);
  }
}

std::string report() { return g_report; }

}  // namespace crashlog
