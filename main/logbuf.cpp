// Captures ESP_LOG output into a RAM ring buffer (served at /logs) and forwards it to API log subscribers.
#include "logbuf.h"

#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <mutex>

#include "api_server.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_attr.h"

namespace logbuf {

// The ring lives in no-init PSRAM so the lines before a crash survive the reset (see crashlog).
static constexpr size_t RING = 16384;
static constexpr uint32_t RING_MAGIC = 0x106B0F0Fu;
struct Persist {
  uint32_t magic;
  uint32_t head;
  uint32_t wrapped;
  char data[RING];
};
static EXT_RAM_NOINIT_ATTR Persist g_p;
static char *g_ring = nullptr;
static bool g_wrapped = false;
static std::string g_prev;
static std::mutex g_mu;
static vprintf_like_t g_orig = nullptr;
static api::Server *g_srv = nullptr;

static int hook(const char *fmt, va_list ap) {
  char line[256];
  va_list ap2;
  va_copy(ap2, ap);
  int n = vsnprintf(line, sizeof(line), fmt, ap2);
  va_end(ap2);
  int r = g_orig ? g_orig(fmt, ap) : n;
  if (n <= 0) return r;
  size_t len = n < (int) sizeof(line) ? n : sizeof(line) - 1;
  {
    std::lock_guard<std::mutex> lk(g_mu);
    if (g_ring) {
      for (size_t i = 0; i < len; i++) {
        g_ring[g_p.head++] = line[i];
        if (g_p.head == RING) {
          g_p.head = 0;
          g_wrapped = true;
          g_p.wrapped = 1;
        }
      }
    }
  }
  if (g_srv) {
    // Strip ANSI colour codes and trailing newline; derive level from the leading letter.
    const char *p = line;
    if (p[0] == 0x1b) {
      const char *m = strchr(p, 'm');
      if (m) p = m + 1;
    }
    int level = 5;
    switch (p[0]) {
      case 'E': level = 1; break;
      case 'W': level = 2; break;
      case 'I': level = 3; break;
      case 'D': level = 5; break;
      case 'V': level = 6; break;
    }
    size_t l = strlen(p);
    while (l && (p[l - 1] == '\n' || p[l - 1] == '\r')) l--;
    if (l > 4 && p[l - 4] == 0x1b) l -= 4;
    if (l) g_srv->post_log(level, p, l);
  }
  return r;
}

void install() {
  if (g_p.magic == RING_MAGIC && g_p.head < RING) {
    if (g_p.wrapped) {
      g_prev.assign(g_p.data + g_p.head, RING - g_p.head);
      g_prev.append(g_p.data, g_p.head);
    } else {
      g_prev.assign(g_p.data, g_p.head);
    }
  }
  g_p.magic = RING_MAGIC;
  g_p.head = 0;
  g_p.wrapped = 0;
  g_ring = g_p.data;
  g_orig = esp_log_set_vprintf(hook);
}

// Used by the hang watchdog, which must not wait on a lock another (stuck) task may hold.
void raw(const char *s, size_t n) {
  bool locked = g_mu.try_lock();
  if (g_ring) {
    for (size_t i = 0; i < n; i++) {
      g_ring[g_p.head++] = s[i];
      if (g_p.head == RING) {
        g_p.head = 0;
        g_wrapped = true;
        g_p.wrapped = 1;
      }
    }
  }
  if (locked) g_mu.unlock();
}

std::string previous() { return g_prev; }

void attach(api::Server *srv) { g_srv = srv; }

std::string dump() {
  std::lock_guard<std::mutex> lk(g_mu);
  if (!g_ring) return "";
  if (!g_wrapped) return std::string(g_ring, g_p.head);
  std::string s(g_ring + g_p.head, RING - g_p.head);
  s.append(g_ring, g_p.head);
  return s;
}

}  // namespace logbuf
