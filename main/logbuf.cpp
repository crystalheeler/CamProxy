// Captures ESP_LOG output into a RAM ring buffer (served at /logs) and forwards it to API log subscribers.
#include "logbuf.h"

#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <mutex>

#include "api_server.h"
#include "esp_heap_caps.h"
#include "esp_log.h"

namespace logbuf {

static size_t RING = 16384;
static char *g_ring = nullptr;
static size_t g_head = 0;
static bool g_wrapped = false;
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
        g_ring[g_head++] = line[i];
        if (g_head == RING) {
          g_head = 0;
          g_wrapped = true;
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
  g_ring = static_cast<char *>(heap_caps_malloc(RING, MALLOC_CAP_SPIRAM));
  if (!g_ring) {
    RING = 4096;
    g_ring = static_cast<char *>(malloc(RING));
  }
  g_orig = esp_log_set_vprintf(hook);
}

void attach(api::Server *srv) { g_srv = srv; }

std::string dump() {
  std::lock_guard<std::mutex> lk(g_mu);
  if (!g_ring) return "";
  if (!g_wrapped) return std::string(g_ring, g_head);
  std::string s(g_ring + g_head, RING - g_head);
  s.append(g_ring, g_head);
  return s;
}

}  // namespace logbuf
