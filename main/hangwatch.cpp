#include "hangwatch.h"

#include <cstdio>
#include <cstring>

#include "esp_attr.h"
#include "esp_debug_helpers.h"
#include "esp_heap_caps.h"
#include "esp_memory_utils.h"
#include "esp_private/freertos_debug.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "logbuf.h"
#include "lwip/tcpip.h"
#include "xtensa_context.h"

namespace hangwatch {

static constexpr uint32_t MAIN_LIMIT_MS = 60000;     // main loop silent this long = hang
static constexpr uint32_t NET_LIMIT_MS = 90000;      // tiT silent this long = hang
static constexpr uint32_t NET_PROBE_MS = 10000;      // how often tiT is asked to answer
static constexpr uint32_t ALIVE_LOG_MS = 600000;     // heartbeat line in the log
static constexpr int MAX_TASKS = 40;
static constexpr int DEPTH = 10;

static volatile uint32_t g_main_ms = 0;
static const char *volatile g_phase = "start";
static volatile uint32_t g_net_ms = 0;
static volatile bool g_net_hang_test = false;
static volatile bool g_main_hang_test = false;
static TaskSnapshot_t g_snap[MAX_TASKS];
static char g_dump[4096];

static uint32_t now_ms() { return static_cast<uint32_t>(esp_timer_get_time() / 1000); }

void beat(const char *phase) {
  if (g_main_hang_test) {
    g_phase = "test hang";
    for (;;) vTaskDelay(pdMS_TO_TICKS(1000));  // test only: block the main loop forever
  }
  g_main_ms = now_ms();
  g_phase = phase;
}

static void net_probe(void *) {
  if (g_net_hang_test) {
    for (;;) vTaskDelay(pdMS_TO_TICKS(1000));  // test only: block tiT forever
  }
  g_net_ms = now_ms();
}

static void out(const char *s) { logbuf::raw(s, strlen(s)); }

static char state_char(eTaskState s) {
  switch (s) {
    case eRunning: return 'R';
    case eReady: return 'r';
    case eBlocked: return 'B';
    case eSuspended: return 'S';
    case eDeleted: return 'D';
    default: return '?';
  }
}

static inline uint32_t fix_pc(uint32_t pc) {
  return (pc & 0x80000000) ? ((pc & 0x3fffffff) | 0x40000000) : pc;
}

// One line per task: name, state, priority, then up to DEPTH return addresses (decode with addr2line).
// Tasks running right now on either core are named but not walked: their stacks are changing.
static void dump_tasks() {
  size_t pos = 0;
  TaskHandle_t self = xTaskGetCurrentTaskHandle();
  TaskHandle_t other = xTaskGetCurrentTaskHandleForCore(!xPortGetCoreID());
  vTaskSuspendAll();
  UBaseType_t n = uxTaskGetSnapshotAll(g_snap, MAX_TASKS, nullptr);
  if (n > MAX_TASKS) n = MAX_TASKS;
  for (UBaseType_t i = 0; i < n && pos < sizeof(g_dump) - 160; i++) {
    TaskHandle_t h = static_cast<TaskHandle_t>(g_snap[i].pxTCB);
    bool dup = false;
    for (UBaseType_t j = 0; j < i; j++) dup |= (g_snap[j].pxTCB == g_snap[i].pxTCB);
    if (dup) continue;
    const char *name = pcTaskGetName(h);
    bool running = (h == self || h == other);
    eTaskState st = running ? eRunning : eTaskGetState(h);
    pos += snprintf(g_dump + pos, sizeof(g_dump) - pos, "  %-12s %c p%-2u", name ? name : "?", state_char(st),
                    (unsigned) uxTaskPriorityGet(h));
    if (!running && esp_stack_ptr_is_sane(reinterpret_cast<uint32_t>(g_snap[i].pxTopOfStack))) {
      const XtExcFrame *f = reinterpret_cast<const XtExcFrame *>(g_snap[i].pxTopOfStack);
      esp_backtrace_frame_t fr = {static_cast<uint32_t>(f->pc), static_cast<uint32_t>(f->a1),
                                  static_cast<uint32_t>(f->a0), nullptr};
      int d = 0;
      pos += snprintf(g_dump + pos, sizeof(g_dump) - pos, " %08x", (unsigned) fix_pc(fr.pc));
      // Only follow frames whose stack pointer is plausible (1.1.3 faulted on a task with sp 0).
      while (++d < DEPTH && fr.next_pc && esp_stack_ptr_is_sane(fr.sp) && esp_backtrace_get_next_frame(&fr) &&
             pos < sizeof(g_dump) - 12)
        pos += snprintf(g_dump + pos, sizeof(g_dump) - pos, " %08x", (unsigned) fix_pc(fr.pc));
    }
    pos += snprintf(g_dump + pos, sizeof(g_dump) - pos, "\n");
  }
  xTaskResumeAll();
}

static void fire(const char *what, uint32_t main_age, uint32_t net_age) {
  char b[200];
  snprintf(b, sizeof(b),
           "E HANG: %s. main loop silent %u s (last phase: %s), network task silent %u s, up %u s\n"
           "E HANG: tasks (name, state R/r/B/S, priority, backtrace):\n",
           what, (unsigned) (main_age / 1000), g_phase, (unsigned) (net_age / 1000), (unsigned) (now_ms() / 1000));
  out(b);
  dump_tasks();
  out(g_dump);
  snprintf(b, sizeof(b), "hang watchdog: %s stuck (phase %s)", what, g_phase);
  esp_system_abort(b);  // the crash recorder keeps this reason and the log ring above
}

static void task(void *) {
  uint32_t last_probe = 0, last_alive = now_ms();
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(1000));
    // Read the beats before the clock: the main loop and tiT run on the other core and can stamp a
    // time later than "now" (1.1.3 read them afterwards, got a negative age that wrapped to ~49 days
    // and restarted healthy boards).
    uint32_t main_t = g_main_ms, net_t = g_net_ms;
    uint32_t now = now_ms();
    uint32_t main_age = static_cast<int32_t>(now - main_t) > 0 ? now - main_t : 0;
    uint32_t net_age = static_cast<int32_t>(now - net_t) > 0 ? now - net_t : 0;
    if (now - last_probe >= NET_PROBE_MS) {
      last_probe = now;
      tcpip_try_callback(net_probe, nullptr);  // never blocks; if tiT is stuck the answer never comes
    }
    if (now - last_alive >= ALIVE_LOG_MS) {
      last_alive = now;
      char b[160];
      snprintf(b, sizeof(b), "I hangwatch: alive, up %u s, heap %u internal / %u psram\n", (unsigned) (now / 1000),
               (unsigned) heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
               (unsigned) heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
      out(b);
    }
    if (main_age > MAIN_LIMIT_MS) fire("main loop", main_age, net_age);
    if (net_age > NET_LIMIT_MS) fire("network task (tiT)", main_age, net_age);
  }
}

void start() {
  uint32_t now = now_ms();
  g_main_ms = now;
  g_net_ms = now;
  // Above tiT (18) and the Bluetooth/WiFi tasks so a busy task can't starve it; below the IPC tasks.
  xTaskCreate(task, "hangwatch", 4096, nullptr, configMAX_PRIORITIES - 3, nullptr);
}

void test_hang(bool network) {
  if (network) {
    g_net_hang_test = true;
    tcpip_try_callback(net_probe, nullptr);
  } else {
    g_main_hang_test = true;  // the main loop blocks at its next beat()
  }
}

}  // namespace hangwatch
