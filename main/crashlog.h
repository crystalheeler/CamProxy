// Crash recorder: on a panic (exception or watchdog) the fault address, reason and backtrace are
// saved in RTC memory, and the log ring survives the reset in no-init PSRAM. On the next boot both
// are kept in NVS as the "last crash" report, shown at /crash and logged as a summary line.
#pragma once
#include <string>

namespace crashlog {
void boot();               // call early in app_main, after nvs_flash_init and logbuf::install
std::string report();      // last crash report ("" if none recorded)
}
