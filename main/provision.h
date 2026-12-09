// First-time setup: open "CamProxy-xxxxxx" hotspot with a captive setup page.
// Only runs while no WiFi is stored. Saves to NVS and restarts.
#pragma once
namespace provision {
void run();  // never returns
}
