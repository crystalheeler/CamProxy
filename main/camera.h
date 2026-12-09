#pragma once
#include <cstdint>
#include <memory>
#include <string>

namespace cam {

bool start();
bool ok();
// Signals that someone wants frames (keeps the capture loop running for a few seconds).
void demand();
// Stops the camera for good (until restart). Used before OTA flash writes.
void suspend();
// Newest frame newer than after_seq; waits up to wait_ms. Returns null on timeout.
std::shared_ptr<const std::string> frame(uint32_t after_seq, uint32_t *seq, uint32_t wait_ms);
uint16_t width();
uint16_t height();
std::string status_json();

}  // namespace cam
