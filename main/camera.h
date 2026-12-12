#pragma once
#include <cstdint>
#include <memory>
#include <string>

namespace cam {

bool start();
bool ok();
// Signals that someone wants frames (keeps the capture loop running for a few seconds).
void demand();
// Stops the camera and its DMA. Used before flash writes: camera DMA while the flash cache is off
// can crash the ESP32. OTA never resumes (it restarts); other writes call resume() afterwards.
void suspend();
void resume();
// Newest frame newer than after_seq; waits up to wait_ms. Returns null on timeout.
std::shared_ptr<const std::string> frame(uint32_t after_seq, uint32_t *seq, uint32_t wait_ms);
uint16_t width();
uint16_t height();
std::string status_json();

}  // namespace cam
