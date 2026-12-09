#pragma once
#include <cstdint>
#include <string>

#include "api_server.h"

namespace ble {

static constexpr int MAX_SLOTS = 3;

// Starts the BLE controller, Bluedroid, scanning and GATT client apps.
bool start(api::Server *server);

// API hooks (called on the API task)
void on_subscribed(bool on);
void device_request(uint64_t addr, uint32_t type, bool has_addr_type, uint32_t addr_type);
void get_services(uint64_t addr);
void read(uint64_t addr, uint16_t handle);
void write(uint64_t addr, uint16_t handle, bool response, const std::string &data);
void read_descr(uint64_t addr, uint16_t handle);
void write_descr(uint64_t addr, uint16_t handle, const std::string &data);
void notify(uint64_t addr, uint16_t handle, bool enable);
void set_scanner_mode(bool active);
void connections_free(pb::Writer &w);
void scanner_state(pb::Writer &w);
// Periodic housekeeping (timeouts), called from the API task.
void tick(uint32_t now_ms);

std::string mac_string();
std::string status_json();

}  // namespace ble
