// Bluetooth proxy backend on Bluedroid: continuous scanning with raw advertisement
// forwarding plus up to MAX_SLOTS active GATT client connections, driven by the
// ESPHome native API messages (the same semantics as ESPHome's bluetooth_proxy).
#include "ble_proxy.h"

#include <cstring>
#include <mutex>
#include <vector>

#include "esp_bt.h"
#include "esp_bt_device.h"
#include "esp_bt_main.h"
#include "esp_gap_ble_api.h"
#include "esp_gatt_common_api.h"
#include "esp_gattc_api.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"

static const char *TAG = "ble";

namespace ble {

enum class SlotState : uint8_t { IDLE, CONNECTING, CONNECTED, ESTABLISHED, DISCONNECTING };

struct Slot {
  uint16_t app_id = 0;
  esp_gatt_if_t gattc_if = ESP_GATT_IF_NONE;
  SlotState state = SlotState::IDLE;
  uint64_t address = 0;
  esp_bd_addr_t bda = {0};
  esp_ble_addr_type_t addr_type = BLE_ADDR_TYPE_PUBLIC;
  bool with_cache = false;
  bool open_issued = false;
  bool want_disconnect = false;
  bool discovered = false;
  bool services_requested = false;
  uint16_t conn_id = 0xFFFF;
  uint16_t mtu = 23;
  int disconnect_reason = 0;
  uint32_t state_since = 0;
  std::vector<uint16_t> notify_handles;
};

static constexpr int GATT_NOT_CONNECTED_ERR = -1;
static api::Server *g_srv = nullptr;
static std::recursive_mutex g_mu;
static Slot g_slots[MAX_SLOTS];
static bool g_scanning = false;
static bool g_scan_stopping = false;
static bool g_scan_active = true;
static bool g_params_set = false;
static uint32_t g_last_scan_attempt = 0;
static uint32_t g_adv_count = 0;
static uint32_t g_scan_restarts = 0;
static uint8_t g_mac[6] = {0};

static uint32_t now_ms() { return static_cast<uint32_t>(esp_timer_get_time() / 1000); }

static uint64_t bda_to_u64(const uint8_t *bda) {
  uint64_t v = 0;
  for (int i = 0; i < 6; i++) v = (v << 8) | bda[i];
  return v;
}
static void u64_to_bda(uint64_t v, uint8_t *bda) {
  for (int i = 5; i >= 0; i--) {
    bda[i] = v & 0xFF;
    v >>= 8;
  }
}

std::string mac_string() {
  char buf[18];
  snprintf(buf, sizeof(buf), "%02X:%02X:%02X:%02X:%02X:%02X", g_mac[0], g_mac[1], g_mac[2], g_mac[3], g_mac[4],
           g_mac[5]);
  return buf;
}

// ---------------- API message helpers ----------------

static void send_connection(uint64_t addr, bool connected, uint16_t mtu, int error) {
  pb::Writer w;
  w.u64(1, addr);
  w.boolean(2, connected);
  w.u32(3, mtu);
  w.i32(4, error);
  g_srv->post_ble(api::BLE_DEVICE_CONNECTION_RESP, std::move(w.buf));
}

static void send_gatt_error(uint64_t addr, uint16_t handle, int error) {
  pb::Writer w;
  w.u64(1, addr);
  w.u32(2, handle);
  w.i32(3, error);
  g_srv->post_ble(api::BLE_GATT_ERROR_RESP, std::move(w.buf));
}

static void send_handle_msg(uint16_t type, uint64_t addr, uint16_t handle) {
  pb::Writer w;
  w.u64(1, addr);
  w.u32(2, handle);
  g_srv->post_ble(type, std::move(w.buf));
}

static void send_data_msg(uint16_t type, uint64_t addr, uint16_t handle, const uint8_t *data, size_t len) {
  pb::Writer w;
  w.u64(1, addr);
  w.u32(2, handle);
  w.bytes(3, data, len);
  g_srv->post_ble(type, std::move(w.buf));
}

void connections_free(pb::Writer &w) {
  std::lock_guard<std::recursive_mutex> lk(g_mu);
  uint32_t free = 0;
  for (auto &s : g_slots)
    if (s.state == SlotState::IDLE) free++;
  w.u32(1, free, true);
  w.u32(2, MAX_SLOTS, true);
  for (auto &s : g_slots)
    if (s.state != SlotState::IDLE && s.address) {
      w.tag(3, 0);
      w.varint(s.address);
    }
}

static void send_connections_free() {
  pb::Writer w;
  connections_free(w);
  g_srv->post_ble(api::BLE_CONN_FREE_RESP, std::move(w.buf));
}

void scanner_state(pb::Writer &w) {
  // RUNNING while scanning (or briefly paused for a connection attempt)
  w.u32(1, 2);
  w.u32(2, g_scan_active ? 1 : 0);
  w.u32(3, 1);
}

// ---------------- scanning ----------------

static void start_scan_locked() {
  if (g_scanning || g_scan_stopping || !g_params_set) return;
  for (auto &s : g_slots)
    if (s.state == SlotState::CONNECTING) return;  // keep the radio free while connecting
  g_last_scan_attempt = now_ms();
  esp_err_t err = esp_ble_gap_start_scanning(0);
  if (err == ESP_OK) {
    g_scanning = true;
  } else {
    ESP_LOGW(TAG, "start_scanning failed: %d", err);
  }
}

static void set_scan_params() {
  esp_ble_scan_params_t p = {};
  p.scan_type = g_scan_active ? BLE_SCAN_TYPE_ACTIVE : BLE_SCAN_TYPE_PASSIVE;
  p.own_addr_type = BLE_ADDR_TYPE_PUBLIC;
  p.scan_filter_policy = BLE_SCAN_FILTER_ALLOW_ALL;
  p.scan_interval = 0x200;  // 320 ms
  p.scan_window = 0x1E0;    // 300 ms: leave the radio a little time for WiFi coexistence
  p.scan_duplicate = BLE_SCAN_DUPLICATE_DISABLE;
  esp_err_t err = esp_ble_gap_set_scan_params(&p);
  if (err != ESP_OK) ESP_LOGW(TAG, "set_scan_params failed: %d", err);
}

static void issue_open_locked(Slot &s) {
  if (s.open_issued) return;
  s.open_issued = true;
  if (s.with_cache) {
    esp_ble_gap_set_prefer_conn_params(s.bda, 0x07, 0x09, 0, 800);
  } else {
    esp_ble_gap_set_prefer_conn_params(s.bda, 0x06, 0x06, 0, 1000);
  }
  esp_err_t err = esp_ble_gattc_open(s.gattc_if, s.bda, s.addr_type, true);
  ESP_LOGI(TAG, "[%d] connecting to %012llX (type %d, %s cache): %s", s.app_id, (unsigned long long) s.address,
           s.addr_type, s.with_cache ? "with" : "without", esp_err_to_name(err));
  if (err != ESP_OK) {
    uint64_t addr = s.address;
    s = Slot{s.app_id, s.gattc_if};
    send_connection(addr, false, 0, err);
    send_connections_free();
  }
}

static void issue_pending_opens_locked() {
  for (auto &s : g_slots)
    if (s.state == SlotState::CONNECTING && !s.open_issued) issue_open_locked(s);
}

static void gap_cb(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param) {
  switch (event) {
    case ESP_GAP_BLE_SCAN_PARAM_SET_COMPLETE_EVT: {
      std::lock_guard<std::recursive_mutex> lk(g_mu);
      g_params_set = true;
      start_scan_locked();
      break;
    }
    case ESP_GAP_BLE_SCAN_START_COMPLETE_EVT: {
      std::lock_guard<std::recursive_mutex> lk(g_mu);
      if (param->scan_start_cmpl.status != ESP_BT_STATUS_SUCCESS) {
        ESP_LOGW(TAG, "scan start failed: %d", param->scan_start_cmpl.status);
        g_scanning = false;
      }
      break;
    }
    case ESP_GAP_BLE_SCAN_STOP_COMPLETE_EVT: {
      std::lock_guard<std::recursive_mutex> lk(g_mu);
      g_scanning = false;
      g_scan_stopping = false;
      issue_pending_opens_locked();
      start_scan_locked();
      break;
    }
    case ESP_GAP_BLE_SCAN_RESULT_EVT: {
      auto &r = param->scan_rst;
      if (r.search_evt == ESP_GAP_SEARCH_INQ_RES_EVT) {
        g_adv_count++;
        size_t len = r.adv_data_len + r.scan_rsp_len;
        if (len > 62) len = 62;
        g_srv->post_advertisement(bda_to_u64(r.bda), r.rssi, r.ble_addr_type, r.ble_adv, len);
      } else if (r.search_evt == ESP_GAP_SEARCH_INQ_CMPL_EVT) {
        std::lock_guard<std::recursive_mutex> lk(g_mu);
        g_scanning = false;
        g_scan_restarts++;
        start_scan_locked();
      }
      break;
    }
    case ESP_GAP_BLE_SEC_REQ_EVT:
      esp_ble_gap_security_rsp(param->ble_security.ble_req.bd_addr, true);
      break;
    default:
      break;
  }
}

// ---------------- connections ----------------

static Slot *slot_by_addr(uint64_t addr) {
  for (auto &s : g_slots)
    if (s.state != SlotState::IDLE && s.address == addr) return &s;
  return nullptr;
}

static Slot *slot_by_if(esp_gatt_if_t gif) {
  for (auto &s : g_slots)
    if (s.gattc_if == gif) return &s;
  return nullptr;
}

// Frees a slot and tells the client the device is disconnected.
static void free_slot_locked(Slot &s, int reason) {
  uint64_t addr = s.address;
  // Bluedroid drops notify registrations on disconnect; unregistering here only logs errors.
  if (addr) esp_ble_gattc_cache_clean(s.bda);
  uint16_t app = s.app_id;
  esp_gatt_if_t gif = s.gattc_if;
  s = Slot{};
  s.app_id = app;
  s.gattc_if = gif;
  if (addr) {
    send_connection(addr, false, 0, reason);
    send_connections_free();
  }
  start_scan_locked();
}

static void set_state(Slot &s, SlotState st) {
  s.state = st;
  s.state_since = now_ms();
}

void device_request(uint64_t addr, uint32_t type, bool has_addr_type, uint32_t addr_type) {
  std::lock_guard<std::recursive_mutex> lk(g_mu);
  switch (type) {
    case 0:  // legacy connect: treat as V3 without cache
    case 4:  // CONNECT_V3_WITH_CACHE
    case 5: {  // CONNECT_V3_WITHOUT_CACHE
      Slot *s = slot_by_addr(addr);
      if (s) {
        if (s->state == SlotState::ESTABLISHED) {
          send_connection(addr, true, s->mtu, 0);
          send_connections_free();
        } else {
          ESP_LOGI(TAG, "connect request for %012llX ignored, already in progress", (unsigned long long) addr);
        }
        return;
      }
      for (auto &cand : g_slots) {
        if (cand.state != SlotState::IDLE || cand.gattc_if == ESP_GATT_IF_NONE) continue;
        s = &cand;
        break;
      }
      if (!s) {
        ESP_LOGW(TAG, "no free connection slot for %012llX", (unsigned long long) addr);
        send_connection(addr, false, 0, ESP_GATT_NO_RESOURCES);
        send_connections_free();
        return;
      }
      s->address = addr;
      u64_to_bda(addr, s->bda);
      s->addr_type = has_addr_type ? static_cast<esp_ble_addr_type_t>(addr_type) : BLE_ADDR_TYPE_PUBLIC;
      s->with_cache = (type == 4);
      s->open_issued = false;
      s->want_disconnect = false;
      s->discovered = false;
      s->services_requested = false;
      s->mtu = 23;
      s->conn_id = 0xFFFF;
      set_state(*s, SlotState::CONNECTING);
      send_connections_free();
      if (g_scanning) {
        if (!g_scan_stopping) {
          g_scan_stopping = true;
          esp_ble_gap_stop_scanning();
        }
      } else {
        issue_open_locked(*s);
      }
      return;
    }
    case 1: {  // DISCONNECT
      Slot *s = slot_by_addr(addr);
      if (!s) {
        send_connection(addr, false, 0, 0);
        send_connections_free();
        return;
      }
      if (s->state == SlotState::CONNECTING) {
        if (!s->open_issued) {
          free_slot_locked(*s, 0);
        } else {
          s->want_disconnect = true;
        }
        return;
      }
      if (s->state == SlotState::DISCONNECTING) return;
      set_state(*s, SlotState::DISCONNECTING);
      esp_err_t err = esp_ble_gattc_close(s->gattc_if, s->conn_id);
      if (err != ESP_OK) {
        ESP_LOGW(TAG, "gattc_close failed: %d, freeing slot", err);
        free_slot_locked(*s, 0);
      }
      return;
    }
    case 2: {  // PAIR (not offered)
      pb::Writer w;
      w.u64(1, addr);
      w.boolean(2, false);
      w.i32(3, ESP_GATT_REQ_NOT_SUPPORTED);
      g_srv->post_ble(api::BLE_DEVICE_PAIRING_RESP, std::move(w.buf));
      return;
    }
    case 3: {  // UNPAIR
      esp_bd_addr_t bda;
      u64_to_bda(addr, bda);
      esp_err_t err = esp_ble_remove_bond_device(bda);
      pb::Writer w;
      w.u64(1, addr);
      w.boolean(2, err == ESP_OK);
      w.i32(3, err);
      g_srv->post_ble(api::BLE_DEVICE_UNPAIRING_RESP, std::move(w.buf));
      return;
    }
    case 6: {  // CLEAR_CACHE
      esp_bd_addr_t bda;
      u64_to_bda(addr, bda);
      esp_err_t err = esp_ble_gattc_cache_clean(bda);
      pb::Writer w;
      w.u64(1, addr);
      w.boolean(2, err == ESP_OK);
      w.i32(3, err);
      g_srv->post_ble(api::BLE_DEVICE_CLEAR_CACHE_RESP, std::move(w.buf));
      return;
    }
    default:
      ESP_LOGW(TAG, "unknown device request type %u", (unsigned) type);
  }
}

static void fill_uuid(pb::Writer &w, uint32_t field128, uint32_t field_short, const esp_bt_uuid_t &u) {
  if (u.len == ESP_UUID_LEN_16) {
    w.u32(field_short, u.uuid.uuid16, true);
  } else if (u.len == ESP_UUID_LEN_32) {
    w.u32(field_short, u.uuid.uuid32, true);
  } else {
    uint64_t hi = 0, lo = 0;
    for (int i = 0; i < 8; i++) {
      hi |= static_cast<uint64_t>(u.uuid.uuid128[8 + i]) << (8 * i);
      lo |= static_cast<uint64_t>(u.uuid.uuid128[i]) << (8 * i);
    }
    w.u64(field128, hi, true);
    w.u64(field128, lo, true);
  }
}

// Walks the Bluedroid attribute cache and streams it to the client.
static void send_services_locked(Slot &s) {
  s.services_requested = false;
  uint16_t count = 0;
  esp_gatt_status_t st = esp_ble_gattc_get_attr_count(s.gattc_if, s.conn_id, ESP_GATT_DB_PRIMARY_SERVICE, 0x0001,
                                                      0xFFFF, 0, &count);
  if (st != ESP_GATT_OK) {
    ESP_LOGW(TAG, "get_attr_count(services) failed: %d", st);
    send_gatt_error(s.address, 0, st);
    return;
  }
  for (uint16_t i = 0; i < count; i++) {
    esp_gattc_service_elem_t svc;
    uint16_t n = 1;
    if (esp_ble_gattc_get_service(s.gattc_if, s.conn_id, nullptr, &svc, &n, i) != ESP_GATT_OK || n == 0) break;
    pb::Writer sw;
    fill_uuid(sw, 1, 4, svc.uuid);
    sw.u32(2, svc.start_handle, true);
    uint16_t ccount = 0;
    esp_ble_gattc_get_attr_count(s.gattc_if, s.conn_id, ESP_GATT_DB_CHARACTERISTIC, svc.start_handle,
                                 svc.end_handle, 0, &ccount);
    for (uint16_t ci = 0; ci < ccount; ci++) {
      esp_gattc_char_elem_t ch;
      uint16_t cn = 1;
      if (esp_ble_gattc_get_all_char(s.gattc_if, s.conn_id, svc.start_handle, svc.end_handle, &ch, &cn, ci) !=
              ESP_GATT_OK ||
          cn == 0)
        break;
      pb::Writer cw;
      fill_uuid(cw, 1, 5, ch.uuid);
      cw.u32(2, ch.char_handle, true);
      cw.u32(3, ch.properties);
      uint16_t dcount = 0;
      esp_ble_gattc_get_attr_count(s.gattc_if, s.conn_id, ESP_GATT_DB_DESCRIPTOR, 0, 0, ch.char_handle, &dcount);
      for (uint16_t di = 0; di < dcount; di++) {
        esp_gattc_descr_elem_t d;
        uint16_t dn = 1;
        if (esp_ble_gattc_get_all_descr(s.gattc_if, s.conn_id, ch.char_handle, &d, &dn, di) != ESP_GATT_OK || dn == 0)
          break;
        pb::Writer dw;
        fill_uuid(dw, 1, 3, d.uuid);
        dw.u32(2, d.handle, true);
        cw.msg(4, dw);
      }
      sw.msg(3, cw);
    }
    pb::Writer resp;
    resp.u64(1, s.address);
    resp.msg(2, sw);
    g_srv->post_ble(api::BLE_GATT_GET_SERVICES_RESP, std::move(resp.buf));
  }
  pb::Writer done;
  done.u64(1, s.address);
  g_srv->post_ble(api::BLE_GATT_GET_SERVICES_DONE, std::move(done.buf));
  ESP_LOGI(TAG, "[%d] sent %u services for %012llX", s.app_id, count, (unsigned long long) s.address);
}

void get_services(uint64_t addr) {
  std::lock_guard<std::recursive_mutex> lk(g_mu);
  Slot *s = slot_by_addr(addr);
  if (!s || (s->state != SlotState::ESTABLISHED && s->state != SlotState::CONNECTED)) {
    send_gatt_error(addr, 0, GATT_NOT_CONNECTED_ERR);
    return;
  }
  if (!s->discovered) {
    s->services_requested = true;
    esp_ble_gattc_search_service(s->gattc_if, s->conn_id, nullptr);
    return;
  }
  send_services_locked(*s);
}

static Slot *ready_slot(uint64_t addr, uint16_t handle) {
  Slot *s = slot_by_addr(addr);
  if (!s || s->state != SlotState::ESTABLISHED) {
    send_gatt_error(addr, handle, GATT_NOT_CONNECTED_ERR);
    return nullptr;
  }
  return s;
}

void read(uint64_t addr, uint16_t handle) {
  std::lock_guard<std::recursive_mutex> lk(g_mu);
  Slot *s = ready_slot(addr, handle);
  if (!s) return;
  esp_err_t err = esp_ble_gattc_read_char(s->gattc_if, s->conn_id, handle, ESP_GATT_AUTH_REQ_NONE);
  if (err != ESP_OK) send_gatt_error(addr, handle, err);
}

void write(uint64_t addr, uint16_t handle, bool response, const std::string &data) {
  std::lock_guard<std::recursive_mutex> lk(g_mu);
  Slot *s = ready_slot(addr, handle);
  if (!s) return;
  esp_err_t err = esp_ble_gattc_write_char(s->gattc_if, s->conn_id, handle, data.size(),
                                           reinterpret_cast<uint8_t *>(const_cast<char *>(data.data())),
                                           response ? ESP_GATT_WRITE_TYPE_RSP : ESP_GATT_WRITE_TYPE_NO_RSP,
                                           ESP_GATT_AUTH_REQ_NONE);
  if (err != ESP_OK) send_gatt_error(addr, handle, err);
}

void read_descr(uint64_t addr, uint16_t handle) {
  std::lock_guard<std::recursive_mutex> lk(g_mu);
  Slot *s = ready_slot(addr, handle);
  if (!s) return;
  esp_err_t err = esp_ble_gattc_read_char_descr(s->gattc_if, s->conn_id, handle, ESP_GATT_AUTH_REQ_NONE);
  if (err != ESP_OK) send_gatt_error(addr, handle, err);
}

void write_descr(uint64_t addr, uint16_t handle, const std::string &data) {
  std::lock_guard<std::recursive_mutex> lk(g_mu);
  Slot *s = ready_slot(addr, handle);
  if (!s) return;
  esp_err_t err = esp_ble_gattc_write_char_descr(s->gattc_if, s->conn_id, handle, data.size(),
                                                 reinterpret_cast<uint8_t *>(const_cast<char *>(data.data())),
                                                 ESP_GATT_WRITE_TYPE_RSP, ESP_GATT_AUTH_REQ_NONE);
  if (err != ESP_OK) send_gatt_error(addr, handle, err);
}

void notify(uint64_t addr, uint16_t handle, bool enable) {
  std::lock_guard<std::recursive_mutex> lk(g_mu);
  Slot *s = ready_slot(addr, handle);
  if (!s) return;
  esp_err_t err;
  if (enable) {
    err = esp_ble_gattc_register_for_notify(s->gattc_if, s->bda, handle);
    if (err == ESP_OK) s->notify_handles.push_back(handle);
  } else {
    err = esp_ble_gattc_unregister_for_notify(s->gattc_if, s->bda, handle);
    for (size_t i = 0; i < s->notify_handles.size(); i++)
      if (s->notify_handles[i] == handle) {
        s->notify_handles.erase(s->notify_handles.begin() + i);
        break;
      }
  }
  if (err != ESP_OK) send_gatt_error(addr, handle, err);
}

void set_scanner_mode(bool active) {
  std::lock_guard<std::recursive_mutex> lk(g_mu);
  if (active == g_scan_active) return;
  g_scan_active = active;
  ESP_LOGI(TAG, "scanner mode -> %s", active ? "active" : "passive");
  g_params_set = false;
  if (g_scanning) {
    g_scan_stopping = true;
    esp_ble_gap_stop_scanning();
  }
  set_scan_params();
  pb::Writer w;
  scanner_state(w);
  g_srv->post_ble(api::BLE_SCANNER_STATE_RESP, std::move(w.buf));
}

void on_subscribed(bool on) {
  if (on) return;
  // The subscriber went away: drop all connections, like ESPHome does.
  std::lock_guard<std::recursive_mutex> lk(g_mu);
  for (auto &s : g_slots) {
    if (s.state == SlotState::ESTABLISHED || s.state == SlotState::CONNECTED) {
      set_state(s, SlotState::DISCONNECTING);
      if (esp_ble_gattc_close(s.gattc_if, s.conn_id) != ESP_OK) free_slot_locked(s, 0);
    } else if (s.state == SlotState::CONNECTING) {
      if (!s.open_issued)
        free_slot_locked(s, 0);
      else
        s.want_disconnect = true;
    }
  }
}

static void gattc_cb(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if, esp_ble_gattc_cb_param_t *param) {
  std::lock_guard<std::recursive_mutex> lk(g_mu);
  if (event == ESP_GATTC_REG_EVT) {
    for (auto &s : g_slots)
      if (s.app_id == param->reg.app_id) {
        if (param->reg.status == ESP_GATT_OK) s.gattc_if = gattc_if;
        ESP_LOGI(TAG, "gattc app %d registered: if=%d status=%d", s.app_id, gattc_if, param->reg.status);
      }
    return;
  }
  Slot *s = slot_by_if(gattc_if);
  if (!s) return;
  switch (event) {
    case ESP_GATTC_CONNECT_EVT:
      if (s->state == SlotState::IDLE || memcmp(param->connect.remote_bda, s->bda, 6) != 0) break;
      s->conn_id = param->connect.conn_id;
      esp_ble_gattc_send_mtu_req(gattc_if, param->connect.conn_id);
      break;
    case ESP_GATTC_OPEN_EVT: {
      if (s->state != SlotState::CONNECTING || memcmp(param->open.remote_bda, s->bda, 6) != 0) {
        if (param->open.status == ESP_GATT_OK) esp_ble_gattc_close(gattc_if, param->open.conn_id);
        break;
      }
      if (param->open.status != ESP_GATT_OK && param->open.status != ESP_GATT_ALREADY_OPEN) {
        ESP_LOGW(TAG, "[%d] connect to %012llX failed: status %d", s->app_id, (unsigned long long) s->address,
                 param->open.status);
        free_slot_locked(*s, param->open.status);
        break;
      }
      s->conn_id = param->open.conn_id;
      if (param->open.mtu > s->mtu) s->mtu = param->open.mtu;
      if (s->want_disconnect) {
        set_state(*s, SlotState::DISCONNECTING);
        esp_ble_gattc_close(gattc_if, s->conn_id);
        break;
      }
      ESP_LOGI(TAG, "[%d] connected to %012llX", s->app_id, (unsigned long long) s->address);
      if (s->with_cache) {
        set_state(*s, SlotState::ESTABLISHED);
        send_connection(s->address, true, s->mtu, 0);
        send_connections_free();
      } else {
        set_state(*s, SlotState::CONNECTED);
        esp_ble_gattc_search_service(gattc_if, s->conn_id, nullptr);
      }
      start_scan_locked();
      break;
    }
    case ESP_GATTC_CFG_MTU_EVT:
      if (param->cfg_mtu.conn_id == s->conn_id && param->cfg_mtu.status == ESP_GATT_OK) s->mtu = param->cfg_mtu.mtu;
      break;
    case ESP_GATTC_SEARCH_CMPL_EVT: {
      if (param->search_cmpl.conn_id != s->conn_id) break;
      s->discovered = true;
      if (param->search_cmpl.status != ESP_GATT_OK) {
        ESP_LOGW(TAG, "[%d] service discovery failed: %d", s->app_id, param->search_cmpl.status);
        set_state(*s, SlotState::DISCONNECTING);
        s->disconnect_reason = param->search_cmpl.status;
        esp_ble_gattc_close(gattc_if, s->conn_id);
        break;
      }
      if (s->state == SlotState::CONNECTED) {
        set_state(*s, SlotState::ESTABLISHED);
        esp_ble_conn_update_params_t cp = {};
        memcpy(cp.bda, s->bda, 6);
        cp.min_int = 0x07;
        cp.max_int = 0x09;
        cp.latency = 0;
        cp.timeout = 800;
        esp_ble_gap_update_conn_params(&cp);
        send_connection(s->address, true, s->mtu, 0);
        send_connections_free();
      }
      if (s->services_requested) send_services_locked(*s);
      break;
    }
    case ESP_GATTC_DISCONNECT_EVT:
      if (memcmp(param->disconnect.remote_bda, s->bda, 6) != 0 || s->state == SlotState::IDLE) break;
      ESP_LOGI(TAG, "[%d] %012llX disconnected, reason 0x%02x", s->app_id, (unsigned long long) s->address,
               param->disconnect.reason);
      s->disconnect_reason = param->disconnect.reason;
      set_state(*s, SlotState::DISCONNECTING);
      break;
    case ESP_GATTC_CLOSE_EVT:
      if (s->state == SlotState::IDLE) break;
      if (s->conn_id != 0xFFFF && param->close.conn_id != s->conn_id) break;
      free_slot_locked(*s, s->disconnect_reason ? s->disconnect_reason : param->close.reason);
      break;
    case ESP_GATTC_READ_CHAR_EVT:
    case ESP_GATTC_READ_DESCR_EVT:
      if (param->read.conn_id != s->conn_id) break;
      if (param->read.status != ESP_GATT_OK) {
        send_gatt_error(s->address, param->read.handle, param->read.status);
      } else {
        send_data_msg(api::BLE_GATT_READ_RESP, s->address, param->read.handle, param->read.value,
                      param->read.value_len);
      }
      break;
    case ESP_GATTC_WRITE_CHAR_EVT:
    case ESP_GATTC_WRITE_DESCR_EVT:
      if (param->write.conn_id != s->conn_id) break;
      if (param->write.status != ESP_GATT_OK) {
        send_gatt_error(s->address, param->write.handle, param->write.status);
      } else {
        send_handle_msg(api::BLE_GATT_WRITE_RESP, s->address, param->write.handle);
      }
      break;
    case ESP_GATTC_REG_FOR_NOTIFY_EVT:
      if (param->reg_for_notify.status != ESP_GATT_OK) {
        send_gatt_error(s->address, param->reg_for_notify.handle, param->reg_for_notify.status);
      } else {
        send_handle_msg(api::BLE_GATT_NOTIFY_RESP, s->address, param->reg_for_notify.handle);
      }
      break;
    case ESP_GATTC_UNREG_FOR_NOTIFY_EVT:
      if (s->state == SlotState::ESTABLISHED) {
        if (param->unreg_for_notify.status != ESP_GATT_OK)
          send_gatt_error(s->address, param->unreg_for_notify.handle, param->unreg_for_notify.status);
        else
          send_handle_msg(api::BLE_GATT_NOTIFY_RESP, s->address, param->unreg_for_notify.handle);
      }
      break;
    case ESP_GATTC_NOTIFY_EVT:
      if (param->notify.conn_id != s->conn_id) break;
      send_data_msg(api::BLE_GATT_NOTIFY_DATA_RESP, s->address, param->notify.handle, param->notify.value,
                    param->notify.value_len);
      break;
    default:
      break;
  }
}

void tick(uint32_t now) {
  std::lock_guard<std::recursive_mutex> lk(g_mu);
  for (auto &s : g_slots) {
    uint32_t age = now - s.state_since;
    if (s.state == SlotState::CONNECTING && age > 40000) {
      ESP_LOGW(TAG, "[%d] connect to %012llX timed out", s.app_id, (unsigned long long) s.address);
      if (s.conn_id != 0xFFFF) esp_ble_gattc_close(s.gattc_if, s.conn_id);
      free_slot_locked(s, ESP_GATT_ERROR);
    } else if (s.state == SlotState::DISCONNECTING && age > 8000) {
      ESP_LOGW(TAG, "[%d] no close event for %012llX, freeing slot", s.app_id, (unsigned long long) s.address);
      free_slot_locked(s, s.disconnect_reason);
    } else if (s.state == SlotState::CONNECTED && age > 30000) {
      ESP_LOGW(TAG, "[%d] service discovery timed out", s.app_id);
      set_state(s, SlotState::DISCONNECTING);
      esp_ble_gattc_close(s.gattc_if, s.conn_id);
    }
  }
  // Scanner watchdog: if scanning stopped unexpectedly, restart it.
  if (!g_scanning && !g_scan_stopping && now - g_last_scan_attempt > 5000) {
    if (!g_params_set) {
      g_last_scan_attempt = now;
      set_scan_params();
    } else {
      start_scan_locked();
    }
  }
}

std::string status_json() {
  std::lock_guard<std::recursive_mutex> lk(g_mu);
  char buf[160];
  std::string out = "{";
  snprintf(buf, sizeof(buf), "\"scanning\":%s,\"active\":%s,\"adverts\":%u,\"scan_restarts\":%u,\"slots\":[",
           g_scanning ? "true" : "false", g_scan_active ? "true" : "false", (unsigned) g_adv_count,
           (unsigned) g_scan_restarts);
  out += buf;
  for (int i = 0; i < MAX_SLOTS; i++) {
    auto &s = g_slots[i];
    snprintf(buf, sizeof(buf), "%s{\"state\":%d,\"address\":\"%012llX\",\"mtu\":%u}", i ? "," : "", (int) s.state,
             (unsigned long long) s.address, s.mtu);
    out += buf;
  }
  out += "]}";
  return out;
}

bool start(api::Server *server) {
  g_srv = server;
  for (int i = 0; i < MAX_SLOTS; i++) g_slots[i].app_id = i;
  ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT));
  esp_bt_controller_config_t cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
  esp_err_t err = esp_bt_controller_init(&cfg);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "controller init failed: %d", err);
    return false;
  }
  if ((err = esp_bt_controller_enable(ESP_BT_MODE_BLE)) != ESP_OK) {
    ESP_LOGE(TAG, "controller enable failed: %d", err);
    return false;
  }
  if ((err = esp_bluedroid_init()) != ESP_OK || (err = esp_bluedroid_enable()) != ESP_OK) {
    ESP_LOGE(TAG, "bluedroid init failed: %d", err);
    return false;
  }
  memcpy(g_mac, esp_bt_dev_get_address(), 6);
  esp_ble_gap_register_callback(gap_cb);
  esp_ble_gattc_register_callback(gattc_cb);
  esp_ble_gatt_set_local_mtu(517);
  for (int i = 0; i < MAX_SLOTS; i++) esp_ble_gattc_app_register(i);
  set_scan_params();
  ESP_LOGI(TAG, "bluetooth started, mac %s", mac_string().c_str());
  return true;
}

}  // namespace ble
