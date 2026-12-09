// ESPHome native API compatible server (subset): device info, camera entity,
// restart button, log streaming and the Bluetooth proxy messages.
#pragma once
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "noise.h"
#include "pb.h"

namespace api {

// Message type ids (api.proto)
enum MsgType : uint16_t {
  HELLO_REQ = 1,
  HELLO_RESP = 2,
  AUTH_REQ = 3,
  AUTH_RESP = 4,
  DISCONNECT_REQ = 5,
  DISCONNECT_RESP = 6,
  PING_REQ = 7,
  PING_RESP = 8,
  DEVICE_INFO_REQ = 9,
  DEVICE_INFO_RESP = 10,
  LIST_ENTITIES_REQ = 11,
  LIST_ENTITIES_DONE = 19,
  SUBSCRIBE_STATES_REQ = 20,
  SUBSCRIBE_LOGS_REQ = 28,
  SUBSCRIBE_LOGS_RESP = 29,
  SUBSCRIBE_HA_SERVICES_REQ = 34,
  GET_TIME_REQ = 36,
  GET_TIME_RESP = 37,
  SUBSCRIBE_HA_STATES_REQ = 38,
  LIST_ENTITIES_CAMERA = 43,
  CAMERA_IMAGE_RESP = 44,
  CAMERA_IMAGE_REQ = 45,
  LIST_ENTITIES_BUTTON = 61,
  BUTTON_COMMAND_REQ = 62,
  BLE_SUBSCRIBE_ADV_REQ = 66,
  BLE_DEVICE_REQ = 68,
  BLE_DEVICE_CONNECTION_RESP = 69,
  BLE_GATT_GET_SERVICES_REQ = 70,
  BLE_GATT_GET_SERVICES_RESP = 71,
  BLE_GATT_GET_SERVICES_DONE = 72,
  BLE_GATT_READ_REQ = 73,
  BLE_GATT_READ_RESP = 74,
  BLE_GATT_WRITE_REQ = 75,
  BLE_GATT_READ_DESCR_REQ = 76,
  BLE_GATT_WRITE_DESCR_REQ = 77,
  BLE_GATT_NOTIFY_REQ = 78,
  BLE_GATT_NOTIFY_DATA_RESP = 79,
  BLE_SUBSCRIBE_CONN_FREE_REQ = 80,
  BLE_CONN_FREE_RESP = 81,
  BLE_GATT_ERROR_RESP = 82,
  BLE_GATT_WRITE_RESP = 83,
  BLE_GATT_NOTIFY_RESP = 84,
  NOISE_SET_KEY_REQ = 124,
  NOISE_SET_KEY_RESP = 125,
  BLE_DEVICE_PAIRING_RESP = 85,
  BLE_DEVICE_UNPAIRING_RESP = 86,
  BLE_UNSUBSCRIBE_ADV_REQ = 87,
  BLE_DEVICE_CLEAR_CACHE_RESP = 88,
  BLE_RAW_ADV_RESP = 93,
  BLE_SCANNER_STATE_RESP = 126,
  BLE_SCANNER_SET_MODE_REQ = 127,
};

enum BleFeature : uint32_t {
  FEATURE_PASSIVE_SCAN = 1 << 0,
  FEATURE_ACTIVE_CONNECTIONS = 1 << 1,
  FEATURE_REMOTE_CACHING = 1 << 2,
  FEATURE_PAIRING = 1 << 3,
  FEATURE_CACHE_CLEARING = 1 << 4,
  FEATURE_RAW_ADVERTISEMENTS = 1 << 5,
  FEATURE_STATE_AND_MODE = 1 << 6,
};

struct Config {
  std::string name;           // hostname-style node name
  std::string friendly_name;  // shown in HA
  std::string mac;            // "AA:BB:CC:DD:EE:FF" (WiFi STA)
  std::string bt_mac;         // "AA:BB:CC:DD:EE:FF" or empty when no proxy
  std::string esphome_version;
  std::string compilation_time;
  std::string model;
  std::string manufacturer;
  std::string project_name;
  std::string project_version;
  std::string server_info;
  uint32_t api_minor = 14;
  uint32_t ble_feature_flags = 0;
  bool has_camera = true;
  bool use_noise = false;
  uint8_t psk[32] = {0};
  uint16_t port = 6053;
};

struct Frame;

// Platform hooks. All are invoked on the API task.
class Backend {
 public:
  virtual ~Backend() = default;
  virtual void ble_subscribed(bool on) {}
  virtual void ble_device_request(uint64_t addr, uint32_t type, bool has_addr_type, uint32_t addr_type) {}
  virtual void ble_get_services(uint64_t addr) {}
  virtual void ble_read(uint64_t addr, uint16_t handle) {}
  virtual void ble_write(uint64_t addr, uint16_t handle, bool response, const std::string &data) {}
  virtual void ble_read_descr(uint64_t addr, uint16_t handle) {}
  virtual void ble_write_descr(uint64_t addr, uint16_t handle, const std::string &data) {}
  virtual void ble_notify(uint64_t addr, uint16_t handle, bool enable) {}
  virtual void ble_set_scanner_mode(bool active) {}
  // Fills a BluetoothConnectionsFreeResponse body.
  virtual void ble_connections_free(pb::Writer &w) {}
  // Fills a BluetoothScannerStateResponse body.
  virtual void ble_scanner_state(pb::Writer &w) {}
  // Returns the newest JPEG frame newer than after_seq, or null if none is ready yet.
  virtual std::shared_ptr<const std::string> camera_frame(uint32_t after_seq, uint32_t *seq) { return nullptr; }
  virtual void camera_demand() {}
  virtual void button_press(uint32_t key) {}
  // Persist a new 32-byte API encryption key (set by Home Assistant). Return false on failure.
  virtual bool save_api_key(const uint8_t *key) { return false; }
  virtual uint32_t millis() = 0;
};

class Server {
 public:
  Server(const Config &cfg, Backend *backend);
  ~Server();
  bool start();
  // Runs one iteration of the event loop (blocks up to timeout_ms in select).
  void loop_once(int timeout_ms);

  // ---- thread-safe producers (any task) ----
  // Sends a message to the connection that subscribed to Bluetooth advertisements.
  void post_ble(uint16_t type, std::string &&payload);
  // Queues a raw advertisement for batching.
  void post_advertisement(uint64_t address, int32_t rssi, uint32_t address_type, const uint8_t *data, size_t len);
  // Queues a log line.
  void post_log(int level, const char *line, size_t len);
  // Runs fn on the API task.
  void post_task(std::function<void()> &&fn);

  bool ble_subscribed() const { return ble_sub_ != nullptr; }
  size_t client_count() const { return clients_.size(); }
  uint32_t hellos() const { return hellos_; }

  static constexpr uint32_t CAMERA_KEY = 0x5E1A0001;
  static constexpr uint32_t RESTART_KEY = 0x5E1A0002;

 private:
  struct Client;
  void accept_clients();
  void handle_read(Client &c);
  bool process_frames(Client &c);
  bool handle_message(Client &c, uint16_t type, const uint8_t *data, size_t len);
  void send(Client &c, uint16_t type, const pb::Writer &w) { send_raw(c, type, w.buf); }
  void send_raw(Client &c, uint16_t type, const std::string &payload);
  void write_frame(Client &c, const uint8_t *data, size_t len);
  void flush(Client &c);
  void close_client(Client &c, const char *why);
  void drain_queues();
  void flush_advertisements(bool force);
  void service_camera(Client &c);
  void send_device_info(Client &c);
  void list_entities(Client &c);

  Config cfg_;
  Backend *backend_;
  int listen_fd_ = -1;
  std::vector<std::unique_ptr<Client>> clients_;
  Client *ble_sub_ = nullptr;
  uint32_t ble_sub_flags_ = 0;

  struct Adv {
    uint64_t address;
    int32_t rssi;
    uint32_t address_type;
    uint8_t len;
    uint8_t data[62];
  };
  std::mutex mu_;
  std::deque<std::pair<uint16_t, std::string>> ble_out_;
  std::deque<Adv> adv_q_;
  std::deque<std::pair<int, std::string>> log_q_;
  std::deque<std::function<void()>> tasks_;
  uint32_t last_adv_flush_ = 0;
  uint32_t adv_dropped_ = 0;
  uint32_t hellos_ = 0;
};

}  // namespace api
