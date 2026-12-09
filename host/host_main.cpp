// Host test harness: runs the API server with a fake Bluetooth/camera backend.
#include <chrono>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <thread>

#include "../main/api_server.h"

void noise::random_bytes(uint8_t *buf, size_t len) {
  std::ifstream f("/dev/urandom", std::ios::binary);
  f.read(reinterpret_cast<char *>(buf), len);
}

static uint32_t now_ms() {
  using namespace std::chrono;
  return static_cast<uint32_t>(duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count());
}

class FakeBackend : public api::Backend {
 public:
  api::Server *srv = nullptr;
  uint64_t connected = 0;
  uint32_t millis() override { return now_ms(); }
  void ble_subscribed(bool on) override { fprintf(stderr, "[fake] ble subscribed=%d\n", on); }
  void ble_device_request(uint64_t addr, uint32_t type, bool, uint32_t atype) override {
    fprintf(stderr, "[fake] device request %llx type %u atype %u\n", (unsigned long long) addr, type, atype);
    if (type == 4 || type == 5) {
      connected = addr;
      pb::Writer w;
      w.u64(1, addr);
      w.boolean(2, true);
      w.u32(3, 247);
      srv->post_ble(api::BLE_DEVICE_CONNECTION_RESP, std::move(w.buf));
      free_update();
    } else if (type == 1) {
      connected = 0;
      pb::Writer w;
      w.u64(1, addr);
      w.boolean(2, false);
      srv->post_ble(api::BLE_DEVICE_CONNECTION_RESP, std::move(w.buf));
      free_update();
    }
  }
  void free_update() {
    pb::Writer w;
    ble_connections_free(w);
    srv->post_ble(api::BLE_CONN_FREE_RESP, std::move(w.buf));
  }
  void ble_get_services(uint64_t addr) override {
    pb::Writer resp;
    resp.u64(1, addr);
    pb::Writer svc;
    svc.u32(4, 0x180F);  // battery service
    svc.u32(2, 1);
    pb::Writer ch;
    ch.u32(5, 0x2A19);
    ch.u32(2, 3);
    ch.u32(3, 0x12);  // read|notify
    pb::Writer d;
    d.u32(3, 0x2902);
    d.u32(2, 4);
    ch.msg(4, d);
    svc.msg(3, ch);
    resp.msg(2, svc);
    // a 128-bit service
    pb::Writer svc2;
    svc2.u64(1, 0xcba20d00224d11e6ULL, true);
    svc2.u64(1, 0x9fb80002a5d5c51bULL, true);
    svc2.u32(2, 5);
    resp.msg(2, svc2);
    srv->post_ble(api::BLE_GATT_GET_SERVICES_RESP, std::move(resp.buf));
    pb::Writer done;
    done.u64(1, addr);
    srv->post_ble(api::BLE_GATT_GET_SERVICES_DONE, std::move(done.buf));
  }
  void ble_read(uint64_t addr, uint16_t handle) override {
    pb::Writer w;
    w.u64(1, addr);
    w.u32(2, handle);
    uint8_t v = 87;
    w.bytes(3, &v, 1);
    srv->post_ble(api::BLE_GATT_READ_RESP, std::move(w.buf));
  }
  void ble_write(uint64_t addr, uint16_t handle, bool response, const std::string &data) override {
    fprintf(stderr, "[fake] write %u len %zu resp %d\n", handle, data.size(), response);
    if (response) {
      pb::Writer w;
      w.u64(1, addr);
      w.u32(2, handle);
      srv->post_ble(api::BLE_GATT_WRITE_RESP, std::move(w.buf));
    }
  }
  void ble_write_descr(uint64_t addr, uint16_t handle, const std::string &data) override {
    pb::Writer w;
    w.u64(1, addr);
    w.u32(2, handle);
    srv->post_ble(api::BLE_GATT_WRITE_RESP, std::move(w.buf));
    // emit a notification
    pb::Writer n;
    n.u64(1, addr);
    n.u32(2, 3);
    uint8_t v = 42;
    n.bytes(3, &v, 1);
    srv->post_ble(api::BLE_GATT_NOTIFY_DATA_RESP, std::move(n.buf));
  }
  void ble_notify(uint64_t addr, uint16_t handle, bool enable) override {
    pb::Writer w;
    w.u64(1, addr);
    w.u32(2, handle);
    srv->post_ble(api::BLE_GATT_NOTIFY_RESP, std::move(w.buf));
  }
  void ble_connections_free(pb::Writer &w) override {
    w.u32(1, connected ? 2 : 3, true);
    w.u32(2, 3, true);
    if (connected) w.u64(3, connected);
  }
  void ble_scanner_state(pb::Writer &w) override {
    w.u32(1, 2);
    w.u32(2, 1);
    w.u32(3, 1);
  }
  std::shared_ptr<const std::string> camera_frame(uint32_t after, uint32_t *seq) override {
    static uint32_t s = 0;
    *seq = ++s;
    auto img = std::make_shared<std::string>();
    img->append("\xff\xd8", 2);
    img->append(30000, 'x');
    img->append("\xff\xd9", 2);
    return img;
  }
  void button_press(uint32_t key) override { fprintf(stderr, "[fake] button %08x\n", key); }
  bool save_api_key(const uint8_t *) override { fprintf(stderr, "[fake] api key saved\n"); return true; }
};

int main(int argc, char **argv) {
  api::Config cfg;
  cfg.name = "test-proxy";
  cfg.friendly_name = "Test Proxy";
  cfg.mac = "02:00:00:00:00:01";
  cfg.bt_mac = "02:00:00:00:00:02";
  cfg.esphome_version = "2026.11.2";
  cfg.compilation_time = "Dec 09 2026, 12:00:00";
  cfg.model = "esp32cam";
  cfg.manufacturer = "Espressif";
  cfg.project_name = "custom.camproxy";
  cfg.project_version = "1.0.0";
  cfg.server_info = "camproxy 1.0.0";
  cfg.ble_feature_flags = 1 | 2 | 4 | 16 | 32 | 64;
  cfg.port = 16053;
  if (argc > 1) {
    cfg.use_noise = noise::base64_decode_key(argv[1], cfg.psk);
    if (!cfg.use_noise) {
      fprintf(stderr, "bad key\n");
      return 1;
    }
  }
  FakeBackend be;
  api::Server srv(cfg, &be);
  be.srv = &srv;
  if (!srv.start()) return 1;
  uint32_t last_adv = 0;
  for (;;) {
    srv.loop_once(20);
    if (now_ms() - last_adv > 50) {
      last_adv = now_ms();
      uint8_t adv[] = {0x02, 0x01, 0x06, 0x05, 0x09, 'T', 'e', 's', 't'};
      srv.post_advertisement(0xE1741925DAB7ULL, -67, 1, adv, sizeof(adv));
    }
  }
}
