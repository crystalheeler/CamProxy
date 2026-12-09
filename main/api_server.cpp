#include "api_server.h"

#include <cerrno>
#include <cstdio>
#include <cstring>

#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
#include <arpa/inet.h>

#ifdef ESP_PLATFORM
#include "esp_log.h"
#define ALOG(fmt, ...) ESP_LOGI("api", fmt, ##__VA_ARGS__)
#define AWARN(fmt, ...) ESP_LOGW("api", fmt, ##__VA_ARGS__)
#else
#define ALOG(fmt, ...) fprintf(stderr, "[api] " fmt "\n", ##__VA_ARGS__)
#define AWARN(fmt, ...) fprintf(stderr, "[api] WARN " fmt "\n", ##__VA_ARGS__)
#endif

namespace api {

static constexpr size_t TX_SOFT_LIMIT = 24 * 1024;   // above this, optional traffic waits
static constexpr size_t TX_HARD_LIMIT = 256 * 1024;  // above this, the client is considered stuck
static constexpr size_t MAX_FRAME = 65535;
static constexpr size_t CAMERA_CHUNK = 12 * 1024;
// Like ESPHome: ping a quiet client after 60 s, drop it after 150 s of silence.
// HA only pings when it hears nothing from us, and BLE adverts keep it busy,
// so the server must ping.
static constexpr uint32_t KEEPALIVE_MS = 60000;
static constexpr uint32_t IDLE_TIMEOUT_MS = 150000;
static constexpr uint32_t ADV_FLUSH_MS = 100;
static constexpr size_t ADV_BATCH = 16;
static constexpr size_t ADV_QUEUE_MAX = 256;
static constexpr size_t LOG_QUEUE_MAX = 64;
static constexpr size_t MAX_CLIENTS = 4;

struct Server::Client {
  enum State { HELLO, HANDSHAKE, DATA, DEAD };
  int fd = -1;
  State st = HELLO;
  bool plaintext = false;
  bool hello_done = false;
  std::string rx;
  std::string tx;
  size_t tx_off = 0;
  noise::Responder hs;
  noise::CipherState send_cs, recv_cs;
  int log_level = 0;
  bool cam_single = false;
  bool cam_stream = false;
  uint32_t cam_seq = 0;
  std::shared_ptr<const std::string> cam_img;
  size_t cam_off = 0;
  uint32_t last_rx_ms = 0;
  bool ping_sent = false;
  bool close_when_flushed = false;
  std::string peer;
  std::string client_info;
  size_t pending() const { return tx.size() - tx_off; }
};

Server::Server(const Config &cfg, Backend *backend) : cfg_(cfg), backend_(backend) {}
Server::~Server() = default;

bool Server::start() {
  listen_fd_ = socket(AF_INET, SOCK_STREAM, 0);
  if (listen_fd_ < 0) return false;
  int one = 1;
  setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(cfg_.port);
  addr.sin_addr.s_addr = htonl(INADDR_ANY);
  if (bind(listen_fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) != 0) {
    AWARN("bind failed errno=%d", errno);
    close(listen_fd_);
    listen_fd_ = -1;
    return false;
  }
  listen(listen_fd_, 4);
  fcntl(listen_fd_, F_SETFL, fcntl(listen_fd_, F_GETFL, 0) | O_NONBLOCK);
  ALOG("listening on %u (%s)", cfg_.port, cfg_.use_noise ? "noise" : "plaintext");
  return true;
}

// ---------------- thread-safe producers ----------------

void Server::post_ble(uint16_t type, std::string &&payload) {
  std::lock_guard<std::mutex> lk(mu_);
  if (ble_out_.size() > 200) ble_out_.pop_front();
  ble_out_.emplace_back(type, std::move(payload));
}

void Server::post_advertisement(uint64_t address, int32_t rssi, uint32_t address_type, const uint8_t *data,
                                size_t len) {
  Adv a;
  a.address = address;
  a.rssi = rssi;
  a.address_type = address_type;
  a.len = static_cast<uint8_t>(len > 62 ? 62 : len);
  memcpy(a.data, data, a.len);
  std::lock_guard<std::mutex> lk(mu_);
  if (adv_q_.size() >= ADV_QUEUE_MAX) {
    adv_q_.pop_front();
    adv_dropped_++;
  }
  adv_q_.push_back(a);
}

void Server::post_log(int level, const char *line, size_t len) {
  std::lock_guard<std::mutex> lk(mu_);
  if (log_q_.size() >= LOG_QUEUE_MAX) log_q_.pop_front();
  log_q_.emplace_back(level, std::string(line, len));
}

void Server::post_task(std::function<void()> &&fn) {
  std::lock_guard<std::mutex> lk(mu_);
  tasks_.push_back(std::move(fn));
}

// ---------------- event loop ----------------

void Server::loop_once(int timeout_ms) {
  if (listen_fd_ < 0) return;
  fd_set rfds, wfds;
  FD_ZERO(&rfds);
  FD_ZERO(&wfds);
  int maxfd = listen_fd_;
  FD_SET(listen_fd_, &rfds);
  for (auto &c : clients_) {
    FD_SET(c->fd, &rfds);
    if (c->pending()) FD_SET(c->fd, &wfds);
    if (c->fd > maxfd) maxfd = c->fd;
  }
  timeval tv{timeout_ms / 1000, (timeout_ms % 1000) * 1000};
  int n = select(maxfd + 1, &rfds, &wfds, nullptr, &tv);
  if (n > 0) {
    if (FD_ISSET(listen_fd_, &rfds)) accept_clients();
    for (size_t i = 0; i < clients_.size(); i++) {
      Client &c = *clients_[i];
      if (c.st != Client::DEAD && FD_ISSET(c.fd, &rfds)) handle_read(c);
      if (c.st != Client::DEAD && FD_ISSET(c.fd, &wfds)) flush(c);
    }
  }
  drain_queues();
  uint32_t now = backend_->millis();
  for (auto &cp : clients_) {
    Client &c = *cp;
    if (c.st == Client::DATA) service_camera(c);
    if (c.st == Client::DATA && !c.ping_sent && now - c.last_rx_ms > KEEPALIVE_MS) {
      pb::Writer w;
      send(c, PING_REQ, w);
      c.ping_sent = true;
    }
    if (c.st != Client::DEAD && now - c.last_rx_ms > IDLE_TIMEOUT_MS) close_client(c, "idle timeout");
    if (c.st != Client::DEAD && c.pending()) flush(c);
    if (c.st != Client::DEAD && c.close_when_flushed && !c.pending()) close_client(c, "new encryption key");
  }
  // reap
  for (size_t i = 0; i < clients_.size();) {
    if (clients_[i]->st == Client::DEAD) {
      if (ble_sub_ == clients_[i].get()) {
        ble_sub_ = nullptr;
        ble_sub_flags_ = 0;
        backend_->ble_subscribed(false);
      }
      close(clients_[i]->fd);
      clients_.erase(clients_.begin() + i);
    } else {
      i++;
    }
  }
}

void Server::accept_clients() {
  for (;;) {
    sockaddr_in addr{};
    socklen_t alen = sizeof(addr);
    int fd = accept(listen_fd_, reinterpret_cast<sockaddr *>(&addr), &alen);
    if (fd < 0) return;
    if (clients_.size() >= MAX_CLIENTS) {
      AWARN("too many clients, rejecting");
      close(fd);
      continue;
    }
    fcntl(fd, F_SETFL, fcntl(fd, F_GETFL, 0) | O_NONBLOCK);
    int one = 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &one, sizeof(one));
    auto c = std::make_unique<Client>();
    c->fd = fd;
    c->last_rx_ms = backend_->millis();
    char ip[32];
    inet_ntop(AF_INET, &addr.sin_addr, ip, sizeof(ip));
    c->peer = ip;
    ALOG("client %s connected", ip);
    clients_.push_back(std::move(c));
  }
}

void Server::handle_read(Client &c) {
  uint8_t buf[1460];
  for (;;) {
    ssize_t r = recv(c.fd, buf, sizeof(buf), 0);
    if (r > 0) {
      c.rx.append(reinterpret_cast<char *>(buf), r);
      c.last_rx_ms = backend_->millis();
      c.ping_sent = false;
      if (c.rx.size() > 2 * MAX_FRAME + 16) {
        close_client(c, "rx overflow");
        return;
      }
      continue;
    }
    if (r == 0) {
      close_client(c, "peer closed");
      return;
    }
    if (errno == EAGAIN || errno == EWOULDBLOCK) break;
    close_client(c, "recv error");
    return;
  }
  process_frames(c);
}

static bool read_varint(const std::string &s, size_t &pos, uint32_t &out) {
  out = 0;
  for (int shift = 0; shift < 35; shift += 7) {
    if (pos >= s.size()) return false;
    uint8_t b = static_cast<uint8_t>(s[pos++]);
    out |= static_cast<uint32_t>(b & 0x7F) << shift;
    if (!(b & 0x80)) return true;
  }
  return false;
}

bool Server::process_frames(Client &c) {
  size_t pos = 0;
  while (c.st != Client::DEAD && pos < c.rx.size()) {
    uint8_t indicator = static_cast<uint8_t>(c.rx[pos]);
    if (c.st == Client::HELLO && pos == 0 && !c.hello_done) {
      // Decide protocol from the first byte the client sends.
      if (indicator == 0x00) c.plaintext = true;
    }
    if (c.plaintext) {
      if (indicator != 0x00) {
        close_client(c, "bad plaintext indicator");
        return false;
      }
      if (cfg_.use_noise) {
        // The client speaks plaintext but we require encryption: tell it so, ESPHome style.
        const char reason[] = "\x01" "Bad indicator byte";
        uint8_t hdr[3] = {0x01, 0, static_cast<uint8_t>(sizeof(reason) - 1)};
        c.tx.append(reinterpret_cast<char *>(hdr), 3);
        c.tx.append(reason, sizeof(reason) - 1);
        flush(c);
        close_client(c, "plaintext client, encryption required");
        return false;
      }
      size_t p = pos + 1;
      uint32_t len, type;
      if (!read_varint(c.rx, p, len) || !read_varint(c.rx, p, type)) break;  // need more data
      if (len > MAX_FRAME) {
        close_client(c, "frame too large");
        return false;
      }
      if (c.rx.size() - p < len) break;
      c.st = Client::DATA;
      if (!handle_message(c, static_cast<uint16_t>(type), reinterpret_cast<const uint8_t *>(c.rx.data()) + p, len))
        return false;
      pos = p + len;
      continue;
    }
    // Noise framing: 0x01, len_hi, len_lo, payload
    if (indicator != 0x01) {
      close_client(c, "bad noise indicator");
      return false;
    }
    if (c.rx.size() - pos < 3) break;
    size_t flen = (static_cast<uint8_t>(c.rx[pos + 1]) << 8) | static_cast<uint8_t>(c.rx[pos + 2]);
    if (c.rx.size() - pos - 3 < flen) break;
    uint8_t *f = reinterpret_cast<uint8_t *>(&c.rx[pos + 3]);
    pos += 3 + flen;
    // Without a key we still accept Noise with the all-zeros PSK, so Home Assistant can
    // provision a key without it crossing the network in the clear.
    if (c.st == Client::HELLO) {
      // Client hello (payload currently unused). Prologue binds it.
      std::string prologue = "NoiseAPIInit";
      prologue.push_back(static_cast<char>(flen >> 8));
      prologue.push_back(static_cast<char>(flen & 0xFF));
      prologue.append(reinterpret_cast<char *>(f), flen);
      c.hs.init(cfg_.psk, prologue);
      // Server hello: chosen proto 0x01, name\0, mac\0 (12 hex chars, no separators)
      std::string sh;
      sh.push_back(0x01);
      sh.append(cfg_.name);
      sh.push_back('\0');
      for (char ch : cfg_.mac)
        if (ch != ':') sh.push_back(static_cast<char>(tolower(static_cast<unsigned char>(ch))));
      sh.push_back('\0');
      write_frame(c, reinterpret_cast<const uint8_t *>(sh.data()), sh.size());
      c.hello_done = true;
      c.st = Client::HANDSHAKE;
      continue;
    }
    if (c.st == Client::HANDSHAKE) {
      if (flen < 1 || f[0] != 0x00 || !c.hs.read_message(f + 1, flen - 1)) {
        const char reason[] = "\x01" "Handshake MAC failure";
        write_frame(c, reinterpret_cast<const uint8_t *>(reason), sizeof(reason) - 1);
        flush(c);
        close_client(c, "handshake failed (wrong key?)");
        return false;
      }
      uint8_t out[1 + 48];
      size_t olen = 0;
      out[0] = 0x00;
      if (!c.hs.write_message(out + 1, &olen)) {
        close_client(c, "handshake write failed");
        return false;
      }
      write_frame(c, out, olen + 1);
      c.hs.split(c.send_cs, c.recv_cs);
      c.st = Client::DATA;
      continue;
    }
    // DATA
    if (flen < 16 + 4 || !c.recv_cs.decrypt(nullptr, 0, f, flen)) {
      close_client(c, "decrypt failed");
      return false;
    }
    size_t plen = flen - 16;
    uint16_t type = (f[0] << 8) | f[1];
    uint16_t dlen = (f[2] << 8) | f[3];
    if (dlen > plen - 4) {
      close_client(c, "bad data length");
      return false;
    }
    // Copy out: handlers may append to rx indirectly via nothing, but keep it safe.
    std::string body(reinterpret_cast<char *>(f + 4), dlen);
    if (!handle_message(c, type, reinterpret_cast<const uint8_t *>(body.data()), body.size())) return false;
  }
  if (c.st != Client::DEAD) c.rx.erase(0, pos);
  return true;
}

void Server::write_frame(Client &c, const uint8_t *data, size_t len) {
  uint8_t hdr[3] = {0x01, static_cast<uint8_t>(len >> 8), static_cast<uint8_t>(len & 0xFF)};
  c.tx.append(reinterpret_cast<const char *>(hdr), 3);
  c.tx.append(reinterpret_cast<const char *>(data), len);
}

void Server::send_raw(Client &c, uint16_t type, const std::string &payload) {
  if (c.st != Client::DATA) return;
  if (c.plaintext) {
    pb::Writer h;
    h.buf.push_back(0x00);
    h.varint(payload.size());
    h.varint(type);
    c.tx += h.buf;
    c.tx += payload;
  } else {
    if (payload.size() + 4 + 16 > MAX_FRAME) {
      AWARN("message %u too large (%u)", type, (unsigned) payload.size());
      return;
    }
    size_t start = c.tx.size();
    size_t plen = 4 + payload.size();
    c.tx.resize(start + 3 + plen + 16);
    uint8_t *p = reinterpret_cast<uint8_t *>(&c.tx[start]);
    size_t flen = plen + 16;
    p[0] = 0x01;
    p[1] = static_cast<uint8_t>(flen >> 8);
    p[2] = static_cast<uint8_t>(flen & 0xFF);
    p[3] = static_cast<uint8_t>(type >> 8);
    p[4] = static_cast<uint8_t>(type & 0xFF);
    p[5] = static_cast<uint8_t>(payload.size() >> 8);
    p[6] = static_cast<uint8_t>(payload.size() & 0xFF);
    memcpy(p + 7, payload.data(), payload.size());
    if (!c.send_cs.encrypt(nullptr, 0, p + 3, plen)) {
      close_client(c, "encrypt failed");
      return;
    }
  }
  if (c.pending() > TX_HARD_LIMIT) close_client(c, "tx overflow (client not reading)");
}

void Server::flush(Client &c) {
  while (c.pending()) {
    ssize_t w = ::send(c.fd, c.tx.data() + c.tx_off, c.pending(), 0);
    if (w > 0) {
      c.tx_off += w;
      continue;
    }
    if (w < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) break;
    c.tx.clear();
    c.tx_off = 0;
    close_client(c, "send error");
    return;
  }
  if (c.tx_off == c.tx.size()) {
    c.tx.clear();
    c.tx_off = 0;
  } else if (c.tx_off > 16384) {
    c.tx.erase(0, c.tx_off);
    c.tx_off = 0;
  }
}

void Server::close_client(Client &c, const char *why) {
  if (c.st == Client::DEAD) return;
  ALOG("client %s closed: %s", c.peer.c_str(), why);
  c.st = Client::DEAD;
  c.tx.clear();
  c.tx_off = 0;
  c.cam_img.reset();
}

// ---------------- message handling ----------------

bool Server::handle_message(Client &c, uint16_t type, const uint8_t *data, size_t len) {
  pb::Reader rd(data, len);
  pb::Field f;
  switch (type) {
    case HELLO_REQ: {
      uint32_t major = 0, minor = 0;
      while (rd.next(f)) {
        if (f.num == 1 && f.wt == 2) c.client_info.assign(reinterpret_cast<const char *>(f.data), f.len);
        if (f.num == 2) major = f.v;
        if (f.num == 3) minor = f.v;
      }
      ALOG("hello from %s (%s, api %u.%u)", c.peer.c_str(), c.client_info.c_str(), (unsigned) major,
           (unsigned) minor);
      pb::Writer w;
      w.u32(1, 1, true);
      w.u32(2, cfg_.api_minor, true);
      w.str(3, cfg_.server_info, true);
      w.str(4, cfg_.name, true);
      send(c, HELLO_RESP, w);
      hellos_++;
      break;
    }
    case AUTH_REQ:
      // No password configured: newer ESPHome sends nothing back.
      break;
    case NOISE_SET_KEY_REQ: {
      std::string key;
      while (rd.next(f))
        if (f.num == 1 && f.wt == 2) key.assign(reinterpret_cast<const char *>(f.data), f.len);
      bool ok = false;
      uint8_t psk[32];
      bool zero = true;
      if (c.plaintext && cfg_.use_noise) {
        ALOG("refusing key change over plaintext");
      } else if (!noise::base64_decode_key(key.c_str(), psk)) {
        ALOG("invalid encryption key");
      } else {
        for (uint8_t b : psk) zero = zero && b == 0;
        if (zero) {
          ALOG("refusing all-zero encryption key");
        } else if (!backend_->save_api_key(psk)) {
          ALOG("failed to save encryption key");
        } else {
          memcpy(cfg_.psk, psk, sizeof(psk));
          cfg_.use_noise = true;
          ok = true;
          ALOG("encryption key saved; reconnect required");
        }
      }
      pb::Writer w;
      w.boolean(1, ok);
      send(c, NOISE_SET_KEY_RESP, w);
      if (ok)
        for (auto &cp : clients_) cp->close_when_flushed = true;
      break;
    }
    case DISCONNECT_REQ: {
      pb::Writer w;
      send(c, DISCONNECT_RESP, w);
      flush(c);
      close_client(c, "client requested disconnect");
      return false;
    }
    case DISCONNECT_RESP:
      close_client(c, "disconnect response");
      return false;
    case PING_REQ: {
      pb::Writer w;
      send(c, PING_RESP, w);
      break;
    }
    case PING_RESP:
      break;
    case DEVICE_INFO_REQ:
      send_device_info(c);
      break;
    case LIST_ENTITIES_REQ:
      list_entities(c);
      break;
    case SUBSCRIBE_STATES_REQ:
      // Push one frame so the camera entity shows available right after (re)connect.
      if (cfg_.has_camera) c.cam_single = true;
      break;
    case SUBSCRIBE_HA_SERVICES_REQ:
    case SUBSCRIBE_HA_STATES_REQ:
    case GET_TIME_RESP:
      break;
    case SUBSCRIBE_LOGS_REQ: {
      int level = 0;
      while (rd.next(f))
        if (f.num == 1) level = static_cast<int>(f.v);
      c.log_level = level;
      break;
    }
    case CAMERA_IMAGE_REQ: {
      bool single = false, stream = false;
      while (rd.next(f)) {
        if (f.num == 1) single = f.v != 0;
        if (f.num == 2) stream = f.v != 0;
      }
      if (single) c.cam_single = true;
      if (stream) c.cam_stream = true;
      backend_->camera_demand();
      break;
    }
    case BUTTON_COMMAND_REQ: {
      uint32_t key = 0;
      while (rd.next(f))
        if (f.num == 1) key = static_cast<uint32_t>(f.v);
      backend_->button_press(key);
      break;
    }
    case BLE_SUBSCRIBE_ADV_REQ: {
      uint32_t flags = 0;
      while (rd.next(f))
        if (f.num == 1) flags = static_cast<uint32_t>(f.v);
      if (ble_sub_ && ble_sub_ != &c) {
        AWARN("bluetooth subscription moved from %s to %s", ble_sub_->peer.c_str(), c.peer.c_str());
      }
      ble_sub_ = &c;
      ble_sub_flags_ = flags;
      ALOG("bluetooth advertisements subscribed by %s (flags %u)", c.peer.c_str(), (unsigned) flags);
      backend_->ble_subscribed(true);
      if (cfg_.ble_feature_flags & FEATURE_STATE_AND_MODE) {
        pb::Writer w;
        backend_->ble_scanner_state(w);
        send(c, BLE_SCANNER_STATE_RESP, w);
      }
      break;
    }
    case BLE_UNSUBSCRIBE_ADV_REQ:
      if (ble_sub_ == &c) {
        ble_sub_flags_ = 0;
        // Keep the connection as the GATT owner (ESPHome behaviour), just stop advertisements.
      }
      break;
    case BLE_DEVICE_REQ: {
      uint64_t addr = 0;
      uint32_t rtype = 0, atype = 0;
      bool has_atype = false;
      while (rd.next(f)) {
        if (f.num == 1) addr = f.v;
        if (f.num == 2) rtype = static_cast<uint32_t>(f.v);
        if (f.num == 3) has_atype = f.v != 0;
        if (f.num == 4) atype = static_cast<uint32_t>(f.v);
      }
      if (ble_sub_ == nullptr) ble_sub_ = &c;
      backend_->ble_device_request(addr, rtype, has_atype, atype);
      break;
    }
    case BLE_GATT_GET_SERVICES_REQ: {
      uint64_t addr = 0;
      while (rd.next(f))
        if (f.num == 1) addr = f.v;
      backend_->ble_get_services(addr);
      break;
    }
    case BLE_GATT_READ_REQ:
    case BLE_GATT_READ_DESCR_REQ: {
      uint64_t addr = 0;
      uint32_t handle = 0;
      while (rd.next(f)) {
        if (f.num == 1) addr = f.v;
        if (f.num == 2) handle = static_cast<uint32_t>(f.v);
      }
      if (type == BLE_GATT_READ_REQ)
        backend_->ble_read(addr, handle);
      else
        backend_->ble_read_descr(addr, handle);
      break;
    }
    case BLE_GATT_WRITE_REQ: {
      uint64_t addr = 0;
      uint32_t handle = 0;
      bool response = false;
      std::string d;
      while (rd.next(f)) {
        if (f.num == 1) addr = f.v;
        if (f.num == 2) handle = static_cast<uint32_t>(f.v);
        if (f.num == 3) response = f.v != 0;
        if (f.num == 4 && f.wt == 2) d.assign(reinterpret_cast<const char *>(f.data), f.len);
      }
      backend_->ble_write(addr, handle, response, d);
      break;
    }
    case BLE_GATT_WRITE_DESCR_REQ: {
      uint64_t addr = 0;
      uint32_t handle = 0;
      std::string d;
      while (rd.next(f)) {
        if (f.num == 1) addr = f.v;
        if (f.num == 2) handle = static_cast<uint32_t>(f.v);
        if (f.num == 3 && f.wt == 2) d.assign(reinterpret_cast<const char *>(f.data), f.len);
      }
      backend_->ble_write_descr(addr, handle, d);
      break;
    }
    case BLE_GATT_NOTIFY_REQ: {
      uint64_t addr = 0;
      uint32_t handle = 0;
      bool enable = false;
      while (rd.next(f)) {
        if (f.num == 1) addr = f.v;
        if (f.num == 2) handle = static_cast<uint32_t>(f.v);
        if (f.num == 3) enable = f.v != 0;
      }
      backend_->ble_notify(addr, handle, enable);
      break;
    }
    case BLE_SUBSCRIBE_CONN_FREE_REQ: {
      pb::Writer w;
      backend_->ble_connections_free(w);
      send(c, BLE_CONN_FREE_RESP, w);
      break;
    }
    case BLE_SCANNER_SET_MODE_REQ: {
      uint32_t mode = 1;
      while (rd.next(f))
        if (f.num == 1) mode = static_cast<uint32_t>(f.v);
      backend_->ble_set_scanner_mode(mode == 1);
      break;
    }
    default:
      ALOG("ignoring message type %u from %s", type, c.peer.c_str());
      break;
  }
  return c.st != Client::DEAD;
}

void Server::send_device_info(Client &c) {
  pb::Writer w;
  w.str(2, cfg_.name, true);
  w.str(3, cfg_.mac, true);
  w.str(4, cfg_.esphome_version, true);
  w.str(5, cfg_.compilation_time, true);
  w.str(6, cfg_.model, true);
  w.str(8, cfg_.project_name);
  w.str(9, cfg_.project_version);
  w.u32(10, 80);  // webserver_port: HA shows a "Visit" link to our status page
  if (cfg_.ble_feature_flags) {
    w.u32(11, 5);  // legacy proxy version for very old clients
  }
  w.str(12, cfg_.manufacturer, true);
  w.str(13, cfg_.friendly_name, true);
  if (cfg_.ble_feature_flags) {
    w.u32(15, cfg_.ble_feature_flags);
    w.str(18, cfg_.bt_mac);
  }
  w.boolean(19, true);              // api_encryption_supported
  w.boolean(26, !cfg_.use_noise);    // api_encryption_provisionable
  send(c, DEVICE_INFO_RESP, w);
}

void Server::list_entities(Client &c) {
  if (cfg_.has_camera) {
    pb::Writer w;
    w.str(1, "camera", true);
    w.fixed32(2, CAMERA_KEY, true);
    w.str(3, "Camera", true);
    send(c, LIST_ENTITIES_CAMERA, w);
  }
  {
    pb::Writer w;
    w.str(1, "restart", true);
    w.fixed32(2, RESTART_KEY, true);
    w.str(3, "Restart", true);
    w.str(5, "mdi:restart");
    w.u32(7, 1);  // entity_category: config
    w.str(8, "restart");
    send(c, LIST_ENTITIES_BUTTON, w);
  }
  pb::Writer done;
  send(c, LIST_ENTITIES_DONE, done);
}

void Server::service_camera(Client &c) {
  if (!cfg_.has_camera) return;
  if (!c.cam_img && (c.cam_single || c.cam_stream)) {
    backend_->camera_demand();
    uint32_t seq = 0;
    auto img = backend_->camera_frame(c.cam_seq, &seq);
    if (!img) return;
    c.cam_img = img;
    c.cam_seq = seq;
    c.cam_off = 0;
    c.cam_single = false;
    c.cam_stream = false;  // HA re-requests stream frames as it consumes them
  }
  while (c.cam_img && c.pending() < TX_SOFT_LIMIT) {
    size_t left = c.cam_img->size() - c.cam_off;
    size_t n = left > CAMERA_CHUNK ? CAMERA_CHUNK : left;
    bool done = (n == left);
    pb::Writer w;
    w.fixed32(1, CAMERA_KEY, true);
    w.bytes(2, c.cam_img->data() + c.cam_off, n);
    w.boolean(3, done);
    send(c, CAMERA_IMAGE_RESP, w);
    c.cam_off += n;
    if (done) c.cam_img.reset();
  }
}

void Server::drain_queues() {
  std::deque<std::pair<uint16_t, std::string>> ble;
  std::deque<std::pair<int, std::string>> logs;
  std::deque<std::function<void()>> tasks;
  {
    std::lock_guard<std::mutex> lk(mu_);
    ble.swap(ble_out_);
    logs.swap(log_q_);
    tasks.swap(tasks_);
  }
  for (auto &t : tasks) t();
  for (auto &m : ble) {
    if (ble_sub_ && ble_sub_->st == Client::DATA) send_raw(*ble_sub_, m.first, m.second);
  }
  if (!logs.empty()) {
    for (auto &cp : clients_) {
      Client &c = *cp;
      if (c.st != Client::DATA || c.log_level <= 0) continue;
      for (auto &l : logs) {
        if (l.first > c.log_level) continue;
        if (c.pending() > TX_SOFT_LIMIT) break;
        pb::Writer w;
        w.u32(1, l.first, true);
        w.str(3, l.second, true);
        send(c, SUBSCRIBE_LOGS_RESP, w);
      }
    }
  }
  flush_advertisements(false);
}

void Server::flush_advertisements(bool force) {
  uint32_t now = backend_->millis();
  if (!force && now - last_adv_flush_ < ADV_FLUSH_MS) return;
  last_adv_flush_ = now;
  std::deque<Adv> q;
  {
    std::lock_guard<std::mutex> lk(mu_);
    q.swap(adv_q_);
  }
  if (!ble_sub_ || ble_sub_->st != Client::DATA || !(ble_sub_flags_ & 1)) return;
  Client &c = *ble_sub_;
  while (!q.empty()) {
    if (c.pending() > TX_SOFT_LIMIT) {
      adv_dropped_ += q.size();
      break;
    }
    pb::Writer w;
    for (size_t i = 0; i < ADV_BATCH && !q.empty(); i++) {
      const Adv &a = q.front();
      pb::Writer m;
      m.u64(1, a.address, true);
      m.s32(2, a.rssi, true);
      m.u32(3, a.address_type);
      m.bytes(4, a.data, a.len, true);
      w.msg(1, m);
      q.pop_front();
    }
    send(c, BLE_RAW_ADV_RESP, w);
  }
}

}  // namespace api
