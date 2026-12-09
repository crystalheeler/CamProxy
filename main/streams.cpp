// Video streaming servers:
//  - RTSP on port 554 (any path), MJPEG over RTP (RFC 2435), TCP interleaved or UDP.
//  - MJPEG over HTTP (multipart/x-mixed-replace) on port 81 (any path).
#include "streams.h"

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <string>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>

#include "camera.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "stream";

namespace streams {

static constexpr int MAX_RTSP_CLIENTS = 3;
static constexpr int MAX_MJPEG_CLIENTS = 3;
static constexpr size_t RTP_PAYLOAD = 1400;
static volatile int g_rtsp_clients = 0;
static volatile int g_mjpeg_clients = 0;
static uint32_t g_rtsp_sessions = 0;
static std::string g_name = "ESP32-CAM";

static int64_t now_us() { return esp_timer_get_time(); }

static bool send_all(int fd, const void *data, size_t len) {
  const uint8_t *p = static_cast<const uint8_t *>(data);
  while (len) {
    ssize_t w = send(fd, p, len, 0);
    if (w <= 0) {
      if (w < 0 && (errno == EINTR)) continue;
      return false;
    }
    p += w;
    len -= w;
  }
  return true;
}

static int listen_on(uint16_t port) {
  int fd = socket(AF_INET, SOCK_STREAM, 0);
  int one = 1;
  setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
  sockaddr_in a{};
  a.sin_family = AF_INET;
  a.sin_port = htons(port);
  a.sin_addr.s_addr = htonl(INADDR_ANY);
  if (bind(fd, reinterpret_cast<sockaddr *>(&a), sizeof(a)) != 0 || listen(fd, 3) != 0) {
    ESP_LOGE(TAG, "listen on %u failed: %d", port, errno);
    close(fd);
    return -1;
  }
  return fd;
}

static void set_timeouts(int fd, int send_ms, int recv_ms) {
  timeval tv{send_ms / 1000, (send_ms % 1000) * 1000};
  setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
  timeval rv{recv_ms / 1000, (recv_ms % 1000) * 1000};
  setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &rv, sizeof(rv));
  int one = 1;
  setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
  setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &one, sizeof(one));
}

// ---------------- JPEG parsing for RTP/JPEG ----------------

struct JpegInfo {
  uint8_t type = 0;  // 0 = 4:2:2, 1 = 4:2:0
  uint16_t width = 0, height = 0;
  uint16_t dri = 0;
  const uint8_t *qt[2] = {nullptr, nullptr};
  const uint8_t *scan = nullptr;
  size_t scan_len = 0;
};

static bool parse_jpeg(const uint8_t *d, size_t n, JpegInfo &j) {
  if (n < 4 || d[0] != 0xFF || d[1] != 0xD8) return false;
  size_t i = 2;
  int nq = 0;
  while (i + 4 <= n) {
    if (d[i] != 0xFF) return false;
    uint8_t m = d[i + 1];
    if (m == 0xFF) {
      i++;
      continue;
    }
    size_t len = (d[i + 2] << 8) | d[i + 3];
    if (i + 2 + len > n) return false;
    const uint8_t *seg = d + i + 4;
    size_t sl = len - 2;
    if (m == 0xDB) {  // DQT, may hold several tables
      size_t k = 0;
      while (k < sl) {
        uint8_t pq = seg[k] >> 4, tq = seg[k] & 0x0F;
        if (pq != 0 || k + 65 > sl) return false;  // only 8-bit tables
        if (tq < 2) j.qt[tq] = seg + k + 1;
        nq++;
        k += 65;
      }
    } else if (m == 0xC0) {  // SOF0 baseline
      if (sl < 6) return false;
      j.height = (seg[1] << 8) | seg[2];
      j.width = (seg[3] << 8) | seg[4];
      if (sl >= 9) {
        uint8_t samp = seg[7];
        j.type = (samp == 0x22) ? 1 : 0;
      }
    } else if (m == 0xDD) {  // DRI
      if (sl >= 2) j.dri = (seg[0] << 8) | seg[1];
    } else if (m == 0xDA) {  // SOS: entropy coded data follows the header
      j.scan = d + i + 2 + len;
      size_t start = j.scan - d;
      if (start >= n) return false;
      size_t end = n;  // exclusive end of entropy data: strip EOI (and padding after it)
      for (size_t k = n; k >= 2 && k + 64 >= n && k > start + 1; k--) {
        if (d[k - 2] == 0xFF && d[k - 1] == 0xD9) {
          end = k - 2;
          break;
        }
      }
      j.scan_len = end - start;
      return j.qt[0] && j.qt[1] && j.width && j.height;
    }
    i += 2 + len;
  }
  return false;
}

// ---------------- RTSP ----------------

struct RtspSession {
  int fd = -1;
  sockaddr_in peer{};
  bool tcp = true;
  uint8_t ch_rtp = 0;
  int udp_fd = -1;
  uint16_t client_rtp_port = 0;
  uint16_t server_rtp_port = 0;
  uint32_t ssrc = 0;
  uint16_t seq = 0;
  uint32_t session_id = 0;
  bool playing = false;
  std::string ip;
};

static bool send_rtp(RtspSession &s, const uint8_t *pkt, size_t len) {
  if (s.tcp) {
    uint8_t hdr[4] = {'$', s.ch_rtp, static_cast<uint8_t>(len >> 8), static_cast<uint8_t>(len)};
    return send_all(s.fd, hdr, 4) && send_all(s.fd, pkt, len);
  }
  sockaddr_in to = s.peer;
  to.sin_port = htons(s.client_rtp_port);
  sendto(s.udp_fd, pkt, len, 0, reinterpret_cast<sockaddr *>(&to), sizeof(to));
  return true;
}

static bool send_jpeg_frame(RtspSession &s, const std::string &img, uint32_t ts) {
  JpegInfo j;
  const uint8_t *d = reinterpret_cast<const uint8_t *>(img.data());
  if (!parse_jpeg(d, img.size(), j)) return true;  // skip undecodable frame
  uint8_t pkt[12 + 8 + 4 + 4 + 128 + RTP_PAYLOAD];
  size_t off = 0;
  while (off < j.scan_len) {
    size_t p = 0;
    bool last;
    // RTP header
    pkt[p++] = 0x80;
    pkt[p++] = 26;  // marker set below
    pkt[p++] = s.seq >> 8;
    pkt[p++] = s.seq & 0xFF;
    s.seq++;
    pkt[p++] = ts >> 24;
    pkt[p++] = ts >> 16;
    pkt[p++] = ts >> 8;
    pkt[p++] = ts;
    pkt[p++] = s.ssrc >> 24;
    pkt[p++] = s.ssrc >> 16;
    pkt[p++] = s.ssrc >> 8;
    pkt[p++] = s.ssrc;
    // JPEG header
    pkt[p++] = 0;
    pkt[p++] = off >> 16;
    pkt[p++] = off >> 8;
    pkt[p++] = off;
    pkt[p++] = j.type + (j.dri ? 64 : 0);
    pkt[p++] = 255;  // Q: tables in band
    pkt[p++] = j.width / 8;
    pkt[p++] = j.height / 8;
    if (j.dri) {
      pkt[p++] = j.dri >> 8;
      pkt[p++] = j.dri & 0xFF;
      pkt[p++] = 0xFF;
      pkt[p++] = 0xFF;
    }
    if (off == 0) {
      pkt[p++] = 0;
      pkt[p++] = 0;
      pkt[p++] = 0;
      pkt[p++] = 128;
      memcpy(pkt + p, j.qt[0], 64);
      memcpy(pkt + p + 64, j.qt[1], 64);
      p += 128;
    }
    size_t n = j.scan_len - off;
    if (n > RTP_PAYLOAD) n = RTP_PAYLOAD;
    memcpy(pkt + p, j.scan + off, n);
    p += n;
    off += n;
    last = off >= j.scan_len;
    if (last) pkt[1] |= 0x80;
    if (!send_rtp(s, pkt, p)) return false;
  }
  return true;
}

static std::string header_value(const std::string &req, const char *name) {
  size_t nl = strlen(name);
  size_t pos = 0;
  while ((pos = req.find("\r\n", pos)) != std::string::npos) {
    pos += 2;
    if (req.size() - pos > nl && strncasecmp(req.c_str() + pos, name, nl) == 0 && req[pos + nl] == ':') {
      size_t v = pos + nl + 1;
      while (v < req.size() && req[v] == ' ') v++;
      size_t e = req.find("\r\n", v);
      return req.substr(v, e - v);
    }
  }
  return "";
}

static void rtsp_reply(RtspSession &s, const std::string &cseq, const char *status, const std::string &extra,
                       const std::string &body = "") {
  char hdr[256];
  snprintf(hdr, sizeof(hdr), "RTSP/1.0 %s\r\nCSeq: %s\r\nServer: %s RTSP\r\n", status, cseq.c_str(),
           g_name.c_str());
  std::string r = hdr;
  r += extra;
  if (!body.empty()) {
    r += "Content-Length: " + std::to_string(body.size()) + "\r\n";
  }
  r += "\r\n";
  r += body;
  send_all(s.fd, r.data(), r.size());
}

// Reads one RTSP request (or skips interleaved binary data). Returns false on socket error.
static bool read_request(RtspSession &s, std::string &buf, std::string &req, bool *got) {
  *got = false;
  uint8_t tmp[512];
  ssize_t r = recv(s.fd, tmp, sizeof(tmp), 0);
  if (r == 0) return false;
  if (r < 0) return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR;
  buf.append(reinterpret_cast<char *>(tmp), r);
  for (;;) {
    if (!buf.empty() && buf[0] == '$') {  // interleaved RTCP from the client
      if (buf.size() < 4) return true;
      size_t len = (static_cast<uint8_t>(buf[2]) << 8) | static_cast<uint8_t>(buf[3]);
      if (buf.size() < 4 + len) return true;
      buf.erase(0, 4 + len);
      continue;
    }
    size_t e = buf.find("\r\n\r\n");
    if (e == std::string::npos) {
      if (buf.size() > 4096) buf.clear();
      return true;
    }
    req = buf.substr(0, e + 4);
    buf.erase(0, e + 4);
    // RTSP requests from players do not carry bodies we care about; skip any.
    std::string cl = header_value(req, "Content-Length");
    if (!cl.empty()) {
      size_t n = atoi(cl.c_str());
      buf.erase(0, n < buf.size() ? n : buf.size());
    }
    *got = true;
    return true;
  }
}

static void local_ip(int fd, char *out, size_t n) {
  sockaddr_in a{};
  socklen_t l = sizeof(a);
  getsockname(fd, reinterpret_cast<sockaddr *>(&a), &l);
  inet_ntop(AF_INET, &a.sin_addr, out, n);
}

static void rtsp_client(void *arg) {
  RtspSession s;
  s.fd = static_cast<int>(reinterpret_cast<intptr_t>(arg));
  socklen_t pl = sizeof(s.peer);
  getpeername(s.fd, reinterpret_cast<sockaddr *>(&s.peer), &pl);
  char ipbuf[20];
  inet_ntop(AF_INET, &s.peer.sin_addr, ipbuf, sizeof(ipbuf));
  s.ip = ipbuf;
  s.ssrc = esp_random();
  s.seq = esp_random() & 0xFFFF;
  s.session_id = esp_random() & 0x7FFFFFFF;
  set_timeouts(s.fd, 5000, 50);
  ESP_LOGI(TAG, "rtsp client %s connected", ipbuf);
  std::string buf, req;
  int64_t last_rx = now_us();
  uint32_t frame_seq = 0;
  int64_t t0 = now_us();
  for (;;) {
    bool got = false;
    if (!read_request(s, buf, req, &got)) break;
    if (got) {
      last_rx = now_us();
      std::string method = req.substr(0, req.find(' '));
      std::string url = req.substr(method.size() + 1, req.find(' ', method.size() + 1) - method.size() - 1);
      std::string cseq = header_value(req, "CSeq");
      std::string sess = "Session: " + std::to_string(s.session_id) + ";timeout=60\r\n";
      if (method == "OPTIONS") {
        rtsp_reply(s, cseq, "200 OK", "Public: OPTIONS, DESCRIBE, SETUP, TEARDOWN, PLAY, GET_PARAMETER\r\n");
      } else if (method == "DESCRIBE") {
        char ip[20];
        local_ip(s.fd, ip, sizeof(ip));
        char sdp[400];
        snprintf(sdp, sizeof(sdp),
                 "v=0\r\no=- %u 1 IN IP4 %s\r\ns=%s\r\ni=MJPEG camera\r\nc=IN IP4 0.0.0.0\r\nt=0 0\r\n"
                 "a=control:*\r\na=range:npt=0-\r\nm=video 0 RTP/AVP 26\r\na=rtpmap:26 JPEG/90000\r\n"
                 "a=control:track1\r\na=framerate:10\r\na=x-dimensions:%u,%u\r\n",
                 (unsigned) s.session_id, ip, g_name.c_str(), cam::width() ? cam::width() : 800,
                 cam::height() ? cam::height() : 600);
        std::string base = url;
        if (base.empty() || base.back() != '/') base += "/";
        rtsp_reply(s, cseq, "200 OK", "Content-Type: application/sdp\r\nContent-Base: " + base + "\r\n", sdp);
      } else if (method == "SETUP") {
        std::string tr = header_value(req, "Transport");
        char reply[200];
        if (tr.find("TCP") != std::string::npos) {
          s.tcp = true;
          size_t p = tr.find("interleaved=");
          s.ch_rtp = p != std::string::npos ? atoi(tr.c_str() + p + 12) : 0;
          snprintf(reply, sizeof(reply), "Transport: RTP/AVP/TCP;unicast;interleaved=%u-%u;ssrc=%08X\r\n", s.ch_rtp,
                   s.ch_rtp + 1, (unsigned) s.ssrc);
        } else {
          s.tcp = false;
          size_t p = tr.find("client_port=");
          s.client_rtp_port = p != std::string::npos ? atoi(tr.c_str() + p + 12) : 0;
          if (s.udp_fd < 0) {
            s.udp_fd = socket(AF_INET, SOCK_DGRAM, 0);
            sockaddr_in a{};
            a.sin_family = AF_INET;
            a.sin_addr.s_addr = htonl(INADDR_ANY);
            for (uint16_t port = 6970; port < 7000; port += 2) {
              a.sin_port = htons(port);
              if (bind(s.udp_fd, reinterpret_cast<sockaddr *>(&a), sizeof(a)) == 0) {
                s.server_rtp_port = port;
                break;
              }
            }
          }
          snprintf(reply, sizeof(reply), "Transport: RTP/AVP;unicast;client_port=%u-%u;server_port=%u-%u;ssrc=%08X\r\n",
                   s.client_rtp_port, s.client_rtp_port + 1, s.server_rtp_port, s.server_rtp_port + 1,
                   (unsigned) s.ssrc);
        }
        rtsp_reply(s, cseq, "200 OK", std::string(reply) + sess);
      } else if (method == "PLAY") {
        s.playing = true;
        g_rtsp_sessions++;
        char rtpinfo[200];
        snprintf(rtpinfo, sizeof(rtpinfo), "Range: npt=0.000-\r\nRTP-Info: url=%s;seq=%u;rtptime=0\r\n",
                 url.c_str(), s.seq);
        rtsp_reply(s, cseq, "200 OK", std::string(rtpinfo) + sess);
        ESP_LOGI(TAG, "rtsp %s playing (%s)", ipbuf, s.tcp ? "tcp" : "udp");
      } else if (method == "TEARDOWN") {
        rtsp_reply(s, cseq, "200 OK", sess);
        break;
      } else if (method == "GET_PARAMETER" || method == "SET_PARAMETER") {
        rtsp_reply(s, cseq, "200 OK", sess);
      } else if (method == "PAUSE") {
        s.playing = false;
        rtsp_reply(s, cseq, "200 OK", sess);
      } else {
        rtsp_reply(s, cseq, "501 Not Implemented", "");
      }
    }
    if (s.playing) {
      uint32_t seq = 0;
      auto img = cam::frame(frame_seq, &seq, 100);
      if (img) {
        frame_seq = seq;
        uint32_t ts = static_cast<uint32_t>((now_us() - t0) * 9 / 100);  // 90 kHz
        if (!send_jpeg_frame(s, *img, ts)) break;
      }
      // UDP clients keep the session alive with RTSP requests; TCP liveness comes from the socket.
      if (!s.tcp && now_us() - last_rx > 70000000LL) break;
    } else if (now_us() - last_rx > 70000000LL) {
      break;
    }
  }
  ESP_LOGI(TAG, "rtsp client %s closed", ipbuf);
  if (s.udp_fd >= 0) close(s.udp_fd);
  close(s.fd);
  g_rtsp_clients--;
  vTaskDelete(nullptr);
}

static void rtsp_server(void *) {
  int lfd = listen_on(554);
  if (lfd < 0) vTaskDelete(nullptr);
  ESP_LOGI(TAG, "rtsp listening on 554");
  for (;;) {
    int fd = accept(lfd, nullptr, nullptr);
    if (fd < 0) {
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }
    if (g_rtsp_clients >= MAX_RTSP_CLIENTS) {
      const char busy[] = "RTSP/1.0 453 Not Enough Bandwidth\r\nCSeq: 1\r\n\r\n";
      send(fd, busy, sizeof(busy) - 1, 0);
      close(fd);
      continue;
    }
    g_rtsp_clients++;
    if (xTaskCreate(rtsp_client, "rtsp_c", 6144, reinterpret_cast<void *>(static_cast<intptr_t>(fd)), 4, nullptr) !=
        pdPASS) {
      g_rtsp_clients--;
      close(fd);
    }
  }
}

// ---------------- MJPEG over HTTP ----------------

static void mjpeg_client(void *arg) {
  int fd = static_cast<int>(reinterpret_cast<intptr_t>(arg));
  set_timeouts(fd, 5000, 2000);
  char req[512];
  ssize_t n = recv(fd, req, sizeof(req) - 1, 0);
  if (n > 0) {
    req[n] = 0;
    bool snapshot = strstr(req, "GET /capture") || strstr(req, "GET /snapshot") || strstr(req, "GET /jpg");
    if (snapshot) {
      uint32_t seq;
      auto img = cam::frame(0, &seq, 3000);
      if (img) {
        char hdr[200];
        int hl = snprintf(hdr, sizeof(hdr),
                          "HTTP/1.1 200 OK\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n"
                          "Cache-Control: no-store\r\nAccess-Control-Allow-Origin: *\r\nConnection: close\r\n\r\n",
                          (unsigned) img->size());
        send_all(fd, hdr, hl);
        send_all(fd, img->data(), img->size());
      }
    } else {
      const char hdr[] =
          "HTTP/1.1 200 OK\r\nContent-Type: multipart/x-mixed-replace;boundary=frame\r\n"
          "Cache-Control: no-store\r\nAccess-Control-Allow-Origin: *\r\nConnection: close\r\n\r\n";
      if (send_all(fd, hdr, sizeof(hdr) - 1)) {
        uint32_t fseq = 0;
        for (;;) {
          uint32_t seq;
          auto img = cam::frame(fseq, &seq, 2000);
          if (!img) continue;
          fseq = seq;
          char ph[120];
          int pl = snprintf(ph, sizeof(ph), "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
                            (unsigned) img->size());
          if (!send_all(fd, ph, pl) || !send_all(fd, img->data(), img->size()) || !send_all(fd, "\r\n", 2)) break;
        }
      }
    }
  }
  close(fd);
  g_mjpeg_clients--;
  vTaskDelete(nullptr);
}

static void mjpeg_server(void *) {
  int lfd = listen_on(81);
  if (lfd < 0) vTaskDelete(nullptr);
  ESP_LOGI(TAG, "mjpeg listening on 81");
  for (;;) {
    int fd = accept(lfd, nullptr, nullptr);
    if (fd < 0) {
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }
    if (g_mjpeg_clients >= MAX_MJPEG_CLIENTS) {
      const char busy[] = "HTTP/1.1 503 Busy\r\nConnection: close\r\n\r\n";
      send(fd, busy, sizeof(busy) - 1, 0);
      close(fd);
      continue;
    }
    g_mjpeg_clients++;
    if (xTaskCreate(mjpeg_client, "mjpeg_c", 4096, reinterpret_cast<void *>(static_cast<intptr_t>(fd)), 4,
                    nullptr) != pdPASS) {
      g_mjpeg_clients--;
      close(fd);
    }
  }
}

void start(const std::string &name) {
  g_name = name;
  xTaskCreate(rtsp_server, "rtsp", 4096, nullptr, 4, nullptr);
  xTaskCreate(mjpeg_server, "mjpeg", 4096, nullptr, 4, nullptr);
}

std::string status_json() {
  char buf[120];
  snprintf(buf, sizeof(buf), "{\"rtsp_clients\":%d,\"mjpeg_clients\":%d,\"rtsp_sessions\":%u}", g_rtsp_clients,
           g_mjpeg_clients, (unsigned) g_rtsp_sessions);
  return buf;
}

}  // namespace streams
