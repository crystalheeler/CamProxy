// Minimal protobuf encoder/decoder for the ESPHome native API subset.
#pragma once
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

namespace pb {

class Writer {
 public:
  std::string buf;
  void varint(uint64_t v) {
    while (v >= 0x80) {
      buf.push_back(static_cast<char>((v & 0x7F) | 0x80));
      v >>= 7;
    }
    buf.push_back(static_cast<char>(v));
  }
  void tag(uint32_t field, uint32_t wt) { varint((field << 3) | wt); }
  // Proto3: default values are omitted unless force is set.
  void u32(uint32_t f, uint64_t v, bool force = false) {
    if (!v && !force) return;
    tag(f, 0);
    varint(v);
  }
  void u64(uint32_t f, uint64_t v, bool force = false) { u32(f, v, force); }
  void i32(uint32_t f, int32_t v, bool force = false) {
    if (!v && !force) return;
    tag(f, 0);
    varint(static_cast<uint64_t>(static_cast<int64_t>(v)));  // negative -> 10 bytes
  }
  void s32(uint32_t f, int32_t v, bool force = false) {
    if (!v && !force) return;
    tag(f, 0);
    varint((static_cast<uint32_t>(v) << 1) ^ static_cast<uint32_t>(v >> 31));
  }
  void boolean(uint32_t f, bool v, bool force = false) {
    if (!v && !force) return;
    tag(f, 0);
    varint(v ? 1 : 0);
  }
  void fixed32(uint32_t f, uint32_t v, bool force = false) {
    if (!v && !force) return;
    tag(f, 5);
    for (int i = 0; i < 4; i++) buf.push_back(static_cast<char>((v >> (8 * i)) & 0xFF));
  }
  void bytes(uint32_t f, const void *data, size_t len, bool force = false) {
    if (!len && !force) return;
    tag(f, 2);
    varint(len);
    buf.append(static_cast<const char *>(data), len);
  }
  void str(uint32_t f, const std::string &s, bool force = false) { bytes(f, s.data(), s.size(), force); }
  void str(uint32_t f, const char *s, bool force = false) { bytes(f, s, strlen(s), force); }
  void msg(uint32_t f, const Writer &w) { bytes(f, w.buf.data(), w.buf.size(), true); }
};

// One decoded field. For length-delimited fields, data/len point into the input.
struct Field {
  uint32_t num = 0;
  uint32_t wt = 0;
  uint64_t v = 0;
  const uint8_t *data = nullptr;
  size_t len = 0;
};

class Reader {
 public:
  Reader(const uint8_t *d, size_t n) : p_(d), end_(d + n) {}
  bool ok() const { return ok_; }
  bool next(Field &f) {
    if (!ok_ || p_ >= end_) return false;
    uint64_t key;
    if (!varint(key)) return fail();
    f.num = static_cast<uint32_t>(key >> 3);
    f.wt = static_cast<uint32_t>(key & 7);
    f.data = nullptr;
    f.len = 0;
    f.v = 0;
    switch (f.wt) {
      case 0:
        if (!varint(f.v)) return fail();
        return true;
      case 1:
        if (end_ - p_ < 8) return fail();
        for (int i = 0; i < 8; i++) f.v |= static_cast<uint64_t>(p_[i]) << (8 * i);
        p_ += 8;
        return true;
      case 2: {
        uint64_t l;
        if (!varint(l) || l > static_cast<uint64_t>(end_ - p_)) return fail();
        f.data = p_;
        f.len = static_cast<size_t>(l);
        p_ += l;
        return true;
      }
      case 5:
        if (end_ - p_ < 4) return fail();
        for (int i = 0; i < 4; i++) f.v |= static_cast<uint64_t>(p_[i]) << (8 * i);
        p_ += 4;
        return true;
      default:
        return fail();
    }
  }

 private:
  bool varint(uint64_t &out) {
    out = 0;
    for (int shift = 0; shift < 64 && p_ < end_; shift += 7) {
      uint8_t b = *p_++;
      out |= static_cast<uint64_t>(b & 0x7F) << shift;
      if (!(b & 0x80)) return true;
    }
    return false;
  }
  bool fail() {
    ok_ = false;
    return false;
  }
  const uint8_t *p_;
  const uint8_t *end_;
  bool ok_ = true;
};

inline size_t varint_size(uint64_t v) {
  size_t n = 1;
  while (v >= 0x80) {
    v >>= 7;
    n++;
  }
  return n;
}

}  // namespace pb
