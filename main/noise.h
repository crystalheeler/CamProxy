// Noise_NNpsk0_25519_ChaChaPoly_SHA256 responder, as used by the ESPHome native API.
#pragma once
#include <cstddef>
#include <cstdint>
#include <string>

namespace noise {

// Fills buf with cryptographically secure random bytes (platform provided).
void random_bytes(uint8_t *buf, size_t len);

class CipherState {
 public:
  void init(const uint8_t key[32]);
  bool has_key() const { return has_key_; }
  // Encrypts in place: data[0..len) -> data[0..len+16). Returns false on nonce exhaustion.
  bool encrypt(const uint8_t *ad, size_t ad_len, uint8_t *data, size_t len);
  // Decrypts in place: data[0..len) (incl. 16 byte tag) -> data[0..len-16). Returns false on auth failure.
  bool decrypt(const uint8_t *ad, size_t ad_len, uint8_t *data, size_t len);

 private:
  uint8_t key_[32] = {0};
  uint64_t n_ = 0;
  bool has_key_ = false;
};

class Responder {
 public:
  // psk: 32 byte pre-shared key; prologue: bytes bound into the handshake hash.
  void init(const uint8_t psk[32], const std::string &prologue);
  // Processes the initiator's first message (e + encrypted empty payload). Returns false on failure.
  bool read_message(const uint8_t *msg, size_t len);
  // Writes the responder message (e + encrypted empty payload) into out (needs 48 bytes).
  bool write_message(uint8_t *out, size_t *out_len);
  // After write_message: derive the transport keys.
  void split(CipherState &send, CipherState &recv);

 private:
  void mix_hash(const uint8_t *data, size_t len);
  void mix_key(const uint8_t *ikm, size_t len);
  void mix_key_and_hash(const uint8_t *ikm, size_t len);
  uint8_t h_[32];
  uint8_t ck_[32];
  uint8_t psk_[32];
  uint8_t re_[32];
  CipherState cs_;
};

bool base64_decode_key(const char *b64, uint8_t out[32]);

}  // namespace noise
