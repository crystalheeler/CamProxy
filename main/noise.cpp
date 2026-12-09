#include "noise.h"

#include <cstring>

#include "mbedtls/base64.h"
#include "mbedtls/chachapoly.h"
#include "mbedtls/ecdh.h"
#include "mbedtls/ecp.h"
#include "mbedtls/md.h"
#include "mbedtls/platform_util.h"
#include "mbedtls/sha256.h"

namespace noise {

static const char PROTOCOL_NAME[] = "Noise_NNpsk0_25519_ChaChaPoly_SHA256";

static int rng_cb(void *, unsigned char *out, size_t len) {
  random_bytes(out, len);
  return 0;
}

static void hmac(const uint8_t key[32], const uint8_t *data, size_t len, uint8_t out[32]) {
  mbedtls_md_hmac(mbedtls_md_info_from_type(MBEDTLS_MD_SHA256), key, 32, data, len, out);
}

// Noise HKDF with 2 or 3 outputs.
static void hkdf(const uint8_t ck[32], const uint8_t *ikm, size_t ikm_len, uint8_t *o1, uint8_t *o2, uint8_t *o3) {
  uint8_t temp[32];
  hmac(ck, ikm, ikm_len, temp);
  uint8_t in[33];
  in[0] = 0x01;
  hmac(temp, in, 1, o1);
  memcpy(in, o1, 32);
  in[32] = 0x02;
  hmac(temp, in, 33, o2);
  if (o3) {
    memcpy(in, o2, 32);
    in[32] = 0x03;
    hmac(temp, in, 33, o3);
  }
  mbedtls_platform_zeroize(temp, sizeof(temp));
}

static void make_nonce(uint64_t n, uint8_t nonce[12]) {
  memset(nonce, 0, 4);
  for (int i = 0; i < 8; i++) nonce[4 + i] = static_cast<uint8_t>(n >> (8 * i));
}

void CipherState::init(const uint8_t key[32]) {
  memcpy(key_, key, 32);
  n_ = 0;
  has_key_ = true;
}

bool CipherState::encrypt(const uint8_t *ad, size_t ad_len, uint8_t *data, size_t len) {
  if (n_ == UINT64_MAX) return false;
  uint8_t nonce[12];
  make_nonce(n_, nonce);
  mbedtls_chachapoly_context ctx;
  mbedtls_chachapoly_init(&ctx);
  mbedtls_chachapoly_setkey(&ctx, key_);
  int r = mbedtls_chachapoly_encrypt_and_tag(&ctx, len, nonce, ad, ad_len, data, data, data + len);
  mbedtls_chachapoly_free(&ctx);
  if (r != 0) return false;
  n_++;
  return true;
}

bool CipherState::decrypt(const uint8_t *ad, size_t ad_len, uint8_t *data, size_t len) {
  if (len < 16 || n_ == UINT64_MAX) return false;
  uint8_t nonce[12];
  make_nonce(n_, nonce);
  mbedtls_chachapoly_context ctx;
  mbedtls_chachapoly_init(&ctx);
  mbedtls_chachapoly_setkey(&ctx, key_);
  int r = mbedtls_chachapoly_auth_decrypt(&ctx, len - 16, nonce, ad, ad_len, data + len - 16, data, data);
  mbedtls_chachapoly_free(&ctx);
  if (r != 0) return false;
  n_++;
  return true;
}

void Responder::init(const uint8_t psk[32], const std::string &prologue) {
  // Protocol name is longer than 32 bytes, so h = SHA256(name)
  mbedtls_sha256(reinterpret_cast<const unsigned char *>(PROTOCOL_NAME), strlen(PROTOCOL_NAME), h_, 0);
  memcpy(ck_, h_, 32);
  memcpy(psk_, psk, 32);
  cs_ = CipherState();
  mix_hash(reinterpret_cast<const uint8_t *>(prologue.data()), prologue.size());
}

void Responder::mix_hash(const uint8_t *data, size_t len) {
  mbedtls_sha256_context ctx;
  mbedtls_sha256_init(&ctx);
  mbedtls_sha256_starts(&ctx, 0);
  mbedtls_sha256_update(&ctx, h_, 32);
  if (len) mbedtls_sha256_update(&ctx, data, len);
  mbedtls_sha256_finish(&ctx, h_);
  mbedtls_sha256_free(&ctx);
}

void Responder::mix_key(const uint8_t *ikm, size_t len) {
  uint8_t k[32];
  hkdf(ck_, ikm, len, ck_, k, nullptr);
  cs_.init(k);
  mbedtls_platform_zeroize(k, sizeof(k));
}

void Responder::mix_key_and_hash(const uint8_t *ikm, size_t len) {
  uint8_t th[32], k[32];
  hkdf(ck_, ikm, len, ck_, th, k);
  mix_hash(th, 32);
  cs_.init(k);
  mbedtls_platform_zeroize(k, sizeof(k));
}

bool Responder::read_message(const uint8_t *msg, size_t len) {
  // Pattern: -> psk, e  (payload follows, encrypted since a key is set)
  if (len < 32 + 16) return false;
  mix_key_and_hash(psk_, 32);
  memcpy(re_, msg, 32);
  mix_hash(re_, 32);
  mix_key(re_, 32);  // psk mode: e also mixes into the key
  size_t clen = len - 32;
  uint8_t buf[256];
  if (clen > sizeof(buf)) return false;
  memcpy(buf, msg + 32, clen);
  if (!cs_.decrypt(h_, 32, buf, clen)) return false;
  mix_hash(msg + 32, clen);
  return true;
}

bool Responder::write_message(uint8_t *out, size_t *out_len) {
  // Pattern: <- e, ee   (+ empty encrypted payload)
  mbedtls_ecp_group grp;
  mbedtls_mpi d, z;
  mbedtls_ecp_point Q, Qp;
  mbedtls_ecp_group_init(&grp);
  mbedtls_mpi_init(&d);
  mbedtls_mpi_init(&z);
  mbedtls_ecp_point_init(&Q);
  mbedtls_ecp_point_init(&Qp);
  bool ok = false;
  do {
    if (mbedtls_ecp_group_load(&grp, MBEDTLS_ECP_DP_CURVE25519) != 0) break;
    if (mbedtls_ecp_gen_keypair(&grp, &d, &Q, rng_cb, nullptr) != 0) break;
    size_t olen = 0;
    if (mbedtls_ecp_point_write_binary(&grp, &Q, MBEDTLS_ECP_PF_UNCOMPRESSED, &olen, out, 32) != 0 || olen != 32)
      break;
    mix_hash(out, 32);
    mix_key(out, 32);  // psk mode
    if (mbedtls_ecp_point_read_binary(&grp, &Qp, re_, 32) != 0) break;
    if (mbedtls_ecdh_compute_shared(&grp, &z, &Qp, &d, rng_cb, nullptr) != 0) break;
    uint8_t dh[32];
    if (mbedtls_mpi_write_binary_le(&z, dh, 32) != 0) break;
    mix_key(dh, 32);
    mbedtls_platform_zeroize(dh, sizeof(dh));
    // EncryptAndHash(empty payload)
    if (!cs_.encrypt(h_, 32, out + 32, 0)) break;
    mix_hash(out + 32, 16);
    *out_len = 48;
    ok = true;
  } while (false);
  mbedtls_ecp_group_free(&grp);
  mbedtls_mpi_free(&d);
  mbedtls_mpi_free(&z);
  mbedtls_ecp_point_free(&Q);
  mbedtls_ecp_point_free(&Qp);
  return ok;
}

void Responder::split(CipherState &send, CipherState &recv) {
  uint8_t k1[32], k2[32];
  hkdf(ck_, nullptr, 0, k1, k2, nullptr);
  // Initiator sends with k1; we are the responder.
  recv.init(k1);
  send.init(k2);
  mbedtls_platform_zeroize(k1, sizeof(k1));
  mbedtls_platform_zeroize(k2, sizeof(k2));
  mbedtls_platform_zeroize(ck_, sizeof(ck_));
  mbedtls_platform_zeroize(psk_, sizeof(psk_));
}

bool base64_decode_key(const char *b64, uint8_t out[32]) {
  size_t olen = 0;
  uint8_t tmp[48];
  if (mbedtls_base64_decode(tmp, sizeof(tmp), &olen, reinterpret_cast<const unsigned char *>(b64), strlen(b64)) != 0)
    return false;
  if (olen != 32) return false;
  memcpy(out, tmp, 32);
  return true;
}

}  // namespace noise
