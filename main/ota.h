#pragma once
#include <cstddef>
#include <cstdint>
#include <string>

#include "esp_ota_ops.h"

namespace ota {

extern volatile bool g_in_progress;

class Writer {
 public:
  ~Writer();
  bool begin(size_t size);  // size 0 = unknown
  bool write(const uint8_t *data, size_t len);
  bool finish();
  void abort();
  const char *error() const { return error_; }
  size_t written() const { return written_; }

 private:
  const esp_partition_t *part_ = nullptr;
  esp_ota_handle_t handle_ = 0;
  bool active_ = false;
  size_t written_ = 0;
  const char *error_ = "";
};

void start();
void set_password(const std::string &pw);
bool check_password(const std::string &pw);  // constant-time compare; false if none set
void schedule_restart();

}  // namespace ota
