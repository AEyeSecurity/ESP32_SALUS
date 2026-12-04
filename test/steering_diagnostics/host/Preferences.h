#pragma once
#include <cstddef>
#include <cstring>

class Preferences {
 public:
  bool begin(const char*, bool) { return true; }
  size_t getBytesLength(const char*) { return length; }
  size_t getBytes(const char*, void* out, size_t size) {
    std::memcpy(out, data, size);
    return size;
  }
  size_t putBytes(const char*, const void* in, size_t size) {
    std::memcpy(data, in, size);
    return length = size;
  }
  void end() {}
  inline static unsigned char data[12]{};
  inline static size_t length = 0;
};
