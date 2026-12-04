#pragma once

// Communication loss cannot release a stop already accepted by the ESP32.
class UartEstopLatch {
 public:
  bool update(bool fresh, bool estop) {
    if (fresh) {
      active_ = estop;
    }
    return active_;
  }

 private:
  bool active_ = false;
};
