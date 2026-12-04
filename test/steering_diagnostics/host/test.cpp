#include <cassert>
#include <array>
#include <cmath>
#include "pid.h"
#include "steering_diagnostics.h"

PidController::PidController() : kp_(6), ki_(6), kd_(0) {}
void PidController::setTunings(float kp, float ki, float kd) { kp_ = kp; ki_ = ki; kd_ = kd; }
void PidController::setTuningsContinuous(float kp, float ki, float kd, float) { setTunings(kp, ki, kd); }

uint8_t crc(const uint8_t* data) {
  uint8_t result = 0;
  for (int i = 0; i < 11; ++i) {
    result ^= data[i];
    for (int bit = 0; bit < 8; ++bit)
      result = (result & 128) ? (result << 1) ^ 49 : result << 1;
  }
  return result;
}

std::array<uint8_t, 12> exchange(uint8_t op, uint8_t id, uint32_t now,
                                  uint8_t a = 0, uint8_t b = 0, uint8_t c = 0) {
  uint8_t raw[12]{static_cast<uint8_t>(0x10 | op), id, 0, a, b, c};
  raw[11] = crc(raw);
  uint8_t wire[25]{0xF1};
  for (unsigned i = 0; i < sizeof(raw); ++i) {
    wire[1 + i * 2] = 0x60 | (raw[i] >> 4);
    wire[2 + i * 2] = 0x60 | (raw[i] & 15);
  }
  steeringDiagnosticRequest(wire, now);
  assert(steeringDiagnosticResponse(wire, now));
  assert(wire[0] == 0xF2);
  std::array<uint8_t, 12> reply{};
  for (unsigned i = 0; i < reply.size(); ++i)
    reply[i] = ((wire[1 + i * 2] & 15) << 4) | (wire[2 + i * 2] & 15);
  assert(reply[0] == raw[0] && reply[1] == id && reply[11] == crc(reply.data()));
  return reply;
}

int main() {
  PidController pid;
  steeringDiagnosticLoad(pid);
  assert(exchange(1, 1, 1000, 0)[3] == 0);
  PidRuntimeSnapshot sample{};
  sample.sensorValid = true;
  sample.targetDeg = 240;
  sample.measuredDeg = 241.5;
  for (int i = 0; i < 67; ++i) steeringDiagnosticSample(sample, 7);
  assert(exchange(2, 2, 1250)[3] == 0);
  for (int i = 0; i < 64; ++i) steeringDiagnosticSample(sample, -20);
  auto status = exchange(0, 3, 1500);
  assert(status[4] == 3 && status[5] == 128 && status[6] == 64);
  auto first = exchange(3, 4, 1750, 0);
  auto last = exchange(3, 5, 2000, 127);
  assert(first[3] == 4 && first[9] == 7 && last[3] == 131 && last[9] == 236);
  assert(exchange(6, 6, 2250, 0, 11, 10)[3] != 0);
  assert(exchange(6, 7, 2500, 0, 10, 10)[3] == 0);
  steeringDiagnosticTick(pid, true, false, 1, 2510);
  assert(std::fabs(pid.kp() - 6.6f) < 0.001f);
  // Duplicate transaction is acknowledged without reapplying or extending it.
  assert(exchange(6, 7, 2750, 0, 10, 10)[3] == 0);
  steeringDiagnosticTick(pid, true, false, 1, 4501);
  assert(pid.kp() == 6);
  assert(exchange(6, 8, 4750, 1, 10, 1)[3] == 0);
  steeringDiagnosticTick(pid, true, false, 1, 4760);
  assert(std::fabs(pid.ki() - 6.6f) < 0.001f);
  steeringDiagnosticTick(pid, true, false, 1, 5750);
  assert(pid.ki() == 6);
  assert(exchange(8, 9, 6000)[3] == 0);
  steeringDiagnosticPersist(false);
  assert(pid.ki() == 6);
  assert(exchange(8, 10, 6250)[3] == 0);
  steeringDiagnosticPersist(true);
  steeringDiagnosticTick(pid, false, true, 0, 6260);
  assert(std::fabs(pid.ki() - 6.6f) < 0.001f);
  assert(exchange(12, 11, 6500)[3] == 0);
  steeringDiagnosticTiming(199, false);
  steeringDiagnosticTiming(250, true);
  auto timing = exchange(12, 12, 6750, 1);
  assert(timing[4] == 2 && timing[6] == 1 && timing[8] == 250 && timing[10] == 2);
}
