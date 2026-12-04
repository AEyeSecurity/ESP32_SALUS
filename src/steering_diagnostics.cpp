#include "steering_diagnostics.h"

#include <Arduino.h>
#include <Preferences.h>
#include <atomic>
#include <cmath>
#include <cstring>

#include "pid.h"

namespace {
constexpr uint8_t kVersion = 0x10;
constexpr uint8_t kCapacity = 128;
constexpr uint8_t kHalf = 64;
constexpr uint32_t kReplyPeriodMs = 250;

enum Operation : uint8_t {
  Status, Arm, Trigger, ReadSample, Disarm, ReadProfile, Trial, Revert, Save, Renew, CaptureProfile, Revision, Timing
};
enum Result : uint8_t { Ok, Invalid, Busy, Unavailable };
enum Capture : uint8_t { Off, Armed, Capturing, Frozen };
struct Frame {
  uint8_t operation;
  uint8_t id[2];
  uint8_t payload[8];
  uint8_t crc;
};
struct Sample {
  uint16_t cycle;
  uint16_t target;
  uint16_t measured;
  int8_t pwm;
  uint8_t flags;
};
struct Profile { float kp, ki, kd; };
static_assert(sizeof(Frame) == 12 && sizeof(Sample) == 8);
portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
Frame response{};
Frame previousRequest{};
bool knownRequest = false;
std::atomic<bool> responsePending{false};
uint32_t lastReply = 0;
Sample ring[kCapacity]{};
Capture capture = Off;
std::atomic<bool> captureWork{false};
std::atomic<bool> profileWork{false};
std::atomic<bool> persistenceWork{false};
uint8_t head = 0;
uint8_t count = 0;
uint8_t remaining = 0;
uint8_t triggerIndex = 0;
uint8_t triggerMask = 0;
int lastCommand = 0;
std::atomic<uint32_t> cycle{0};
bool manualTrigger = false;
Profile active{}, baseline{}, captured{}, candidate{};
bool candidateReady = false;
bool loadSavedPending = false;
bool saving = false;
bool initialized = false;
bool trial = false;
bool changePending = false;
bool revertPending = false;
bool savePending = false;
uint8_t coefficient = 0;
int8_t percent = 0;
uint32_t deadline = 0;
uint32_t renewal = 0;
uint8_t profileResult = Unavailable;
std::atomic<bool> timingEnabled{false};
uint16_t timingSamples = 0;
uint16_t missedDeadlines = 0;
uint16_t timingMaxUs = 0;
uint16_t timingHistogram[64]{};

uint8_t crc8(const uint8_t* data, size_t len) {
  uint8_t crc = 0;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (unsigned bit = 0; bit < 8; ++bit)
      crc = (crc & 0x80) ? (crc << 1) ^ 0x31 : crc << 1;
  }
  return crc;
}
void put16(uint8_t* p, uint16_t v) {
  p[0] = v & 0xff;
  p[1] = v >> 8;
}
uint16_t scaled(float v) {
  return static_cast<uint16_t>(constrain(lroundf(v * 100.0f), 0L, 65535L));
}
Profile get(PidController& pid) { return {pid.kp(), pid.ki(), pid.kd()}; }
void encodeProfile(uint8_t* payload, const Profile& p) {
  put16(payload + 1, scaled(p.kp));
  put16(payload + 3, scaled(p.ki));
  put16(payload + 5, scaled(p.kd));
}
}  // namespace

void steeringDiagnosticRequest(const uint8_t (&wire)[kSteeringWireSize], uint32_t nowMs) {
  Frame req{};
  auto* raw = reinterpret_cast<uint8_t*>(&req);
  for (size_t i = 0; i < sizeof(req); ++i) {
    uint8_t hi = wire[1 + i * 2], lo = wire[2 + i * 2];
    if ((hi & 0xf0) != 0x60 || (lo & 0xf0) != 0x60) return;
    raw[i] = ((hi & 15) << 4) | (lo & 15);
  }
  if ((req.operation & 0xf0) != kVersion || crc8(raw, sizeof(req) - 1) != req.crc) return;

  portENTER_CRITICAL(&lock);
  if (knownRequest && std::memcmp(previousRequest.id, req.id, sizeof(req.id)) == 0) {
    if (std::memcmp(&previousRequest, &req, sizeof(req)) == 0) responsePending = true;
    portEXIT_CRITICAL(&lock);
    return;
  }
  if (responsePending) {
    portEXIT_CRITICAL(&lock);
    return;
  }
  previousRequest = req;
  knownRequest = true;
  response = {};
  response.operation = req.operation;
  std::memcpy(response.id, req.id, sizeof(req.id));
  auto& out = response.payload;
  out[0] = Ok;
  switch (req.operation & 15) {
    case Status:
      out[1] = capture;
      out[2] = count;
      out[3] = triggerIndex;
      put16(out + 4, cycle.load(std::memory_order_relaxed));
      out[6] = profileResult;
      out[7] = trial;
      break;
    case Arm:
      if (capture == Capturing || req.payload[0] > 3) out[0] = Busy;
      else {
        capture = Armed;
        captureWork.store(true, std::memory_order_relaxed);
        head = count = triggerIndex = 0;
        triggerMask = req.payload[0];
        manualTrigger = false;
        lastCommand = 0;
      }
      break;
    case Trigger:
      if (capture != Armed) out[0] = Unavailable;
      else manualTrigger = true;
      break;
    case ReadSample: {
      const uint8_t index = req.payload[0];
      if (capture != Frozen || index >= count) {
        out[7] = 0x80;
        break;
      }
      const auto& s = ring[(head + kCapacity - count + index) % kCapacity];
      put16(out, s.cycle);
      put16(out + 2, s.target);
      put16(out + 4, s.measured);
      out[6] = static_cast<uint8_t>(s.pwm);
      out[7] = s.flags;
      break;
    }
    case Disarm:
      capture = Off;
      captureWork.store(false, std::memory_order_relaxed);
      count = 0;
      break;
    case ReadProfile:
      if (!initialized) out[0] = Unavailable;
      else {
        encodeProfile(out, active);
        out[7] = trial;
      }
      break;
    case Trial: {
      const auto delta = static_cast<int8_t>(req.payload[1]);
      if (!initialized || trial || changePending || savePending || saving || loadSavedPending) out[0] = Busy;
      else if (req.payload[0] > 1 || delta == 0 || delta < -10 || delta > 10 ||
               req.payload[2] == 0 || req.payload[2] > 60) out[0] = Invalid;
      else {
        coefficient = req.payload[0];
        percent = delta;
        deadline = nowMs + 1000u * req.payload[2];
        renewal = nowMs;
        changePending = true;
        profileWork.store(true, std::memory_order_relaxed);
        profileResult = Busy;
      }
      break;
    }
    case Revert:
      changePending = false;
      revertPending = trial;
      break;
    case Renew:
      if (!trial) out[0] = Unavailable;
      else renewal = nowMs;
      break;
    case Save:
      if (trial || !candidateReady || savePending || saving) out[0] = Unavailable;
      else {
        savePending = true;
        persistenceWork.store(true, std::memory_order_relaxed);
        profileResult = Busy;
      }
      break;
    case CaptureProfile:
      if (capture != Frozen) out[0] = Unavailable;
      else encodeProfile(out, captured);
      break;
    case Revision:
      for (unsigned i = 0; i < sizeof(out); ++i)
        out[i] = "0123456789abcdef"[(SALUS_STEERING_REVISION >> (28u - i * 4u)) & 15u];
      break;
    case Timing:
      if (req.payload[0] == 0) {
        timingSamples = missedDeadlines = timingMaxUs = 0;
        std::memset(timingHistogram, 0, sizeof(timingHistogram));
        timingEnabled.store(true, std::memory_order_relaxed);
      } else {
        timingEnabled.store(false, std::memory_order_relaxed);
        put16(out + 1, timingSamples);
        put16(out + 3, missedDeadlines);
        put16(out + 5, timingMaxUs);
        const uint32_t rank = (99u * timingSamples + 99u) / 100u;
        uint32_t cumulative = 0;
        for (uint8_t i = 0; i < 64; ++i) {
          cumulative += timingHistogram[i];
          if (cumulative >= rank) {
            out[7] = i;
            break;
          }
        }
      }
      break;
    default: out[0] = Invalid;
  }
  responsePending = true;
  portEXIT_CRITICAL(&lock);
}

bool steeringDiagnosticReplyPending() { return responsePending.load(std::memory_order_relaxed); }

bool steeringDiagnosticResponse(uint8_t (&wire)[kSteeringWireSize], uint32_t nowMs) {
  Frame reply;
  portENTER_CRITICAL(&lock);
  const bool ready = responsePending && nowMs - lastReply >= kReplyPeriodMs;
  if (ready) {
    lastReply = nowMs;
    reply = response;
    responsePending = false;
  }
  portEXIT_CRITICAL(&lock);
  if (!ready) return false;
  auto* raw = reinterpret_cast<uint8_t*>(&reply);
  reply.crc = crc8(raw, sizeof(reply) - 1);
  wire[0] = kSteeringResponseHeader;
  for (size_t i = 0; i < sizeof(reply); ++i) {
    wire[1 + i * 2] = 0x60 | (raw[i] >> 4);
    wire[2 + i * 2] = 0x60 | (raw[i] & 15);
  }
  return true;
}

bool steeringDiagnosticProfilePending() { return profileWork.load(std::memory_order_relaxed); }
bool steeringDiagnosticPersistencePending() { return persistenceWork.load(std::memory_order_relaxed); }

void steeringDiagnosticTick(PidController& pid, bool eligible, bool parked, float error, uint32_t nowMs) {
  portENTER_CRITICAL(&lock);
  initialized = true;
  if (loadSavedPending && parked) {
    pid.setTuningsContinuous(candidate.kp, candidate.ki, candidate.kd, error);
    loadSavedPending = false;
    profileResult = Ok;
  }
  const bool expired = static_cast<int32_t>(nowMs - deadline) >= 0 ||
                       nowMs - renewal >= 2000;
  if (trial && (!eligible || revertPending || expired)) {
    pid.setTuningsContinuous(baseline.kp, baseline.ki, baseline.kd, error);
    trial = false;
    revertPending = false;
    savePending = false;
    profileResult = Ok;
  }
  if (changePending) {
    changePending = false;
    if (eligible && !expired) {
      baseline = get(pid);
      Profile next = baseline;
      float& gain = coefficient == 0 ? next.kp : next.ki;
      gain *= 1.0f + percent / 100.0f;
      candidate = next;
      candidateReady = true;
      pid.setTuningsContinuous(next.kp, next.ki, next.kd, error);
      trial = true;
      profileResult = Ok;
    } else {
      profileResult = Unavailable;
    }
  }
  active = get(pid);
  profileWork.store(trial || changePending || loadSavedPending, std::memory_order_relaxed);
  portEXIT_CRITICAL(&lock);
}

void steeringDiagnosticSample(const PidRuntimeSnapshot& s, int8_t appliedPwm) {
  const uint16_t sampleCycle = cycle.fetch_add(1, std::memory_order_relaxed) + 1;
  if (!captureWork.load(std::memory_order_relaxed)) return;
  const Sample sample{
      sampleCycle, scaled(s.targetDeg), s.sensorValid ? scaled(s.measuredDeg) : uint16_t(0xffff),
      appliedPwm, static_cast<uint8_t>((s.sensorValid ? 1 : 0) | (s.steeringFromPi ? 2 : 0) |
                                      (s.limitLeftActive ? 4 : 0) | (s.limitRightActive ? 8 : 0))};
  portENTER_CRITICAL(&lock);
  if (capture == Armed || capture == Capturing) {
    const bool neutral = lastCommand != 0 && s.steeringCommand == 0;
    const bool reversal = lastCommand * s.steeringCommand < 0;
    if (capture == Armed && (manualTrigger || ((triggerMask & 1) && neutral) ||
                             ((triggerMask & 2) && reversal))) {
      triggerIndex = count;
      captured = active;
      capture = Capturing;
      remaining = kHalf;
    }
    lastCommand = s.steeringCommand;
    ring[head] = sample;
    head = (head + 1) % kCapacity;
    if (capture == Capturing) {
      ++count;
      if (--remaining == 0) {
        capture = Frozen;
        captureWork.store(false, std::memory_order_relaxed);
      }
    } else if (count < kHalf) {
      ++count;
    }
  }
  portEXIT_CRITICAL(&lock);
}

void steeringDiagnosticLoad(PidController& pid) {
  Preferences prefs;
  Profile profile;
  if (prefs.begin("steer_pid", true)) {
    if (prefs.getBytesLength("profile_v1") == sizeof(profile) &&
        prefs.getBytes("profile_v1", &profile, sizeof(profile)) == sizeof(profile) &&
        std::isfinite(profile.kp) && std::isfinite(profile.ki) && profile.kp >= 0 &&
        profile.ki >= 0 && profile.kp <= 100 && profile.ki <= 100 && profile.kd == pid.kd()) {
      pid.setTunings(profile.kp, profile.ki, profile.kd);
    }
    prefs.end();
  }
  active = get(pid);
  initialized = true;
}

void steeringDiagnosticPersist(bool parked) {
  portENTER_CRITICAL(&lock);
  const bool requested = savePending;
  const Profile profile = candidate;
  savePending = false;
  persistenceWork.store(false, std::memory_order_relaxed);
  saving = requested && parked;
  if (requested && !parked) profileResult = Unavailable;
  portEXIT_CRITICAL(&lock);
  if (!requested || !parked) return;
  Preferences prefs;
  bool saved = false;
  if (prefs.begin("steer_pid", false)) {
    saved = prefs.putBytes("profile_v1", &profile, sizeof(profile)) == sizeof(profile);
    prefs.end();
  }
  portENTER_CRITICAL(&lock);
  saving = false;
  if (saved) {
    candidateReady = false;
    loadSavedPending = true;
    profileWork.store(true, std::memory_order_relaxed);
  } else {
    profileResult = Unavailable;
  }
  portEXIT_CRITICAL(&lock);
}


void steeringDiagnosticTiming(uint32_t executionUs, bool deadlineMissed) {
  if (!timingEnabled.load(std::memory_order_relaxed)) return;
  portENTER_CRITICAL(&lock);
  if (timingEnabled.load(std::memory_order_relaxed) && timingSamples < 65535) {
    ++timingSamples;
    missedDeadlines += deadlineMissed;
    timingMaxUs = max(timingMaxUs, static_cast<uint16_t>(min(executionUs, uint32_t(65535))));
    ++timingHistogram[min(executionUs / 100, uint32_t(63))];
  }
  portEXIT_CRITICAL(&lock);
}
