#pragma once

#include <stddef.h>
#include <stdint.h>

class PidController;
struct PidRuntimeSnapshot;

constexpr uint8_t kSteeringRequestHeader = 0xF1;
constexpr uint8_t kSteeringResponseHeader = 0xF2;
constexpr size_t kSteeringWireSize = 25;

// Returns false when no valid response has been queued.
void steeringDiagnosticRequest(const uint8_t (&wire)[kSteeringWireSize], uint32_t nowMs);
bool steeringDiagnosticReplyPending();
bool steeringDiagnosticResponse(uint8_t (&wire)[kSteeringWireSize], uint32_t nowMs);

bool steeringDiagnosticProfilePending();
bool steeringDiagnosticPersistencePending();
void steeringDiagnosticTick(PidController& pid, bool eligible, bool parked, float error, uint32_t nowMs);
void steeringDiagnosticSample(const PidRuntimeSnapshot& snapshot, int8_t appliedPwm);
void steeringDiagnosticLoad(PidController& pid);
void steeringDiagnosticPersist(bool parked);

void steeringDiagnosticTiming(uint32_t executionUs, bool deadlineMissed);
