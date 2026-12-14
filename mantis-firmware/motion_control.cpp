#include "firmware.h"
#include <math.h>
#include <string.h>

namespace mantis {
static uint8_t jogDirection[4] = {};
static unsigned jogSpeed[4] = {};
static double jogPosition[4] = {}; // Preserve increments smaller than a physical servo tick.
static uint32_t jogInputMs[4] = {}, lastJogTick = 0;
static Source jogSource[4] = {};
static int gripLastPosition = -1;
static uint32_t gripStableSince = 0, gripCheckedMs = 0;

static bool snapshotRaw(int16_t raw[5], uint32_t maxAge) {
  const Snapshot &s = state.snapshot;
  if (!s.number || uint32_t(millis() - s.startedMs) > maxAge) return false;
  if (!mapping::active) return false;
  for (unsigned i = 0; i < 5; ++i) {
    if (!s.servo[i].online) return false;
    raw[i] = s.servo[i].position;
  }
  return true;
}
bool actualJoints(double q[4], uint32_t maxAge) {
  int16_t raw[5]; if (!snapshotRaw(raw, maxAge)) return false;
  mapping::fromServos(raw, q);
  return true;
}
constexpr int MeasuredOvershootTolerance = 30;
bool clampMeasuredRaw(int16_t raw[5]) {
  if (!mapping::active || abs(mapping::shoulderError(raw)) > ShoulderHoldError) return false;
  for (unsigned i = 0; i < 5; ++i) {
    const int low = mapping::rawMin(i), high = mapping::rawMax(i);
    if (raw[i] < low - MeasuredOvershootTolerance || raw[i] > high + MeasuredOvershootTolerance) return false;
    if (raw[i] < low) raw[i] = int16_t(low);
    if (raw[i] > high) raw[i] = int16_t(high);
  }
  return true;
}
bool actualTarget(double q[4]) {
  int16_t raw[5]; if (!snapshotRaw(raw, MaxFeedbackAgeMs) || !clampMeasuredRaw(raw)) return false;
  mapping::targetFromServos(raw, q);
  return true;
}
void resetGrip(int raw) {
  state.gripTarget = raw; state.grip = Grip::Idle;
  gripLastPosition = -1; gripStableSince = 0; gripCheckedMs = millis();
}
void seedTargets(bool preserveHomedGoals) {
  int16_t raw[5];
  for (unsigned i = 0; i < 5; ++i) {
    raw[i] = state.live[i].position;
    state.target[i] = raw[i];
    state.speed[i] = mapping::InitSpeed;
    state.acceleration[i] = mapping::InitAcceleration;
  }
  // Preserve the measured active shoulder while absorbing minor endpoint overshoot.
  if (!clampMeasuredRaw(raw)) { state.targetsReady = false; resetGrip(state.target[4]); return; }
  double q[4];
  if (preserveHomedGoals) {
    // Retain the homed goal already latched in all five servos so the first
    // single-axis command (e.g. T106 gripper) does not re-feed P-only gravity droop.
    const int16_t homed[5] = {mapping::Middle, mapping::Middle, mapping::Middle, mapping::Middle, mapping::Middle};
    mapping::targetFromServos(homed, q);
  } else {
    mapping::targetFromServos(raw, q);
  }
  state.targetsReady = mapping::toServos(q, state.target);
  resetGrip(state.target[4]);
}
Error admitMotion(Source source) {
  if (state.startup == Startup::Failed) return Error::StartupLocked;
  if (state.startup != Startup::Ready || !state.targetsReady) return Error::NotReady;
  if (state.stopped) return Error::Stopped;
  if (source == Source::Serial && state.webControl) return Error::SourceConflict;
  if (source == Source::Web && !state.webControl) return Error::SourceConflict;
  if (taskActive() && source != Source::Task && source != Source::Boot) return Error::Busy;
  if (storageBusy()) return Error::Busy;
  return Error::Ok;
}
static Error prepareGrip(int target) {
  const auto &profile = *mapping::active;
  if (!profile.smart) { state.gripTarget = target; return Error::Ok; }
  const int delta = target - state.gripTarget;
  if (abs(delta) <= profile.smart->repeatTicks) return Error::Ok; // Do not restart detection for repeated T102 targets.
  Error result = Error::Communication;
  const unsigned limit = delta > 0 ? profile.smart->closeTorque : profile.normalTorque;
  for (int attempt = 0; attempt < 3; ++attempt) {
    result = busTorqueLimit(mapping::ServoIds[4], limit);
    if (result != Error::Communication) break;
  }
  if (result != Error::Ok) return result;
  state.gripTarget = target; gripLastPosition = -1; gripStableSince = 0; gripCheckedMs = millis();
  state.grip = delta > 0 ? Grip::Gripping : Grip::Idle;
  return Error::Ok;
}
Error moveJoints(const double input[4], uint16_t speed, uint8_t acc, Source source, int joint) {
  Error result = admitMotion(source);
  if (result != Error::Ok) return result;
  if (joint < -1 || joint > 3 || speed > mapping::MaxSpeed || acc > mapping::MaxAcceleration) return Error::Range;
  double q[4];
  if (joint < 0) memcpy(q, input, sizeof(q));
  else { mapping::targetFromServos(state.target, q); q[joint] = input[joint]; }
  int16_t raw[5];
  if (!mapping::toServos(q, raw)) return Error::Range;
  uint16_t speeds[5]; uint8_t accelerations[5];
  for (unsigned i = 0; i < 5; ++i) {
    unsigned logical = i == 0 ? 0 : (i < 3 ? 1 : i - 1);
    speeds[i] = joint < 0 || logical == unsigned(joint) ? speed : state.speed[i];
    accelerations[i] = joint < 0 || logical == unsigned(joint) ? acc : state.acceleration[i];
    if (!mapping::validRate(i, speeds[i], accelerations[i])) return Error::Range;
  }
  if (joint < 0 || joint == 3) { result = prepareGrip(raw[4]); if (result != Error::Ok) return result; }
  result = busSync(raw, speeds, accelerations);
  if (result == Error::Ok) {
    memcpy(state.target, raw, sizeof(raw)); memcpy(state.speed, speeds, sizeof(speeds));
    memcpy(state.acceleration, accelerations, sizeof(accelerations)); state.lastTargetMs = millis();
  }
  return result;
}
Error moveRaw(uint8_t id, int raw, uint16_t speed, uint8_t acc, Source source) {
  Error result = admitMotion(source); if (result != Error::Ok) return result;
  if (id < 11 || id > 15 || !mapping::validRaw(id - 11, raw)) return Error::Range;
  int16_t candidate[5]; memcpy(candidate, state.target, sizeof(candidate));
  candidate[id - 11] = raw;
  if (id == 12 || id == 13) candidate[id == 12 ? 2 : 1] = 2 * mapping::Middle - raw;
  if (!mapping::validTargets(candidate)) return Error::Range;
  double q[4]; mapping::targetFromServos(candidate, q);
  return moveJoints(q, speed, acc, source, id == 11 ? 0 : (id <= 13 ? 1 : id - 12));
}
void stopJog() { memset(jogDirection, 0, sizeof(jogDirection)); }
Error jog(unsigned joint, unsigned direction, unsigned speed, Source source) {
  if (joint >= 4 || direction > 2 || speed > 100) return Error::Range;
  if (direction == 0) { jogDirection[joint] = 0; return Error::Ok; }
  if (speed == 0) return Error::Range;
  Error result = admitMotion(source); if (result != Error::Ok) return result;
  if (!jogDirection[joint] || jogDirection[joint] != direction || jogSource[joint] != source) {
    double q[4]; mapping::targetFromServos(state.target, q); jogPosition[joint] = q[joint];
  }
  jogDirection[joint] = direction; jogSpeed[joint] = speed;
  jogInputMs[joint] = millis(); jogSource[joint] = source;
  return Error::Ok;
}
bool maintenanceBusy() {
  if (state.startup == Startup::Pending || state.startup == Startup::Running || taskActive() || storageBusy()) return true;
  for (unsigned j = 0; j < 4; ++j) if (jogDirection[j]) return true;
  return false;
}
Error stopMotion() {
  // No servo motion or initialized bus during the power wait. A late host stop
  // must not become a cancellation of the startup that has not begun yet.
  if (state.startup == Startup::Pending) return Error::Ok;
  stopJog(); stopTask(); state.grip = Grip::Idle; state.stopped = true;
  if (state.startup != Startup::Ready) return busHoldCurrent();
  int16_t measured[5];
  if (!snapshotRaw(measured, MaxFeedbackAgeMs)) {
    busHoldCurrent(); return Error::StaleState;
  }
  double q[4]; int16_t raw[5];
  if (!clampMeasuredRaw(measured) || (mapping::targetFromServos(measured, q), !mapping::toServos(q, raw))) {
    // Fresh feedback beyond command limits: hold actual physical pose without trapping the host in StaleState retries.
    const Error held = busHoldCurrent();
    if (held == Error::Ok) resetGrip(state.target[4]);
    return held;
  }
  Error result = busSync(raw, state.speed, state.acceleration);
  if (result == Error::Ok) { memcpy(state.target, raw, sizeof(raw)); resetGrip(raw[4]); }
  return result;
}
Error setTorque(uint8_t id, bool enabled, Source source) {
  if (id != 254 && (id < 11 || id > 15)) return Error::Range;
  if (!enabled) {
    if (state.startup == Startup::Pending || state.startup == Startup::Running) state.stopped = true;
    stopJog();
    if (source != Source::Task && source != Source::Boot) stopTask();
    if (id == 15 || id == 254) resetGrip(state.target[4]);
    return busTorque(id, false);
  }
  if (state.startup == Startup::Failed) return Error::StartupLocked;
  if (state.startup != Startup::Ready) return Error::NotReady;
  if ((taskActive() && source != Source::Task && source != Source::Boot) || storageBusy()) return Error::Busy;
  bool enable[5] = {}, needsEnable = false;
  for (unsigned i = 0; i < 5; ++i) {
    if (id != 254 && id != mapping::ServoIds[i]) continue;
    // Read the device, not the periodically refreshed diagnostic cache.
    const int torque = busReadTorque(mapping::ServoIds[i]);
    if (torque != 0 && torque != 1) return Error::Communication;
    enable[i] = torque == 0;
    needsEnable = needsEnable || enable[i];
  }
  if (!needsEnable) return Error::Ok;
  // Set current position before enabling, avoiding a jump to a stale servo goal.
  double q[4]; int16_t raw[5];
  if (!actualTarget(q) || !mapping::toServos(q, raw)) return Error::StaleState;
  Error result = busSync(raw, state.speed, state.acceleration);
  if (result != Error::Ok) return result;
  memcpy(state.target, raw, sizeof(raw));
  resetGrip(raw[4]);
  for (unsigned i = 0; i < 5; ++i) {
    if (!enable[i]) continue;
    result = busTorque(mapping::ServoIds[i], true);
    if (result != Error::Ok) return result;
  }
  return Error::Ok;
}
Error setJointTorque(unsigned joint, unsigned limit) {
  if (joint >= 4) return Error::Range;
  const uint8_t id = joint == 0 ? 11 : (joint == 1 ? 12 : joint + 12);
  Error result = busTorqueLimit(id, limit);
  if (joint == 1) { Error other = busTorqueLimit(13, limit); if (other != Error::Ok) result = other; }
  return result;
}
void motionTick() {
  const uint32_t now = millis();
  if (state.startup != Startup::Ready || state.stopped) { stopJog(); return; }
  if (uint32_t(now - lastJogTick) >= 10) {
    lastJogTick = now;
    double q[4];
    bool changed = false; Source source = Source::Serial;
    for (unsigned j = 0; j < 4; ++j) {
      if (!jogDirection[j]) continue;
      bool local = jogSource[j] == Source::Task || jogSource[j] == Source::Boot;
      if (!local && uint32_t(now - jogInputMs[j]) >= JogTimeoutMs) { jogDirection[j] = 0; continue; }
      if (!changed) mapping::targetFromServos(state.target, q);
      source = jogSource[j];
      jogPosition[j] += (jogDirection[j] == 1 ? 1 : -1) * jogSpeed[j] * 0.0005; // Original 10 ms increment.
      q[j] = jogPosition[j];
      if (q[j] >= mapping::jointMax(j)) { q[j] = mapping::jointMax(j); jogDirection[j] = 0; }
      if (q[j] <= mapping::jointMin(j)) { q[j] = mapping::jointMin(j); jogDirection[j] = 0; }
      changed = true;
    }
    if (changed && moveJoints(q, 0, 0, source) != Error::Ok) stopJog();
  }
  const auto *smart = mapping::active ? mapping::active->smart : nullptr;
  if (!smart || state.grip != Grip::Gripping || uint32_t(now - gripCheckedMs) < smart->pollMs) return;
  gripCheckedMs = now;
  const ServoState &s = state.live[4];
  if (!s.online || uint32_t(now - s.sampledMs) > 100) { gripStableSince = 0; gripLastPosition = -1; return; }
  if (abs(s.load) < smart->load) { gripStableSince = 0; gripLastPosition = s.position; return; }
  if (gripLastPosition < 0 || abs(s.position - gripLastPosition) > smart->stableTicks || !gripStableSince) {
    gripLastPosition = s.position; gripStableSince = now; return;
  }
  if (uint32_t(now - gripStableSince) >= smart->stableMs && busTorqueLimit(15, smart->holdTorque) == Error::Ok) state.grip = Grip::Holding;
}
}
