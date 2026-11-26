#include "firmware.h"
#include <math.h>

namespace mantis {
// Physical startup order retained. Communication gets a bounded retry window;
// failures hold torque instead of releasing a loaded arm.
constexpr uint32_t FeedbackMs = 20, ConfirmMs = 250, MoveTimeoutMs = 5000;
constexpr int CurrentThresholdMa = 2000, MovementWindow = 10, GoalError = 80, HoldError = 40;
constexpr uint32_t CommunicationWaitMs = 2000, RetryMs = 100;
constexpr int CenterError = 8, ShoulderPairError = 8, ShoulderHomeError = 120, TrimStep = 20, TrimLimit = 60;
constexpr uint32_t TrimTimeoutMs = 4000, TrimSettleMs = 250;

static void pauseStartup(uint32_t ms) {
  const uint32_t began = millis();
  do { startupService(); delay(1); } while (!state.stopped && uint32_t(millis() - began) < ms);
}
void latchStartupFailure(uint8_t id, Fault reason) {
  if (state.startup == Startup::Failed) return;
  state.faultServo = id; state.fault = reason; state.startup = Startup::Failed;
  state.stopped = true; stopJog(); stopTask(); state.grip = Grip::Idle;
  busHoldCurrent(); // Best effort only: a lost bus cannot guarantee delivery. Never release torque.
  event("startup_failed", Error::StartupLocked, id);
}
static Fault checkCanceled() { return state.stopped ? Fault::Canceled : Fault::None; }
static bool readStartup(unsigned index, bool diagnostics = false) {
  const uint32_t began = millis();
  do {
    if (state.stopped) break;
    if (busRead(index, diagnostics)) return true;
    pauseStartup(RetryMs);
  } while (uint32_t(millis() - began) < CommunicationWaitMs);
  latchStartupFailure(mapping::ServoIds[index], state.stopped ? Fault::Canceled : Fault::Communication);
  return false;
}
enum class StartupWrite { Position, ShoulderHold, ShoulderCenter, Pid, Torque, TorqueLimit };
static bool writeStartup(StartupWrite operation, uint8_t id, int value = 0) {
  const uint32_t began = millis();
  Error result = Error::Communication;
  do {
    if (state.stopped) break;
    switch (operation) {
    case StartupWrite::Position: result = busStartupPosition(id, value); break;
    case StartupWrite::ShoulderHold: result = busStartupHoldShoulder(); break;
    case StartupWrite::ShoulderCenter: result = busStartupCenterShoulders(); break;
    case StartupWrite::Pid: result = busPid(id, 16, 0); break;
    case StartupWrite::Torque:
      result = busTorque(id, value != 0);
      // A write can take effect even if its acknowledgement was lost.
      if (busReadTorque(id) == value) result = Error::Ok;
      else result = Error::Communication;
      break;
    case StartupWrite::TorqueLimit: result = busTorqueLimit(id, value); break;
    }
    if (result == Error::Ok) return true;
    if (result != Error::Communication) break;
    pauseStartup(RetryMs);
  } while (uint32_t(millis() - began) < CommunicationWaitMs);
  latchStartupFailure(id, state.stopped ? Fault::Canceled :
                        (result == Error::Range ? Fault::Range : Fault::Communication));
  return false;
}
static Fault monitorCurrent(const uint8_t ids[], unsigned count, uint32_t duration, uint8_t &failed) {
  uint32_t overSince[5] = {}, failureSince[5] = {}; bool over[5] = {}, missing[5] = {};
  uint32_t began = millis();
  bool retry = false;
  while (uint32_t(millis() - began) < duration || retry) {
    if (checkCanceled() != Fault::None) return Fault::Canceled;
    retry = false;
    for (unsigned i = 0; i < count; ++i) {
      if (!busRead(ids[i] - 11)) {
        if (!missing[i]) { missing[i] = true; failureSince[i] = millis(); }
        if (uint32_t(millis() - failureSince[i]) >= CommunicationWaitMs ||
            uint32_t(millis() - began) >= duration + CommunicationWaitMs) { failed = ids[i]; return Fault::Communication; }
        retry = true;
        continue;
      }
      missing[i] = false;
      if (fabsf(state.live[ids[i] - 11].currentRaw * 6.5f) >= CurrentThresholdMa) {
        if (!over[i]) { over[i] = true; overSince[i] = millis(); }
        else if (uint32_t(millis() - overSince[i]) >= ConfirmMs) { failed = ids[i]; return Fault::Stall; }
      } else over[i] = false;
    }
    pauseStartup(FeedbackMs);
  }
  return checkCanceled();
}
static Fault checkHold(uint8_t id, int position, uint32_t &failureSince, bool &over, uint32_t &overSince) {
  if (checkCanceled() != Fault::None) return Fault::Canceled;
  if (!busRead(id - 11)) {
    if (!failureSince) failureSince = millis();
    return uint32_t(millis() - failureSince) >= CommunicationWaitMs ? Fault::Communication : Fault::None;
  }
  failureSince = 0;
  if (abs(state.live[id - 11].position - position) > HoldError) return Fault::Hold;
  if (fabsf(state.live[id - 11].currentRaw * 6.5f) >= CurrentThresholdMa) {
    if (!over) { over = true; overSince = millis(); }
    else if (uint32_t(millis() - overSince) >= ConfirmMs) return Fault::Stall;
  } else over = false;
  return Fault::None;
}
static bool holdObserve(int position) {
  bool over = false; uint32_t failureSince = 0, overSince = 0, began = millis();
  while (uint32_t(millis() - began) < 300 || failureSince) {
    Fault result = checkHold(12, position, failureSince, over, overSince);
    if (result != Fault::None) { latchStartupFailure(12, result); return false; }
    pauseStartup(FeedbackMs);
  }
  return !state.stopped;
}
static Fault waitMove(uint8_t id, int goal, int tolerance, uint8_t holdId, int holdPosition, uint8_t &failed) {
  uint32_t began = millis(), stallSince = 0, holdOverSince = 0;
  int minPosition = 0, maxPosition = 0;
  bool stall = false, holdOver = false;
  uint32_t failureSince = 0, holdFailureSince = 0;
  failed = id;
  while (uint32_t(millis() - began) < MoveTimeoutMs) {
    if (checkCanceled() != Fault::None) return Fault::Canceled;
    bool reached = false;
    if (!busRead(id - 11)) {
      if (!failureSince) failureSince = millis();
      if (uint32_t(millis() - failureSince) >= CommunicationWaitMs) return Fault::Communication;
    } else {
      failureSince = 0;
      const ServoState &s = state.live[id - 11];
      int error = abs(goal - s.position); reached = error <= tolerance;
      if (!reached && error > GoalError && fabsf(s.currentRaw * 6.5f) >= CurrentThresholdMa) {
        if (!stall) { stall = true; stallSince = millis(); minPosition = maxPosition = s.position; }
        else {
          minPosition = min(minPosition, int(s.position)); maxPosition = max(maxPosition, int(s.position));
          if (maxPosition - minPosition > MovementWindow) { stallSince = millis(); minPosition = maxPosition = s.position; }
          else if (uint32_t(millis() - stallSince) >= ConfirmMs) return Fault::Stall;
        }
      } else stall = false;
    }
    if (holdId) {
      Fault result = checkHold(holdId, holdPosition, holdFailureSince, holdOver, holdOverSince);
      if (result != Fault::None) { failed = holdId; return result; }
    }
    if (reached && !holdFailureSince) return Fault::None;
    pauseStartup(FeedbackMs);
  }
  return Fault::Timeout;
}
static bool moveInitServo(uint8_t id, int tolerance, uint8_t holdId = 0, int holdPosition = 0) {
  if (!writeStartup(StartupWrite::Position, id, mapping::Middle)) return false;
  uint8_t failed = id;
  Fault result = waitMove(id, mapping::Middle, tolerance, holdId, holdPosition, failed);
  if (result != Fault::None) {
    latchStartupFailure(failed, result); return false;
  }
  return true;
}
static bool checkServos() {
  state.startupPhase = "servo check";
  uint8_t failed = 0;
  // Always inspect all five, including 13, before deciding whether to start any movement.
  for (unsigned i = 0; i < 5; ++i) busRead(i, true);
  for (unsigned i = 0; i < 5; ++i) if (!state.live[i].online && !readStartup(i, true)) return false;
  for (unsigned i = 0; i < 5; ++i) state.snapshot.servo[i] = state.live[i];
  state.snapshot.startedMs = state.snapshot.endedMs = millis(); ++state.snapshot.number;
  Fault result = monitorCurrent(mapping::ServoIds, 5, 300, failed);
  if (result != Fault::None) { latchStartupFailure(failed, result); return false; }
  return true;
}
static bool trimShoulderCenter() {
  // With P-only holding, the commanded middle can settle above the real middle
  // under load. Integrate measured error into a small, bounded target offset.
  const uint32_t began = millis();
  uint32_t changed = began - TrimSettleMs, overSince = 0;
  int target = mapping::Middle;
  unsigned stable = 0;
  bool over = false;
  if (!readStartup(1)) return false;
  const int sagError = mapping::Middle - state.live[1].position;
  if (abs(sagError) > CenterError) {
    // Cancel the measured single-motor gravity offset in one bounded step.
    target += max(-TrimLimit, min(TrimLimit, sagError));
    if (!writeStartup(StartupWrite::Position, 12, target)) return false;
    changed = millis();
  }
  while (uint32_t(millis() - began) < TrimTimeoutMs) {
    if (!readStartup(1)) return false;
    const ServoState &s = state.live[1];
    if (fabsf(s.currentRaw * 6.5f) >= CurrentThresholdMa) {
      if (!over) { over = true; overSince = millis(); }
      else if (uint32_t(millis() - overSince) >= ConfirmMs) {
        latchStartupFailure(12, Fault::Stall); return false;
      }
    } else over = false;
    const int error = mapping::Middle - s.position;
    if (abs(error) <= CenterError && !over) {
      // Require consecutive samples after the most recent target has settled.
      if (uint32_t(millis() - changed) >= TrimSettleMs && ++stable >= 3) return true;
    } else {
      stable = 0;
      if (uint32_t(millis() - changed) >= TrimSettleMs) {
        // Damping leaves time for the loaded joint to respond before adding bias.
        const int next = max(int(mapping::Middle) - TrimLimit,
          min(int(mapping::Middle) + TrimLimit, target + max(-TrimStep, min(TrimStep, error / 2))));
        if (next != target) {
          if (!writeStartup(StartupWrite::Position, 12, next)) return false;
          target = next; changed = millis();
        }
      }
    }
    pauseStartup(FeedbackMs);
  }
  latchStartupFailure(12, state.stopped ? Fault::Canceled : Fault::Timeout);
  return false;
}
static bool centerFollower() {
  if (!readStartup(2) || !readStartup(1)) return false;
  // Follower communication retries can outlast the last trim sample.
  if (abs(state.live[1].position - mapping::Middle) > CenterError) {
    latchStartupFailure(12, Fault::Hold); return false;
  }
  if (abs(state.live[1].position + state.live[2].position - 2 * mapping::Middle) <= ShoulderPairError)
    return true; // Already aligned: avoid an unnecessary EEPROM write.
  // Calibration writes EEPROM: issue it once, even if its acknowledgement is lost.
  const Error centered = busMiddle(13);
  if (centered != Error::Ok && centered != Error::Communication) {
    latchStartupFailure(13, Fault::Range); return false;
  }
  const uint32_t began = millis();
  do {
    pauseStartup(RetryMs);
    if (state.stopped) break;
    if (busRead(1) && busRead(2) && abs(state.live[1].position - mapping::Middle) <= CenterError &&
        abs(state.live[2].position - mapping::Middle) <= CenterError &&
        abs(state.live[1].position + state.live[2].position - 2 * mapping::Middle) <= ShoulderPairError)
      return true;
  } while (uint32_t(millis() - began) < CommunicationWaitMs);
  latchStartupFailure(13, state.stopped ? Fault::Canceled : Fault::Communication);
  return false;
}
static bool protectedHome() {
  state.startupPhase = "shoulder hold";
  for (unsigned i = 0; i < 5; ++i) if (!writeStartup(StartupWrite::Pid, mapping::ServoIds[i])) return false;
  if (!readStartup(1)) return false;
  const int holdPosition = state.live[1].position;
  if (!writeStartup(StartupWrite::ShoulderHold, 12)) return false;
  if (!writeStartup(StartupWrite::Torque, 12, 1)) return false;
  if (!writeStartup(StartupWrite::Torque, 13, 0)) return false;
  if (!holdObserve(holdPosition)) return false;
  state.startupPhase = "elbow home";
  if (!moveInitServo(14, 80, 12, holdPosition) || !holdObserve(holdPosition)) return false;
  state.startupPhase = "base home";
  if (!moveInitServo(11, 80, 12, holdPosition) || !holdObserve(holdPosition)) return false;
  if (!writeStartup(StartupWrite::Torque, 13, 0)) return false;
  state.startupPhase = "shoulder home";
  if (!moveInitServo(12, ShoulderHomeError)) return false;
  const int homeError = abs(state.live[1].position - mapping::Middle);
  pauseStartup(1200); // Original mechanical settling delay, now services serial and display.
  if (state.stopped) { latchStartupFailure(12, Fault::Canceled); return false; }
  state.startupPhase = "shoulder pair check";
  if (!readStartup(2) || !readStartup(1)) return false;
  const int settledError = abs(state.live[1].position - mapping::Middle);
  if (settledError > ShoulderHomeError) {
    latchStartupFailure(12, Fault::Hold); return false;
  }
  // Bypass trimming only for a paired joint that has held through settling.
  const bool paired = abs(state.live[1].position + state.live[2].position - 2 * mapping::Middle) <= ShoulderPairError;
  if (!paired || settledError > homeError + HoldError) {
    state.startupPhase = "shoulder trim";
    if (!trimShoulderCenter()) return false;
    state.startupPhase = "follower center";
    if (!centerFollower()) return false;
  }
  if (!writeStartup(StartupWrite::Torque, 13, 1)) return false;
  // Both motors now share the load: remove the single-motor trim bias promptly.
  if (!writeStartup(StartupWrite::ShoulderCenter, 12)) return false;
  const uint8_t shoulders[] = {12, 13}; uint8_t failed = 0;
  Fault check = monitorCurrent(shoulders, 2, 500, failed);
  if (check != Fault::None) { latchStartupFailure(failed, check); return false; }
  state.startupPhase = "gripper home";
  if (!moveInitServo(15, 80)) return false;
  resetGrip(mapping::Middle);
  pauseStartup(1000);
  if (state.stopped) { latchStartupFailure(15, Fault::Canceled); return false; }
  return true;
}
bool startupRun() {
  state.startup = Startup::Running;
  state.startupPhase = "gripper profile";
  if (!loadProfile()) { latchStartupFailure(0, Fault::Configuration); return false; }
  if (!checkServos()) return false;
  if (!protectedHome()) { if (state.startup != Startup::Failed) latchStartupFailure(0, Fault::Canceled); return false; }
  state.startupPhase = "startup torque";
  for (unsigned i = 0; i < 5; ++i) {
    if (!writeStartup(StartupWrite::TorqueLimit, mapping::ServoIds[i], 1000) || !readStartup(i, true)) return false;
    state.snapshot.servo[i] = state.live[i];
  }
  state.snapshot.startedMs = state.snapshot.endedMs = millis(); ++state.snapshot.number;
  seedTargets();
  if (!state.targetsReady) { latchStartupFailure(0, Fault::Range); return false; }
  state.startup = Startup::Ready; state.startupPhase = "ready";
  event("startup_ready");
  return true;
}
}
