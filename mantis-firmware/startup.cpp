#include "firmware.h"
#include <math.h>

namespace mantis {
// Physical startup order retained. Communication gets a bounded retry window;
// failures hold torque instead of releasing a loaded arm.
constexpr uint32_t FeedbackMs = 20, ConfirmMs = 250, MoveTimeoutMs = 5000;
constexpr int CurrentThresholdMa = 2000, MovementWindow = 10, GoalError = 80;
constexpr int HoldError = 80;
constexpr int ElbowHomeError = 160, BaseHomeError = 120, GripperHomeError = 120;
constexpr int ShoulderPairSkipError = 35, ShoulderHomeError = 160;
constexpr int CenterError = 20, CalibCenterError = 25, CalibPairError = 25;
constexpr int TrimStep = 24, TrimMinStep = 4, TrimLimit = 150;
constexpr uint32_t CommunicationWaitMs = 2000, RetryMs = 100;
constexpr uint32_t TrimTimeoutMs = 4500, TrimSettleMs = 250;
constexpr float MinServoSupplyV = 6.0f;
constexpr uint32_t PowerWaitTimeoutMs = 15000, PowerReadyDelayMs = 500;

unsigned defaultServoP(uint8_t id) { return id == mapping::ServoIds[4] ? 16 : 32; }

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
enum class StartupWrite { Position, ShoulderHold, ShouldersHold, FollowerPreset, ShoulderCenter, Pid, Torque, TorqueLimit };
static bool writeStartup(StartupWrite operation, uint8_t id, int value = 0) {
  const uint32_t began = millis();
  Error result = Error::Communication;
  do {
    if (state.stopped) break;
    switch (operation) {
    case StartupWrite::Position: result = busStartupPosition(id, value); break;
    case StartupWrite::ShoulderHold: result = busStartupHoldShoulder(); break;
    case StartupWrite::ShouldersHold: result = busStartupHoldShoulders(); break;
    case StartupWrite::FollowerPreset: result = busStartupPresetFollower(); break;
    case StartupWrite::ShoulderCenter: result = busStartupCenterShoulders(); break;
    case StartupWrite::Pid: result = busPid(id, defaultServoP(id), 0); break;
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
static bool holdObservePair(int pos12, int pos13) {
  bool over[2] = {}; uint32_t failureSince[2] = {}, overSince[2] = {}, began = millis();
  const uint8_t ids[2] = {12, 13};
  const int targets[2] = {pos12, pos13};
  while (uint32_t(millis() - began) < 300 || failureSince[0] || failureSince[1]) {
    for (unsigned i = 0; i < 2; ++i) {
      Fault result = checkHold(ids[i], targets[i], failureSince[i], over[i], overSince[i]);
      if (result != Fault::None) { latchStartupFailure(ids[i], result); return false; }
    }
    pauseStartup(FeedbackMs);
  }
  return !state.stopped;
}
static Fault waitMove(uint8_t id, int goal, int tolerance, const uint8_t holdIds[], const int holdPos[], unsigned holdCount, uint8_t &failed) {
  uint32_t began = millis(), stallSince = 0, failureSince = 0;
  uint32_t holdFailureSince[2] = {}, holdOverSince[2] = {};
  int minPosition = 0, maxPosition = 0;
  bool stall = false, holdOver[2] = {};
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
    bool holdMissing = false;
    for (unsigned i = 0; i < holdCount; ++i) {
      Fault result = checkHold(holdIds[i], holdPos[i], holdFailureSince[i], holdOver[i], holdOverSince[i]);
      if (result != Fault::None) { failed = holdIds[i]; return result; }
      if (holdFailureSince[i]) holdMissing = true;
    }
    if (reached && !holdMissing) return Fault::None;
    pauseStartup(FeedbackMs);
  }
  return Fault::Timeout;
}
static Fault waitMovePair(int goal, int tolerance, uint8_t &failed) {
  const uint8_t ids[2] = {12, 13};
  uint32_t began = millis(), stallSince[2] = {}, failureSince[2] = {};
  int minPosition[2] = {}, maxPosition[2] = {};
  bool stall[2] = {}, reached[2] = {};
  failed = 12;
  while (uint32_t(millis() - began) < MoveTimeoutMs) {
    if (checkCanceled() != Fault::None) return Fault::Canceled;
    for (unsigned i = 0; i < 2; ++i) {
      reached[i] = false;
      if (!busRead(ids[i] - 11)) {
        if (!failureSince[i]) failureSince[i] = millis();
        if (uint32_t(millis() - failureSince[i]) >= CommunicationWaitMs) { failed = ids[i]; return Fault::Communication; }
        continue;
      }
      failureSince[i] = 0;
      const ServoState &s = state.live[ids[i] - 11];
      const int error = abs(goal - s.position);
      reached[i] = error <= tolerance;
      if (!reached[i] && error > GoalError && fabsf(s.currentRaw * 6.5f) >= CurrentThresholdMa) {
        if (!stall[i]) { stall[i] = true; stallSince[i] = millis(); minPosition[i] = maxPosition[i] = s.position; }
        else {
          minPosition[i] = min(minPosition[i], int(s.position)); maxPosition[i] = max(maxPosition[i], int(s.position));
          if (maxPosition[i] - minPosition[i] > MovementWindow) { stallSince[i] = millis(); minPosition[i] = maxPosition[i] = s.position; }
          else if (uint32_t(millis() - stallSince[i]) >= ConfirmMs) { failed = ids[i]; return Fault::Stall; }
        }
      } else stall[i] = false;
    }
    if (reached[0] && reached[1]) return Fault::None;
    pauseStartup(FeedbackMs);
  }
  failed = reached[0] ? 13 : 12;
  return Fault::Timeout;
}
static bool moveInitServo(uint8_t id, int tolerance, uint8_t holdId = 0, int holdPosition = 0) {
  if (!writeStartup(StartupWrite::Position, id, mapping::Middle)) return false;
  uint8_t failed = id;
  const uint8_t holdIds[1] = {holdId};
  const int holdPos[1] = {holdPosition};
  Fault result = waitMove(id, mapping::Middle, tolerance, holdIds, holdPos, holdId ? 1 : 0, failed);
  if (result != Fault::None) { latchStartupFailure(failed, result); return false; }
  return true;
}
static bool moveInitServoPairHold(uint8_t id, int tolerance, int hold12, int hold13) {
  if (!writeStartup(StartupWrite::Position, id, mapping::Middle)) return false;
  uint8_t failed = id;
  const uint8_t holdIds[2] = {12, 13};
  const int holdPos[2] = {hold12, hold13};
  Fault result = waitMove(id, mapping::Middle, tolerance, holdIds, holdPos, 2, failed);
  if (result != Fault::None) { latchStartupFailure(failed, result); return false; }
  return true;
}
static bool checkServos() {
  state.startupPhase = "servo check";
  uint8_t failed = 0;
  // Probe all five servos first; if none respond while 12V is clearly absent, wait instead of locking out.
  unsigned onlineCount = 0;
  for (unsigned i = 0; i < 5; ++i) if (busRead(i, true)) ++onlineCount;
  if (onlineCount == 0 && state.powerOk && state.voltage < MinServoSupplyV) {
    state.startupPhase = "wait 12v";
    const uint32_t waitBegan = millis();
    while (!state.stopped && state.powerOk && state.voltage < MinServoSupplyV &&
           uint32_t(millis() - waitBegan) < PowerWaitTimeoutMs) {
      pauseStartup(RetryMs);
    }
    if (state.stopped) { latchStartupFailure(0, Fault::Canceled); return false; }
    if (state.powerOk && state.voltage < MinServoSupplyV) {
      latchStartupFailure(0, Fault::Communication); return false;
    }
    pauseStartup(PowerReadyDelayMs);
    if (state.stopped) { latchStartupFailure(0, Fault::Canceled); return false; }
    state.startupPhase = "servo check";
    for (unsigned i = 0; i < 5; ++i) busRead(i, true);
  }
  for (unsigned i = 0; i < 5; ++i) if (!state.live[i].online && !readStartup(i, true)) return false;
  for (unsigned i = 0; i < 5; ++i) state.snapshot.servo[i] = state.live[i];
  state.snapshot.startedMs = state.snapshot.endedMs = millis(); ++state.snapshot.number;
  Fault result = monitorCurrent(mapping::ServoIds, 5, 300, failed);
  if (result != Fault::None) { latchStartupFailure(failed, result); return false; }
  return true;
}
static bool trimShoulderCenter() {
  // With P-only single-motor holding, integrate measured gravity sag into a bounded target offset.
  const uint32_t began = millis();
  uint32_t changed = began - TrimSettleMs, overSince = 0;
  int target = mapping::Middle;
  unsigned stable = 0;
  bool over = false;
  if (!readStartup(1)) return false;
  const int sagError = mapping::Middle - state.live[1].position;
  if (abs(sagError) > CenterError) {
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
      if (uint32_t(millis() - changed) >= TrimSettleMs && ++stable >= 3) return true;
    } else {
      stable = 0;
      if (uint32_t(millis() - changed) >= TrimSettleMs) {
        int step = error / 2;
        if (abs(step) < TrimMinStep) step = error > 0 ? TrimMinStep : -TrimMinStep;
        step = max(-TrimStep, min(TrimStep, step));
        const int next = max(int(mapping::Middle) - TrimLimit, min(int(mapping::Middle) + TrimLimit, target + step));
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
  if (abs(state.live[1].position - mapping::Middle) > CalibCenterError) {
    latchStartupFailure(12, Fault::Hold); return false;
  }
  if (abs(state.live[1].position + state.live[2].position - 2 * mapping::Middle) <= CalibPairError)
    return true;
  // Calibration writes EEPROM: issue once (with extended timeout), then verify readback.
  const Error centered = busMiddle(13);
  if (centered != Error::Ok && centered != Error::Communication) {
    latchStartupFailure(13, Fault::Range); return false;
  }
  const uint32_t began = millis();
  do {
    pauseStartup(RetryMs);
    if (state.stopped) break;
    if (busRead(1) && busRead(2) &&
        abs(state.live[1].position - mapping::Middle) <= CalibCenterError &&
        abs(state.live[2].position - mapping::Middle) <= CalibCenterError &&
        abs(state.live[1].position + state.live[2].position - 2 * mapping::Middle) <= CalibPairError)
      return true;
  } while (uint32_t(millis() - began) < CommunicationWaitMs);
  latchStartupFailure(13, state.stopped ? Fault::Canceled : Fault::Communication);
  return false;
}
static bool protectedHome() {
  state.startupPhase = "shoulder hold";
  // Restore full startup torque limits and verify PID before moving any axis.
  for (unsigned i = 0; i < 5; ++i) {
    if (!writeStartup(StartupWrite::TorqueLimit, mapping::ServoIds[i], 1000)) return false;
    if (!writeStartup(StartupWrite::Pid, mapping::ServoIds[i])) return false;
  }
  if (!readStartup(1) || !readStartup(2)) return false;
  const int initialPairError = abs(state.live[1].position + state.live[2].position - 2 * mapping::Middle);
  const uint8_t shoulders[] = {12, 13};
  uint8_t failed = 0;

  if (initialPairError <= ShoulderPairSkipError) {
    // Normal boot: keep both shoulders engaged together, avoiding single-motor twist and EEPROM writes.
    const int hold12 = state.live[1].position, hold13 = state.live[2].position;
    if (!writeStartup(StartupWrite::ShouldersHold, 12)) return false;
    if (!writeStartup(StartupWrite::Torque, 12, 1)) return false;
    if (!writeStartup(StartupWrite::Torque, 13, 1)) return false;
    if (!holdObservePair(hold12, hold13)) return false;
    state.startupPhase = "elbow home";
    if (!moveInitServoPairHold(14, ElbowHomeError, hold12, hold13) || !holdObservePair(hold12, hold13)) return false;
    state.startupPhase = "base home";
    if (!moveInitServoPairHold(11, BaseHomeError, hold12, hold13) || !holdObservePair(hold12, hold13)) return false;
    state.startupPhase = "shoulder home";
    if (!writeStartup(StartupWrite::ShoulderCenter, 12)) return false;
    Fault moveCheck = waitMovePair(mapping::Middle, ShoulderHomeError, failed);
    if (moveCheck != Fault::None) { latchStartupFailure(failed, moveCheck); return false; }
    Fault pairCheck = monitorCurrent(shoulders, 2, 500, failed);
    if (pairCheck != Fault::None) { latchStartupFailure(failed, pairCheck); return false; }
  } else {
    // Misaligned pair (e.g. replaced servo or skewed offset): release 13, home & trim 12, recalibrate 13.
    const int holdPosition = state.live[1].position;
    if (!writeStartup(StartupWrite::ShoulderHold, 12)) return false;
    if (!writeStartup(StartupWrite::Torque, 12, 1)) return false;
    if (!writeStartup(StartupWrite::Torque, 13, 0)) return false;
    if (!holdObserve(holdPosition)) return false;
    state.startupPhase = "elbow home";
    if (!moveInitServo(14, ElbowHomeError, 12, holdPosition) || !holdObserve(holdPosition)) return false;
    state.startupPhase = "base home";
    if (!moveInitServo(11, BaseHomeError, 12, holdPosition) || !holdObserve(holdPosition)) return false;
    if (!writeStartup(StartupWrite::Torque, 13, 0)) return false;
    state.startupPhase = "shoulder home";
    if (!moveInitServo(12, ShoulderHomeError)) return false;
    const uint8_t leadShoulder[] = {12};
    Fault settle = monitorCurrent(leadShoulder, 1, 800, failed);
    if (settle != Fault::None) { latchStartupFailure(failed, settle); return false; }
    state.startupPhase = "shoulder pair check";
    if (!readStartup(2) || !readStartup(1)) return false;
    if (abs(state.live[1].position - mapping::Middle) > ShoulderHomeError) {
      latchStartupFailure(12, Fault::Hold); return false;
    }
    if (abs(state.live[1].position + state.live[2].position - 2 * mapping::Middle) > CalibPairError) {
      state.startupPhase = "shoulder trim";
      if (!trimShoulderCenter()) return false;
      state.startupPhase = "follower center";
      if (!centerFollower()) return false;
    }
    // Preset 13 to middle before confirming torque so 13 cannot jump to a stale goal,
    // then drop 12's single-motor trim bias once both shoulders share the load.
    if (!writeStartup(StartupWrite::FollowerPreset, 13)) return false;
    if (!writeStartup(StartupWrite::Torque, 13, 1)) return false;
    if (!writeStartup(StartupWrite::ShoulderCenter, 12)) return false;
    Fault check = monitorCurrent(shoulders, 2, 500, failed);
    if (check != Fault::None) { latchStartupFailure(failed, check); return false; }
  }

  state.startupPhase = "gripper home";
  if (!moveInitServo(15, GripperHomeError)) return false;
  resetGrip(mapping::Middle);
  Fault finalCheck = monitorCurrent(mapping::ServoIds, 5, 500, failed);
  if (finalCheck != Fault::None) { latchStartupFailure(failed, finalCheck); return false; }
  return true;
}
bool startupRun() {
  state.startup = Startup::Running;
  state.startupPhase = "gripper profile";
  if (!loadProfile()) { latchStartupFailure(0, Fault::Configuration); return false; }
  if (!checkServos()) return false;
  if (!protectedHome()) { if (state.startup != Startup::Failed) latchStartupFailure(0, Fault::Canceled); return false; }
  state.startupPhase = "startup snapshot";
  for (unsigned i = 0; i < 5; ++i) {
    if (!readStartup(i, true)) return false;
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
