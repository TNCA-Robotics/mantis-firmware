#include "firmware.h"
#include <math.h>

namespace mantis {
// Physical startup order retained. Communication gets a bounded retry window;
// failures hold torque instead of releasing a loaded arm.
constexpr uint32_t FeedbackMs = 20, ConfirmMs = 250, MoveTimeoutMs = 5000;
constexpr int CurrentThresholdMa = 2000, MovementWindow = 10;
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
static bool readShoulders() {
  const uint32_t began = millis();
  uint8_t failed = 13;
  do {
    startupService();
    if (state.stopped) break;
    // Retry both together. Never combine a new sample with one from before a bus timeout.
    failed = 13;
    if (busRead(2)) {
      failed = 12;
      if (busRead(1) && uint32_t(millis() - state.live[2].sampledMs) <= FeedbackMs) return true;
    }
    pauseStartup(RetryMs);
  } while (uint32_t(millis() - began) < CommunicationWaitMs);
  latchStartupFailure(failed, state.stopped ? Fault::Canceled : Fault::Communication);
  return false;
}
enum class StartupWrite { Position, ShoulderHold, ShouldersHold, FollowerPreset, ShoulderCenter, Pid, Torque, TorqueLimit };
static bool writeStartup(StartupWrite operation, uint8_t id, int value = 0) {
  const uint32_t began = millis();
  Error result = Error::Communication;
  do {
    // Service stops between transactions even when every write succeeds.
    startupService();
    if (state.stopped || state.restartPending) break;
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
        if (uint32_t(millis() - began) >= duration + CommunicationWaitMs) { failed = ids[i]; return Fault::Timeout; }
        retry = true; // Resolve a late high-current sample before handing off to the next axis.
      } else over[i] = false;
    }
    pauseStartup(FeedbackMs);
  }
  return checkCanceled();
}
struct HoldState {
  bool missing = false, over = false;
  uint32_t failureSince = 0, overSince = 0;
};
static Fault checkHold(uint8_t id, int position, HoldState &hold) {
  if (checkCanceled() != Fault::None) return Fault::Canceled;
  if (!busRead(id - 11)) {
    if (!hold.missing) { hold.missing = true; hold.failureSince = millis(); }
    return uint32_t(millis() - hold.failureSince) >= CommunicationWaitMs ? Fault::Communication : Fault::None;
  }
  hold.missing = false;
  if (abs(state.live[id - 11].position - position) > ShoulderHoldError) return Fault::Hold;
  if (fabsf(state.live[id - 11].currentRaw * 6.5f) >= CurrentThresholdMa) {
    if (!hold.over) { hold.over = true; hold.overSince = millis(); }
    else if (uint32_t(millis() - hold.overSince) >= ConfirmMs) return Fault::Stall;
  } else hold.over = false;
  return Fault::None;
}
static bool holdObserve(int pos12, int pos13 = -1) {
  HoldState holds[2];
  const int targets[] = {pos12, pos13};
  const unsigned count = pos13 < 0 ? 1 : 2;
  const uint32_t began = millis();
  bool pending;
  do {
    pending = false;
    for (unsigned i = 0; i < count; ++i) {
      Fault result = checkHold(12 + i, targets[i], holds[i]);
      if (holds[i].missing || holds[i].over) {
        pending = true;
        if (result == Fault::None && uint32_t(millis() - began) >= 300 + CommunicationWaitMs)
          result = holds[i].missing ? Fault::Communication : Fault::Timeout;
      }
      if (result != Fault::None) { latchStartupFailure(12 + i, result); return false; }
    }
    pauseStartup(FeedbackMs);
  } while (!state.stopped && (uint32_t(millis() - began) < 300 || pending));
  return !state.stopped;
}
struct MoveState {
  bool missing = false, stall = false;
  uint32_t failureSince = 0, stallSince = 0;
  int minPosition = 0, maxPosition = 0;
};
static Fault waitMove(const uint8_t ids[], unsigned count, int tolerance, const uint8_t holdIds[],
                      const int holdPos[], unsigned holdCount, uint8_t &failed) {
  const uint32_t began = millis();
  MoveState moves[2];
  HoldState holds[2];
  failed = ids[0];
  while (uint32_t(millis() - began) < MoveTimeoutMs) {
    if (checkCanceled() != Fault::None) return Fault::Canceled;
    bool ready = true;
    for (unsigned i = 0; i < count; ++i) {
      MoveState &m = moves[i];
      if (!busRead(ids[i] - 11)) {
        if (!m.missing) { m.missing = true; m.failureSince = millis(); }
        failed = ids[i]; ready = false;
        if (uint32_t(millis() - m.failureSince) >= CommunicationWaitMs) return Fault::Communication;
        continue;
      }
      m.missing = false;
      const ServoState &s = state.live[ids[i] - 11];
      const bool reached = abs(mapping::Middle - s.position) <= tolerance;
      const bool high = fabsf(s.currentRaw * 6.5f) >= CurrentThresholdMa;
      // Inside the home tolerance, require current to settle as well as position.
      if (!reached || high) { ready = false; failed = ids[i]; }
      if (!high) { m.stall = false; continue; }
      m.minPosition = min(m.minPosition, int(s.position));
      m.maxPosition = max(m.maxPosition, int(s.position));
      if (!m.stall || (!reached && m.maxPosition - m.minPosition > MovementWindow)) {
        m.stall = true; m.stallSince = millis(); m.minPosition = m.maxPosition = s.position;
      } else if (uint32_t(millis() - m.stallSince) >= ConfirmMs) return Fault::Stall;
    }
    for (unsigned i = 0; i < holdCount; ++i) {
      Fault result = checkHold(holdIds[i], holdPos[i], holds[i]);
      if (result != Fault::None) { failed = holdIds[i]; return result; }
      if (holds[i].missing || holds[i].over) { ready = false; failed = holdIds[i]; }
    }
    if (ready) return Fault::None;
    pauseStartup(FeedbackMs);
  }
  return Fault::Timeout;
}
static bool moveInitServo(uint8_t id, int tolerance, uint8_t holdId = 0, int holdPosition = 0) {
  if (!writeStartup(StartupWrite::Position, id, mapping::Middle)) return false;
  uint8_t failed = id;
  const uint8_t holdIds[1] = {holdId};
  const int holdPos[1] = {holdPosition};
  Fault result = waitMove(&id, 1, tolerance, holdIds, holdPos, holdId ? 1 : 0, failed);
  if (result != Fault::None) { latchStartupFailure(failed, result); return false; }
  return true;
}
static bool moveInitServoPairHold(uint8_t id, int tolerance, int hold12, int hold13) {
  if (!writeStartup(StartupWrite::Position, id, mapping::Middle)) return false;
  uint8_t failed = id;
  const uint8_t holdIds[2] = {12, 13};
  const int holdPos[2] = {hold12, hold13};
  Fault result = waitMove(&id, 1, tolerance, holdIds, holdPos, 2, failed);
  if (result != Fault::None) { latchStartupFailure(failed, result); return false; }
  return true;
}
static bool waitPower() {
  state.startupPhase = "wait 12v";
  const uint32_t began = millis();
  bool stable = false;
  uint32_t since = 0;
  while (!state.stopped) {
    startupService(true);
    const uint32_t now = millis();
    if (state.stopped || uint32_t(now - began) > PowerWaitTimeoutMs) break;
    if (state.powerOk && state.voltage >= MinServoSupplyV) {
      if (!stable) { stable = true; since = now; }
      if (uint32_t(now - since) >= PowerReadyDelayMs) return true;
    } else stable = false;
    if (uint32_t(now - began) >= PowerWaitTimeoutMs) break;
    delay(1);
  }
  latchStartupFailure(0, state.stopped ? Fault::Canceled : Fault::Communication);
  return false;
}
static bool startupSnapshot(bool probePower) {
  uint32_t began = millis();
  uint8_t failed = 0;
  do {
    const uint32_t started = millis();
    unsigned online = 0;
    failed = 0;
    for (unsigned i = 0; i < 5; ++i) {
      startupService();
      if (state.stopped) break;
      if (busRead(i, true)) ++online;
      else if (!failed) failed = mapping::ServoIds[i];
    }
    if (state.stopped) break;
    const uint32_t now = millis();
    if (online == 5 && uint32_t(now - started) <= MaxFeedbackAgeMs) {
      for (unsigned i = 0; i < 5; ++i) state.snapshot.servo[i] = state.live[i];
      state.snapshot.startedMs = started; state.snapshot.endedMs = now;
      ++state.snapshot.number;
      return true;
    }
    if (probePower && !online && state.powerOk && state.voltage < MinServoSupplyV) {
      if (!waitPower()) return false;
      state.startupPhase = "servo check";
      probePower = false; began = millis();
      continue;
    }
    probePower = false;
    pauseStartup(RetryMs);
  } while (uint32_t(millis() - began) < CommunicationWaitMs);
  latchStartupFailure(failed, state.stopped ? Fault::Canceled : Fault::Communication);
  return false;
}
static bool checkServos() {
  state.startupPhase = "servo check";
  // Refresh the supply before deciding whether an offline bus needs the 12 V wait.
  state.powerPolled = false;
  uint8_t failed = 0;
  if (!startupSnapshot(true)) return false;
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
  if (!readShoulders()) return false;
  if (abs(state.live[1].position - mapping::Middle) > CalibCenterError) {
    latchStartupFailure(12, Fault::Hold); return false;
  }
  if (abs(state.live[1].position + state.live[2].position - 2 * mapping::Middle) <= CalibPairError)
    return true;
  // Calibration writes EEPROM: issue once (with extended timeout), then verify readback.
  startupService();
  if (state.stopped) { latchStartupFailure(13, Fault::Canceled); return false; }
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
static bool verifyShoulders() {
  const int a = state.live[1].position - mapping::Middle;
  const int b = state.live[2].position - mapping::Middle;
  // The tighter pairing threshold only selects the startup path before homing.
  if (abs(a) <= ShoulderHomeError && abs(b) <= ShoulderHomeError && abs(a + b) <= ShoulderHoldError)
    return true;
  latchStartupFailure(abs(a) > ShoulderHomeError ? 12 : 13, Fault::Hold);
  return false;
}
static bool protectedHome() {
  state.startupPhase = "shoulder hold";
  // Restore full startup torque limits and verify PID before moving any axis.
  for (unsigned i = 0; i < 5; ++i) {
    if (!writeStartup(StartupWrite::TorqueLimit, mapping::ServoIds[i], 1000)) return false;
    if (!writeStartup(StartupWrite::Pid, mapping::ServoIds[i])) return false;
  }
  if (!readShoulders()) return false;
  const int initialPairError = abs(state.live[1].position + state.live[2].position - 2 * mapping::Middle);
  const uint8_t shoulders[] = {12, 13};
  uint8_t failed = 0;

  if (initialPairError <= ShoulderPairSkipError) {
    // Normal boot: keep both shoulders engaged together, avoiding single-motor twist and EEPROM writes.
    const int hold12 = state.live[1].position, hold13 = state.live[2].position;
    if (!writeStartup(StartupWrite::ShouldersHold, 12)) return false;
    if (!writeStartup(StartupWrite::Torque, 12, 1)) return false;
    if (!writeStartup(StartupWrite::Torque, 13, 1)) return false;
    if (!holdObserve(hold12, hold13)) return false;
    state.startupPhase = "elbow home";
    if (!moveInitServoPairHold(14, ElbowHomeError, hold12, hold13) || !holdObserve(hold12, hold13)) return false;
    state.startupPhase = "base home";
    if (!moveInitServoPairHold(11, BaseHomeError, hold12, hold13) || !holdObserve(hold12, hold13)) return false;
    state.startupPhase = "shoulder home";
    if (!writeStartup(StartupWrite::ShoulderCenter, 12)) return false;
    Fault moveCheck = waitMove(shoulders, 2, ShoulderHomeError, nullptr, nullptr, 0, failed);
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
    if (!readShoulders()) return false;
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

  if (!readShoulders() || !verifyShoulders()) return false;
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
  if (!startupSnapshot(false) || !verifyShoulders()) return false;
  seedTargets(true);
  if (!state.targetsReady) { latchStartupFailure(0, Fault::Range); return false; }
  state.startup = Startup::Ready; state.startupPhase = "ready";
  event("startup_ready");
  return true;
}
}
