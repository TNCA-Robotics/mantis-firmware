#include "firmware.h"
#include <SCServo.h>

namespace mantis {
static SMS_STS servo;
static bool initialized = false;
static int torqueLimit[5] = {-1, -1, -1, -1, -1};
constexpr decltype(servo.IOTimeOut) BusTimeoutMs = 5, EepromTimeoutMs = 40;
struct EepromTimeoutGuard {
  decltype(servo.IOTimeOut) previous;
  EepromTimeoutGuard() : previous(servo.IOTimeOut) { servo.IOTimeOut = EepromTimeoutMs; }
  ~EepromTimeoutGuard() { servo.IOTimeOut = previous; }
};
static bool ack(int result) { return result == 1; }
static bool known(uint8_t id) { return id >= mapping::ServoIds[0] && id <= mapping::ServoIds[4]; }

void busInit() {
  // Same UART, pins, framing and library as the physical baseline.
  Serial1.begin(1000000, SERIAL_8N1, 18, 19);
  servo.pSerial = &Serial1;
  servo.IOTimeOut = BusTimeoutMs; // Bound offline polling; EEPROM writes temporarily extend this.
  for (int &limit : torqueLimit) limit = -1;
  initialized = true;
}
bool busRead(unsigned i, bool diagnostics) {
  if (i >= 5) return false;
  ServoState &s = state.live[i];
  const uint8_t id = mapping::ServoIds[i];
  if (servo.FeedBack(id) == -1) { s.online = false; torqueLimit[i] = -1; return false; }
  s.online = true;
  s.position = servo.ReadPos(-1);
  s.speed = servo.ReadSpeed(-1);
  s.load = servo.ReadLoad(-1);
  s.currentRaw = servo.ReadCurrent(-1);
  // Voltage/temperature already reside in the same feedback block: no additional bus transaction.
  s.voltageRaw = servo.ReadVoltage(-1);
  s.temperature = servo.ReadTemper(-1);
  s.sampledMs = millis();
  if (diagnostics) {
    int mode = servo.ReadMode(id); // Never ReadMode(-1): mode is outside SCServo's cached block.
    int torque = servo.readByte(id, SMS_STS_TORQUE_ENABLE);
    s.diagnosticsOk = mode >= 0 && torque >= 0;
    if (s.diagnosticsOk) {
      s.mode = mode; s.torque = torque; s.diagnosticsMs = millis();
    }
  }
  return true;
}
void busTick() {
  static uint32_t started = 0;
  static unsigned index = 0;
  static bool sampling = false;
  static uint32_t diagnosticAttempt[5] = {};
  if (!sampling) {
    if (uint32_t(millis() - started) < FeedbackPeriodMs) return;
    started = millis(); index = 0; sampling = true;
  }
  bool diagnostic = uint32_t(millis() - diagnosticAttempt[index]) >= DiagnosticPeriodMs;
  if (diagnostic) diagnosticAttempt[index] = millis();
  busRead(index, diagnostic);
  if (++index == 5) {
    unsigned onlineCount = 0;
    for (unsigned i = 0; i < 5; ++i) {
      state.snapshot.servo[i] = state.live[i];
      if (state.live[i].online) ++onlineCount;
    }
    const uint32_t now = millis();
    state.snapshot.startedMs = started; state.snapshot.endedMs = now;
    ++state.snapshot.number; sampling = false;
    if (state.startup == Startup::Ready && onlineCount == 0) {
      if (!state.allOffline) { state.allOffline = true; state.allOfflineSince = now; }
      const uint32_t lostMs = uint32_t(now - state.allOfflineSince);
      const bool confirmedLowPower = state.powerOk && state.voltage < 6.0f && lostMs >= 200;
      if (confirmedLowPower || lostMs >= 1000) {
        state.startupPhase = "power lost";
        latchStartupFailure(0, Fault::Communication);
      }
    } else {
      state.allOffline = false; state.allOfflineSince = 0;
    }
  }
}
Error busSync(const int16_t raw[5], const uint16_t speed[5], const uint8_t acc[5]) {
  if (state.startup == Startup::Failed) return Error::StartupLocked;
  if (state.startup != Startup::Ready) return Error::NotReady;
  if (!mapping::validTargets(raw)) return Error::Range;
  int16_t positions[5]; uint16_t speeds[5]; uint8_t accelerations[5], ids[5];
  for (unsigned i = 0; i < 5; ++i) {
    if (!mapping::validRate(i, speed[i], acc[i])) return Error::Range;
    positions[i] = raw[i]; speeds[i] = speed[i]; accelerations[i] = acc[i]; ids[i] = mapping::ServoIds[i];
  }
  // The original single five-servo packet. Broadcast writes have no acknowledgement.
  servo.SyncWritePosEx(ids, 5, positions, speeds, accelerations);
  return Error::Ok;
}
Error busStartupPosition(uint8_t id, int raw) {
  // Only the protected startup sequence may temporarily release the shoulder follower.
  if (state.startup != Startup::Running) return Error::NotReady;
  if (!known(id) || id == mapping::ServoIds[2] || !mapping::validRaw(id - 11, raw)) return Error::Range;
  return ack(servo.WritePosEx(id, raw, mapping::InitSpeed, mapping::InitAcceleration)) ? Error::Ok : Error::Communication;
}
Error busStartupHoldShoulder() {
  if (state.startup != Startup::Running) return Error::NotReady;
  const ServoState &shoulder = state.live[1]; // Fresh busRead(1) in protectedHome().
  if (!shoulder.online) return Error::Communication;
  // Holding the measured position is not a requested move beyond the joint limits.
  // Accept the servo's native single-turn range; keep all motion target limits intact.
  if (shoulder.position < 0 || shoulder.position > 4095) return Error::Range;
  return ack(servo.WritePosEx(mapping::ServoIds[1], shoulder.position,
                             mapping::InitSpeed, mapping::InitAcceleration)) ? Error::Ok : Error::Communication;
}
Error busStartupHoldShoulders() {
  if (state.startup != Startup::Running) return Error::NotReady;
  const ServoState &active = state.live[1], &follower = state.live[2];
  if (!active.online || !follower.online) return Error::Communication;
  if (active.position < 0 || active.position > 4095 || follower.position < 0 || follower.position > 4095)
    return Error::Range;
  const bool ok12 = ack(servo.WritePosEx(12, active.position, mapping::InitSpeed, mapping::InitAcceleration));
  const bool ok13 = ack(servo.WritePosEx(13, follower.position, mapping::InitSpeed, mapping::InitAcceleration));
  return ok12 && ok13 ? Error::Ok : Error::Communication;
}
bool busPing(uint8_t id) { return id > 0 && id <= 253 && servo.Ping(id) == id; }
int busReadTorque(uint8_t id) { return servo.readByte(id, SMS_STS_TORQUE_ENABLE); }
Error busStartupPresetFollower() {
  if (state.startup != Startup::Running) return Error::NotReady;
  return ack(servo.WritePosEx(13, mapping::Middle, mapping::InitSpeed, mapping::InitAcceleration)) ? Error::Ok : Error::Communication;
}
Error busStartupCenterShoulders() {
  if (state.startup != Startup::Running) return Error::NotReady;
  // Write both even if one acknowledgement is lost, so retries do not prolong
  // holding a single-motor compensation target against the enabled follower.
  const bool active = ack(servo.WritePosEx(12, mapping::Middle, mapping::InitSpeed, mapping::InitAcceleration));
  const bool follower = ack(servo.WritePosEx(13, mapping::Middle, mapping::InitSpeed, mapping::InitAcceleration));
  return active && follower ? Error::Ok : Error::Communication;
}
Error busHoldCurrent() {
  if (!initialized) return Error::NotReady;
  Error result = Error::Ok;
  for (unsigned i = 0; i < 5; ++i) {
    const uint8_t id = mapping::ServoIds[i];
    const int torque = busReadTorque(id);
    if (torque == 0) continue; // Never enable an already released servo implicitly.
    if (torque != 1 || !busRead(i)) { result = Error::Communication; continue; }
    const int raw = state.live[i].position;
    if (raw < 0 || raw > 4095) { result = Error::Range; continue; }
    // Hold fresh actual position, even outside command limits; never write torque-off.
    if (!ack(servo.WritePosEx(id, raw, mapping::InitSpeed, mapping::InitAcceleration))) {
      result = Error::Communication; continue;
    }
    state.target[i] = raw;
  }
  return result;
}
Error busTorque(uint8_t id, bool enabled) {
  if (!initialized) return Error::NotReady;
  if (enabled && state.startup == Startup::Failed) return Error::StartupLocked;
  if (id == 254) {
    Error result = Error::Ok;
    for (unsigned i = 0; i < 5; ++i) if (busTorque(mapping::ServoIds[i], enabled) != Error::Ok) result = Error::Communication;
    return result;
  }
  if (!known(id)) return Error::Range;
  const bool ok = ack(servo.EnableTorque(id, enabled));
  if (ok) {
    state.live[id - 11].torque = enabled ? 1 : 0;
    if (state.live[id - 11].diagnosticsOk) state.live[id - 11].diagnosticsMs = millis();
  } else {
    state.live[id - 11].diagnosticsOk = false;
  }
  return ok ? Error::Ok : Error::Communication;
}
Error busTorqueLimit(uint8_t id, unsigned limit) {
  if (!known(id)) return Error::Range;
  if (id == 15 && !mapping::active) return Error::StartupLocked;
  if (limit < (id == 15 ? mapping::active->minTorque : mapping::MinTorque) ||
      limit > (id == 15 ? mapping::active->maxTorque : mapping::MaxTorque)) return Error::Range;
  if (torqueLimit[id - 11] == int(limit)) return Error::Ok;
  // Address 48 is SRAM in the original SCServo register map. No EEPROM unlock is needed.
  if (!ack(servo.writeWord(id, SMS_STS_TORQUE_LIMIT_L, limit))) return Error::Communication;
  torqueLimit[id - 11] = limit;
  if (id == mapping::ServoIds[4]) state.gripTorque = limit;
  return Error::Ok;
}
Error busPid(uint8_t id, unsigned p, unsigned i, int d) {
  if (!known(id) || p > 254 || i > 254 || d < -1 || d > 254) return Error::Range;
  // Low-frequency only; confirm current registers first to avoid blind or redundant EEPROM writes.
  const int curP = servo.readByte(id, 21);
  const int curI = servo.readByte(id, 23);
  const int curD = d >= 0 ? servo.readByte(id, 22) : d;
  if (curP < 0 || curI < 0 || (d >= 0 && curD < 0)) return Error::Communication;
  if (curP == int(p) && curI == int(i) && (d < 0 || curD == d)) return Error::Ok;
  EepromTimeoutGuard guard;
  if (!ack(servo.unLockEprom(id))) return Error::Communication;
  bool ok = ack(servo.writeByte(id, 21, p));
  ok = ack(servo.writeByte(id, 23, i)) && ok;
  if (d >= 0) ok = ack(servo.writeByte(id, 22, d)) && ok;
  ok = ack(servo.LockEprom(id)) && ok;
  return ok ? Error::Ok : Error::Communication;
}
Error busMiddle(uint8_t id) {
  if (!known(id)) return Error::Range;
  if (state.startup != Startup::Running) latchStartupFailure(id, Fault::Maintenance);
  EepromTimeoutGuard guard;
  return ack(servo.CalibrationOfs(id)) ? Error::Ok : Error::Communication;
}
Error busChangeId(uint8_t oldId, uint8_t newId) {
  if (!oldId || oldId > 253 || !newId || newId > 253 || oldId == newId) return Error::Range;
  if (servo.Ping(oldId) != oldId) return Error::Communication;
  if (servo.Ping(newId) == newId) return Error::Exists;
  if (!ack(servo.EnableTorque(oldId, 0))) return Error::Communication;
  EepromTimeoutGuard guard;
  if (!ack(servo.unLockEprom(oldId))) return Error::Communication;
  // A lost response after an EEPROM write must not leave normal motion enabled with an uncertain ID.
  latchStartupFailure(oldId, Fault::Maintenance);
  // The ID change response can use the old or new ID; verify by pinging and relocking the new ID.
  servo.writeByte(oldId, SMS_STS_ID, newId);
  if (servo.Ping(newId) != newId) { servo.LockEprom(oldId); return Error::Communication; }
  return ack(servo.LockEprom(newId)) ? Error::Ok : Error::Communication;
}
Error busInspect(uint8_t id, JsonObject out) {
  if (!id || id > 253) return Error::Range;
  out["id"] = id;
  if (servo.FeedBack(id) == -1) { out["online"] = false; return Error::Communication; }
  out["online"] = true;
  out["position"] = servo.ReadPos(-1); out["speed"] = servo.ReadSpeed(-1);
  out["load"] = servo.ReadLoad(-1); out["current_raw"] = servo.ReadCurrent(-1);
  out["voltage_raw"] = servo.ReadVoltage(-1); out["temperature_c"] = servo.ReadTemper(-1);
  out["mode"] = servo.ReadMode(id); out["torque"] = busReadTorque(id);
  out["p"] = servo.readByte(id, 21); out["i"] = servo.readByte(id, 23); out["d"] = servo.readByte(id, 22);
  return Error::Ok;
}
}
