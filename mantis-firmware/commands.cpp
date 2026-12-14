#include "firmware.h"
#include "command_validation.h"
#include <string.h>
#include <initializer_list>

namespace mantis {
#define REQUIRE(expr) do { Error result_ = (expr); if (result_ != Error::Ok) return result_; } while (0)
bool highRateCommand(int t) { return t == 101 || t == 102 || t == 106 || t == 121 || t == 122 || t == 123; }
bool taskCommandAllowed(int t) {
  return t == 100 || t == 101 || t == 102 || t == 106 || t == 111 ||
    t == 121 || t == 122;
}
static Error motionParameters(JsonObjectConst c, bool degrees, uint16_t &speed, uint8_t &acc) {
  if (degrees) {
    double s, a; REQUIRE(numberField(c, "spd", s)); REQUIRE(numberField(c, "acc", a));
    return mapping::degreesToMotion(s, a, speed, acc) ? Error::Ok : Error::Range;
  }
  int s, a; REQUIRE(integerField(c, "spd", 0, mapping::MaxSpeed, s));
  REQUIRE(integerField(c, "acc", 0, mapping::MaxAcceleration, a)); speed = s; acc = a; return Error::Ok;
}
void fillStatus(JsonDocument &out) {
  out["T"] = 1051;
  const Snapshot &snapshot = state.snapshot;
  const uint32_t age = snapshot.number ? uint32_t(millis() - snapshot.endedMs) : uint32_t(millis());
  int16_t raw[5]; uint8_t online = 0;
  bool valid = mapping::active && snapshot.number && age <= 150;
  for (unsigned i = 0; i < 5; ++i) {
    raw[i] = snapshot.servo[i].position;
    if (snapshot.servo[i].online) online |= uint8_t(1U << i); else valid = false;
  }
  out["n"] = snapshot.number; out["age"] = age; out["v"] = valid ? 1 : 0;
  JsonArray joints = out.createNestedArray("q");
  static char jointText[4][24];
  if (valid) {
    double q[4]; mapping::fromServos(raw, q);
    for (unsigned i = 0; i < 4; ++i) {
      snprintf(jointText[i], sizeof(jointText[i]), "%.4f", q[i]);
      joints.add(serialized(jointText[i]));
    }
  } else for (unsigned i = 0; i < 4; ++i) joints.add(nullptr);
  out["on"] = online;
  if (mapping::active && snapshot.servo[1].online && snapshot.servo[2].online) out["se"] = mapping::shoulderError(raw);
  else out["se"] = nullptr;
  out["g"] = int(state.grip);
}
void fillDetailedStatus(JsonDocument &out) {
  out["T"] = 1041; out["product"] = "Mantis";
  out["mapping"] = "mantis-urdf-v1";
  out["active_gripper_profile"] = mapping::active ? mapping::active->name : nullptr;
  out["sample"] = state.snapshot.number; out["sample_start_ms"] = state.snapshot.startedMs;
  out["sample_end_ms"] = state.snapshot.endedMs; out["age_ms"] = uint32_t(millis() - state.snapshot.startedMs);
  int16_t raw[5]; bool valid = mapping::active && state.snapshot.number && uint32_t(millis() - state.snapshot.startedMs) <= 150;
  for (unsigned i = 0; i < 5; ++i) { raw[i] = state.snapshot.servo[i].position; valid = valid && state.snapshot.servo[i].online; }
  double q[4], legacy[4]; mapping::fromServos(raw, q); mapping::legacyFeedback(raw, legacy);
  out["valid"] = valid;
  JsonArray joints = out.createNestedArray("joints");
  const char *keys[] = {"b", "s", "e", "t"};
  for (unsigned i = 0; i < 4; ++i) {
    if (valid) { joints.add(q[i]); out[keys[i]] = legacy[i]; }
    else { joints.add(nullptr); out[keys[i]] = nullptr; }
  }
  if (valid) {
    int16_t clamped[5]; memcpy(clamped, raw, sizeof(clamped));
    double target[4]; int16_t check[5];
    if (clampMeasuredRaw(clamped)) {
      mapping::targetFromServos(clamped, target);
      if (mapping::toServos(target, check)) {
        JsonArray replay = out.createNestedArray("replay_joints");
        for (double angle : target) replay.add(mapping::recordedRadians(angle));
      }
    }
  }
  out["legacy_feedback"] = true; out["shoulder_error_ticks"] = mapping::shoulderError(raw);
  JsonArray torque = out.createNestedArray("torque_enabled");
  for (unsigned j = 0; j < 4; ++j) {
    unsigned i = j == 0 ? 0 : (j == 1 ? 1 : j + 1);
    const ServoState &s = state.snapshot.servo[i];
    bool known = s.online && s.diagnosticsOk && uint32_t(millis() - s.diagnosticsMs) <= 2000;
    if (j == 1) {
      const ServoState &follower = state.snapshot.servo[2];
      known = known && follower.online && follower.diagnosticsOk && uint32_t(millis() - follower.diagnosticsMs) <= 2000 && follower.torque == s.torque;
    }
    if (known && (s.torque == 0 || s.torque == 1)) torque.add(s.torque == 1); else torque.add(nullptr);
  }
  JsonArray servos = out.createNestedArray("servos");
  for (unsigned i = 0; i < 5; ++i) {
    const ServoState &s = state.snapshot.servo[i]; JsonObject item = servos.createNestedObject();
    item["id"] = mapping::ServoIds[i]; item["online"] = s.online;
    item["position"] = s.position; item["speed"] = s.speed; item["load"] = s.load;
    item["current_raw"] = s.currentRaw; item["current_ma"] = s.currentRaw * 6.5;
    item["voltage_raw"] = s.voltageRaw; item["temperature_c"] = s.temperature;
    item["mode"] = s.mode; item["torque"] = s.torque;
    item["sample_ms"] = s.sampledMs; item["diagnostic_ms"] = s.diagnosticsMs;
    item["diagnostics_ok"] = s.diagnosticsOk && uint32_t(millis() - s.diagnosticsMs) <= 2000;
  }
  out["startup"] = int(state.startup); out["phase"] = state.startupPhase;
  out["fault_servo"] = state.faultServo; out["fault"] = faultText(state.fault);
  out["source"] = sourceText(); out["stopped"] = state.stopped; out["restarting"] = state.restartPending;
  JsonObject task = out.createNestedObject("task");
  task["name"] = state.taskName; task["phase"] = int(state.taskPhase); task["step"] = state.taskStep;
  task["code"] = errorText(state.taskError); task["boot"] = state.bootTask;
  JsonObject grip = out.createNestedObject("gripper");
  grip["state"] = int(state.grip); grip["target"] = state.gripTarget;
  grip["actual"] = raw[4]; grip["load"] = state.snapshot.servo[4].load; grip["torque_limit"] = state.gripTorque;
  out["power_ok"] = state.powerOk; out["voltage_v"] = state.voltage; out["current_ma"] = state.currentMa;
  out["power_age_ms"] = uint32_t(millis() - state.powerMs);
  out["heap_free"] = ESP.getFreeHeap(); out["heap_min"] = ESP.getMinFreeHeap();
  out["max_loop_us"] = state.maxLoopUs; out["dropped_events"] = state.droppedEvents;
  out["storage_busy"] = storageBusy(); out["storage_code"] = errorText(state.storageError);
  out["storage_command"] = state.storageCommand; networkInfo(out.createNestedObject("network"));
}
// 信息帧中的端点保留 double 的可往返精度，便于上位机按返回的限位下发目标。
static void addJointLimit(JsonArray row, double angle) {
  char number[32];
  snprintf(number, sizeof(number), "%.17g", angle);
  row.add(serialized(number));
}
void fillInfo(JsonDocument &out) {
  out["product"] = "Mantis"; out["firmware"] = FirmwareVersion; out["protocol"] = ProtocolVersion;
  out["build"] = BuildId; out["mapping"] = "mantis-urdf-v1";
  out["startup"] = int(state.startup); out["host_init_pending"] = state.hostInitPending;
  out["active_gripper_profile"] = mapping::active ? mapping::active->name : nullptr;
  out["stored_gripper_profile"] = state.storedProfile ? state.storedProfile->name : nullptr;
  out["restart_required"] = state.profileRestart;
  JsonArray profiles = out.createNestedArray("supported_gripper_profiles");
  for (auto profile : {&mapping::GripperA, &mapping::LegacyGripper}) {
    JsonObject item = profiles.createNestedObject();
    item["name"] = profile->name; item["smart_grip"] = profile->smart != nullptr;
  }
  out["max_frame"] = MaxFrame; out["baud"] = 115200; out["jog_timeout_ms"] = JogTimeoutMs;
  out["speed_max"] = mapping::MaxSpeed; out["acc_max"] = mapping::MaxAcceleration;
  out["speed_zero"] = "servo_native"; out["source"] = sourceText();
  JsonArray capabilities = out.createNestedArray("capabilities");
  for (const char *cap : {"joint_rad", "joint_deg", "jog", "raw5", "startup_protection",
                          "host_init_handshake", "tasks", "littlefs", "oled", "wifi4", "web", "maintenance"}) capabilities.add(cap);
  if (mapping::active && mapping::active->smart) capabilities.add("smart_grip");
  JsonArray limits = out.createNestedArray("joint_limits");
  for (unsigned i = 0; i < 4 && mapping::active; ++i) { JsonArray row = limits.createNestedArray(); addJointLimit(row, mapping::jointMin(i)); addJointLimit(row, mapping::jointMax(i)); }
  JsonArray raw = out.createNestedArray("raw_limits");
  for (unsigned i = 0; i < 5 && mapping::active; ++i) { JsonArray row = raw.createNestedArray(); row.add(mapping::rawMin(i)); row.add(mapping::rawMax(i)); }
  networkInfo(out.createNestedObject("network"));
}
static Error dispatch(int t, JsonObjectConst c, Source source, JsonDocument &out) {
  if (state.restartPending && t != 0 && t != 104 && t != 105 && t != 606 && t != 600) return Error::Busy;
  if ((source == Source::Task || source == Source::Boot) && !taskCommandAllowed(t)) return Error::TaskForbidden;
  switch (t) {
  case 0: return stopMotion();
  case 999:
    if (state.startup == Startup::Failed) return Error::StartupLocked;
    if (state.startup != Startup::Ready) return Error::NotReady;
    state.stopped = false; return Error::Ok;
  case 100: {
    REQUIRE(admitMotion(source));
    double q[4]; mapping::initialJoints(q); stopJog();
    return moveJoints(q, mapping::InitSpeed, mapping::InitAcceleration, source);
  }
  case 101: case 102: case 106: case 121: case 122: {
    bool degrees = t == 121 || t == 122;
    uint16_t speed; uint8_t acc; REQUIRE(motionParameters(c, degrees, speed, acc));
    double q[4] = {}; int joint = -1;
    if (t == 101 || t == 121) {
      int n; REQUIRE(integerField(c, "joint", 1, 4, n)); joint = n - 1;
      REQUIRE(numberField(c, degrees ? "angle" : "rad", q[joint]));
      if (degrees) q[joint] = mapping::degreesToRadians(q[joint]);
    } else if (t == 106) { joint = 3; REQUIRE(numberField(c, "cmd", q[3])); }
    else {
      const char *radNames[] = {"base", "shoulder", "elbow", "hand"};
      const char *degNames[] = {"b", "s", "e", "h"};
      for (unsigned i = 0; i < 4; ++i) {
        REQUIRE(numberField(c, degrees ? degNames[i] : radNames[i], q[i]));
        if (degrees) q[i] = mapping::degreesToRadians(q[i]);
      }
    }
    // A finite absolute target supersedes ongoing jog generation.
    Error result = moveJoints(q, speed, acc, source, joint);
    if (result == Error::Ok) stopJog();
    return result;
  }
  case 123: {
    int mode, axis, direction, speed;
    REQUIRE(integerField(c, "m", 0, 0, mode)); REQUIRE(integerField(c, "axis", 1, 4, axis));
    REQUIRE(integerField(c, "cmd", 0, 2, direction)); REQUIRE(integerField(c, "spd", 0, 100, speed));
    return jog(axis - 1, direction, speed, source);
  }
  case 104: fillDetailedStatus(out); return Error::Ok;
  case 105: fillStatus(out); return Error::Ok;
  case 606: fillInfo(out); return Error::Ok;
  case 607: {
    if (source != Source::Serial) return Error::TaskForbidden;
    if (maintenanceBusy()) return Error::Busy;
    const char *name;
    REQUIRE(stringField(c, "gripper_profile", name, 23));
    const auto *next = mapping::findProfile(name);
    if (!next) return Error::Range;
    REQUIRE(storeProfile(*next));
    out["stored_gripper_profile"] = next->name; out["restart_required"] = state.profileRestart;
    return Error::Ok;
  }
  case 608: {
    if (source != Source::Serial) return Error::TaskForbidden;
    if (state.startup == Startup::Failed) return Error::StartupLocked;
    if (state.startup != Startup::Ready) return Error::NotReady;
    bool complete; REQUIRE(boolField(c, "complete", complete));
    if (!complete) return Error::Range;
    state.hostInitPending = false;
    out["host_init_pending"] = false;
    return Error::Ok;
  }
  case 107: {
    if (maintenanceBusy()) return Error::Busy;
    if (!mapping::active) return Error::StartupLocked;
    int limit; REQUIRE(integerField(c, "tor", mapping::active->minTorque, mapping::active->maxTorque, limit));
    return setJointTorque(3, limit);
  }
  case 112: {
    if (maintenanceBusy()) return Error::Busy;
    if (!mapping::active) return Error::StartupLocked;
    int mode; REQUIRE(integerField(c, "mode", 0, 1, mode)); int limits[4];
    const char *keys[] = {"b", "s", "e", "h"};
    for (unsigned i = 0; i < 4; ++i) {
      int low = i == 3 ? mapping::active->minTorque : mapping::MinTorque;
      int high = i == 3 ? mapping::active->maxTorque : mapping::MaxTorque;
      limits[i] = high;
      if (mode) REQUIRE(integerField(c, keys[i], low, high, limits[i]));
    }
    for (unsigned i = 0; i < 4; ++i) REQUIRE(setJointTorque(i, limits[i]));
    return Error::Ok;
  }
  case 210: {
    int enabled, id = 254; REQUIRE(integerField(c, "cmd", 0, 1, enabled));
    if (c.containsKey("id")) REQUIRE(integerField(c, "id", 11, 254, id));
    return setTorque(id, enabled, source);
  }
  case 108: case 109: case 503: {
    if (maintenanceBusy()) return Error::Busy;
    int p = 16, i = 0, d = -1, joint = 0, id = 0;
    if (t != 109) REQUIRE(integerField(c, "p", 0, 254, p));
    if (t == 108) { REQUIRE(integerField(c, "joint", 1, 4, joint)); REQUIRE(integerField(c, "i", 0, 254, i)); }
    if (t == 503) REQUIRE(integerField(c, "id", 11, 15, id));
    if (c.containsKey("i")) REQUIRE(integerField(c, "i", 0, 254, i));
    if (c.containsKey("d")) REQUIRE(integerField(c, "d", 0, 254, d));
    for (unsigned n = 0; n < 5; ++n) {
      int logical = n == 0 ? 1 : (n < 3 ? 2 : n);
      const uint8_t targetId = mapping::ServoIds[n];
      if (t == 109 || (t == 108 && logical == joint) || (t == 503 && targetId == id))
        REQUIRE(busPid(targetId, t == 109 ? defaultServoP(targetId) : unsigned(p), i, d));
    }
    return Error::Ok;
  }
  case 501: case 502: {
    if (source != Source::Serial) return Error::TaskForbidden;
    if (maintenanceBusy()) return Error::Busy;
    int id, next = 0;
    REQUIRE(integerField(c, t == 501 ? "raw" : "id", t == 501 ? 1 : 11, t == 501 ? 253 : 15, id));
    if (t == 501) {
      REQUIRE(integerField(c, "new", 1, 253, next));
      if (id == next) return Error::Range;
      if (!busPing(id)) return Error::Communication;
      if (busPing(next)) return Error::Exists;
    } else if (!busPing(id)) {
      return Error::Communication;
    }
    // Factory recovery must remain possible when one of the expected IDs is absent.
    busTorque(254, false);
    REQUIRE(t == 501 ? busChangeId(id, next) : busMiddle(id));
    latchStartupFailure(id, Fault::Maintenance); out["reboot_required"] = true; return Error::Ok;
  }
  case 504: {
    bool factory; REQUIRE(boolField(c, "factory", factory)); if (!factory || source != Source::Serial) return Error::TaskForbidden;
    int id, raw; uint16_t speed; uint8_t acc;
    REQUIRE(integerField(c, "id", 11, 15, id)); REQUIRE(integerField(c, "raw", 0, 4095, raw));
    REQUIRE(motionParameters(c, false, speed, acc));
    Error result = moveRaw(id, raw, speed, acc, source);
    if (result == Error::Ok) stopJog();
    return result;
  }
  case 506: {
    int id; REQUIRE(integerField(c, "id", 1, 253, id));
    if (maintenanceBusy()) return Error::Busy;
    return busInspect(id, out.createNestedObject("servo"));
  }
  case 111: {
    if (source != Source::Task && source != Source::Boot) return Error::TaskForbidden;
    int duration; REQUIRE(integerField(c, "cmd", 0, 86400000, duration));
    delayTask(duration); return Error::Ok;
  }
  case 241: case 242: {
    REQUIRE(admitMotion(source));
    const char *name; REQUIRE(stringField(c, "name", name, 24));
    int times = 1, step = 0;
    if (t == 242) { REQUIRE(integerField(c, "times", -1, 10000, times)); if (times == 0) return Error::Range; }
    else REQUIRE(integerField(c, "stepNum", 1, 256, step));
    Error result = startTask(name, times, false, step);
    if (result == Error::Ok) stopJog();
    return result;
  }
  case 243: stopTask(); stopJog(); return stopMotion();
  case 200: case 201: case 202: case 203: case 204: case 205: case 206: case 207: case 208:
  case 220: case 221: case 222: case 223: case 224: case 225: case 226: case 227: case 228:
  case 229: case 230: case 231: case 601: case 602: case 603:
    return storageCommand(c, out);
  case 401: case 402: case 403: case 404: case 405: case 406: case 407: case 408: case 409: case 410: case 604:
    return networkCommand(c, source, out);
  case 605: {
    int level; REQUIRE(integerField(c, "cmd", 0, 2, level)); state.logLevel = level; return Error::Ok;
  }
  case 600:
    stopMotion(); out["restarting"] = true;
    // Deferred until the response is drained; never restart inside the parser.
    extern void requestRestart(); requestRestart(); return Error::Ok;
  default: return Error::Unsupported;
  }
}
static StaticJsonDocument<2048> command;
static StaticJsonDocument<ResponseJsonCapacity> response;
static Error parseCommand(const char *frame, int &type) {
  command.clear(); response.clear();
  if (strlen(frame) > MaxFrame) return Error::FrameTooLong;
  if (!singleObjectFrame(frame) || deserializeJson(command, frame, DeserializationOption::NestingLimit(6))) return Error::Parse;
  if (!command.is<JsonObject>()) return Error::Type;
  return integerField(command.as<JsonObjectConst>(), "T", 0, 2000, type);
}
static bool emergencyCommand(int type, JsonObjectConst c) {
  if (type == 0 || type == 243 || type == 600) return true;
  int cmd = -1;
  return type == 210 && integerField(c, "cmd", 0, 1, cmd) == Error::Ok && cmd == 0;
}
static Error prepareResponse(const char *frame, Source source, size_t capacity, bool &quiet, bool serialInput = false) {
  int type = -1;
  Error result = parseCommand(frame, type);
  if (result == Error::Ok) {
    // Only commands requiring a reply depend on TX space. Finite targets, jog and emergency stops keep flowing.
    const size_t required = type == 105 ? FastStatusFrameSize : ResponseSize + 1;
    if (serialInput && !emergencyCommand(type, command.as<JsonObjectConst>()) && !highRateCommand(type) && !serialReplyAvailable(required))
      result = Error::Busy;
    else result = dispatch(type, command.as<JsonObjectConst>(), source, response);
  }
  quiet = result == Error::Ok && source == Source::Serial && highRateCommand(type);
  if (quiet) return result;
  if (result == Error::Ok && type == 105) {
    if (!response.overflowed() && measureJson(response) + 2 <= FastStatusFrameSize && measureJson(response) < capacity) return result;
    response.clear(); result = Error::TooLarge;
  }
  if (!response.containsKey("T")) response["T"] = type;
  response["ok"] = result == Error::Ok; response["code"] = errorText(result);
  if (result == Error::SourceConflict) response["source"] = sourceText();
  if (result == Error::StartupLocked) { response["servo"] = state.faultServo; response["reason"] = faultText(state.fault); }
  if (response.overflowed() || measureJson(response) >= capacity) {
    response.clear(); response["T"] = type; response["ok"] = false; response["code"] = errorText(Error::TooLarge);
    result = Error::TooLarge; quiet = false;
  }
  return result;
}
Error processFrame(const char *frame, Source source, char *buffer, size_t capacity, bool &quiet) {
  Error result = prepareResponse(frame, source, capacity, quiet);
  if (!quiet) serializeJson(response, buffer, capacity);
  else if (capacity) buffer[0] = 0;
  return result;
}
Error processTaskFrame(const char *frame, Source source) {
  int type = -1;
  Error result = parseCommand(frame, type);
  // Internal task execution needs the result code, not a serialized acknowledgement.
  return result == Error::Ok ? dispatch(type, command.as<JsonObjectConst>(), source, response) : result;
}
void processSerialFrame(const char *frame) {
  bool quiet;
  prepareResponse(frame, Source::Serial, ResponseSize, quiet, true);
  // Single main-loop dispatcher: serialize before its shared JSON document can be reused.
  if (!quiet && !serialEnqueue(response)) ++state.droppedEvents;
}
#undef REQUIRE
}
