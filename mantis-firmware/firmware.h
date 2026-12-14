#pragma once
#include <Arduino.h>
#include <ArduinoJson.h>
#include "joint_servo_mapping.h"
#include "line_receiver.h"
#if ARDUINOJSON_VERSION_MAJOR != 6
#error Mantis requires ArduinoJson 6.19.4. Select that library version in Arduino IDE.
#endif

namespace mantis {
constexpr const char *FirmwareVersion = "1.2.0";
constexpr const char *ProtocolVersion = "json-v1";
constexpr const char *BuildId = __DATE__ " " __TIME__;
constexpr uint32_t FeedbackPeriodMs = 20, DiagnosticPeriodMs = 1000, JogTimeoutMs = 250;
constexpr uint32_t MaxFeedbackAgeMs = 150;
constexpr int ShoulderHoldError = 80;
constexpr size_t ResponseSize = 4096;
// T1051 含 CRLF 的线上硬上限；不含 T102/T105 下行、USB 和处理延迟。
constexpr size_t FastStatusFrameSize = 128;
// Budget slots, not native pointer bytes: 16-byte slots on ESP32, 32-byte slots in host tests.
// A 16-entry listing can contain legacy filenames longer than the new command name limit.
// Keep 5 KiB on ESP32: wire-size-valid listings peak at 4560 bytes in the boundary tests.
constexpr size_t ResponseJsonSlots = 192, ResponseJsonExtraBytes = 2048;
constexpr size_t ResponseJsonCapacity = JSON_OBJECT_SIZE(ResponseJsonSlots) + ResponseJsonExtraBytes;
enum class Error : uint8_t { Ok, Parse, FrameTooLong, Missing, Type, Range, Unsupported, SourceConflict,
  StartupLocked, NotReady, Stopped, Busy, Communication, StaleState, Io, NotFound, Exists, TooLarge,
  TaskForbidden, Timeout, MaintenanceRequired, TaskSchema, Internal };
enum class Source : uint8_t { Serial, Web, Task, Boot, Startup };
enum class Startup : uint8_t { Pending, Running, Ready, Failed };
enum class Fault : uint8_t { None, Stall, Communication, Timeout, Hold, Canceled, Range, Maintenance, Configuration };
enum class Grip : uint8_t { Idle, Gripping, Holding };
// Value 4 was the removed implicit arrival wait; preserve the other wire values.
enum class TaskPhase : uint8_t { Idle, Loading, Running, Delay, Done = 5, Failed, Stopped };
struct ServoState {
  int16_t position = 0, speed = 0, load = 0, currentRaw = 0;
  int16_t voltageRaw = 0, temperature = 0, mode = -1, torque = -1;
  bool online = false, diagnosticsOk = false;
  uint32_t sampledMs = 0, diagnosticsMs = 0;
};
struct Snapshot {
  ServoState servo[5];
  uint32_t number = 0, startedMs = 0, endedMs = 0;
};
struct Runtime {
  Startup startup = Startup::Pending;
  Fault fault = Fault::None;
  uint8_t faultServo = 0;
  const char *startupPhase = "power";
  bool stopped = false, webControl = false, fsReady = false, restartPending = false;
  bool targetsReady = false, powerOk = false, allOffline = false;
  bool powerPolled = false;
  uint32_t lastPowerPollMs = 0;
  uint8_t logLevel = 0;
  float voltage = 0, currentMa = 0;
  uint32_t powerMs = 0, lastTargetMs = 0, maxLoopUs = 0, droppedEvents = 0, allOfflineSince = 0;
  int16_t target[5] = {};
  uint16_t speed[5] = {};
  uint8_t acceleration[5] = {};
  ServoState live[5];
  Snapshot snapshot;
  Grip grip = Grip::Idle;
  int gripTarget = mapping::Middle, gripTorque = -1;
  TaskPhase taskPhase = TaskPhase::Idle;
  char taskName[25] = {};
  uint16_t taskStep = 0;
  Error taskError = Error::Ok;
  Error storageError = Error::Ok;
  unsigned storageCommand = 0;
  bool bootTask = false, profileRestart = false, hostInitPending = true;
  const mapping::GripperProfile *storedProfile = nullptr;
  uint32_t taskGeneration = 0;
};
extern Runtime state;
const char *errorText(Error e);
const char *faultText(Fault f);
const char *sourceText();
bool taskActive();
bool maintenanceBusy();
void event(const char *kind, Error error = Error::Ok, unsigned detail = 0);

void busInit();
bool busRead(unsigned index, bool diagnostics = false);
void busTick();
Error busSync(const int16_t raw[5], const uint16_t speed[5], const uint8_t acc[5]);
Error busStartupPosition(uint8_t id, int raw);
Error busStartupHoldShoulder();
Error busStartupHoldShoulders();
Error busStartupPresetFollower();
Error busStartupCenterShoulders();
Error busHoldCurrent();
Error busTorque(uint8_t id, bool enabled);
Error busTorqueLimit(uint8_t id, unsigned limit, bool verifyCached = false);
Error busPid(uint8_t id, unsigned p, unsigned i, int d = -1);
unsigned defaultServoP(uint8_t id);
Error busMiddle(uint8_t id);
Error busMaintenance(uint8_t id, uint8_t newId);
Error busInspect(uint8_t id, JsonObject out);
int busReadTorque(uint8_t id);

Error admitMotion(Source source);
Error moveJoints(const double q[4], uint16_t speed, uint8_t acc, Source source, int joint = -1);
Error moveRaw(uint8_t id, int raw, uint16_t speed, uint8_t acc, Source source);
Error setTorque(uint8_t id, bool enabled, Source source = Source::Serial);
Error setJointTorque(unsigned joint, unsigned limit);
Error jog(unsigned joint, unsigned direction, unsigned speed, Source source);
void motionTick();
void stopJog();
Error stopMotion();
bool actualJoints(double q[4], uint32_t maxAgeMs = MaxFeedbackAgeMs);
bool actualTarget(double q[4]);
bool clampMeasuredRaw(int16_t raw[5]);
void resetGrip(int raw);
void seedTargets(bool preserveHomedGoals = false);

bool loadProfile();
Error storeProfile(const mapping::GripperProfile &next);
Error resetConfiguration(bool factory);
bool startupRun();
void latchStartupFailure(uint8_t id, Fault reason);
void startupService(bool waitingForPower = false);

Error processFrame(const char *frame, Source source, char *response, size_t capacity, bool &quiet);
Error processTaskFrame(const char *frame, Source source);
void processSerialFrame(const char *frame);
bool taskCommandAllowed(int type);
bool highRateCommand(int type);
void fillStatus(JsonDocument &out);
void fillDetailedStatus(JsonDocument &out);
void fillInfo(JsonDocument &out);

void serialInit();
void serialTick();
bool serialEnqueue(const char *line);
bool serialEnqueue(const JsonDocument &document);
bool serialReplyAvailable(size_t required = ResponseSize + 1);
void serialFlushTick();

void storageInit();
void storageTick();
bool storageBusy();
Error storageCommand(JsonObjectConst command, JsonDocument &response);
Error startTask(const char *name, int times, bool boot = false, int onlyStep = 0);
void taskTick();
void delayTask(uint32_t duration);
void stopTask();
void startBootTask();

void networkInit();
void networkTick();
Error networkCommand(JsonObjectConst command, Source source, JsonDocument &response);
void networkInfo(JsonObject out);
uint8_t wifiMode();
bool webRunning();
void networkAddress(char *out, size_t size);
void displayInit();
void displayTick();
void samplePower();
void firmwareSetup();
void firmwareLoop();
}
