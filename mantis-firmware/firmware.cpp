#include "firmware.h"
#include <esp_log.h>
#include <driver/gpio.h>

namespace mantis {
Runtime state;
const char *errorText(Error e) {
  switch (e) {
  case Error::Ok: return "OK"; case Error::Parse: return "E_JSON";
  case Error::FrameTooLong: return "E_FRAME_TOO_LONG"; case Error::Missing: return "E_MISSING_FIELD";
  case Error::Type: return "E_FIELD_TYPE"; case Error::Range: return "E_RANGE";
  case Error::Unsupported: return "E_UNSUPPORTED"; case Error::SourceConflict: return "E_CONTROL_SOURCE";
  case Error::StartupLocked: return "E_STARTUP_LOCKED"; case Error::NotReady: return "E_NOT_READY";
  case Error::Stopped: return "E_STOPPED"; case Error::Busy: return "E_BUSY";
  case Error::Communication: return "E_SERVO_COMM"; case Error::StaleState: return "E_STALE_STATE";
  case Error::Io: return "E_STORAGE"; case Error::NotFound: return "E_NOT_FOUND";
  case Error::Exists: return "E_EXISTS"; case Error::TooLarge: return "E_CAPACITY";
  case Error::TaskForbidden: return "E_TASK_COMMAND"; case Error::Timeout: return "E_TIMEOUT";
  case Error::TaskSchema: return "E_TASK_SCHEMA";
  case Error::MaintenanceRequired: return "E_REBOOT_REQUIRED"; default: return "E_INTERNAL";
  }
}
const char *faultText(Fault f) {
  switch (f) {
  case Fault::None: return "none"; case Fault::Stall: return "jam/overcurrent";
  case Fault::Communication: return "communication"; case Fault::Timeout: return "move timeout";
  case Fault::Hold: return "shoulder hold"; case Fault::Canceled: return "canceled";
  case Fault::Configuration: return "gripper configuration";
  case Fault::Range: return "raw range"; default: return "maintenance";
  }
}
bool taskActive() {
  return state.taskPhase == TaskPhase::Loading || state.taskPhase == TaskPhase::Running ||
    state.taskPhase == TaskPhase::Delay;
}
const char *sourceText() { return taskActive() ? (state.bootTask ? "boot" : "task") : (state.webControl ? "web" : "serial"); }
void event(const char *kind, Error result, unsigned detail) {
  StaticJsonDocument<256> doc;
  doc["event"] = kind; doc["product"] = "Mantis"; doc["code"] = errorText(result);
  doc["detail"] = detail; doc["ms"] = millis();
  if (state.startup == Startup::Failed) { doc["phase"] = state.startupPhase; doc["servo"] = state.faultServo; doc["reason"] = faultText(state.fault); }
  char buffer[384]; serializeJson(doc, buffer, sizeof(buffer));
  if (!serialEnqueue(buffer)) ++state.droppedEvents;
}
static void powerTick(bool waitingForPower = false) {
  const bool offline = state.startup == Startup::Ready && state.allOffline;
  const uint32_t period = waitingForPower || offline ? 100 : 1000;
  const uint32_t now = millis();
  if (state.powerPolled && uint32_t(now - state.lastPowerPollMs) < period) return;
  // Rate-limit failed I2C attempts too, without changing the last valid sample time.
  state.powerPolled = true;
  state.lastPowerPollMs = now;
  samplePower();
}
void startupService(bool waitingForPower) { serialFlushTick(); serialTick(); powerTick(waitingForPower); displayTick(); }
void firmwareSetup() {
  // First executable action: all six retired driver outputs LOW, no PWM attachment.
  const uint8_t pins[] = {25, 17, 21, 22, 23, 26};
  // Core 3.x digitalWrite() ignores a pin before pinMode(). Set the IDF latch before enabling output.
  for (uint8_t pin : pins) { gpio_set_level(static_cast<gpio_num_t>(pin), 0); gpio_set_direction(static_cast<gpio_num_t>(pin), GPIO_MODE_OUTPUT); }
  esp_log_level_set("*", ESP_LOG_NONE); // SDK logs cannot interleave application JSON frames.
  serialInit(); displayInit(); storageInit();
  state.startupPhase = "servo power";
  uint32_t began = millis();
  while (uint32_t(millis() - began) < 1700) { startupService(); delay(1); }
  powerTick(); busInit();
  bool ready = startupRun();
  networkInit();
  if (ready) startBootTask();
}
void firmwareLoop() {
  uint32_t began = micros();
  serialFlushTick(); serialTick();
  busTick(); motionTick();
  networkTick(); storageTick(); taskTick();
  powerTick(); displayTick(); serialFlushTick();
  state.maxLoopUs = max(state.maxLoopUs, uint32_t(micros() - began));
  delay(1);
}
}
