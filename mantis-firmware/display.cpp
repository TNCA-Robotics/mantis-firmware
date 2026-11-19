#include "firmware.h"
#include <Wire.h>
#include <INA219_WE.h>
#include <Adafruit_SSD1306.h>

namespace mantis {
static INA219_WE power(0x42);
static Adafruit_SSD1306 oled(128, 32, &Wire, -1);
static bool oledReady = false, powerReady = false;
static int transferOffset = -1;
static uint32_t lastDisplay = 0, lastPower = 0;
void displayInit() {
  Wire.begin(32, 33);
  Wire.setTimeOut(5);
  oledReady = oled.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  if (oledReady) { oled.setTextSize(1); oled.setTextColor(SSD1306_WHITE); oled.clearDisplay(); }
  Wire.setClock(400000);
  powerReady = power.init();
  if (powerReady) {
    power.setADCMode(BIT_MODE_9); power.setPGain(PG_320); power.setBusRange(BRNG_16);
    power.setShuntSizeInOhms(0.01); // Physical board baseline.
  }
}
void powerTick() {
  if (!powerReady || (lastPower && uint32_t(millis() - lastPower) < 1000)) return;
  lastPower = millis();
  Wire.beginTransmission(0x42);
  if (Wire.endTransmission() != 0) { state.powerOk = false; return; }
  state.voltage = power.getBusVoltage_V() + power.getShuntVoltage_mV() / 1000;
  state.currentMa = power.getCurrent_mA(); state.powerOk = !power.getOverflow(); state.powerMs = millis();
}
static void render() {
  oled.clearDisplay(); oled.setCursor(0, 0);
  char line[32];
  if (state.startup == Startup::Failed) {
    oled.println("Mantis STARTUP FAILED");
    snprintf(line, sizeof(line), "Servo %u", state.faultServo); oled.println(line);
    oled.println(faultText(state.fault)); oled.println(state.startupPhase); return;
  }
  if (state.startup != Startup::Ready) {
    oled.print("Mantis "); oled.println(FirmwareVersion); oled.println(state.startupPhase);
    snprintf(line, sizeof(line), "Servos %d%d%d%d%d", state.live[0].online, state.live[1].online,
      state.live[2].online, state.live[3].online, state.live[4].online); oled.println(line);
    snprintf(line, sizeof(line), "Power %.2fV", double(state.voltage)); oled.println(line); return;
  }
  if (!wifiMode() || (millis() / 3000) % 2 == 0) {
    snprintf(line, sizeof(line), "Mantis %s", FirmwareVersion);
  } else { networkAddress(line, sizeof(line)); }
  oled.println(line);
  // 21 characters at text size 1 fit the 128-pixel row without wrapping.
  const char *control = taskActive() ? sourceText() : (state.webControl ? "Mantis web" : "serial");
  snprintf(line, sizeof(line), "Control via %s", control); oled.println(line);
  const char *modes[] = {"OFF", "AP", "STA", "AP+STA"};
  snprintf(line, sizeof(line), "WiFi %s Web %s", modes[wifiMode()], webRunning() ? "ON" : "OFF"); oled.println(line);
  const char *tasks[] = {"IDLE", "LOAD", "RUN", "DELAY", "WAIT", "DONE", "FAIL", "STOP"};
  snprintf(line, sizeof(line), "Task %s V%.1f %s", tasks[unsigned(state.taskPhase)], double(state.voltage),
    !state.powerOk ? "?" : (state.voltage > 12.9f ? "HIGH" : (state.voltage < 6 ? "LOW" : ""))); oled.println(line);
}
void displayTick() {
  if (!oledReady) return;
  if (transferOffset < 0) {
    if (lastDisplay && uint32_t(millis() - lastDisplay) < 1000) return;
    lastDisplay = millis(); render();
    Wire.beginTransmission(0x3C); Wire.write(uint8_t(0));
    const uint8_t address[] = {0x21, 0, 127, 0x22, 0, 3}; Wire.write(address, sizeof(address));
    if (Wire.endTransmission() != 0) return;
    transferOffset = 0; return;
  }
  // Transfer only 16 display bytes per loop. Never block on a complete 512-byte frame.
  Wire.beginTransmission(0x3C); Wire.write(uint8_t(0x40));
  Wire.write(oled.getBuffer() + transferOffset, 16);
  if (Wire.endTransmission() != 0) { transferOffset = -1; return; }
  transferOffset += 16;
  if (transferOffset == 512) transferOffset = -1;
}
}
