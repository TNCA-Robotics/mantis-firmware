#include "firmware.h"
#include <string.h>

namespace mantis {
static LineReceiver receiver;
static char tx[8192];
static size_t txHead = 0, txTail = 0;
static uint32_t restartAt = 0;
static size_t freeTx() { return (txTail + sizeof(tx) - txHead - 1) % sizeof(tx); }
bool serialReplyAvailable(size_t required) { return freeTx() >= required; }
void serialInit() { Serial.setRxBufferSize(4096); Serial.begin(115200); }
bool serialEnqueue(const char *line) {
  size_t length = strlen(line);
  if (length + 2 > freeTx()) return false;
  for (size_t i = 0; i < length; ++i) { tx[txHead] = line[i]; txHead = (txHead + 1) % sizeof(tx); }
  tx[txHead] = '\r'; txHead = (txHead + 1) % sizeof(tx);
  tx[txHead] = '\n'; txHead = (txHead + 1) % sizeof(tx);
  return true;
}
bool serialEnqueue(const JsonDocument &document) {
  // Preflight the complete frame; write straight into the existing ring, without a 4 KiB staging copy.
  if (measureJson(document) + 2 > freeTx()) return false;
  struct RingWriter {
    size_t write(uint8_t c) { tx[txHead] = char(c); txHead = (txHead + 1) % sizeof(tx); return 1; }
    size_t write(const uint8_t *data, size_t count) { for (size_t i = 0; i < count; ++i) write(data[i]); return count; }
  } writer;
  serializeJson(document, writer); writer.write('\r'); writer.write('\n');
  return true;
}
void requestRestart() {
  if (state.restartPending) return;
  state.restartPending = true; restartAt = millis() + 500; if (!restartAt) restartAt = 1;
}
void serialFlushTick() {
  if (txTail != txHead) {
    size_t count = txHead > txTail ? txHead - txTail : sizeof(tx) - txTail;
    count = min(count, size_t(max(0, Serial.availableForWrite())));
    if (count) txTail = (txTail + Serial.write(reinterpret_cast<uint8_t *>(tx + txTail), count)) % sizeof(tx);
  }
  if (restartAt && int32_t(millis() - restartAt) >= 0 &&
      (txTail == txHead || int32_t(millis() - restartAt) >= 1000)) ESP.restart();
}
void serialTick() {
  // Bound each turn; no RTOS task, no unbounded String and no 50-frame stale-motion queue.
  unsigned bytes = 0;
  while (Serial.available() && bytes++ < 256) {
    FrameResult result = receiver.push(char(Serial.read()));
    if (result == FrameResult::None) continue;
    if (result != FrameResult::Ready) {
      serialEnqueue(result == FrameResult::TooLong ? "{\"ok\":false,\"code\":\"E_FRAME_TOO_LONG\"}" : "{\"ok\":false,\"code\":\"E_JSON\"}");
    } else {
      processSerialFrame(receiver.data);
    }
    break; // At most one complete command per turn.
  }
  static uint32_t lastTelemetry = 0;
  if (state.logLevel == 1 && uint32_t(millis() - lastTelemetry) >= 5000 && freeTx() >= ResponseSize) {
    lastTelemetry = millis(); event("diagnostic", Error::Ok, state.snapshot.number);
  }
  if (state.logLevel == 2 && uint32_t(millis() - lastTelemetry) >= 500 && freeTx() >= ResponseSize) {
    lastTelemetry = millis(); processSerialFrame("{\"T\":105}");
  }
}
}
