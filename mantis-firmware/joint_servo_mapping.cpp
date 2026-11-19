#include "joint_servo_mapping.h"
#include <math.h>
#include <string.h>

namespace mantis { namespace mapping {
const uint8_t ServoIds[5] = {11, 12, 13, 14, 15};
static const SmartGrip SmartA = {400, 180, 2, 200, 10, 50, 300};
const GripperProfile GripperA = {"GRIPPER_A_V1", 1699, 3200, 2.15, 2.15, 1501,
                                 MaxSpeed, MaxAcceleration, MinTorque, MaxTorque, 300, &SmartA};
const GripperProfile LegacyGripper = {"LEGACY_GRIPPER_V1", 1070, 2048, 1.5, TickRadians, 1,
                                      MaxSpeed, MaxAcceleration, MinTorque, MaxTorque, 300, nullptr};
const GripperProfile *active = nullptr;
const GripperProfile *findProfile(const char *name) {
  if (!name) return nullptr;
  if (!strcmp(name, GripperA.name)) return &GripperA;
  if (!strcmp(name, LegacyGripper.name)) return &LegacyGripper;
  return nullptr;
}
static constexpr int BodyRawMin[] = {0, 1023, 1023, 512}, BodyRawMax[] = {4095, 3071, 3071, 3071};
static constexpr double BodyMin[] = {-Pi, -Pi / 2, -Pi / 4}, BodyMax[] = {Pi, Pi / 2, Pi};
int rawMin(unsigned i) { return i < 4 ? BodyRawMin[i] : (active && i == 4 ? active->open : -1); }
int rawMax(unsigned i) { return i < 4 ? BodyRawMax[i] : (active && i == 4 ? active->closed : -1); }
double jointMin(unsigned j) { return j < 3 ? BodyMin[j] : 0; }
double jointMax(unsigned j) { return j < 3 ? BodyMax[j] : (active && j == 3 ? active->maxRadians : NAN); }

bool validRaw(unsigned i, int raw) { return active && i < 5 && raw >= rawMin(i) && raw <= rawMax(i); }
bool validRate(unsigned i, unsigned speed, unsigned acceleration) {
  if (!active || i >= 5) return false;
  return speed <= (i == 4 ? active->maxSpeed : MaxSpeed) &&
         acceleration <= (i == 4 ? active->maxAcceleration : MaxAcceleration);
}
bool validTargets(const int16_t raw[5]) {
  for (unsigned i = 0; i < 5; ++i) if (!validRaw(i, raw[i])) return false;
  return raw[1] + raw[2] == 2 * Middle;
}
bool toServos(const double q[4], int16_t raw[5]) {
  if (!active) return false;
  for (unsigned j = 0; j < 4; ++j)
    if (!isfinite(q[j]) || q[j] < jointMin(j) || q[j] > jointMax(j)) return false;
  int base = Middle - lround(q[0] / TickRadians);
  int shoulder = lround(q[1] / TickRadians);
  int elbow = ElbowOffset + lround(q[2] / TickRadians);
  // 底座与肘的正端各吸收一个不可表示的刻度。
  if (base == -1) base = 0;
  if (elbow == 3072) elbow = 3071;
  int16_t candidate[5] = {int16_t(base), int16_t(Middle + shoulder), int16_t(Middle - shoulder),
                          int16_t(elbow), int16_t(active->closed - lround(q[3] * active->unitTicks / active->unitRadians))};
  if (!validTargets(candidate)) return false;
  memcpy(raw, candidate, sizeof(candidate));
  return true;
}
void fromServos(const int16_t raw[5], double q[4]) {
  q[0] = (Middle - raw[0]) * TickRadians;
  q[1] = (raw[1] - Middle) * TickRadians;
  q[2] = (raw[3] - ElbowOffset) * TickRadians;
  q[3] = active ? (active->closed - raw[4]) * active->unitRadians / active->unitTicks : NAN;
}
void targetFromServos(const int16_t raw[5], double q[4]) {
  fromServos(raw, q);
  if (active && raw[4] == active->open) q[3] = active->maxRadians;
}
// 保存八位小数，向零截断可避免 JSON 四舍五入把端点写到命令范围外。
double recordedRadians(double angle) { return trunc(angle * 1e8) / 1e8; }
void legacyFeedback(const int16_t raw[5], double q[4]) {
  q[0] = Pi - raw[0] * TickRadians;
  q[1] = raw[1] * TickRadians - Pi;
  q[2] = raw[3] * TickRadians - Pi / 2;
  q[3] = active == &LegacyGripper ? raw[4] * TickRadians : 3 * Pi / 2 - raw[4] * TickRadians;
}
void initialJoints(double q[4]) {
  const int16_t raw[5] = {Middle, Middle, Middle, Middle, Middle};
  fromServos(raw, q);
}
double degreesToRadians(double degrees) { return degrees / 180.0 * Pi; }
bool degreesToMotion(double speed, double acceleration, uint16_t &s, uint8_t &a) {
  if (!isfinite(speed) || !isfinite(acceleration) || speed < 0 || acceleration < 0 ||
      speed > MaxSpeed * 360.0 / 4096.0 || acceleration > MaxAcceleration * 360.0 / 4096.0) return false;
  s = lround(speed / 360.0 * 4096.0);
  a = lround(acceleration / 360.0 * 4096.0);
  return true;
}
int shoulderError(const int16_t raw[5]) { return raw[1] + raw[2] - 2 * Middle; }
}}
