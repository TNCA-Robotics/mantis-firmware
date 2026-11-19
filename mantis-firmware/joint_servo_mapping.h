#pragma once
#include <stdint.h>

namespace mantis { namespace mapping {
constexpr double Pi = 3.14159265358979323846;
constexpr double TickRadians = 2.0 * Pi / 4096.0;
constexpr int16_t Middle = 2047, ElbowOffset = 1024;
constexpr uint16_t MaxSpeed = 4096, InitSpeed = 600;
constexpr uint8_t MaxAcceleration = 254, InitAcceleration = 20;
constexpr unsigned MinTorque = 50, MaxTorque = 1000;

struct SmartGrip {
  int closeTorque, holdTorque, repeatTicks, load, stableTicks;
  uint32_t pollMs, stableMs;
};
struct GripperProfile {
  const char *name;
  int16_t open, closed;
  double maxRadians, unitRadians;
  unsigned unitTicks;
  unsigned maxSpeed, maxAcceleration, minTorque, maxTorque, normalTorque;
  const SmartGrip *smart;
};
extern const GripperProfile GripperA, LegacyGripper;
extern const GripperProfile *active;
const GripperProfile *findProfile(const char *name);
extern const uint8_t ServoIds[5];
int rawMin(unsigned index);
int rawMax(unsigned index);
double jointMin(unsigned joint);
double jointMax(unsigned joint);
bool validRaw(unsigned index, int raw);
bool validTargets(const int16_t raw[5]);
bool validRate(unsigned index, unsigned speed, unsigned acceleration);
bool toServos(const double q[4], int16_t raw[5]);
void fromServos(const int16_t raw[5], double q[4]);
void targetFromServos(const int16_t raw[5], double q[4]);
double recordedRadians(double angle);
void legacyFeedback(const int16_t raw[5], double q[4]);
void initialJoints(double q[4]);
double degreesToRadians(double degrees);
bool degreesToMotion(double speed, double acceleration, uint16_t &rawSpeed, uint8_t &rawAcceleration);
int shoulderError(const int16_t raw[5]);
}}
