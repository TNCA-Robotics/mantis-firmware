#include "firmware.h"
#include "SCServo.h"
namespace mantis {
void displayInit(){}
void displayTick(){}
void samplePower(){ if(fakebus::onPowerTick) fakebus::onPowerTick(); }
}
