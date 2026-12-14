#include "firmware.h"
#include "SCServo.h"
namespace mantis {
void displayInit(){}
void displayTick(){}
void powerTick(){ if(fakebus::onPowerTick) fakebus::onPowerTick(); }
}
