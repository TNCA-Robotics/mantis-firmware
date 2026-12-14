#pragma once
#include "Arduino.h"
#include <array>
#include <set>
constexpr int SMS_STS_TORQUE_ENABLE=40, SMS_STS_TORQUE_LIMIT_L=48, SMS_STS_ID=5, SMS_STS_LOCK=55;
namespace fakebus {
struct Device { int pos=2047, goal=2047, speed=0, load=0, current=0, volts=120, temp=25, mode=0, torque=1, limit=1000, p=16, i=0, d=0; bool locked=true; uint8_t alarm=0; };
inline std::array<Device,254> devices;
inline std::set<int> online;
inline std::vector<std::string> operations;
inline std::vector<uint32_t> operationMs;
inline std::array<unsigned,254> feedbackFailures;
inline std::array<unsigned,254> positionAckFailures;
inline bool calibrationAckLost=false;
inline int shoulderSag=0, calibrationOffset=0;
inline uint32_t shoulderMoveMs=0, shoulderMoveBegan=0;
inline int shoulderMoveFrom=2047, shoulderMoveTo=2047;
inline bool shoulderMoving=false;
inline std::vector<int> shoulderAtCalibration;
inline void (*onFeedback)(int)=nullptr;
inline void (*onPowerTick)()=nullptr;
inline int blockedId=0, currentWhenBlocked=0, driftWhenMoving=0, driftAmount=85, failWhenMoving=0, syncCount=0, reads=0, modeReads=0, eepromUnlocks=0;
inline int maxEepromTimeout=0;
inline bool pidReadFail=false;
inline std::array<unsigned,254> pingFailures, torqueFailures, limitFailures;
inline std::array<unsigned,256> registerWrites;
inline int ignoredLimit=0, lockFailures=0, unlockAckLost=0, ignoredRegister=0;
inline void reset() {
  devices={}; for(int id=11;id<=14;++id) devices[id].p=32; devices[15].p=16;
  feedbackFailures={}; positionAckFailures={}; calibrationAckLost=false; shoulderSag=calibrationOffset=0;
  shoulderMoveMs=shoulderMoveBegan=0; shoulderMoving=false; shoulderAtCalibration.clear();
  onFeedback=nullptr; onPowerTick=nullptr; online={11,12,13,14,15}; operations.clear();
  blockedId=currentWhenBlocked=driftWhenMoving=failWhenMoving=syncCount=reads=modeReads=eepromUnlocks=maxEepromTimeout=0;
  driftAmount=85; pidReadFail=false;
  pingFailures={}; torqueFailures={}; limitFailures={}; registerWrites={};
  ignoredLimit=lockFailures=unlockAckLost=ignoredRegister=0;
}
inline void op(const char *name,int id,int value) { if(operations.empty())operationMs.clear(); operationMs.push_back(millis()); operations.push_back(std::string(name)+":"+std::to_string(id)+":"+std::to_string(value)); }
inline void advanceShoulder() {
  if(!shoulderMoving) return;
  const uint32_t elapsed=min(uint32_t(millis()-shoulderMoveBegan),shoulderMoveMs);
  const int previous=devices[12].pos;
  devices[12].pos=shoulderMoveFrom+(shoulderMoveTo-shoulderMoveFrom)*int(elapsed)/int(shoulderMoveMs);
  if(!devices[13].torque) devices[13].pos-=devices[12].pos-previous;
  shoulderMoving=elapsed<shoulderMoveMs;
  devices[12].speed=shoulderMoving?1:0;
}
}
class SMS_STS {
  int selected=11;
  bool reply(int id) {
    if(!fakebus::online.count(id)) { Error=0; return false; }
    Error=fakebus::devices[id].alarm;
    return true;
  }
public:
  uint8_t Error=0;
  int IOTimeOut=100; FakeSerial *pSerial=nullptr;
  int FeedBack(int id) { ++fakebus::reads; selected=id; fakebus::advanceShoulder(); if(fakebus::onFeedback)fakebus::onFeedback(id); if(fakebus::feedbackFailures[id]){--fakebus::feedbackFailures[id];return -1;} return reply(id)?15:-1; }
  int ReadPos(int) { return fakebus::devices[selected].pos; }
  int ReadSpeed(int) { return fakebus::devices[selected].speed; }
  int ReadLoad(int) { return fakebus::devices[selected].load; }
  int ReadCurrent(int) { return fakebus::devices[selected].current; }
  int ReadVoltage(int) { return fakebus::devices[selected].volts; }
  int ReadTemper(int) { return fakebus::devices[selected].temp; }
  int ReadMode(int id) { ++fakebus::modeReads; if(id<0) std::abort(); return reply(id)?fakebus::devices[id].mode:-1; }
  int Ping(int id) {
    if(fakebus::pingFailures[id]) { --fakebus::pingFailures[id]; return -1; }
    return reply(id)?id:-1;
  }
  int readByte(int id,int reg) {
    if(!reply(id)) return -1;
    if(fakebus::pidReadFail && (reg==21||reg==22||reg==23)) return -1;
    auto &s=fakebus::devices[id];
    return reg==SMS_STS_LOCK?s.locked:reg==40?s.torque:reg==21?s.p:reg==23?s.i:reg==22?s.d:0;
  }
  int readWord(int id,int reg) {
    return reply(id)&&reg==SMS_STS_TORQUE_LIMIT_L?fakebus::devices[id].limit:-1;
  }
  int writeByte(int id,int reg,int value) {
    if(!reply(id)) return -1;
    auto &s=fakebus::devices[id];
    ++fakebus::registerWrites[reg];
    if(s.locked || fakebus::ignoredRegister==reg) return 1;
    if(reg==5){fakebus::devices[value]=s;fakebus::online.erase(id);fakebus::online.insert(value);}
    else if(reg==21)s.p=value;else if(reg==23)s.i=value;else if(reg==22)s.d=value;
    return 1;
  }
  int writeWord(int id,int,int value) {
    if(!reply(id)) return -1;
    if(fakebus::limitFailures[id]) { --fakebus::limitFailures[id]; return -1; }
    if(fakebus::ignoredLimit!=id) fakebus::devices[id].limit=value;
    fakebus::op("limit",id,value);
    return 1;
  }
  int EnableTorque(int id,int value) {
    if(!reply(id)) return -1;
    if(fakebus::torqueFailures[id]) { --fakebus::torqueFailures[id]; return -1; }
    fakebus::devices[id].torque=value;fakebus::op("torque",id,value);return 1;
  }
  int unLockEprom(int id) {
    if(!reply(id)) return -1;
    ++fakebus::eepromUnlocks; fakebus::maxEepromTimeout=max(fakebus::maxEepromTimeout,IOTimeOut);
    fakebus::devices[id].locked=false;
    if(fakebus::unlockAckLost) { --fakebus::unlockAckLost; return -1; }
    return 1;
  }
  int LockEprom(int id) {
    if(!reply(id)) return -1;
    if(fakebus::lockFailures) { --fakebus::lockFailures; return -1; }
    fakebus::devices[id].locked=true; return 1;
  }
  int CalibrationOfs(int id) { if(!reply(id))return -1; fakebus::maxEepromTimeout=max(fakebus::maxEepromTimeout,IOTimeOut); fakebus::shoulderAtCalibration.push_back(fakebus::devices[12].pos);fakebus::devices[id].goal=2048;fakebus::devices[id].pos=2048+fakebus::calibrationOffset;fakebus::op("center",id,2048);return fakebus::calibrationAckLost?-1:1; }
  int WritePosEx(int id,int pos,int,int) {
    if(!reply(id))return -1;
    fakebus::advanceShoulder(); fakebus::devices[id].goal=pos;
    const int previous=fakebus::devices[id].pos;
    fakebus::op("position",id,pos); if(fakebus::blockedId!=id)fakebus::devices[id].pos=pos;
    else fakebus::devices[id].current=fakebus::currentWhenBlocked;
    if(id==12 && fakebus::shoulderSag && !fakebus::devices[13].torque) {
      if(fakebus::blockedId!=id)fakebus::devices[id].pos+=fakebus::shoulderSag;
      if(fakebus::blockedId!=id && fakebus::shoulderMoveMs) {
        fakebus::shoulderMoveFrom=previous; fakebus::shoulderMoveTo=fakebus::devices[id].pos;
        fakebus::shoulderMoveBegan=millis(); fakebus::shoulderMoving=true;
        fakebus::devices[id].pos=previous; fakebus::devices[id].speed=1;
      }
      // Passive follower turns in the opposite direction on the same joint.
      fakebus::devices[13].pos-=fakebus::devices[id].pos-previous;
    }
    if(fakebus::driftWhenMoving==id)fakebus::devices[12].pos+=fakebus::driftAmount;
    if(fakebus::failWhenMoving==id)fakebus::online.erase(id);
    if(fakebus::positionAckFailures[id]) { --fakebus::positionAckFailures[id]; return -1; }
    return 1;
  }
  void SyncWritePosEx(uint8_t *ids,int count,int16_t *pos,uint16_t *,uint8_t *) {
    ++fakebus::syncCount;
    for(int i=0;i<count;++i) if(fakebus::online.count(ids[i])) {
      fakebus::devices[ids[i]].goal=pos[i];
      if(fakebus::blockedId!=ids[i]&&fakebus::devices[ids[i]].torque)fakebus::devices[ids[i]].pos=pos[i];
    }
  }
};
