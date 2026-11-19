#pragma once
#include "Arduino.h"
#include <array>
#include <set>
constexpr int SMS_STS_TORQUE_ENABLE=40, SMS_STS_TORQUE_LIMIT_L=48, SMS_STS_ID=5;
namespace fakebus {
struct Device { int pos=2047, speed=0, load=0, current=0, volts=120, temp=25, mode=0, torque=1, limit=1000, p=16, i=0, d=0; };
inline std::array<Device,254> devices;
inline std::set<int> online;
inline std::vector<std::string> operations;
inline std::vector<uint32_t> operationMs;
inline std::array<unsigned,254> feedbackFailures;
inline bool calibrationAckLost=false;
inline int blockedId=0, currentWhenBlocked=0, driftWhenMoving=0, failWhenMoving=0, syncCount=0, reads=0, modeReads=0;
inline void reset() { devices={}; feedbackFailures={}; calibrationAckLost=false; online={11,12,13,14,15}; operations.clear(); blockedId=currentWhenBlocked=driftWhenMoving=failWhenMoving=syncCount=reads=modeReads=0; }
inline void op(const char *name,int id,int value) { if(operations.empty())operationMs.clear(); operationMs.push_back(millis()); operations.push_back(std::string(name)+":"+std::to_string(id)+":"+std::to_string(value)); }
}
class SMS_STS {
  int selected=11;
public:
  int Error=0, IOTimeOut=100; FakeSerial *pSerial=nullptr;
  int FeedBack(int id) { ++fakebus::reads; selected=id; if(fakebus::feedbackFailures[id]){--fakebus::feedbackFailures[id];return -1;} return fakebus::online.count(id)?15:-1; }
  int ReadPos(int) { return fakebus::devices[selected].pos; }
  int ReadSpeed(int) { return fakebus::devices[selected].speed; }
  int ReadLoad(int) { return fakebus::devices[selected].load; }
  int ReadCurrent(int) { return fakebus::devices[selected].current; }
  int ReadVoltage(int) { return fakebus::devices[selected].volts; }
  int ReadTemper(int) { return fakebus::devices[selected].temp; }
  int ReadMode(int id) { ++fakebus::modeReads; if(id<0) std::abort(); return fakebus::online.count(id)?fakebus::devices[id].mode:-1; }
  int Ping(int id) { return fakebus::online.count(id)?id:-1; }
  int readByte(int id,int reg) { if(!fakebus::online.count(id)) return -1; auto &s=fakebus::devices[id]; return reg==40?s.torque:reg==21?s.p:reg==23?s.i:reg==22?s.d:0; }
  int writeByte(int id,int reg,int value) { if(!fakebus::online.count(id)) return -1; auto &s=fakebus::devices[id]; if(reg==5){fakebus::devices[value]=s;fakebus::online.erase(id);fakebus::online.insert(value);}else if(reg==21)s.p=value;else if(reg==23)s.i=value;else if(reg==22)s.d=value; return 1; }
  int writeWord(int id,int,int value) { if(!fakebus::online.count(id))return -1; fakebus::devices[id].limit=value;fakebus::op("limit",id,value);return 1; }
  int EnableTorque(int id,int value) { if(!fakebus::online.count(id))return -1;fakebus::devices[id].torque=value;fakebus::op("torque",id,value);return 1; }
  int unLockEprom(int id) { return fakebus::online.count(id)?1:-1; }
  int LockEprom(int id) { return fakebus::online.count(id)?1:-1; }
  int CalibrationOfs(int id) { if(!fakebus::online.count(id))return -1; fakebus::devices[id].pos=2047;fakebus::op("center",id,2047);return fakebus::calibrationAckLost?-1:1; }
  int WritePosEx(int id,int pos,int,int) {
    if(!fakebus::online.count(id))return -1;
    fakebus::op("position",id,pos); if(fakebus::blockedId!=id)fakebus::devices[id].pos=pos;
    else fakebus::devices[id].current=fakebus::currentWhenBlocked;
    if(fakebus::driftWhenMoving==id)fakebus::devices[12].pos+=41;
    if(fakebus::failWhenMoving==id)fakebus::online.erase(id);
    return 1;
  }
  void SyncWritePosEx(uint8_t *ids,int count,int16_t *pos,uint16_t *,uint8_t *) {
    ++fakebus::syncCount;
    for(int i=0;i<count;++i) if(fakebus::online.count(ids[i])&&fakebus::blockedId!=ids[i]&&fakebus::devices[ids[i]].torque)fakebus::devices[ids[i]].pos=pos[i];
  }
};
