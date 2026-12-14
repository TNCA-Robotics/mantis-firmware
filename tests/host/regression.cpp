#include "firmware.h"
#include "command_validation.h"
#include "SCServo.h"
#include "LittleFS.h"
#include "WiFi.h"
#include "nvs.h"
#include "driver/gpio.h"
#include <iostream>
#include <sstream>
#include <limits>
#include <functional>
using namespace mantis;
static unsigned assertions=0, cases=0;
#define VERIFY(x) do {++assertions; if(!(x)){std::cerr<<"FAIL "<<__FILE__<<":"<<__LINE__<<" " #x "\n";std::exit(1);}}while(0)
static char reply[ResponseSize]; static bool quiet=false;
static Error command(const std::string &c,Source source=Source::Serial){return processFrame(c.c_str(),source,reply,sizeof(reply),quiet);}
static void refresh(){for(unsigned i=0;i<5;++i){busRead(i,true);state.snapshot.servo[i]=state.live[i];}++state.snapshot.number;state.snapshot.startedMs=state.snapshot.endedMs=millis();}
static void reset(bool ready=true){
  stopJog();stopTask();while(storageBusy())storageTick();for(int i=0;i<5;++i)serialFlushTick();
  state=Runtime();fakeMs+=10000;fakebus::reset();busInit();
  fakenvs::strings.clear(); fakenvs::counters.clear(); fakenvs::failRead=false; VERIFY(loadProfile());
  for(int id=11;id<=15;++id)busTorqueLimit(id,555);
  fakebus::operations.clear();fakefs::files.clear();fakefs::failWrite=fakefs::failRename=fakefs::failRead=false;
  Serial.writeCapacity=4096;
  Serial.input.clear();Serial.output.clear();storageInit();
  if(ready){state.startup=Startup::Ready;refresh();seedTargets();}
}
static void setDistinctServoPositions(){for(int id=11;id<=15;++id)fakebus::devices[id].pos=1800+id;}
static void verifyFailureHold(){
  for(int id=11;id<=15;++id){
    const std::string expected="position:"+std::to_string(id)+":"+std::to_string(fakebus::devices[id].pos);
    bool found=false;for(const auto &op:fakebus::operations)if(op==expected)found=true;VERIFY(found);
  }
  for(const auto &op:fakebus::operations)VERIFY(op.find("center:")!=0);
}
static void ticks(unsigned n){while(n--){++fakeMs;busTick();motionTick();storageTick();taskTick();serialFlushTick();}}
static void run(const char *name,const std::function<void()> &test){test();++cases;std::cout<<"PASS "<<name<<"\n";}
static std::string step(double b=0){return "{\"T\":102,\"base\":"+std::to_string(b)+",\"shoulder\":0,\"elbow\":1,\"hand\":1,\"spd\":600,\"acc\":20}";}
static void flushEdit(){unsigned n=0;while(storageBusy()&&n++<200){
  size_t r=fakefs::readBytes,w=fakefs::writeBytes;storageTick();++fakeMs;
  VERIFY(fakefs::readBytes-r<=256&&fakefs::writeBytes-w<=256);
}VERIFY(!storageBusy());}
static void waitTask(){unsigned n=0;while(taskActive()&&n++<40000)ticks(1);VERIFY(!taskActive());}
static std::string httpRequest(const std::string &text){fakenet::input=text;fakenet::output.clear();fakenet::pending=true;for(unsigned n=0;n<1600;++n){networkTick();++fakeMs;if(!fakenet::pending&&!fakenet::connected)break;}return fakenet::output;}
static std::string httpPost(const std::string &body){return "POST /command HTTP/1.1\r\nHost: 192.168.4.1\r\nContent-Type: application/json\r\nContent-Length: "+std::to_string(body.size())+"\r\n\r\n"+body;}
static size_t jsonSlots(JsonVariantConst v){
  size_t n=0;
  if(v.is<JsonObjectConst>())for(JsonPairConst item:v.as<JsonObjectConst>())n+=1+jsonSlots(item.value());
  else if(v.is<JsonArrayConst>())for(JsonVariantConst item:v.as<JsonArrayConst>())n+=1+jsonSlots(item);
  return n;
}
static void checkPool(const char *label,JsonDocument &d){
  d["ok"]=true;d["code"]="OK";
  const size_t slots=jsonSlots(d.as<JsonVariantConst>()),strings=d.memoryUsage()-JSON_OBJECT_SIZE(slots);
  VERIFY(!d.overflowed());VERIFY(d.memoryUsage()<=ResponseJsonCapacity);VERIFY(measureJson(d)<ResponseSize);
  VERIFY(slots*16+strings<=ResponseJsonSlots*16+ResponseJsonExtraBytes);
  std::cout<<"POOL "<<label<<" slots="<<slots<<" string_bytes="<<strings<<" esp32_pool_bytes="<<(slots*16+strings)<<" wire_bytes="<<measureJson(d)<<"\n";
}
int main(){
run("logical and physical endpoints for both grippers",[]{
  for (auto profile : {&mapping::GripperA, &mapping::LegacyGripper}) {
    mapping::active = profile;
    double q[] = {-mapping::Pi, -mapping::Pi/2, -mapping::Pi/4, 0};
    int16_t raw[5]; VERIFY(mapping::toServos(q,raw));
    VERIFY(raw[0]==4095 && raw[1]==1023 && raw[2]==3071 && raw[3]==512 && raw[4]==profile->closed);
    for (unsigned j=0;j<4;++j) q[j]=mapping::jointMax(j);
    VERIFY(mapping::toServos(q,raw));
    VERIFY(raw[0]==0 && raw[1]==3071 && raw[2]==1023 && raw[3]==3071 && raw[4]==profile->open);
    for (unsigned j=0;j<4;++j) {
      q[j]=std::nextafter(mapping::jointMax(j),INFINITY); VERIFY(!mapping::toServos(q,raw));
      q[j]=std::nextafter(mapping::jointMin(j),-INFINITY); VERIFY(!mapping::toServos(q,raw)); q[j]=0;
    }
    q[0]=NAN; VERIFY(!mapping::toServos(q,raw));
  }
});
run("all legal raw positions round trip through saved JSON for both profiles",[]{
  for(auto profile : {&mapping::GripperA, &mapping::LegacyGripper}) {
    mapping::active=profile;
    for(unsigned i=0;i<5;++i) for(int value=mapping::rawMin(i);value<=mapping::rawMax(i);++value) {
      int16_t raw[5]={2047,2047,2047,2047,2047}; raw[i]=value;
      if(i==1||i==2) raw[i==1?2:1]=4094-value;
      double q[4]; mapping::targetFromServos(raw,q);
      StaticJsonDocument<384> d; auto angles=d.to<JsonArray>();
      for(double angle:q) angles.add(mapping::recordedRadians(angle));
      char encoded[384]; serializeJson(d,encoded,sizeof(encoded)); d.clear(); VERIFY(!deserializeJson(d,encoded));
      for(unsigned j=0;j<4;++j) q[j]=d[j].as<double>();
      int16_t back[5]; VERIFY(mapping::toServos(q,back)); VERIFY(!memcmp(back,raw,sizeof(back)));
    }
  }
  uint16_t s;uint8_t a;VERIFY(mapping::degreesToMotion(360,22.32421875,s,a)&&s==4096&&a==254);VERIFY(!mapping::degreesToMotion(10,100,s,a));
});
run("fixed receiver fragmentation overflow invalid bytes and resynchronization",[]{
  LineReceiver r;for(size_t i=0;i<MaxFrame;++i)VERIFY(r.push('a')==FrameResult::None);VERIFY(r.push('\n')==FrameResult::Ready);VERIFY(strlen(r.data)==MaxFrame);
  for(size_t i=0;i<MaxFrame+100;++i){r.push('b');}VERIFY(r.push('\n')==FrameResult::TooLong);
  for(char c:std::string("{\"T\":105}\r")){r.push(c);}VERIFY(r.push('\n')==FrameResult::Ready);VERIFY(std::string(r.data)=="{\"T\":105}");
  r.push(0);r.push('x');VERIFY(r.push('\n')==FrameResult::InvalidByte);VERIFY(r.push('\n')==FrameResult::None);
});
run("schema errors never emit servo motion; high rate success has no ACK",[]{
  reset();int before=fakebus::syncCount;
  for(const char *c:{"[]","{","{}","{\"T\":102}","{\"T\":105}{}","{\"T\":true}","{\"T\":102.5}","{\"T\":102,\"base\":0,\"shoulder\":0,\"elbow\":1,\"hand\":1,\"spd\":-1,\"acc\":0}","{\"T\":101,\"joint\":5,\"rad\":0,\"spd\":0,\"acc\":0}"}){VERIFY(command(c)!=Error::Ok);VERIFY(!quiet);}
  VERIFY(fakebus::syncCount==before);VERIFY(command(step())==Error::Ok&&quiet);VERIFY(fakebus::syncCount==before+1);VERIFY(state.target[1]+state.target[2]==4094);
  VERIFY(command("{\"T\":105}")==Error::Ok&&!quiet);StaticJsonDocument<10000>d;VERIFY(!deserializeJson(d,reply));
  VERIFY(d["T"]==1051&&d["q"].size()==4&&!d.containsKey("d"));VERIFY(!d.containsKey("ok")&&!d.containsKey("code"));
  VERIFY(strlen(reply)+2<=FastStatusFrameSize);
  VERIFY(command("{\"T\":104}")==Error::Ok);VERIFY(!deserializeJson(d,reply));VERIFY(d["T"]==1041&&d["servos"].size()==5&&d["joints"].size()==4);
  VERIFY(command("{\"T\":606}")==Error::Ok);VERIFY(std::string(reply).find("json-v1")!=std::string::npos);
  for(int t:{103,114,125,300})VERIFY(command("{\"T\":"+std::to_string(t)+"}")==Error::Unsupported);
});
run("compact feedback uses four decimal joints and excludes diagnostics",[]{
  reset();
  const int16_t positions[5]={4095,1023,3071,3071,mapping::GripperA.open};
  for(unsigned i=0;i<5;++i){
    ServoState &s=state.snapshot.servo[i];s.online=s.diagnosticsOk=true;s.position=positions[i];
    s.speed=std::numeric_limits<int16_t>::min();s.load=-1000;s.currentRaw=1023;
    s.voltageRaw=255;s.temperature=100;s.mode=255;s.torque=255;s.diagnosticsMs=fakeMs+1;
  }
  state.snapshot.endedMs=fakeMs;state.grip=Grip::Holding;
  StaticJsonDocument<2048> d;
  for(uint32_t sample=1;sample<=5;++sample){
    state.snapshot.number=sample;VERIFY(command(R"({"T":105})")==Error::Ok&&!quiet);
    const std::string wireText(reply);
    const size_t wire=wireText.size()+2;VERIFY(wire<=FastStatusFrameSize);VERIFY(wire*50<11520);
    VERIFY(!deserializeJson(d,wireText));VERIFY(d["T"]==1051&&d["n"]==sample&&d["v"]==1);
    VERIFY(d["q"].size()==4&&d["on"]==31&&d["se"]==0&&d["g"]==int(Grip::Holding));
    VERIFY(!d.containsKey("d")&&!d.containsKey("ok")&&!d.containsKey("code"));
    double measured[4];mapping::fromServos(positions,measured);
    for(unsigned j=0;j<4;++j)VERIFY(fabs(d["q"][j].as<double>()-measured[j])<=0.000051);
    const char *qText=strstr(wireText.c_str(),"\"q\":[");VERIFY(qText!=nullptr);
    for(const char *p=qText;*p&&*p!=']';++p)if(*p=='.'){
      unsigned digits=0;while(p[1]>='0'&&p[1]<='9'){++p;++digits;}VERIFY(digits==4);
    }
    d.clear();
  }
  state.snapshot.number=std::numeric_limits<uint32_t>::max();
  VERIFY(command(R"({"T":105})")==Error::Ok);VERIFY(strlen(reply)+2<=FastStatusFrameSize);
  constexpr size_t WorstDownlinkPerCycle=103+11;
  VERIFY(WorstDownlinkPerCycle*50<11520);
});
run("serial Web task and boot share source checks and hard limits",[]{
  reset();state.webControl=true;VERIFY(command(step())==Error::SourceConflict);VERIFY(std::string(reply).find("E_CONTROL_SOURCE")!=std::string::npos);
  VERIFY(command(step(),Source::Web)==Error::Ok&&!quiet);VERIFY(command("{\"T\":105}")==Error::Ok);VERIFY(command("{\"T\":606}")==Error::Ok);
  for(Source source:{Source::Web,Source::Task,Source::Boot}){VERIFY(command(step(100),source)==Error::Range);VERIFY(command(step(),source)==Error::Ok);}
  state.webControl=false;VERIFY(command(step(),Source::Web)==Error::SourceConflict);VERIFY(command(step())==Error::Ok);
  VERIFY(command("{\"T\":504,\"factory\":true,\"id\":13,\"raw\":2500,\"spd\":500,\"acc\":20}")==Error::Ok);VERIFY(state.target[1]==1594&&state.target[2]==2500);
  VERIFY(command("{\"T\":504,\"factory\":true,\"id\":15,\"raw\":4000,\"spd\":500,\"acc\":20}")==Error::Range);
});
run("jog release timeout wraparound and local task exemption",[]{
  reset();VERIFY(jog(0,1,5,Source::Serial)==Error::Ok);ticks(30);int moving=state.target[0];VERIFY(moving<2047);ticks(250);int held=state.target[0];ticks(300);VERIFY(state.target[0]==held);
  VERIFY(command(step())==Error::Ok);ticks(1000);VERIFY(state.target[0]==2047); // Absolute commands have no communication watchdog.
  fakeMs=0xfffffff0U;refresh();VERIFY(jog(0,1,2,Source::Serial)==Error::Ok);ticks(300);held=state.target[0];ticks(100);VERIFY(state.target[0]==held);
  reset();state.taskPhase=TaskPhase::Running;VERIFY(jog(0,1,1,Source::Task)==Error::Ok);fakeMs+=300;motionTick();moving=state.target[0];fakeMs+=300;motionTick();VERIFY(state.target[0]<moving);state.taskPhase=TaskPhase::Idle;stopJog();
});
run("smart grip repeated targets retain detection and holding torque",[]{
  reset();fakebus::blockedId=15;fakebus::devices[15].load=220;
  for(int n=0;n<45;++n){VERIFY(command("{\"T\":106,\"cmd\":0.5,\"spd\":600,\"acc\":20}")==Error::Ok);ticks(10);}
  VERIFY(state.grip==Grip::Holding);VERIFY(state.gripTorque==180);int target=state.target[4];VERIFY(target!=state.snapshot.servo[4].position);
  VERIFY(command("{\"T\":106,\"cmd\":0.5,\"spd\":600,\"acc\":20}")==Error::Ok);VERIFY(state.grip==Grip::Holding&&state.target[4]==target);
  VERIFY(command("{\"T\":106,\"cmd\":2.0,\"spd\":600,\"acc\":20}")==Error::Ok);VERIFY(state.grip==Grip::Idle&&state.gripTorque==300);
});
run("stopping a blocked Gripper-A resets the direction reference to its actual hold",[]{
  reset(); fakebus::blockedId=15;
  const char *close=R"({"T":106,"cmd":0.5,"spd":600,"acc":20})";
  VERIFY(command(close)==Error::Ok && state.grip==Grip::Gripping);
  refresh(); VERIFY(command(R"({"T":0})")==Error::Ok && state.gripTarget==2047);
  VERIFY(command(R"({"T":999})")==Error::Ok);
  VERIFY(command(close)==Error::Ok && state.grip==Grip::Gripping && state.gripTorque==400);
});
run("home command keeps existing jog cancellation on a gripper write failure",[]{
  reset();VERIFY(jog(0,1,5,Source::Serial)==Error::Ok);
  state.gripTarget=mapping::GripperA.closed;fakebus::online.erase(15);
  VERIFY(command("{\"T\":100}")==Error::Communication);
  fakebus::online.insert(15);int writes=fakebus::syncCount;fakeMs+=10;motionTick();VERIFY(fakebus::syncCount==writes);
});
run("host initialization handshake survives late connection and acknowledges once",[]{
  reset();
  StaticJsonDocument<8192> info;
  VERIFY(command(R"({"T":606})")==Error::Ok);
  VERIFY(std::string(reply).find("host_init_handshake")!=std::string::npos);
  VERIFY(!deserializeJson(info,reply));
  VERIFY(info["startup"]==int(Startup::Ready)); VERIFY(info["host_init_pending"]==true);
  const int writes=fakebus::syncCount;
  VERIFY(command(R"({"T":608,"complete":true})",Source::Web)==Error::TaskForbidden);
  VERIFY(command(R"({"T":608})")==Error::Missing);
  VERIFY(command(R"({"T":608,"complete":false})")==Error::Range);
  VERIFY(command(R"({"T":608,"complete":true})")==Error::Ok); VERIFY(!deserializeJson(info,reply));
  VERIFY(info["host_init_pending"]==false && !state.hostInitPending);
  VERIFY(command(R"({"T":608,"complete":true})")==Error::Ok); VERIFY(fakebus::syncCount==writes);
  VERIFY(command(R"({"T":606})")==Error::Ok); VERIFY(!deserializeJson(info,reply));
  VERIFY(info["host_init_pending"]==false);
  state=Runtime(); VERIFY(state.hostInitPending); info.clear();
  VERIFY(command(R"({"T":606})")==Error::Ok); VERIFY(!deserializeJson(info,reply));
  VERIFY(info["startup"]==int(Startup::Pending) && info["host_init_pending"]==true);
  state.startup=Startup::Running; VERIFY(command(R"({"T":608,"complete":true})")==Error::NotReady);
  state.startup=Startup::Failed; VERIFY(command(R"({"T":608,"complete":true})")==Error::StartupLocked);
});
run("advertised joint limits can be submitted through the JSON command path",[]{
  for(auto profile : {&mapping::GripperA, &mapping::LegacyGripper}) {
    reset();mapping::active=profile;seedTargets();
    VERIFY(command(R"({"T":606})")==Error::Ok);
    StaticJsonDocument<8192> info;VERIFY(!deserializeJson(info,reply));
    const char *keys[]={"base","shoulder","elbow","hand"};
    for(unsigned endpoint=0;endpoint<2;++endpoint) {
      std::ostringstream frame;frame.precision(17);frame<<"{\"T\":102,\"spd\":100,\"acc\":10";
      for(unsigned joint=0;joint<4;++joint)frame<<",\""<<keys[joint]<<"\":"<<info["joint_limits"][joint][endpoint].as<double>();
      frame<<"}";int writes=fakebus::syncCount;
      VERIFY(command(frame.str())==Error::Ok&&quiet);VERIFY(fakebus::syncCount==writes+1);
      VERIFY(mapping::validTargets(state.target));
    }
  }
});
run("serial host acknowledgement has no actuator or persistent side effects under TX pressure",[]{
  reset();VERIFY(state.hostInitPending);VERIFY(command(step())==Error::Ok); // Pending is not a motion interlock.
  const int writes=fakebus::syncCount;const auto operations=fakebus::operations;
  const auto strings=fakenvs::strings;const auto counters=fakenvs::counters;const auto files=fakefs::files;
  Serial.output.clear();Serial.writeCapacity=0;
  std::string eventLine="{\"event\":\""+std::string(470,'x')+"\"}";
  while(serialEnqueue(eventLine.c_str())){}
  Serial.input="{\"T\":608,\"complete\":true}\n";serialTick();VERIFY(state.hostInitPending);
  Serial.writeCapacity=4096;for(int n=0;n<8;++n)serialFlushTick();
  Serial.output.clear();Serial.input="{\"T\":608,\"complete\":true}\n{\"T\":608,\"complete\":true}\n{\"T\":606}\n";
  for(int n=0;n<12;++n){serialTick();serialFlushTick();}
  VERIFY(!state.hostInitPending);std::istringstream stream(Serial.output);std::string line;unsigned frames=0;
  while(std::getline(stream,line)) {
    StaticJsonDocument<8192> result;VERIFY(!deserializeJson(result,line));VERIFY(result["ok"]==true);
    VERIFY(result["host_init_pending"]==false);++frames;
  }
  VERIFY(frames==3&&fakebus::syncCount==writes&&fakebus::operations==operations);
  VERIFY(fakenvs::strings==strings&&fakenvs::counters==counters&&fakefs::files==files);
});
run("torque enable is idempotent for single servos and broadcast",[]{
  for(int id : {11,12,13,14,15,254}) {
    reset(); fakebus::devices[12].pos+=15; fakebus::devices[13].pos+=3;
    state.grip=Grip::Holding; const int gripTarget=state.gripTarget;
    int16_t targets[5]; memcpy(targets,state.target,sizeof(targets));
    fakeMs+=101; // An already enabled servo does not need a fresh pose snapshot.
    const std::string enable="{\"T\":210,\"cmd\":1,\"id\":"+std::to_string(id)+"}";
    for(int repeat=0;repeat<3;++repeat) VERIFY(command(enable)==Error::Ok);
    VERIFY(fakebus::syncCount==0 && fakebus::operations.empty());
    VERIFY(fakebus::devices[12].pos==2062 && fakebus::devices[13].pos==2050);
    VERIFY(!memcmp(targets,state.target,sizeof(targets)));
    VERIFY(state.grip==Grip::Holding && state.gripTarget==gripTarget);
  }
});
run("torque enable synchronizes only when a requested servo is released",[]{
  for(int id : {11,12,13,14,15,254}) {
    reset(); const int released=id==254?13:id;
    fakebus::devices[released].torque=0; // Cached diagnostics still report enabled.
    fakebus::devices[11].pos=1900; fakebus::devices[12].pos=2062; fakebus::devices[13].pos=2032;
    refresh(); state.live[released-11].torque=1;
    VERIFY(setTorque(id,true)==Error::Ok);
    VERIFY(fakebus::syncCount==1 && state.target[0]==1900 && state.target[1]==2062 && state.target[2]==2032);
    VERIFY((fakebus::operations==std::vector<std::string>{"torque:"+std::to_string(released)+":1"}));
    VERIFY(setTorque(id,true)==Error::Ok && fakebus::syncCount==1);
  }
  reset(); fakebus::devices[11].torque=0; fakebus::online.erase(15);
  VERIFY(setTorque(254,true)==Error::Communication);
  VERIFY(fakebus::syncCount==0 && fakebus::operations.empty() && fakebus::devices[11].torque==0);
  reset(); fakebus::devices[12].torque=0; fakeMs+=151;
  VERIFY(setTorque(12,true)==Error::StaleState && fakebus::syncCount==0 && fakebus::devices[12].torque==0);
  reset(); fakebus::devices[15].torque=0;
  VERIFY(setTorque(12,true)==Error::Ok && fakebus::syncCount==0 && fakebus::devices[15].torque==0);
});
run("late T0 during the power wait does not cancel startup or touch the bus",[]{
  reset(false); const int reads=fakebus::reads;
  VERIFY(command(R"({"T":0})")==Error::Ok);
  VERIFY(!state.stopped && state.startup==Startup::Pending);
  VERIFY(fakebus::reads==reads && fakebus::operations.empty() && fakebus::syncCount==0);
  Serial.input="{\"T\":0}\n{\"T\":0}\n"; const uint32_t began=millis();
  firmwareSetup();
  VERIFY(Serial.input.empty() && state.startup==Startup::Ready && !state.stopped && state.bootTask);
  VERIFY(!fakebus::operations.empty() && fakebus::operationMs.front()-began>=1700);
  VERIFY(Serial.output.find("startup_failed")==std::string::npos);
  reset(false); state.startup=Startup::Running;
  VERIFY(command(R"({"T":0})")==Error::Ok && state.stopped);
  VERIFY(!startupRun() && state.fault==Fault::Canceled && state.startup==Startup::Failed);
  reset(false); VERIFY(command(R"({"T":210,"cmd":0})")==Error::Ok && state.stopped);
  VERIFY(command(R"({"T":0})")==Error::Ok && state.stopped);
  VERIFY(!startupRun() && state.fault==Fault::Canceled); // T0 must not clear another cancellation.
});
run("startup compensates misaligned loaded shoulder before calibrating the follower",[]{
  for(int sag : {25,-25,40,70,110}) for(unsigned responseMs : {0,150,300}) {
    reset(false); fakebus::shoulderSag=sag; fakebus::devices[13].pos+=45;
    fakebus::calibrationOffset=2; fakebus::shoulderMoveMs=responseMs;
    VERIFY(startupRun() && state.startup==Startup::Ready);
    VERIFY(fakebus::shoulderAtCalibration.size()==1 && abs(fakebus::shoulderAtCalibration[0]-2047)<=20);
    VERIFY(fakebus::maxEepromTimeout>=40);
    VERIFY(abs(state.snapshot.servo[1].position-2047)<=2);
    VERIFY(abs(state.snapshot.servo[1].position+state.snapshot.servo[2].position-4094)<=3);
    // Follower goal is preset before torque enable, then both shoulders receive matched middle goals.
    const auto center=std::find(fakebus::operations.begin(),fakebus::operations.end(),"center:13:2048");
    VERIFY(center!=fakebus::operations.end());
    const auto enable=std::find(center,fakebus::operations.end(),"torque:13:1");
    VERIFY(enable!=fakebus::operations.end());
    const size_t enabledAt=size_t(enable-fakebus::operations.begin());
    VERIFY(enabledAt>=1 && fakebus::operations[enabledAt-1]=="position:13:2047");
    VERIFY(fakebus::operations[enabledAt+1]=="position:12:2047" && fakebus::operations[enabledAt+2]=="position:13:2047");
    VERIFY(fakebus::devices[12].goal==2047 && fakebus::devices[13].goal==2047);
    const int follower=fakebus::devices[13].pos;
    VERIFY(command(R"({"T":210,"cmd":1})")==Error::Ok && fakebus::syncCount==0);
    VERIFY(command(R"({"T":0})")==Error::Ok && abs(fakebus::devices[13].pos-follower)<=3);
    VERIFY(command(R"({"T":999})")==Error::Ok);
    VERIFY(command(step())==Error::Ok && abs(fakebus::devices[13].pos-follower)<=3);
  }
});
run("paired shoulders use dual-shoulder cooperative boot without releasing 13 or writing EEPROM",[]{
  for(int pairError : {-35,-24,-10,0,10,24,35}) {
    reset(false); fakebus::devices[12].pos=2200; fakebus::devices[13].pos=4094-2200+pairError;
    fakebus::onFeedback=[](int){
      VERIFY(std::string(state.startupPhase)!="shoulder trim");
      VERIFY(std::string(state.startupPhase)!="follower center");
    };
    VERIFY(startupRun() && state.startup==Startup::Ready);
    VERIFY(fakebus::shoulderAtCalibration.empty() && fakebus::eepromUnlocks==0);
    for(const auto &op:fakebus::operations) VERIFY(op!="torque:13:0" && op.find("center:")!=0);
    VERIFY(fakebus::devices[12].goal==2047 && fakebus::devices[13].goal==2047);
    VERIFY(fakebus::devices[12].torque==1 && fakebus::devices[13].torque==1);
  }
});
run("pair checks protect against abnormal settling drift and stale feedback in misaligned boot",[]{
  for(int failure : {0,1,2}) {
    reset(false); fakebus::shoulderSag=28; fakebus::devices[13].pos+=50;
    static int problem; problem=failure;
    fakebus::onFeedback=[](int id){
      if(std::string(state.startupPhase)!="shoulder pair check") return;
      if(problem==0 && id==13) {
        fakebus::devices[12].pos=2047+165;
        fakebus::devices[13].pos=4094-fakebus::devices[12].pos;
      }
      if(problem==1 && id==13) fakebus::online.erase(13);
      if(problem==2 && id==12) fakebus::online.erase(12);
    };
    VERIFY(!startupRun() && state.startup==Startup::Failed);
    VERIFY(state.fault==(failure==0?Fault::Hold:Fault::Communication));
    VERIFY(fakebus::shoulderAtCalibration.empty() && fakebus::devices[13].torque==0);
  }
});
run("prebiased shoulder accepts static friction within twenty ticks and avoids 2048 self-lock",[]{
  for(int residual : {-18,-8,8,15}) {
    reset(false); fakebus::shoulderSag=28; fakebus::devices[13].pos+=50;
    static int friction; friction=residual;
    fakebus::onFeedback=[](int id){
      if(id==12 && std::string(state.startupPhase)=="shoulder trim" && fakebus::devices[12].goal!=2047)
        fakebus::devices[12].pos=2047+friction;
    };
    VERIFY(startupRun() && state.startup==Startup::Ready);
    VERIFY(fakebus::shoulderAtCalibration.size()==1 && fakebus::shoulderAtCalibration[0]==2047+residual);
    VERIFY(fakebus::devices[12].goal==2047 && fakebus::devices[13].goal==2047);
  }
});
run("unpaired shoulders receive a measured prebias followed by bounded stiction-breaking corrections",[]{
  for(int pairError : {-40,40}) {
    reset(false); fakebus::shoulderSag=28; fakebus::devices[13].pos+=pairError;
    fakebus::onFeedback=[](int id){
      if(id==12 && std::string(state.startupPhase)=="shoulder trim" && fakebus::devices[12].goal==2019) {
        fakebus::shoulderSag=55; fakebus::devices[12].pos+=27; fakebus::devices[13].pos-=27;
        fakebus::onFeedback=nullptr;
      }
    };
    VERIFY(startupRun() && fakebus::shoulderAtCalibration.size()==1);
    std::vector<int> trimTargets; std::vector<uint32_t> trimTimes;
    for(size_t i=0;i<fakebus::operations.size();++i) {
      const auto &op=fakebus::operations[i];
      if(op.find("position:12:")==0 && op!="position:12:2047") {
        trimTargets.push_back(std::stoi(op.substr(12))); trimTimes.push_back(fakebus::operationMs[i]);
      }
    }
    VERIFY(trimTargets.size()>=2 && trimTargets[0]==2019 && trimTargets[1]<2019);
    VERIFY(trimTimes[1]-trimTimes[0]>=250);
    VERIFY(fakebus::devices[12].goal==2047 && fakebus::devices[13].goal==2047);
  }
});
run("shoulder trim allows delayed settling within the 4.5 second budget",[]{
  reset(false); fakebus::shoulderSag=28; fakebus::devices[13].pos+=45;
  static uint32_t trimAt; trimAt=0;
  fakebus::onFeedback=[](int id){
    if(id==12 && std::string(state.startupPhase)=="shoulder trim") {
      if(!trimAt) trimAt=millis();
      fakebus::devices[12].pos=millis()-trimAt<3000?2080:2047;
    }
  };
  VERIFY(startupRun() && fakebus::shoulderAtCalibration.size()==1);
  const auto center=std::find(fakebus::operations.begin(),fakebus::operations.end(),"center:13:2048");
  VERIFY(center!=fakebus::operations.end());
  const uint32_t elapsed=fakebus::operationMs[size_t(center-fakebus::operations.begin())]-trimAt;
  VERIFY(elapsed>=3000 && elapsed<4500);
  VERIFY(fakebus::devices[12].goal==2047 && fakebus::devices[13].goal==2047);
});
run("STS3215 calibration accepts 2050 feedback and shoulder jitter within calibration window",[]{
  reset(false); fakebus::shoulderSag=15; fakebus::devices[13].pos+=50; fakebus::calibrationOffset=2;
  fakebus::onFeedback=[](int id){
    if(std::string(state.startupPhase)!="follower center" || fakebus::devices[13].torque) return;
    if(id==12) fakebus::devices[12].pos=2055;
    if(id==13 && !fakebus::shoulderAtCalibration.empty()) VERIFY(fakebus::devices[13].pos==2050);
  };
  VERIFY(startupRun() && state.startup==Startup::Ready);
  VERIFY(fakebus::shoulderAtCalibration.size()==1 && fakebus::shoulderAtCalibration[0]==2055);
  VERIFY(fakebus::devices[12].goal==2047 && fakebus::devices[13].goal==2047);
});
run("follower calibration rejects broken calibration readback beyond calibration window",[]{
  for(int offset : {26,40}) {
    reset(false); fakebus::devices[13].pos+=50; fakebus::calibrationOffset=offset;
    VERIFY(!startupRun() && state.faultServo==13 && state.fault==Fault::Communication);
    VERIFY(fakebus::shoulderAtCalibration.size()==1 && fakebus::devices[13].torque==0);
  }
});
run("paired startup goals retry lost acknowledgements and remain startup-only",[]{
  static int failedId;
  for(int id : {12,13}) {
    reset(false); fakebus::shoulderSag=15; fakebus::devices[13].pos+=50; failedId=id;
    fakebus::onFeedback=[](int servo){
      if(servo==12 && std::string(state.startupPhase)=="follower center") {
        fakebus::positionAckFailures[failedId]=1;
        fakebus::onFeedback=nullptr;
      }
    };
    VERIFY(startupRun());
    const auto center=std::find(fakebus::operations.begin(),fakebus::operations.end(),"center:13:2048");
    VERIFY(center!=fakebus::operations.end());
    const auto enable=std::find(center,fakebus::operations.end(),"torque:13:1");
    VERIFY(enable!=fakebus::operations.end());
    const size_t at=size_t(enable-fakebus::operations.begin());
    VERIFY(at>=1 && fakebus::operations[at-1]=="position:13:2047");
    VERIFY(fakebus::operations[at+1]=="position:12:2047" && fakebus::operations[at+2]=="position:13:2047");
    if(failedId==12) { VERIFY(fakebus::operations[at+3]=="position:12:2047" && fakebus::operations[at+4]=="position:13:2047"); }
    else { VERIFY(at>=2 && fakebus::operations[at-2]=="position:13:2047"); }
    VERIFY(fakebus::devices[id].goal==2047);
  }
  for(Startup phase : {Startup::Pending,Startup::Ready,Startup::Failed}) {
    reset(false); state.startup=phase;
    VERIFY(busStartupCenterShoulders()==Error::NotReady && fakebus::operations.empty());
  }
});
run("shoulder trim bounds movement and fails before calibration if it cannot converge",[]{
  reset(false); fakebus::shoulderSag=155; fakebus::devices[13].pos+=50;
  fakebus::onFeedback=[](int id){
    if(id==12 && std::string(state.startupPhase)=="shoulder trim") fakebus::shoulderSag=180;
  };
  VERIFY(!startupRun() && state.faultServo==12 && state.fault==Fault::Timeout);
  VERIFY(std::string(state.startupPhase)=="shoulder trim" && fakebus::shoulderAtCalibration.empty());
  unsigned trimWrites=0;
  uint32_t trimBegan=0;
  for(size_t i=0;i<fakebus::operations.size();++i) {
    const auto &op=fakebus::operations[i];
    if(op.find("position:12:")!=0) continue;
    const int target=std::stoi(op.substr(12));
    if(target<2047) {
      if(!trimBegan) trimBegan=fakebus::operationMs[i];
      VERIFY(target==2047-150); ++trimWrites;
    }
  }
  VERIFY(trimWrites==1 && fakebus::devices[12].torque==1 && fakebus::devices[13].torque==0);
  VERIFY(millis()-trimBegan>=4500 && millis()-trimBegan<=4520);
});
run("shoulder trim preserves cancellation current and communication protection",[]{
  for(int failure : {0,1,2}) {
    reset(false); fakebus::shoulderSag=30; fakebus::devices[13].pos+=50;
    if(failure==0) fakebus::onFeedback=[](int id){
      if(id==12 && std::string(state.startupPhase)=="shoulder trim") Serial.input="{\"T\":0}\n";
    };
    if(failure==1) fakebus::onFeedback=[](int id){
      if(id==12 && std::string(state.startupPhase)=="shoulder trim") fakebus::devices[id].current=400;
    };
    if(failure==2) fakebus::onFeedback=[](int id){
      if(id==12 && std::string(state.startupPhase)=="shoulder trim") fakebus::online.erase(id);
    };
    VERIFY(!startupRun() && state.startup==Startup::Failed && state.faultServo==12);
    VERIFY(state.fault==(failure==0?Fault::Canceled:failure==1?Fault::Stall:Fault::Communication));
    VERIFY(fakebus::shoulderAtCalibration.empty() && fakebus::devices[13].torque==0);
  }
});
run("follower calibration requires a fresh centered shoulder after read retries",[]{
  reset(false); fakebus::shoulderSag=15; fakebus::devices[13].pos+=50;
  fakebus::onFeedback=[](int id){
    if(id==13 && std::string(state.startupPhase)=="follower center") {
      fakebus::feedbackFailures[13]=1;
      fakebus::devices[12].pos+=30;
      fakebus::onFeedback=nullptr;
    }
  };
  VERIFY(!startupRun() && state.faultServo==12 && state.fault==Fault::Hold);
  VERIFY(fakebus::shoulderAtCalibration.empty() && fakebus::devices[13].torque==0);
});
run("startup physical order restores torque limits first and uses dual-shoulder home when paired",[]{
  reset(false);fakebus::devices[12].pos=2200;fakebus::devices[13].pos=1894;VERIFY(startupRun());VERIFY(state.startup==Startup::Ready);
  std::vector<std::string> movement;for(auto &op:fakebus::operations)if(op.find("position:")==0||op.find("center:")==0)movement.push_back(op);
  VERIFY((movement==std::vector<std::string>{"position:12:2200","position:13:1894","position:14:2047","position:11:2047","position:12:2047","position:13:2047","position:15:2047"}));
  for(auto &s:state.snapshot.servo){VERIFY(s.online);}VERIFY(state.gripTorque==1000);
  startBootTask();waitTask();VERIFY(state.gripTorque==300);
});
run("protected startup order restores torque limits before homing for each gripper",[]{
  for (auto profile : {&mapping::GripperA, &mapping::LegacyGripper}) {
    reset(false); fakenvs::strings["gripper_profile"]=profile->name;
    fakebus::devices[12].pos=2300; fakebus::devices[13].pos=1794;
    VERIFY(startupRun()); VERIFY(mapping::active==profile);
    const std::vector<std::string> expected = {
      "limit:11:1000","limit:12:1000","limit:13:1000","limit:14:1000","limit:15:1000",
      "position:12:2300","position:13:1794","torque:12:1","torque:13:1",
      "position:14:2047","position:11:2047","position:12:2047","position:13:2047","position:15:2047"};
    VERIFY(fakebus::operations==expected);
    auto &at=fakebus::operationMs;
    VERIFY(at[9]-at[8]>=300 && at[10]-at[9]>=300 && at[11]-at[10]>=300);
    VERIFY(at[13]-at[12]>=500);
    VERIFY(command(R"({"T":603})")==Error::Ok); flushEdit();
    fakefs::files["/boot.mission"]+=R"({"T":111,"cmd":500})"; startBootTask(); ticks(100);
    VERIFY(state.taskPhase==TaskPhase::Delay && state.gripTorque==1000);
    waitTask(); VERIFY(state.taskPhase==TaskPhase::Done && fakebus::operations.back()=="limit:15:300");
  }
});
run("legacy profile storage limits feedback recording and resets",[]{
  reset(); networkInit();
  const auto selectLegacy=R"({"T":607,"gripper_profile":"LEGACY_GRIPPER_V1"})";
  const auto selectA=R"({"T":607,"gripper_profile":"GRIPPER_A_V1"})";
  const auto factory=R"({"T":604,"factory":true,"confirm":true})";
  VERIFY(command(R"({"T":606})")==Error::Ok);
  StaticJsonDocument<8192> info;
  VERIFY(!deserializeJson(info,reply)); VERIFY(info["active_gripper_profile"]=="GRIPPER_A_V1");
  VERIFY(info["stored_gripper_profile"].isNull() && !info["restart_required"].as<bool>());
  VERIFY(info["supported_gripper_profiles"].size()==2);
  VERIFY(command(selectLegacy,Source::Web)==Error::TaskForbidden);
  VERIFY(command(R"({"T":607,"gripper_profile":"unknown"})")==Error::Range);
  VERIFY(command(R"({"T":603})")==Error::Ok); flushEdit();
  const auto originalBoot=fakefs::files["/boot.mission"]+step()+"\n";
  fakefs::files["/boot.mission"]=originalBoot;
  fakeprefs::failWrite=true; VERIFY(command(selectLegacy)==Error::Io); fakeprefs::failWrite=false;
  VERIFY(!state.profileRestart && state.taskGeneration==0);
  VERIFY(command(selectLegacy)==Error::Ok && state.profileRestart && state.taskGeneration==1);
  VERIFY(command(selectLegacy)==Error::Ok && state.taskGeneration==1);
  VERIFY(command(R"({"T":606})")==Error::Ok); VERIFY(!deserializeJson(info,reply));
  VERIFY(info["active_gripper_profile"]=="GRIPPER_A_V1" && info["stored_gripper_profile"]=="LEGACY_GRIPPER_V1");
  VERIFY(info["restart_required"]==true);
  VERIFY(command(R"({"T":241,"name":"boot","stepNum":1})")==Error::MaintenanceRequired);
  VERIFY(command(selectA)==Error::Ok && !state.profileRestart && state.taskGeneration==2);
  startBootTask(); waitTask(); VERIFY(state.taskError==Error::TaskSchema && fakebus::syncCount==0);
  VERIFY(command(selectLegacy)==Error::Ok && state.taskGeneration==3);
  VERIFY(startupRun()); startBootTask(); waitTask(); VERIFY(mapping::active==&mapping::LegacyGripper);
  VERIFY(fakefs::files["/boot.mission"]==originalBoot && state.taskError==Error::TaskSchema);
  VERIFY(command(R"({"T":606})")==Error::Ok); VERIFY(!deserializeJson(info,reply));
  VERIFY(info["joint_limits"][3][1]==1.5 && info["raw_limits"][4][0]==1070);
  VERIFY(command(R"({"T":107,"tor":501})")==Error::Ok);
  const auto count=fakebus::operations.size();
  VERIFY(command(R"({"T":106,"cmd":1.5,"spd":4096,"acc":254})")==Error::Ok);
  VERIFY(state.target[4]==1070 && state.gripTorque==501 && state.grip==Grip::Idle);
  VERIFY(command(R"({"T":106,"cmd":1.5002,"spd":600,"acc":20})")==Error::Range);
  fakebus::devices[15].load=400; ticks(500); VERIFY(state.gripTorque==501 && fakebus::operations.size()==count);
  VERIFY(command(R"({"T":104})")==Error::Ok); VERIFY(!deserializeJson(info,reply));
  VERIFY(fabs(info["joints"][3].as<double>()-978*mapping::TickRadians)<1e-8 && info["replay_joints"][3]==1.5);
  VERIFY(fabs(info["t"].as<double>()-1070*mapping::TickRadians)<1e-8);
  VERIFY(command(R"({"T":220,"name":"endpoint","intro":"legacy"})")==Error::Ok); flushEdit();
  VERIFY(command(R"({"T":223,"name":"endpoint","spd":600})")==Error::Ok); flushEdit();
  VERIFY(command(R"({"T":106,"cmd":0,"spd":600,"acc":20})")==Error::Ok);
  VERIFY(state.target[4]==2048 && state.gripTorque==501);
  VERIFY(startTask("endpoint",1)==Error::Ok); waitTask(); VERIFY(state.taskPhase==TaskPhase::Done && state.target[4]==1070);
  refresh(); VERIFY(command(R"({"T":0})")==Error::Ok && state.target[4]==1070 && state.gripTarget==1070);
  VERIFY(command(R"({"T":999})")==Error::Ok);
  VERIFY(command(R"({"T":604})")==Error::Ok); state=Runtime(); storageInit(); busInit(); VERIFY(startupRun());
  VERIFY(mapping::active==&mapping::LegacyGripper && state.taskGeneration==3);
  const auto beforePreview=fakebus::operations.size();
  VERIFY(command(R"({"T":604,"factory":true})")==Error::Ok);
  VERIFY(!deserializeJson(info,reply)); VERIFY(info["confirmation_required"]==true);
  VERIFY(fakebus::operations.size()==beforePreview && state.taskGeneration==3 && !state.restartPending);
  VERIFY(command(factory)==Error::Ok); state=Runtime(); storageInit(); busInit(); setDistinctServoPositions(); fakebus::operations.clear();
  VERIFY(!startupRun() && state.fault==Fault::Configuration && !mapping::active);
  verifyFailureHold();
  VERIFY(command(selectLegacy)==Error::Ok); state=Runtime(); storageInit(); busInit(); VERIFY(startupRun()); VERIFY(state.taskGeneration>3);
  VERIFY(startTask("endpoint",1)==Error::Ok); waitTask(); VERIFY(state.taskError==Error::TaskSchema);
});
run("invalid or unreadable profile prevents homing and boot; serial can repair it",[]{
  for(int failure : {0,1,2}) {
    reset(false);
    setDistinctServoPositions();
    if(failure==0) fakenvs::strings["gripper_profile"]="broken";
    if(failure==1) fakenvs::counters["gripper_profile"]=123;
    if(failure==2) fakenvs::failRead=true;
    firmwareSetup();
    VERIFY(!mapping::active && state.startup==Startup::Failed && state.fault==Fault::Configuration);
    VERIFY(std::string(state.startupPhase)=="gripper profile" && !taskActive() && !state.bootTask);
    VERIFY(command(step())==Error::StartupLocked && fakebus::syncCount==0);
    verifyFailureHold();
    fakenvs::failRead=false;
    VERIFY(command(R"({"T":607,"gripper_profile":"LEGACY_GRIPPER_V1"})")==Error::Ok);
    VERIFY(!mapping::active && state.profileRestart); state=Runtime(); storageInit(); busInit(); VERIFY(startupRun());
    VERIFY(mapping::active==&mapping::LegacyGripper);
  }
});
run("unversioned boot never moves; factory reset from Gripper-A invalidates its generation",[]{
  reset(); fakefs::files["/boot.mission"]=R"({"name":"boot","intro":"old"})" "\n"+step()+"\n";
  startBootTask(); waitTask(); VERIFY(state.taskError==Error::TaskSchema && state.taskStep==0 && fakebus::syncCount==0);
  VERIFY(command(R"({"T":603})")==Error::Ok); flushEdit(); fakefs::files["/boot.mission"]+=step()+"\n";
  VERIFY(command(R"({"T":604,"factory":true,"confirm":true})")==Error::Ok);
  state=Runtime(); storageInit(); busInit(); VERIFY(startupRun() && mapping::active==&mapping::GripperA && !state.storedProfile);
  startBootTask(); waitTask(); VERIFY(state.taskError==Error::TaskSchema && fakebus::syncCount==1);
});
run("startup communication overcurrent hold stall timeout and stop lock",[]{
  reset(false);fakebus::online.erase(13);VERIFY(!startupRun());VERIFY(state.faultServo==13&&state.fault==Fault::Communication);VERIFY(command(step())==Error::StartupLocked);VERIFY(command("{\"T\":999}")==Error::StartupLocked);VERIFY(command("{\"T\":105}")==Error::Ok);
  reset(false);fakebus::devices[11].current=400;VERIFY(!startupRun());VERIFY(state.faultServo==11&&state.fault==Fault::Stall);VERIFY(fakebus::devices[11].torque==1);
  reset(false);fakebus::driftWhenMoving=14;VERIFY(!startupRun());VERIFY(state.faultServo==12&&state.fault==Fault::Hold);VERIFY(fakebus::devices[12].torque==1&&fakebus::devices[13].torque==1&&fakebus::devices[14].torque==1);
  reset(false);fakebus::blockedId=14;fakebus::currentWhenBlocked=400;fakebus::devices[14].pos=1200;VERIFY(!startupRun());VERIFY(state.fault==Fault::Stall&&state.faultServo==14);
  reset(false);fakebus::blockedId=14;fakebus::devices[14].pos=1200;VERIFY(!startupRun());VERIFY(state.fault==Fault::Timeout&&state.faultServo==14);
  reset(false);fakebus::failWhenMoving=14;VERIFY(!startupRun());VERIFY(state.fault==Fault::Communication&&state.faultServo==14);
  reset(false);Serial.input="{\"T\":0}\n";VERIFY(!startupRun());VERIFY(state.fault==Fault::Canceled&&state.stopped);
  reset(false);Serial.input="{\"T\":210,\"cmd\":0}\n";VERIFY(!startupRun());VERIFY(state.fault==Fault::Canceled&&state.stopped);
});
run("all startup servo communication failures wait then lock without torque release",[]{
  for(int id=11;id<=15;++id){
    reset(false);fakebus::online.erase(id);uint32_t began=millis();
    VERIFY(!startupRun());VERIFY(uint32_t(millis()-began)>=2000);
    VERIFY(state.faultServo==id&&state.fault==Fault::Communication&&state.stopped);
    for(int other=11;other<=15;++other)VERIFY(fakebus::devices[other].torque==1);
    for(const auto &op:fakebus::operations)VERIFY(op.find("torque:")==std::string::npos);
  }
  for(int id=11;id<=15;++id){
    reset(false);fakebus::feedbackFailures[id]=4;VERIFY(startupRun());
  }
  reset(false);fakebus::devices[13].pos+=50;fakebus::calibrationAckLost=true;VERIFY(startupRun());
  unsigned calibrations=0;for(const auto &op:fakebus::operations)if(op=="center:13:2048")++calibrations;
  VERIFY(calibrations==1); // Lost ACK must not repeat EEPROM calibration.
  reset();fakebus::devices[15].torque=0;fakebus::operations.clear();
  latchStartupFailure(11,Fault::Communication);VERIFY(fakebus::devices[15].torque==0);
  VERIFY(command("{\"T\":0}")==Error::Ok);for(int id=11;id<=14;++id)VERIFY(fakebus::devices[id].torque==1);
});
run("snapshot failure freshness and low rate diagnostics",[]{
  reset();ticks(200);int read=fakebus::reads,mode=fakebus::modeReads;ticks(200);VERIFY(fakebus::reads-read<=55);VERIFY(fakebus::modeReads-mode<=5);
  fakebus::online.erase(13);ticks(100);VERIFY(!state.snapshot.servo[2].online);double q[4];VERIFY(!actualJoints(q));
  VERIFY(command("{\"T\":105}")==Error::Ok);StaticJsonDocument<1024>d;VERIFY(!deserializeJson(d,reply));
  VERIFY(d["v"]==0&&d["on"]==27&&d["se"].isNull()&&!d.containsKey("d"));for(auto value:d["q"].as<JsonArray>())VERIFY(value.isNull());
  VERIFY(command("{\"T\":0}")==Error::StaleState);VERIFY(state.stopped);for(int id:{11,12,14,15})VERIFY(fakebus::devices[id].torque==1);
});
run("bounded file edits commit or preserve original on error",[]{
  reset();VERIFY(command("{\"T\":201,\"name\":\"demo.txt\",\"content\":\"first\"}")==Error::Ok);VERIFY(storageBusy());VERIFY(command(step())==Error::Busy);flushEdit();VERIFY(fakefs::files["/demo.txt"]=="first\n");
  VERIFY(command("{\"T\":204,\"name\":\"demo.txt\",\"content\":\"second\"}")==Error::Ok);flushEdit();VERIFY(fakefs::files["/demo.txt"]=="first\nsecond\n");
  fakefs::failWrite=true;VERIFY(command("{\"T\":206,\"name\":\"demo.txt\",\"lineNum\":1,\"content\":\"replacement\"}")==Error::Ok);flushEdit();VERIFY(state.storageError==Error::Io);VERIFY(fakefs::files["/demo.txt"]=="first\nsecond\n");fakefs::failWrite=false;
  VERIFY(command("{\"T\":206,\"name\":\"demo.txt\",\"lineNum\":9,\"content\":\"replacement\"}")==Error::Ok);flushEdit();VERIFY(state.storageError==Error::Range);VERIFY(fakefs::files["/demo.txt"]=="first\nsecond\n");
  VERIFY(command("{\"T\":202,\"name\":\"../secret\"}")==Error::Range);VERIFY(command("{\"T\":202,\"name\":\"demo.txt\"}")==Error::Ok);VERIFY(std::string(reply).find("demo.txt")!=std::string::npos);
  fakefs::files["/blank"]="first\n\nthird\n";VERIFY(command("{\"T\":207,\"name\":\"blank\",\"lineNum\":3}")==Error::Ok);VERIFY(std::string(reply).find("third")!=std::string::npos);
});
run("streamed file edits preserve line semantics across chunk and size boundaries",[]{
  for(size_t length:{size_t(0),size_t(1),size_t(255),size_t(256),size_t(257),size_t(767),size_t(768),size_t(8191),size_t(8192)}){
    for(bool newline:{false,true})for(int t:{204,205,206,208})for(unsigned line:{1U,2U,33U,40U}){
      reset();std::string original(length,'a');for(size_t p=251;p<length;p+=253)original[p]='\n';if(length&&newline)original.back()='\n';
      fakefs::files["/edit.txt"]=original;const std::string inserted="Mantis replacement";std::string expected=original;Error expectedError=Error::Ok;
      if(t==204){if(!expected.empty()&&expected.back()!='\n')expected+='\n';expected+=inserted+'\n';}
      else {
        std::vector<size_t> starts{0};for(size_t p=0;p<original.size();++p)if(original[p]=='\n')starts.push_back(p+1);
        if(line>starts.size()||(starts[line-1]==original.size()&&t!=205))expectedError=Error::Range;
        else {size_t begin=starts[line-1],end=original.find('\n',begin);end=end==std::string::npos?original.size():end+1;
          expected.replace(begin,t==205?0:end-begin,t==208?"":inserted+'\n');}
      }
      if(expectedError==Error::Ok&&expected.size()>8192)expectedError=Error::TooLarge;
      StaticJsonDocument<512> c;c["T"]=t;c["name"]="edit.txt";c["lineNum"]=line;if(t!=208)c["content"]=inserted;
      std::string encoded;serializeJson(c,encoded);VERIFY(command(encoded)==Error::Ok);flushEdit();
      VERIFY(state.storageError==expectedError);VERIFY(fakefs::files["/edit.txt"]==(expectedError==Error::Ok?expected:original));
    }
  }
  for(int failure:{0,1,2}){
    reset();std::string original(1024,'x');fakefs::files["/edit.txt"]=original;
    VERIFY(command("{\"T\":204,\"name\":\"edit.txt\",\"content\":\"tail\"}")==Error::Ok);
    unsigned n=0;while(!fakefs::files.count("/.mantis-edit")&&n++<20)storageTick();VERIFY(n<20);
    if(failure==0)fakefs::failRead=true;
    if(failure==1){storageTick();storageTick();VERIFY(fakefs::files["/.mantis-edit"].size()==512);fakefs::failWrite=true;}
    if(failure==2)fakefs::failRename=true;
    flushEdit();VERIFY(state.storageError==Error::Io);VERIFY(fakefs::files["/edit.txt"]==original);VERIFY(!fakefs::files.count("/.mantis-edit"));
  }
});
run("direct serial serialization handles ring wrap backpressure and stop",[]{
  reset();
  for(int n=0;n<40;++n){
    VERIFY(command("{\"T\":105}")==Error::Ok);std::string expected(reply);
    Serial.output.clear();processSerialFrame("{\"T\":105}");serialFlushTick();serialFlushTick();VERIFY(Serial.output==expected+"\r\n");
  }
  Serial.output.clear();Serial.writeCapacity=0;
  std::string eventLine="{\"event\":\""+std::string(470,'x')+"\"}";unsigned queued=0;
  while(serialEnqueue(eventLine.c_str())){++queued;}VERIFY(queued>8);
  int writes=fakebus::syncCount;Serial.input=step()+"\n";serialTick();VERIFY(fakebus::syncCount==writes+1);
  Serial.input="{\"T\":605,\"cmd\":2}\n";serialTick();VERIFY(state.logLevel==0); // Required reply has no room.
  writes=fakebus::syncCount;Serial.input=step(99)+"\n";serialTick();VERIFY(fakebus::syncCount==writes);
  state.webControl=true;Serial.input=step()+"\n";serialTick();VERIFY(fakebus::syncCount==writes);state.webControl=false;
  Serial.input="{\"T\":123,\"m\":0,\"axis\":1,\"cmd\":1,\"spd\":5}\n";serialTick();fakeMs+=10;motionTick();VERIFY(fakebus::syncCount==writes+1);
  Serial.input="{\"T\":123,\"m\":0,\"axis\":1,\"cmd\":0,\"spd\":0}\n";serialTick();fakeMs+=10;motionTick();VERIFY(fakebus::syncCount==writes+1);
  Serial.input="{\"T\":0}\n";serialTick();VERIFY(state.stopped);
  Serial.writeCapacity=4096;for(int n=0;n<8;++n)serialFlushTick();
  std::istringstream stream(Serial.output);std::string line;unsigned received=0;
  while(std::getline(stream,line)){StaticJsonDocument<1024>d;VERIFY(!deserializeJson(d,line));++received;}
  VERIFY(received>=queued); // No half JSON line even when the ring is full.
});
run("save actual joints and execute repeated tasks including delay and stop",[]{
  reset();VERIFY(command("{\"T\":220,\"name\":\"demo\",\"intro\":\"Mantis test\"}")==Error::Ok);flushEdit();
  VERIFY(command("{\"T\":210,\"cmd\":0}")==Error::Ok);fakebus::devices[11].pos=1800;refresh();
  VERIFY(command("{\"T\":223,\"name\":\"demo\",\"spd\":600}")==Error::Ok);flushEdit();VERIFY(fakefs::files["/demo.mission"].find("\"T\":102")!=std::string::npos);VERIFY(fakefs::files["/demo.mission"].find("\"x\"")==std::string::npos);
  VERIFY(command("{\"T\":224,\"name\":\"demo\",\"delay\":20}")==Error::Ok);flushEdit();
  VERIFY(command("{\"T\":210,\"cmd\":1}")==Error::Ok);
  VERIFY(command("{\"T\":242,\"name\":\"demo\",\"times\":2}")==Error::Ok);waitTask();VERIFY(state.taskPhase==TaskPhase::Done&&state.taskError==Error::Ok);VERIFY(state.target[0]==1800);
  VERIFY(command("{\"T\":242,\"name\":\"demo\",\"times\":-1}")==Error::Ok);ticks(100);VERIFY(taskActive());VERIFY(command("{\"T\":243}")==Error::Ok);VERIFY(!taskActive()&&state.stopped);
});
run("task forbidden steps out of range malformed EOF and boot errors",[]{
  const std::string header="{\"name\":\"bad\",\"intro\":\"Mantis\",\"schema_version\":1,\"gripper_profile\":\"GRIPPER_A_V1\",\"generation\":0}\n";
  for(const std::string &bad:{std::string("{\"T\":501,\"raw\":11,\"new\":10}\n"),step(99)+"\n",std::string("\r\n"),std::string(MaxFrame+5,'a')}){
    reset();fakefs::files["/bad.mission"]=header+bad;VERIFY(startTask("bad",1)==Error::Ok);waitTask();VERIFY(state.taskPhase==TaskPhase::Failed&&state.taskStep==1);VERIFY(fakebus::syncCount==0);}
  reset();fakefs::files["/boot.mission"]=header+"{\"T\":104}\n";startBootTask();waitTask();VERIFY(state.bootTask&&state.taskPhase==TaskPhase::Failed&&state.taskStep==1);
  reset();startBootTask();waitTask();VERIFY(state.bootTask&&state.taskPhase==TaskPhase::Done);VERIFY(fakefs::files.count("/boot.mission"));
});
run("joint tasks use explicit delay without implicit arrival or runtime timeout",[]{
  const std::string header="{\"name\":\"flow\",\"intro\":\"Mantis\",\"schema_version\":1,\"gripper_profile\":\"GRIPPER_A_V1\",\"generation\":0}\n";
  for(bool boot:{false,true}) {
    reset();networkInit();fakebus::blockedId=11;
    fakefs::files["/flow.mission"]=header+step(0.5)+"\n{\"T\":111,\"cmd\":31000}\n"+step(1.0)+"\n";
    VERIFY(startTask("flow",1,boot)==Error::Ok);ticks(100);
    VERIFY(state.taskPhase==TaskPhase::Delay&&state.taskStep==2&&fakebus::syncCount==1);
    ticks(30000);VERIFY(state.taskPhase==TaskPhase::Delay&&!state.stopped);
    ticks(1100);VERIFY(state.taskPhase==TaskPhase::Done&&fakebus::syncCount==2&&!state.stopped);
    VERIFY(state.target[0]!=state.snapshot.servo[0].position);
    VERIFY(!maintenanceBusy()); // Finite servo targets no longer impose a settling gate on configuration.
    VERIFY(command("{\"T\":401,\"cmd\":0}")==Error::Ok);
    VERIFY(startTask("flow",1,boot,1)==Error::Ok);ticks(100);VERIFY(state.taskPhase==TaskPhase::Done&&fakebus::syncCount==3);
  }
  reset();fakefs::files["/flow.mission"]=header+"{\"T\":111,\"cmd\":-1}\n";
  VERIFY(startTask("flow",1)==Error::Ok);waitTask();VERIFY(state.taskError==Error::Range);
  VERIFY(command("{\"T\":111,\"cmd\":10}")==Error::TaskForbidden);
});
run("serial framing quiet traffic and low frequency replies",[]{
  reset();Serial.input=step()+"\n{\"T\":606}\n{\"T\":105}\n";
  for(int i=0;i<40;++i){serialTick();serialFlushTick();++fakeMs;}
  VERIFY(fakebus::syncCount==1);VERIFY(Serial.output.find("\"T\":102")==std::string::npos);VERIFY(Serial.output.find("\"T\":606")!=std::string::npos);VERIFY(Serial.output.find("\"T\":1051")!=std::string::npos);
  Serial.input=std::string(MaxFrame+10,'a')+"\n{\"T\":606}\n";for(int i=0;i<20;++i){serialTick();serialFlushTick();}VERIFY(Serial.output.find("E_FRAME_TOO_LONG")!=std::string::npos);
});
run("boot position waits for a fresh sweep after slow network startup",[]{
  reset(false);VERIFY(startupRun());fakeMs+=3000;
  fakefs::files["/boot.mission"]="{\"name\":\"boot\",\"intro\":\"Mantis\",\"schema_version\":1,\"gripper_profile\":\"GRIPPER_A_V1\",\"generation\":0}\n"+step()+"\n";
  startBootTask();waitTask();VERIFY(state.taskPhase==TaskPhase::Done&&state.taskError==Error::Ok);
});
run("JSON response pool covers extreme telemetry info listing and file pages",[]{
  reset();networkInit();
  for(int type:{402,403}){StaticJsonDocument<512> c;c["T"]=type;c["ssid"]=std::string(32,type==402?'\n':'\r');c["password"]="";std::string text;serializeJson(c,text);VERIFY(command(text)==Error::Ok);}
  VERIFY(command("{\"T\":401,\"cmd\":3}")==Error::Ok);
  fakeMs=0xffffffffU;refresh();state.snapshot.number=0xffffffffU;state.maxLoopUs=state.droppedEvents=0xffffffffU;
  state.voltage=std::numeric_limits<float>::max();state.currentMa=-std::numeric_limits<float>::max();
  memset(state.taskName,'z',24);state.taskName[24]=0;state.taskStep=65535;
  for(auto &s:state.snapshot.servo){s.position=s.speed=s.load=s.currentRaw=s.voltageRaw=s.temperature=s.mode=s.torque=-32768;s.sampledMs=s.diagnosticsMs=0xffffffffU;}
  StaticJsonDocument<16384> d;fillDetailedStatus(d);checkPool("detailed_status",d);VERIFY(command("{\"T\":104}")==Error::Ok);
  d.clear();fillInfo(d);checkPool("info",d);VERIFY(command("{\"T\":606}")==Error::Ok);
  reset();for(unsigned i=0;i<16;++i)fakefs::files["/"+std::string(38,'x')+(i<10?"0":"")+std::to_string(i)]=std::string(8192,'a');
  StaticJsonDocument<256> c;c["T"]=200;d.clear();VERIFY(storageCommand(c.as<JsonObjectConst>(),d)==Error::Ok);d["T"]=200;checkPool("list16",d);
  fakefs::files["/page"]=std::string(512,'\n');c.clear();c["T"]=202;c["name"]="page";d.clear();VERIFY(storageCommand(c.as<JsonObjectConst>(),d)==Error::Ok);d["T"]=202;checkPool("escaped512",d);
  fakefs::files["/line"]=std::string(768,'\\')+'\n';c.clear();c["T"]=207;c["name"]="line";c["lineNum"]=1;d.clear();VERIFY(storageCommand(c.as<JsonObjectConst>(),d)==Error::Ok);d["T"]=207;checkPool("line768",d);
  size_t peakPool=0,peakWire=0;
  for(unsigned length=2;length<=255;++length){
    fakefs::files.clear();for(unsigned i=0;i<16;++i)fakefs::files["/"+std::string(length-2,'x')+(i<10?"0":"")+std::to_string(i)]="";
    c.clear();c["T"]=200;d.clear();VERIFY(storageCommand(c.as<JsonObjectConst>(),d)==Error::Ok);d["T"]=200;d["ok"]=true;d["code"]="OK";
    size_t slots=jsonSlots(d.as<JsonVariantConst>()),pool=slots*16+d.memoryUsage()-JSON_OBJECT_SIZE(slots),wire=measureJson(d);
    if(wire<ResponseSize){
      VERIFY(pool<=ResponseJsonSlots*16+ResponseJsonExtraBytes);VERIFY(command("{\"T\":200}")==Error::Ok);
      peakPool=max(peakPool,pool);peakWire=max(peakWire,wire);
    }else VERIFY(command("{\"T\":200}")==Error::TooLarge);
  }
  std::cout<<"POOL legacy_list16_max esp32_pool_bytes="<<peakPool<<" wire_bytes="<<peakWire<<"\n";
});
run("four Wi-Fi modes persistence and serial control escape",[]{
  reset();networkInit();VERIFY(wifiMode()==0&&!webRunning()&&fakenet::mode==WIFI_OFF);
  VERIFY(command("{\"T\":402,\"ssid\":\"Mantis-test\",\"password\":\"testpassword\",\"save\":true}")==Error::Ok);
  VERIFY(command("{\"T\":401,\"cmd\":1,\"save\":true}")==Error::Ok);VERIFY(fakenet::mode==WIFI_AP);
  VERIFY(command("{\"T\":408,\"cmd\":true,\"save\":true}")==Error::Ok);VERIFY(webRunning());
  VERIFY(command("{\"T\":409,\"cmd\":true,\"save\":true}")==Error::Ok);VERIFY(command(step())==Error::SourceConflict);
  VERIFY(command("{\"T\":405}")==Error::Ok);VERIFY(std::string(reply).find("testpassword")==std::string::npos);
  VERIFY(command("{\"T\":409,\"cmd\":false}")==Error::Ok);VERIFY(command(step())==Error::Ok);ticks(100);
  VERIFY(command("{\"T\":401,\"cmd\":2}")==Error::Range);
  VERIFY(command("{\"T\":403,\"ssid\":\"Mantis-router\",\"password\":\"abcdefgh\"}")==Error::Ok);
  VERIFY(command("{\"T\":401,\"cmd\":2}")==Error::Ok);VERIFY(fakenet::mode==WIFI_STA);
  VERIFY(command("{\"T\":401,\"cmd\":3}")==Error::Ok);VERIFY(fakenet::mode==WIFI_AP_STA);
  VERIFY(command("{\"T\":401,\"cmd\":0}")==Error::Ok);unsigned attempts=fakenet::accepts;for(int n=0;n<100;++n)networkTick();VERIFY(fakenet::accepts==attempts&&!webRunning());
  VERIFY(command("{\"T\":407}")==Error::Ok);VERIFY(wifiMode()==1&&webRunning()&&state.webControl);
  fakeprefs::failWrite=true;VERIFY(command("{\"T\":401,\"cmd\":0,\"save\":true}")==Error::Io);VERIFY(wifiMode()==1);fakeprefs::failWrite=false;
});
run("bounded HTTP framing and Web reuses command validation",[]{
  refresh();std::string response=httpRequest("GET /status HTTP/1.1\r\nHost: 192.168.4.1\r\n\r\n");VERIFY(response.find("200 OK")!=std::string::npos);VERIFY(response.find("\"T\":1041")!=std::string::npos);
  const std::string motionRequest=httpPost(step());unsigned recvBefore=fakenet::recvCalls;
  response=httpRequest(motionRequest);VERIFY(response.find("\"ok\":true")!=std::string::npos);
  VERIFY(fakenet::recvCalls-recvBefore==(motionRequest.size()+127)/128);
  for(size_t fragment:{size_t(1),size_t(7),size_t(127)}) {
    fakenet::recvLimit=fragment;int before=fakebus::syncCount;
    response=httpRequest(motionRequest);VERIFY(response.find("\"ok\":true")!=std::string::npos);VERIFY(fakebus::syncCount==before+1);
  }
  fakenet::recvLimit=128;
  int writes=fakebus::syncCount;response=httpRequest(httpPost(step(999)));VERIFY(response.find("E_RANGE")!=std::string::npos);VERIFY(fakebus::syncCount==writes);
  for(const std::string &bad:{std::string("POST /command HTTP/1.1\r\nHost: x\r\nContent-Length: 9999\r\n\r\n"),std::string("POST /command HTTP/1.1\r\nHost: x\r\nContent-Length: 5\r\nContent-Length: 5\r\n\r\n{}xxx"),std::string("GET / HTTP/1.1\r\nHost: x\r\nOrigin: http://evil\r\n\r\n")}){response=httpRequest(bad);VERIFY(response.find("E_HTTP_FRAME")!=std::string::npos);VERIFY(fakebus::syncCount==writes);}
  response=httpRequest(httpPost("{\"T\":105}{}"));VERIFY(response.find("E_JSON")!=std::string::npos);
  response=httpRequest("GET / HTTP/1.1\r\nHost: x\r\n\r\n");VERIFY(response.find("<title>TNCA天控智能 | Mantis</title>")!=std::string::npos);
  response=httpRequest("POST /command HTTP/1.1\r\nHost: x\r\nContent-Type: application/json\r\nContent-Length: 10\r\n\r\n{");VERIFY(response.empty());VERIFY(!fakenet::connected);
  refresh();fakefs::files["/http.txt"]=std::string(512,'h');
  const std::string query="{\"T\":202,\"name\":\"http.txt\"}";
  VERIFY(command(query,Source::Web)==Error::Ok);const std::string expected(reply);
  fakenet::input=httpPost(query);fakenet::output.clear();fakenet::pending=true;
  for(unsigned n=0;n<1500;++n){processSerialFrame("{\"T\":606}");serialFlushTick();networkTick();++fakeMs;if(!fakenet::pending&&!fakenet::connected)break;}
  VERIFY(fakenet::output.substr(fakenet::output.find("\r\n\r\n")+4)==expected);
  refresh();std::string create="{\"T\":201,\"name\":\"web-edit\",\"content\":\""+std::string(600,'w')+"\"}";create.resize(MaxFrame,' ');
  response=httpRequest(httpPost(create));VERIFY(response.find("\"ok\":true")!=std::string::npos);flushEdit();VERIFY(fakefs::files["/web-edit"]==std::string(600,'w')+'\n');
  refresh();VERIFY(command("{\"T\":604}")==Error::Ok);VERIFY(!webRunning()&&fakeprefs::bytes.empty());
  VERIFY(command("{\"T\":999}")==Error::Busy);VERIFY(command(step())==Error::Busy);VERIFY(command("{\"T\":606}")==Error::Ok);
});
run("setup preloads retired output latches and starts boot only after protection",[]{
  reset(false);fakegpio::operations.clear();firmwareSetup();
  VERIFY(state.startup==Startup::Ready&&state.bootTask);
  std::vector<std::string> expected;for(int pin:{25,17,21,22,23,26}){expected.push_back("level:"+std::to_string(pin)+":0");expected.push_back("direction:"+std::to_string(pin)+":1");}
  VERIFY(fakegpio::operations==expected);waitTask();VERIFY(state.taskPhase==TaskPhase::Done);
});
run("wait 12v holds startup up to 15s, remains cancelable, and latches failure on timeout",[]{
  reset(false); state.powerOk=true; state.voltage=0.01f; fakebus::online.clear();
  static uint32_t waitBegan; waitBegan=millis();
  static bool sawWaitPhase; sawWaitPhase=false;
  fakebus::onPowerTick=[](){
    if(std::string(state.startupPhase)=="wait 12v") sawWaitPhase=true;
    if(millis()-waitBegan>=600) {
      state.voltage=12.1f;
      fakebus::online={11,12,13,14,15};
    }
  };
  VERIFY(startupRun() && state.startup==Startup::Ready && sawWaitPhase);
  reset(false); state.powerOk=true; state.voltage=0.01f; fakebus::online.clear();
  fakebus::onPowerTick=[](){
    if(std::string(state.startupPhase)=="wait 12v") Serial.input="{\"T\":0}\n";
  };
  VERIFY(!startupRun() && state.startup==Startup::Failed && state.fault==Fault::Canceled);
  reset(false); state.powerOk=true; state.voltage=0.01f; fakebus::online.clear();
  const uint32_t timeoutBegan=millis();
  VERIFY(!startupRun() && state.startup==Startup::Failed && state.fault==Fault::Communication && state.faultServo==0);
  VERIFY(std::string(state.startupPhase)=="wait 12v" && uint32_t(millis()-timeoutBegan)>=15000 && uint32_t(millis()-timeoutBegan)<15300);
  VERIFY(!maintenanceBusy()); // Maintenance commands (e.g. T607/T604) must be unblocked after timeout.
});
run("measured endpoint overshoot clamps cleanly in seedTargets T0 T210 T223 and T104",[]{
  // Gripper-A closed overshoot by 5 ticks (3205 > 3200).
  reset(); fakebus::devices[15].pos=3205; refresh(); seedTargets();
  VERIFY(state.targetsReady && state.target[4]==3200);
  VERIFY(command(R"({"T":0})")==Error::Ok && state.target[4]==3200);
  VERIFY(command(R"({"T":999})")==Error::Ok);
  fakebus::devices[15].torque=0; fakebus::devices[15].pos=3205; refresh();
  VERIFY(command(R"({"T":210,"cmd":1,"id":15})")==Error::Ok && state.target[4]==3200);
  VERIFY(command(R"({"T":104})")==Error::Ok);
  StaticJsonDocument<8192> doc; VERIFY(!deserializeJson(doc,reply));
  VERIFY(doc.containsKey("replay_joints") && fabs(doc["replay_joints"][3].as<double>())<1e-8);
  // Large overshoot (> 30 ticks): T0 holds actual pose instead of trapping host in E_STALE_STATE.
  fakebus::devices[15].pos=3260; refresh();
  VERIFY(command(R"({"T":0})")==Error::Ok && state.target[4]==3260);
  // Legacy gripper homing to 2049 (+1 over 2048) must not brick startup; homed goal stays 2047.
  reset(false); fakenvs::strings["gripper_profile"]="LEGACY_GRIPPER_V1";
  fakebus::blockedId=15; fakebus::devices[15].pos=2049;
  VERIFY(startupRun() && state.startup==Startup::Ready && state.target[4]==mapping::Middle);
  // First gripper-only T106 after startup must retain homed arm goals rather than feeding gravity droop.
  reset(false); fakebus::blockedId=14; fakebus::devices[14].pos=2047+15;
  VERIFY(startupRun() && state.startup==Startup::Ready && state.target[3]==mapping::Middle);
  VERIFY(command(R"({"T":106,"cmd":0.5,"spd":600,"acc":20})")==Error::Ok);
  VERIFY(fakebus::devices[11].goal==mapping::Middle && fakebus::devices[12].goal==mapping::Middle &&
         fakebus::devices[13].goal==mapping::Middle && fakebus::devices[14].goal==mapping::Middle);
});
run("v1.2 reliability fixes: PID read guard, T506 PID inspect, torque diagnostics, boot torque, emergency bypass, T501/T502 precheck",[]{
  // 1. busPid must not unlock EEPROM when register read fails.
  reset(); fakebus::pidReadFail=true;
  VERIFY(busPid(12,24,0)==Error::Communication && fakebus::eepromUnlocks==0);
  fakebus::pidReadFail=false;
  VERIFY(busPid(12,24,0)==Error::Ok && fakebus::eepromUnlocks==1 && fakebus::maxEepromTimeout>=40);
  // 2. T506 reports p/i/d, and T109 restores per-servo defaults (32 for arm, 16 for gripper).
  VERIFY(command(R"({"T":506,"id":12})")==Error::Ok);
  StaticJsonDocument<1024> inspect; VERIFY(!deserializeJson(inspect,reply));
  VERIFY(inspect["servo"]["p"]==24 && inspect["servo"]["i"]==0 && inspect["servo"]["d"]==0);
  VERIFY(command(R"({"T":109})")==Error::Ok && fakebus::devices[12].p==32 && fakebus::devices[14].p==32 && fakebus::devices[15].p==16);
  // First v1.2 boot from legacy v1.1 (P=16) upgrades arm joints once; next boot writes zero EEPROM.
  reset(false); for(int id=11;id<=14;++id) fakebus::devices[id].p=16;
  VERIFY(startupRun() && fakebus::eepromUnlocks==4 && fakebus::devices[12].p==32 && fakebus::devices[15].p==16);
  fakebus::eepromUnlocks=0; state=Runtime(); storageInit(); busInit();
  VERIFY(startupRun() && fakebus::eepromUnlocks==0);
  // 3. busTorque success keeps diagnosticsOk valid (no torque_enabled null dropout).
  reset(); VERIFY(state.live[0].diagnosticsOk);
  VERIFY(busTorque(11,false)==Error::Ok && state.live[0].diagnosticsOk && state.live[0].torque==0);
  // 4. An unconfirmed boot torque limit must block motion after reconnection.
  reset(); fakebus::online.erase(15); startBootTask(); waitTask();
  VERIFY(state.taskPhase==TaskPhase::Failed && state.startup==Startup::Failed && state.faultServo==15);
  fakebus::online.insert(15);
  VERIFY(command(step())==Error::StartupLocked);
  // 5. T501/T502 validate ID before releasing arm torque.
  reset(); fakebus::operations.clear();
  VERIFY(command(R"({"T":501,"raw":12,"new":12})")==Error::Range && fakebus::operations.empty());
  VERIFY(command(R"({"T":501,"raw":12,"new":13})")==Error::Exists && fakebus::operations.empty());
  VERIFY(command(R"({"T":502,"id":15})")==Error::Ok); // Valid target proceeds.
  reset(); fakebus::online.erase(15); fakebus::operations.clear();
  VERIFY(command(R"({"T":502,"id":15})")==Error::Communication && fakebus::operations.empty());
  // 6. Emergency T210 cmd=0 and T243 bypass serial TX backpressure.
  reset(); Serial.output.clear(); Serial.writeCapacity=0;
  std::string filler="{\"event\":\""+std::string(470,'x')+"\"}";
  while(serialEnqueue(filler.c_str())){}
  Serial.input="{\"T\":210,\"cmd\":0}\n"; serialTick();
  VERIFY(fakebus::devices[11].torque==0 && fakebus::devices[12].torque==0);
  // 7. Elbow hot droop (+140 ticks) passes startup home.
  reset(false); fakebus::blockedId=14; fakebus::devices[14].pos=2047+140;
  VERIFY(startupRun() && state.startup==Startup::Ready);
});
run("runtime 12v power loss latches power lost without false-tripping on brief glitches",[]{
  // Single servo offline for >1s does not latch power lost.
  reset(); fakebus::online.erase(13); ticks(1200);
  VERIFY(state.startup==Startup::Ready);
  // Brief 5-servo glitch (<500ms with healthy voltage) recovers cleanly without latching.
  reset(); state.powerOk=true; state.voltage=12.1f; fakebus::online.clear(); ticks(400);
  VERIFY(state.startup==Startup::Ready);
  fakebus::online={11,12,13,14,15}; ticks(100);
  VERIFY(state.startup==Startup::Ready && !state.allOffline);
  // Confirmed 12V drop (<6V + all 5 offline >= 200ms) latches power lost and blocks silent re-arm.
  state.voltage=0.01f; fakebus::online.clear(); ticks(300);
  VERIFY(state.startup==Startup::Failed && state.fault==Fault::Communication && state.faultServo==0);
  VERIFY(std::string(state.startupPhase)=="power lost");
  // When 12V returns, firmware stays safely latched until explicit reboot (T600).
  state.voltage=12.1f; fakebus::online={11,12,13,14,15}; ticks(200);
  VERIFY(state.startup==Startup::Failed && command(step())==Error::StartupLocked);
  VERIFY(command(R"({"T":600})")==Error::Ok && state.restartPending);
  // Without INA219 (powerOk=false), sustained all-5 offline >= 1000ms also latches power lost.
  reset(); state.powerOk=false; fakebus::online.clear(); ticks(1100);
  VERIFY(state.startup==Startup::Failed && std::string(state.startupPhase)=="power lost");
});
run("boot torque readback failure locks either gripper and allows maintenance",[]{
  for(auto profile : {&mapping::GripperA, &mapping::LegacyGripper}) {
    reset(false); fakenvs::strings["gripper_profile"]=profile->name;
    VERIFY(startupRun()); fakebus::limitFailures[15]=3;
    startBootTask(); waitTask();
    VERIFY(fakebus::limitFailures[15]==0 && state.startup==Startup::Failed && state.faultServo==15);
    VERIFY(state.gripTorque==-1 && fakebus::devices[15].limit==1000);
    VERIFY(command(step())==Error::StartupLocked && command(R"({"T":999})")==Error::StartupLocked);
    VERIFY(command(R"({"T":104})")==Error::Ok && command(R"({"T":210,"cmd":0})")==Error::Ok);
  }
  reset(false); VERIFY(startupRun()); fakebus::limitFailures[15]=2;
  startBootTask(); waitTask();
  VERIFY(state.startup==Startup::Ready && state.taskPhase==TaskPhase::Done && fakebus::devices[15].limit==300);
  reset(); fakebus::limitFailures[15]=1;
  VERIFY(busTorqueLimit(15,300)==Error::Communication && state.gripTorque==-1);
  fakebus::ignoredLimit=15;
  VERIFY(busTorqueLimit(15,300)==Error::Communication && state.gripTorque==-1);
  fakebus::ignoredLimit=0;
  VERIFY(busTorqueLimit(15,300)==Error::Ok);
  fakebus::devices[15].limit=1000; // A servo reset can invalidate a matching cached value.
  startBootTask(); waitTask(); VERIFY(fakebus::devices[15].limit==300);
});
run("alarm bits preserve SmartGrip, actual-position hold, release and diagnostic reads",[]{
  reset(); auto &gripper=fakebus::devices[15];
  fakebus::blockedId=15; gripper.load=220;
  VERIFY(command(R"({"T":106,"cmd":0.5,"spd":600,"acc":20})")==Error::Ok && gripper.limit==400);
  gripper.alarm=32;
  ticks(450);
  VERIFY(state.grip==Grip::Holding && state.gripTorque==180 && gripper.limit==180);
  const auto writes=fakebus::operations.size();
  VERIFY(busTorqueLimit(15,180,true)==Error::Ok && fakebus::operations.size()==writes);
  VERIFY(command(R"({"T":506,"id":15})")==Error::Ok);
  StaticJsonDocument<1024> inspect; VERIFY(!deserializeJson(inspect,reply));
  VERIFY(inspect["servo"]["alarm"]==32 && inspect["servo"]["torque"]==1);
  gripper.pos=3231; refresh(); // Force T0 down the per-servo hold path.
  VERIFY(command(R"({"T":0})")==Error::Ok && gripper.goal==3231);
  VERIFY(command(R"({"T":210,"id":15,"cmd":0})")==Error::Ok && busReadTorque(15)==0);
  gripper.alarm=5;
  fakebus::ignoredLimit=15;
  VERIFY(busTorqueLimit(15,300)==Error::Communication && gripper.limit==180);
  fakebus::online.erase(15);
  VERIFY(busReadTorque(15)==-1 && busTorque(15,false)==Error::Communication);
});
run("alarm status does not invalidate PID, EEPROM lock or maintenance readback",[]{
  reset(); fakebus::devices[12].alarm=1; fakebus::devices[15].alarm=32;
  VERIFY(busPid(12,24,0)==Error::Ok && fakebus::devices[12].locked && fakebus::devices[12].p==24);
  VERIFY(busPid(12,24,0)==Error::Ok && fakebus::eepromUnlocks==1);
  VERIFY(command(R"({"T":502,"id":15})")==Error::Ok);
  VERIFY(fakebus::shoulderAtCalibration.size()==1 && fakebus::devices[15].torque==0);
  reset(); fakebus::devices[15].alarm=32; fakebus::torqueFailures[15]=1;
  VERIFY(command(R"({"T":502,"id":15})")==Error::Communication && fakebus::shoulderAtCalibration.empty());
});
run("PID failures never skip relock or rewrite unchanged registers",[]{
  reset(); fakebus::unlockAckLost=1;
  VERIFY(busPid(12,22,0)==Error::Communication && fakebus::devices[12].locked);
  VERIFY(fakebus::registerWrites[21]==0);
  fakebus::lockFailures=2;
  VERIFY(busPid(12,22,0)==Error::Communication && !fakebus::devices[12].locked);
  VERIFY(busPid(12,22,0)==Error::Ok && fakebus::devices[12].locked);
  VERIFY(fakebus::registerWrites[21]==1 && fakebus::registerWrites[23]==0);
  fakebus::ignoredRegister=22;
  VERIFY(busPid(12,22,5,17)==Error::Communication && fakebus::devices[12].locked);
  fakebus::ignoredRegister=0;
  VERIFY(busPid(12,22,5,17)==Error::Ok && fakebus::registerWrites[23]==1 && fakebus::registerWrites[22]==2);
  reset(false); fakebus::devices[12].p=16; fakebus::lockFailures=200;
  VERIFY(!startupRun() && state.faultServo==12 && fakebus::registerWrites[21]==1);
});
run("maintenance preflight, partial release and factory recovery",[]{
  reset(); fakebus::pingFailures[13]=1;
  VERIFY(command(R"({"T":501,"raw":12,"new":13})")==Error::Exists && fakebus::operations.empty());
  reset(); fakebus::online.erase(12);
  VERIFY(command(R"({"T":501,"raw":12,"new":42})")==Error::Communication && fakebus::operations.empty());
  for(int failed : {12,15}) {
    reset(); fakebus::torqueFailures[failed]=1;
    VERIFY(command(R"({"T":502,"id":15})")==Error::Communication);
    VERIFY(fakebus::shoulderAtCalibration.empty() && state.startup==Startup::Failed);
    VERIFY(command(step())==Error::StartupLocked);
  }
  reset(); fakebus::torqueFailures[12]=1;
  VERIFY(command(R"({"T":501,"raw":12,"new":42})")==Error::Communication);
  VERIFY(state.startup==Startup::Failed && fakebus::eepromUnlocks==0);
  reset(); fakebus::online.erase(15); fakebus::online.insert(42);
  VERIFY(command(R"({"T":501,"raw":42,"new":15})")==Error::Ok);
  VERIFY(fakebus::online.count(15) && !fakebus::online.count(42) && fakebus::devices[15].locked);
  VERIFY(!fakebus::devices[15].torque && state.startup==Startup::Failed);
});
run("overcurrent inside relaxed home tolerances stops before the next axis",[]{
  for(int id : {11,12,13,14,15}) {
    reset(false); fakebus::blockedId=id; fakebus::currentWhenBlocked=400;
    if(id==14) fakebus::devices[id].pos=2047+140;
    // Inject shoulder current only during the move, after the initial hold observation.
    if(id==12 || id==13) {
      fakebus::currentWhenBlocked=0;
      fakebus::onFeedback=[](int servo){
        if(servo==fakebus::blockedId && !strcmp(state.startupPhase,"shoulder home"))
          fakebus::devices[servo].current=400;
      };
    }
    VERIFY(!startupRun() && state.fault==Fault::Stall && state.faultServo==id);
    if(id==14) VERIFY(!strcmp(state.startupPhase,"elbow home"));
    if(id==11) VERIFY(!strcmp(state.startupPhase,"base home"));
  }
  for(uint32_t duration : {249U,250U,251U}) {
    reset(false); fakebus::devices[14].pos=2187; fakebus::blockedId=14; fakebus::currentWhenBlocked=400;
    static uint32_t first, lastHigh; first=0; lastHigh=duration;
    fakebus::onFeedback=[](int id){
      if(id!=14 || strcmp(state.startupPhase,"elbow home")) return;
      if(!first) first=millis();
      // Align the final high sample with the exact boundary despite the 20 ms polling period.
      if(millis()-first==240) fakeMs+=lastHigh-240;
      if(millis()-first>lastHigh) fakebus::devices[id].current=0;
    };
    VERIFY(startupRun()==(duration<250));
    if(duration>=250) VERIFY(state.fault==Fault::Stall && state.faultServo==14);
  }
});
run("shoulder pairing, drift and settlement are checked on both sides",[]{
  for(int error : {-36,-35,35,36}) {
    reset(false); fakebus::devices[13].pos+=error;
    VERIFY(startupRun());
    VERIFY(fakebus::shoulderAtCalibration.size()==unsigned(abs(error)>35));
  }
  for(int drift : {-81,-80,80,81}) {
    reset(false); fakebus::driftWhenMoving=14; fakebus::driftAmount=drift;
    VERIFY(startupRun()==(abs(drift)<=80));
    if(abs(drift)>80) VERIFY(state.fault==Fault::Hold);
  }
  reset(false); fakebus::devices[12].pos=2167; fakebus::devices[13].pos=1927; fakebus::blockedId=13;
  VERIFY(!startupRun() && state.fault==Fault::Hold && state.faultServo==13);
  for(const char *phase : {"shoulder home","startup snapshot"}) for(int error : {-81,-80,-36,36,80,81}) {
    reset(false); fakebus::devices[13].pos+=34;
    static const char *injectAt; static int residual;
    injectAt=phase; residual=error;
    fakebus::onFeedback=[](int id){
      if(id==13 && !strcmp(state.startupPhase,injectAt)) fakebus::devices[13].pos=2047+residual;
    };
    VERIFY(startupRun()==(abs(error)<=80));
    VERIFY(fakebus::shoulderAtCalibration.empty());
    if(abs(error)>80) VERIFY(state.fault==Fault::Hold && !strcmp(state.startupPhase,phase));
  }
});
run("alternating shoulder loss has a total deadline and a queued stop prevents enable",[]{
  reset(false); static unsigned turn; turn=0;
  fakebus::onFeedback=[](int id){
    if(strcmp(state.startupPhase,"shoulder hold") || fakebus::operations.empty() ||
       fakebus::operations.back()!="torque:13:1") return;
    if(id==12) ++turn;
    if((turn%2==1 && id==12) || (turn%2==0 && id==13)) ++fakebus::feedbackFailures[id];
    VERIFY(turn<130);
  };
  VERIFY(!startupRun() && state.fault==Fault::Communication && turn>100);
  reset(false); fakebus::onFeedback=[](int id){
    if(id==12 && !strcmp(state.startupPhase,"shoulder hold")) Serial.input="{\"T\":0}\n";
  };
  VERIFY(!startupRun() && state.fault==Fault::Canceled);
  for(const auto &op:fakebus::operations) VERIFY(op.find("torque:")==std::string::npos);
});
run("fresh startup sweep retries all axes and re-reads both shoulder samples",[]{
  reset(false); fakebus::onFeedback=[](int id){
    if(id==12 && !strcmp(state.startupPhase,"shoulder hold")) {
      fakebus::devices[12].pos=2200; fakebus::devices[13].pos=1894;
      fakebus::feedbackFailures[12]=3; fakebus::onFeedback=nullptr;
    }
  };
  VERIFY(startupRun() && fakebus::shoulderAtCalibration.empty());
  VERIFY(fakebus::operations[5]=="position:12:2200" && fakebus::operations[6]=="position:13:1894");
  reset(false); fakebus::onFeedback=[](int id){
    if(id==15 && !strcmp(state.startupPhase,"startup snapshot")) {
      fakebus::feedbackFailures[15]=5; fakebus::onFeedback=nullptr;
      fakebus::devices[11].pos=2101;
    }
  };
  VERIFY(startupRun() && state.snapshot.servo[0].position==2101);
  VERIFY(uint32_t(millis()-state.snapshot.servo[0].sampledMs)<=150);
});
run("power polling speeds up only while waiting or fully offline, including rollover",[]{
  reset(false); fakeMs=0xffffff9cU; state.startup=Startup::Running;
  static int polls; polls=0;
  fakebus::onPowerTick=[](){ ++polls; };
  startupService(true); VERIFY(polls==1);
  fakeMs+=99; startupService(true); VERIFY(polls==1);
  ++fakeMs; startupService(true); VERIFY(polls==2 && millis()==0);
  ++fakeMs; startupService(true); VERIFY(polls==2);
  state.startupPhase="shoulder home";
  fakeMs+=998; startupService(); VERIFY(polls==2);
  ++fakeMs; startupService(); VERIFY(polls==3);
  state.startup=Startup::Ready; state.allOffline=true;
  fakeMs+=99; startupService(); VERIFY(polls==3);
  ++fakeMs; startupService(); VERIFY(polls==4);
  state.allOffline=false;
  fakeMs+=999; startupService(); VERIFY(polls==4);
  ++fakeMs; startupService(); VERIFY(polls==5);
});
run("first servo check refreshes stale power before selecting the 12 V wait",[]{
  reset(false); fakebus::online.clear();
  static uint32_t began; began=millis();
  fakebus::onPowerTick=[](){
    const uint32_t elapsed=millis()-began;
    state.powerOk=true;
    state.voltage=elapsed<700 || elapsed>=4000 ? 12.0f : 0.0f;
    if(elapsed>=4000) fakebus::online={11,12,13,14,15};
  };
  startupService(); VERIFY(state.voltage==12.0f);
  fakeMs+=700;
  VERIFY(startupRun() && state.startup==Startup::Ready);
});
run("power wait rejects glitches and includes settling in the rollover-safe deadline",[]{
  static uint32_t start, rise;
  for(uint32_t ms : {5000U,14500U,14501U,15001U}) {
    reset(false); fakeMs=0xfffffe00U; start=millis(); rise=ms;
    state.powerOk=true; state.voltage=0; fakebus::online.clear();
    fakebus::onPowerTick=[](){
      if(strcmp(state.startupPhase,"wait 12v")) return;
      const uint32_t elapsed=millis()-start;
      state.powerOk=!(elapsed>=100 && elapsed<150);
      state.voltage=(elapsed>=rise || (elapsed>=200 && elapsed<380))?6.0f:5.99f;
      if(elapsed>=rise) fakebus::online={11,12,13,14,15};
      if(elapsed==600) Serial.input="{\"T\":104}\n{\"T\":105}\n{\"T\":606}\n";
    };
    VERIFY(startupRun()==(rise<=14500));
    if(rise>14500) VERIFY(millis()-start==15000 && state.fault==Fault::Communication);
    for(auto response : {"\"T\":1041","\"T\":1051","\"T\":606","wait 12v"})
      VERIFY(Serial.output.find(response)!=std::string::npos);
  }
});
run("power loss triggers at the exact offline threshold across rollover",[]{
  for(float voltage : {5.99f,6.0f,6.01f}) {
    reset(); fakeMs=0xffffff80U; state.powerOk=true; state.voltage=voltage; fakebus::online.clear();
    const unsigned limit=voltage<6.0f?200:1000;
    for(int i=0;!state.allOffline && i<30;++i) ticks(1);
    VERIFY(state.allOffline);
    ticks(limit-1); VERIFY(state.startup==Startup::Ready);
    ticks(1); VERIFY(state.startup==Startup::Failed && state.fault==Fault::Communication);
  }
});
run("T1051 age starts at completion while motion uses the oldest sample across rollover",[]{
  for(unsigned age : {149,150,151}) {
    reset(); fakeMs=0xffffff80U; refresh();
    fakeMs+=5; state.snapshot.endedMs=millis(); fakeMs+=age;
    VERIFY(command(R"({"T":105})")==Error::Ok);
    StaticJsonDocument<512> status; VERIFY(!deserializeJson(status,reply));
    VERIFY(status["age"]==age && status["v"]==(age<=150?1:0));
    VERIFY(command(R"({"T":0})")==Error::StaleState && fakebus::syncCount==0);
  }
});
run("freshness, follower overshoot and T223 endpoint recording",[]{
  for(unsigned age : {149,150,151}) {
    reset(); fakeMs=0xffffff80U; refresh(); fakeMs+=age;
    VERIFY(command(R"({"T":0})")== (age<=150?Error::Ok:Error::StaleState));
    VERIFY(fakebus::syncCount==(age<=150?1:0));
  }
  for(int id : {13,15}) for(int extra : {30,31}) {
    reset();
    if(id==13) fakebus::devices[12].pos=1023;
    const int high=mapping::rawMax(id-11);
    fakebus::devices[id].pos=high+extra; refresh();
    VERIFY(command(R"({"T":0})")==Error::Ok && fakebus::syncCount==(extra==30?1:0));
    VERIFY(state.target[id-11]==(extra==30?high:high+extra));
  }
  reset(); fakebus::devices[13].pos+=81; refresh();
  VERIFY(command(R"({"T":0})")==Error::Ok && fakebus::syncCount==0 && state.target[2]==2128);
  reset(); VERIFY(command(R"({"T":220,"name":"edge","intro":"test"})")==Error::Ok); flushEdit();
  fakebus::devices[15].pos=3230; refresh();
  VERIFY(command(R"({"T":223,"name":"edge","spd":600})")==Error::Ok); flushEdit();
  fakebus::devices[15].pos=3231; refresh();
  VERIFY(command(R"({"T":223,"name":"edge","spd":600})")==Error::StaleState);
  fakebus::devices[15].pos=2047; refresh();
  VERIFY(startTask("edge",1)==Error::Ok); waitTask(); VERIFY(state.target[4]==3200);
});
run("T243 and T600 bypass a completely full serial queue",[]{
  for(int t : {243,600}) {
    reset(); Serial.writeCapacity=0;
    const std::string filler(470,'x');
    while(serialEnqueue(filler.c_str())) {}
    while(serialEnqueue("x")) {}
    Serial.input="{\"T\":"+std::to_string(t)+"}\n"; serialTick();
    VERIFY(state.stopped && state.restartPending==(t==600));
    VERIFY(state.droppedEvents>0);
    Serial.writeCapacity=4096; for(int i=0;i<5;++i) serialFlushTick();
  }
});
std::cout<<"PASS "<<cases<<" scenarios, "<<assertions<<" assertions. Hardware timing/electrical behavior not simulated.\n";
}
