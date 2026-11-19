#include "firmware.h"
#include "SCServo.h"
#include "LittleFS.h"
#include "WiFi.h"
#include <algorithm>
#include <chrono>
#include <iomanip>
#include <iostream>
using namespace mantis;
static const char *target="{\"T\":102,\"base\":0,\"shoulder\":0,\"elbow\":1,\"hand\":1,\"spd\":600,\"acc\":20}";
static void ready() {
  stopJog();stopTask();state=Runtime();fakeMs=10000;fakebus::reset();busInit();storageInit();
  if (!startupRun()) std::abort();
  for(unsigned i=0;i<5;++i){busRead(i,true);state.snapshot.servo[i]=state.live[i];}
  state.snapshot.number=1;state.snapshot.startedMs=fakeMs;seedTargets();
}
template<typename Work> static void measure(const char *name,unsigned count,Work work) {
  double runs[5];
  for(double &value:runs){auto begin=std::chrono::steady_clock::now();work(count);
    value=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-begin).count()/count;}
  std::sort(runs,runs+5);std::cout<<name<<" median_us="<<runs[2]<<" min_us="<<runs[0]<<" max_us="<<runs[4]<<"\n";
}
int main() {
  std::cout<<std::fixed<<std::setprecision(3)<<"Host CPU only; mocked UART/Flash/network, not ESP32 latency. Five runs.\n";
  ready();processSerialFrame(target);
  measure("serial_T102",200000,[](unsigned n){while(n--)processSerialFrame(target);});
  ready();
  measure("idle_motion_10ms",1000000,[](unsigned n){while(n--){fakeMs+=10;motionTick();}});
  ready();fakefs::files["/bench.mission"]=std::string("{\"name\":\"bench\",\"intro\":\"Mantis\",\"schema_version\":1,\"gripper_profile\":\"GRIPPER_A_V1\",\"generation\":0}\n")+target+'\n';
  startTask("bench",-1);++state.snapshot.number;
  measure("task_joint_step",50000,[](unsigned n){int end=fakebus::syncCount+int(n);while(fakebus::syncCount<end){
    taskTick();for(unsigned i=0;i<5;++i){state.snapshot.servo[i].position=state.target[i];state.snapshot.servo[i].speed=0;}
  }});
  stopTask();networkInit();char response[ResponseSize];bool quiet;
  processFrame("{\"T\":401,\"cmd\":1}",Source::Serial,response,sizeof(response),quiet);
  processFrame("{\"T\":408,\"cmd\":true}",Source::Serial,response,sizeof(response),quiet);
  processFrame("{\"T\":409,\"cmd\":true}",Source::Serial,response,sizeof(response),quiet);
  fakenet::input=std::string("POST /command HTTP/1.1\r\nHost: 192.168.4.1\r\nContent-Type: application/json\r\nContent-Length: ")+std::to_string(strlen(target))+"\r\n\r\n"+target;
  size_t bytes=fakenet::input.size();fakenet::pending=true;fakenet::recvCalls=0;
  for(unsigned i=0;i<2000;++i){networkTick();++fakeMs;if(!fakenet::pending&&!fakenet::connected)break;}
  if(fakenet::output.find("\"ok\":true")==std::string::npos)return 1;
  std::cout<<"http_request bytes="<<bytes<<" recv_calls="<<fakenet::recvCalls<<"\n";
}
