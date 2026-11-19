#pragma once
#include "Arduino.h"
#include <cerrno>
enum wifi_mode_t {WIFI_OFF=0,WIFI_STA=1,WIFI_AP=2,WIFI_AP_STA=3};
constexpr int WL_CONNECTED=3;
class IPAddress { uint8_t bytes[4]={}; public: IPAddress()=default;IPAddress(int a,int b,int c,int d){bytes[0]=a;bytes[1]=b;bytes[2]=c;bytes[3]=d;}uint8_t operator[](int n){return bytes[n];} };
namespace fakenet { inline bool pending=false, connected=false;inline unsigned accepts=0,recvCalls=0;inline size_t recvLimit=128;inline std::string input,output;inline wifi_mode_t mode=WIFI_OFF; }
class WiFiClient { bool active=false; public:WiFiClient()=default;explicit WiFiClient(bool a):active(a){}explicit operator bool(){return active&&fakenet::connected;}void stop(){if(active)fakenet::connected=false;active=false;}void setNoDelay(bool){}int fd(){return 10;} };
class WiFiServer { public:explicit WiFiServer(int,int=4){}void begin(){}void end(){}void setNoDelay(bool){}WiFiClient accept(){++fakenet::accepts;if(!fakenet::pending)return {};fakenet::pending=false;fakenet::connected=true;return WiFiClient(true);} };
struct FakeWiFi {void persistent(bool){}void setAutoReconnect(bool){}bool mode(wifi_mode_t m){fakenet::mode=m;return true;}bool softAP(const char*,const char*){return true;}void begin(const char*,const char*){}int status(){return fakenet::mode==WIFI_STA||fakenet::mode==WIFI_AP_STA?WL_CONNECTED:0;}IPAddress softAPIP(){return {192,168,4,1};}IPAddress localIP(){return {192,168,1,9};}};
inline FakeWiFi WiFi;
