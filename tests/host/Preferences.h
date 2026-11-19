#pragma once
#include "Arduino.h"
namespace fakeprefs {inline std::string bytes;inline bool failWrite=false;}
class Preferences {public:bool begin(const char*,bool){return true;}void end(){}size_t getBytesLength(const char*){return fakeprefs::bytes.size();}size_t getBytes(const char*,void *p,size_t n){size_t size=min(n,fakeprefs::bytes.size());memcpy(p,fakeprefs::bytes.data(),size);return size;}size_t putBytes(const char*,const void *p,size_t n){if(fakeprefs::failWrite)return 0;fakeprefs::bytes.assign(static_cast<const char*>(p),n);return n;}};
