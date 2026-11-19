#pragma once
#include "WiFi.h"
#define MSG_DONTWAIT 1
inline int send(int,const void *p,size_t n,int){fakenet::output.append(static_cast<const char*>(p),n);return int(n);}
inline int recv(int,void *p,size_t n,int){++fakenet::recvCalls;if(fakenet::input.empty()){errno=EAGAIN;return -1;}size_t count=min(min(n,fakenet::input.size()),fakenet::recvLimit);memcpy(p,fakenet::input.data(),count);fakenet::input.erase(0,count);return int(count);}
