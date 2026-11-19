#pragma once
#include "Arduino.h"
#include <map>
#include <memory>
namespace fakefs {
inline std::map<std::string,std::string> files;
inline bool failWrite=false, failRename=false, failRead=false;
inline size_t readBytes=0, writeBytes=0;
}
class File {
  struct Handle { std::string path; size_t offset=0, next=0; bool directory=false; };
  std::shared_ptr<Handle> h;
public:
  File()=default;
  File(std::string path,bool directory=false):h(std::make_shared<Handle>()){h->path=path;h->directory=directory;}
  explicit operator bool() const {return bool(h);}
  bool isDirectory(){return h&&h->directory;}
  const char *name(){return h->path.c_str()+1;}
  size_t size(){return h?fakefs::files[h->path].size():0;}
  size_t position(){return h?h->offset:0;}
  bool seek(size_t p){if(!h||p>size())return false;h->offset=p;return true;}
  int available(){return h?int(size()-h->offset):0;}
  int read(){if(!available())return -1;return uint8_t(fakefs::files[h->path][h->offset++]);}
  size_t read(uint8_t *p,size_t n){if(fakefs::failRead)return 0;size_t k=min(n,size_t(available()));memcpy(p,fakefs::files[h->path].data()+h->offset,k);h->offset+=k;fakefs::readBytes+=k;return k;}
  size_t write(const uint8_t *p,size_t n){if(!h||fakefs::failWrite)return 0;auto &s=fakefs::files[h->path];if(h->offset+n>s.size())s.resize(h->offset+n);memcpy(&s[h->offset],p,n);h->offset+=n;fakefs::writeBytes+=n;return n;}
  size_t print(const char *p){return write(reinterpret_cast<const uint8_t *>(p),strlen(p));}
  void flush(){}
  void close(){h.reset();}
  File openNextFile(){if(!h||h->next>=fakefs::files.size())return {};auto i=fakefs::files.begin();std::advance(i,h->next++);return File(i->first);}
};
struct FakeLittleFS {
  bool begin(bool){return true;}
  bool exists(const char *p){return fakefs::files.count(p);}
  File open(const char *p,const char *mode="r"){if(std::string(p)=="/")return File("/",true);if(*mode=='w')fakefs::files[p]="";if(!exists(p))return {};return File(p);}
  bool remove(const char *p){return fakefs::files.erase(p);}
  bool rename(const char *a,const char *b){if(fakefs::failRename||!exists(a))return false;fakefs::files[b]=fakefs::files[a];fakefs::files.erase(a);return true;}
  size_t totalBytes(){return 917504;}
  size_t usedBytes(){size_t n=0;for(auto &x:fakefs::files)n+=x.second.size();return n;}
};
inline FakeLittleFS LittleFS;
