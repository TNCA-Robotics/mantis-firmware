#pragma once
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
#include <cmath>
using std::min; using std::max;
using String = std::string;
using byte = uint8_t;
constexpr int LOW = 0, OUTPUT = 1, SERIAL_8N1 = 0;
#define PROGMEM
inline uint32_t fakeMs = 1000;
inline uint32_t millis() { return fakeMs; }
inline uint32_t micros() { return fakeMs * 1000; }
inline void delay(uint32_t ms) { fakeMs += ms; }
inline void digitalWrite(int, int) {}
inline void pinMode(int, int) {}
struct FakeSerial {
  std::string input, output;
  int writeCapacity=4096;
  void begin(unsigned, int = 0, int = 0, int = 0) {}
  void setRxBufferSize(unsigned) {}
  int available() { return int(input.size()); }
  int availableForWrite() { return writeCapacity; }
  int read() { int c = static_cast<unsigned char>(input[0]); input.erase(0, 1); return c; }
  size_t write(const uint8_t *data, size_t count) { output.append(reinterpret_cast<const char *>(data), count); return count; }
};
inline FakeSerial Serial, Serial1;
struct FakeEsp { unsigned restarts = 0; unsigned getFreeHeap() { return 200000; } unsigned getMinFreeHeap() { return 180000; } void restart() { ++restarts; } };
inline FakeEsp ESP;
