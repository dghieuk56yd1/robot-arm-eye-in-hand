#pragma once
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <cmath>
#include <cstdlib>
#include <cstdarg>
#include <algorithm>
#include <string>
using std::max; using std::min;
#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define PI 3.14159265358979f
#define RTC_NOINIT_ATTR __attribute__((section("rtcmem")))
extern uint32_t FAKE_US; void advance(uint32_t us); extern uint32_t ECHO_US; uint32_t micros();
inline uint32_t millis(){return micros()/1000;} inline void delay(int ms){advance(ms*1000);} inline void delayMicroseconds(int us){advance(us);}
inline void pinMode(int,int){} inline void digitalWrite(int,int){} inline unsigned long pulseIn(int,int,unsigned long to){ uint32_t w=std::min<uint32_t>(ECHO_US,to); advance(w); return ECHO_US<to?ECHO_US:0; }
struct SerialT{ void begin(int){} int available(); int read(); void print(const char*s); }; extern SerialT Serial;
typedef bool boolean; typedef uint8_t byte;
