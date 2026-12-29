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
#define RTC_NOINIT_ATTR
extern uint32_t FAKE_US; void advance(uint32_t us); extern uint32_t ECHO_US;
inline uint32_t micros(){return FAKE_US;} inline uint32_t millis(){return FAKE_US/1000;} inline void delay(int ms){advance(ms*1000);} inline void delayMicroseconds(int us){advance(us);}
inline void pinMode(int,int){} inline void digitalWrite(int,int){} inline unsigned long pulseIn(int,int,unsigned long to){ uint32_t w=std::min<uint32_t>(ECHO_US,to); advance(w); return ECHO_US<to?ECHO_US:0; }
struct SerialT{ std::string in, line; size_t p=0; double fifo=0; uint32_t last=0; void begin(int){} int available(){return in.size()-p;} int read(){return in[p++];}
 void put(const char*s); void print(const char*s){put(s);} void printf(const char*f,...){ char b[200]; va_list a; va_start(a,f); vsnprintf(b,200,f,a); va_end(a); put(b);} }; extern SerialT Serial;
typedef bool boolean; typedef uint8_t byte;
inline long map(long x,long a,long b,long c,long d){return (x-a)*(d-c)/(b-a)+c;}
