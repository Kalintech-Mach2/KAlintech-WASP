#pragma once
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include <ctype.h>
typedef unsigned int uint;
#define OUTPUT 1
template<class T, class A, class B> T constrain(T x, A a, B b){ return x<a?a:(x>b?b:x);} 
uint32_t micros(); uint32_t millis(); void delayMicroseconds(uint32_t);
void pinMode(int,int); void analogWrite(int,int); void analogWriteFreq(int); void analogWriteRange(int);
struct SerialT { void begin(long); int available(); int read(); size_t write(const uint8_t*, size_t); };
extern SerialT Serial;
void busy_wait_at_least_cycles(uint32_t); void busy_wait_us(uint32_t);
