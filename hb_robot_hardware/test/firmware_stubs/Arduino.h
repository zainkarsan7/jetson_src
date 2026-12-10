#pragma once
#include <cstdint>
#include <cstdio>
#include <cstddef>
#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define F_CPU 16000000UL
#define min(a,b) ((a)<(b)?(a):(b))
#define max(a,b) ((a)>(b)?(a):(b))
inline bool test_home_switch=false;
inline unsigned test_step_pulses=0;
inline int digitalRead(int) { return test_home_switch?LOW:HIGH; }
inline void digitalWrite(int pin,int level) { if(pin==4 && level==HIGH) ++test_step_pulses; }
inline void pinMode(int,int) {}
inline uint32_t micros() { return 0; }
struct TestSerial {
  void begin(unsigned long) {}
  int available() {return 0;}
  int read() {return -1;}
  int availableForWrite() {return 0;}
  void write(char) {}
};
inline TestSerial Serial;
struct TestTimer { uint32_t CTRLA=0,CTRLB=0,CCMP=0,CNT=0,INTFLAGS=0,INTCTRL=0; };
inline TestTimer TCB1;
#define TCB_CAPT_bm 1
#define TCB_CNTMODE_INT_gc 0
#define TCB_CLKSEL_CLKDIV2_gc 0
#define TCB_ENABLE_bm 1
