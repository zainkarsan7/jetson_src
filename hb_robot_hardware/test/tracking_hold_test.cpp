// Exercise the actual firmware supervisor and pulse ISR without serial/hardware.
#include <cassert>
#include <initializer_list>
#define __AVR_ATmega4809__
#include "../firmware/nano_every_bridge/nano_torch_height.cpp"

static void resetTracking(int32_t p,int8_t cmd) {
  for(auto& v:cfg) v=0;
  cfg[RET]=200;cfg[DIVE]=800;cfg[LINK_MS]=750;
  cfg[TRACK_RATE]=20;cfg[TRACK_OFFSET]=80;
  configured=true;referenced=true;trackingAuthorized=true;qualified=true;
  permit=2;permitAt=ms;fault=NONE;state=TRACK;position=p;
  trackLow=-720;trackHigh=-560;correction=direction=cmd;
  rate=targetRate=20;phase=0;activeId=0;remaining=0;
  test_home_switch=false;test_step_pulses=0;pulse=false;
  trackingProgressValid=true;startupHomePending=false;
}

static void ticks(unsigned n) {
  for(unsigned i=0;i<n;++i) {permitAt=ms;TCB1_INT_vect();}
}

int main() {
  for(const auto dir:{-1,1}) {
    const int32_t limit=dir<0?-720:-560;
    resetTracking(limit,dir);superviseAxis();
    assert(state==HOLD && fault==NONE && trackingAuthorized && qualified);
    ticks(20000);
    assert(state==HOLD && position==limit && test_step_pulses==0);
    // An inward request resumes tracking; the window never moves with saturation.
    correction=-dir;superviseAxis();assert(state==TRACK);
    ticks(1000);assert((dir<0?position>limit:position<limit));
    assert(position>=trackLow && position<=trackHigh && fault==NONE);
  }
  resetTracking(-1000,-1);trackLow=-1100;
  ticks(2000);
  assert(state==HOLD && position==-1000 && fault==NONE && test_step_pulses==0);
  correction=1;superviseAxis();ticks(1000);assert(position>-1000);

  resetTracking(-720,-1);superviseAxis();permitAt=ms-751;superviseAxis();
  assert(state==PAUSED && fault==LINK_LOST && !trackingAuthorized);
  resetTracking(-720,-1);superviseAxis();permit=3;superviseAxis();
  assert(state==PAUSED && fault==TORCH_INVALID);
  resetTracking(-720,-1);superviseAxis();permit=1;qualified=false;superviseAxis();
  assert(state==FAULT && fault==ARC_UNSTABLE);
  resetTracking(-1000,-1);state=SEARCH;remaining=10;budget=10000;began=ms;
  ticks(1);assert(state==FAULT && fault==SEARCH_END);
  resetTracking(-570,1);test_home_switch=true;ticks(1);
  assert(state==FAULT && fault==HOME_LOST);
  puts("tracking hold: saturation, reversal, travel limits, search and watchdog checks passed");
}
