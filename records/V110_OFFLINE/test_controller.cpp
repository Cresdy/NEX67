// Host-only tests: this cpp is excluded from the Arduino build below.
#ifndef ARDUINO
#include "controller.h"
#include <cassert>
#include <iostream>
int main() {
  Controller c;
  assert(!c.ready && !c.motor && !c.lightOn && !c.armMotor(0) && !c.runMotor(0));
  c.confirmPower(0); assert(c.turnLightOn(10)); assert(!c.armMotor(11));
  c.stopAll(20); assert(!c.ready && !c.lightOn && !c.runMotor(21));
  c.confirmPower(30); assert(c.armMotor(31)); assert(c.runMotor(32));
  assert(!c.turnLightOn(33) && !c.armMotor(33) && !c.runMotor(33));
  assert(c.tick(1031)==0 && c.motor);
  assert(c.tick(1032)==1 && !c.motor && !c.armed && c.cooling);
  assert(!c.armMotor(11031)); c.tick(11032); assert(c.armMotor(11032));
  assert(!c.runMotor(26032) && !c.armed); // exact 15s expiry, even without tick
  assert(c.armMotor(26033)); assert(c.turnLightOn(26034)); assert(!c.armed && !c.runMotor(26035));
  assert(c.tick(56033)==0 && c.lightOn); assert(c.tick(56034)==4 && !c.lightOn);
  assert(c.armMotor(56035)); assert(c.runMotor(56036));
  c.stopAll(56037); assert(!c.ready && !c.motor && c.cooling);
  c.confirmPower(56038); assert(!c.armMotor(56038)); // P/STOP cannot bypass cooldown
  c.tick(66037); assert(c.armMotor(66037)); assert(c.tick(81037)==2 && !c.armed);
  c.stopAll(0); c.cooling=false;
  c.confirmPower(UINT32_MAX-500); assert(c.armMotor(UINT32_MAX-500));
  assert(c.runMotor(UINT32_MAX-500));
  assert(c.tick(uint32_t(UINT32_MAX-500+999u))==0);
  assert(c.tick(uint32_t(UINT32_MAX-500+1000u))==1);
  c.tick(uint32_t(c.stoppedAt+10000)); assert(!c.cooling);
  c.confirmPower(0); c.turnLightOn(0);
  for(int mode=0;mode<4;++mode) {
    c.mode=static_cast<Controller::Mode>(mode);
    for(uint32_t t=0;t<12000;t+=37) for(uint16_t i=0;i<30;++i) {
      uint8_t r,g,b;c.color(i,t,r,g,b);assert(r<=4 && g<=4 && b<=4);
    }
  }
  c.mode=Controller::SOLID;uint8_t r,g,b;c.color(0,0,r,g,b);assert(r==4 && g==0 && b==0);
  c.stopAll(1);c.color(0,1,r,g,b);assert(r==0 && g==0 && b==0);
  assert(containsStop("RGB 255 0 0; stop ;ON"));
  assert(containsStop("\toFf\r\n")); assert(containsStop("X"));
  assert(!containsStop("MODE CHASE;ON")); assert(!containsStop("STOPPED"));
  assert(!containsStop(""));
  std::cout<<"PASS: readiness, LED/motor interlock, 1s cutoff, 10s cooldown, 15s arm expiry, global stop/disarm, 30s light timeout, rollover, all mode cap4, priority STOP token detection.\n";
}
#endif
