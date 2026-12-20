#pragma once
#include <stdint.h>

// Hardware-independent state and interlocks; elapsed checks tolerate millis wrap.
struct Controller {
  enum Mode : uint8_t { SOLID, BREATHE, CHASE, RAINBOW };
  bool ready=false, lightOn=false, armed=false, motor=false, cooling=false;
  uint32_t armedAt=0, motorAt=0, stoppedAt=0, lightAt=0;
  uint8_t red=255, green=0, blue=0, brightness=100;
  Mode mode=SOLID;
  void stopMotor(uint32_t now) {
    if (motor) { cooling=true; stoppedAt=now; }
    motor=false; armed=false;
  }
  void stopAll(uint32_t now) { stopMotor(now); lightOn=false; ready=false; }
  void confirmPower(uint32_t now) { stopAll(now); ready=true; }
  bool armMotor(uint32_t now) {
    if (!ready || lightOn || motor || cooling) return false;
    armed=true; armedAt=now; return true;
  }
  bool runMotor(uint32_t now) {
    if (armed && uint32_t(now-armedAt)>=15000) armed=false;
    if (!ready || lightOn || !armed || motor || cooling) return false;
    armed=false; motor=true; motorAt=now; return true;
  }
  bool turnLightOn(uint32_t now) {
    if (!ready || motor) return false;
    armed=false; lightOn=true; lightAt=now; return true;
  }
  // Returns event bits: 1 motor timeout, 2 arm expired, 4 light timeout.
  uint8_t tick(uint32_t now) {
    uint8_t events=0;
    if (cooling && uint32_t(now-stoppedAt)>=10000) cooling=false;
    if (motor && uint32_t(now-motorAt)>=1000) { stopMotor(now); events|=1; }
    if (armed && uint32_t(now-armedAt)>=15000) { armed=false; events|=2; }
    if (lightOn && uint32_t(now-lightAt)>=30000) { lightOn=false; events|=4; }
    return events;
  }
  void color(uint16_t i, uint32_t now, uint8_t& r, uint8_t& g, uint8_t& b) const {
    r=g=b=0;
    if (!ready || !lightOn || motor) return;
    uint32_t rr=red, gg=green, bb=blue, level=brightness;
    if (mode==BREATHE) {
      const uint32_t phase=now%4000;
      level=level*(phase<=2000 ? phase : 4000-phase)/2000;
    } else if (mode==CHASE && i!=(now/150)%30) return;
    else if (mode==RAINBOW) {
      const uint8_t hue=uint8_t((uint32_t(i)*256/30+now/40)%256);
      if (hue<85) { rr=255-hue*3; gg=hue*3; bb=0; }
      else if (hue<170) { rr=0; gg=255-(hue-85)*3; bb=(hue-85)*3; }
      else { rr=(hue-170)*3; gg=0; bb=255-(hue-170)*3; }
    }
    r=uint8_t(rr*level*4/25500);
    g=uint8_t(gg*level*4/25500);
    b=uint8_t(bb*level*4/25500);
  }
};

// STOP tokens are detected before queueing, even in a semicolon batch.
inline bool containsStop(const char* text) {
  char token[201]; unsigned n=0;
  for (unsigned i=0;;++i) {
    char c=text[i];
    if (c==';' || c=='\n' || c=='\0') {
      while (n && (token[n-1]==' ' || token[n-1]=='\r' || token[n-1]=='\t')) --n;
      token[n]='\0'; unsigned start=0;
      while (token[start]==' ' || token[start]=='\t' || token[start]=='\r') ++start;
      const char* p=token+start;
      if ((p[0]=='X' && p[1]=='\0') ||
          (p[0]=='O' && p[1]=='F' && p[2]=='F' && p[3]=='\0') ||
          (p[0]=='S' && p[1]=='T' && p[2]=='O' && p[3]=='P' && p[4]=='\0')) return true;
      n=0; if (!c) break;
    } else {
      if (n>=200) return true; // Oversize input fails closed.
      if (c>='a' && c<='z') c-=('a'-'A');
      token[n++]=c;
    }
  }
  return false;
}
