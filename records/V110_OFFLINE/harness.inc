
#include <cstdint>
#include <cmath>
#include <cstring>
#include <cassert>
#include <array>
#include <vector>
#include <iostream>
#include "target_tracker.h"
using namespace std;
uint32_t now=0;uint32_t millis(){return now;}
vector<int> pulses;vector<unsigned> axes;bool lossNotice=false;array<uint16_t,64> frame;
bool ledcWrite(uint8_t pin,unsigned duty){if(duty){axes.push_back(pin);if(pin==16)pulses.push_back(duty<1229?-1:1);}return true;}
void ledcDetach(uint8_t){}void holdLow(uint8_t){}
struct {template<class...A>void printf(const char*,A...){}void println(const char*s=""){if(strstr(s,"FOLLOW LOST"))lossNotice=true;}int availableForWrite(){return 0;} void write(const uint8_t*,int){} int available(){return 0;}} Serial;
bool readStopPending(){return false;}const char* rxError="NONE";void printRxError(){}
bool exchange(uint8_t,const uint8_t*,size_t,uint8_t*out,size_t*len){assert(*len==128);for(int i=0;i<64;i++){out[i*2]=frame[i]&255;out[i*2+1]=frame[i]>>8;}*len=128;return true;}
#include "actual.inc"
