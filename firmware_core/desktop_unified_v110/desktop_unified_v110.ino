// v110: sequential dual-axis ToF follow with independent time budgets.
#include <Arduino.h>
#include <Wire.h>
#include <cmath>
#include <cstring>
#include "target_tracker.h"

constexpr uint8_t PAN=15, TILT=16, SDA_PIN=17, SCL_PIN=18;
constexpr uint32_t POLL_MS=100, LEASE_MS=160, REVERSE_PAUSE_MS=80;
constexpr uint32_t STEP_MS=40, OBSERVE_MS=160;
constexpr uint32_t MAX_NET_MS=640, MAX_TOTAL_MS=12800;
constexpr float CENTER=3.5f, HOLD_ERROR=0.8f, START_ERROR=1.35f, REARM_ERROR=1.15f;
uint8_t address=0;
bool reading=false, settling=false, following=false;
uint32_t settlingAt=0,lastPoll=0,requestAt=0,receivedAt=0,replySequence=0;
uint8_t lastServed=16;
struct Axis {
 uint8_t pin; const char* name;
 bool locked=false,moving=false,waitingForCenter=false,attached=false,budgetExceeded=false;
 uint32_t renewedAt=0,runAt=0,stoppedAt=0,driveMs=0;
 int32_t netDriveMs=0;
 int lastDirection=0,candidateDirection=0;
 uint8_t centerFrames=0,directionFrames=0;
 const char* lastStop="NONE";
 uint32_t lastRunMs=0,plannedStepMs=STEP_MS;
 bool observing=false, stepResultPending=false;
 float stepError=0, previousObservation=0;
 bool previousApproached=false,havePrior=false;
 float priorError=0;
 uint8_t worseningSteps=0;
 uint32_t starts=0, otherStartsAtStep=0;
};
Axis pan{PAN,"PAN"},tilt{TILT,"TILT"};
bool tiltOnly=false;
void serviceMotion();
void stopAll();
bool readStopPending();

bool budgetLimit(const Axis& a,uint32_t elapsed=0){
 const int32_t projected=a.netDriveMs+a.lastDirection*int32_t(elapsed);
 return a.driveMs+elapsed>=MAX_TOTAL_MS || projected>=int32_t(MAX_NET_MS) || projected<=-int32_t(MAX_NET_MS);
}

bool readExact(uint8_t* dst,size_t n){
 while(n){
  serviceMotion();
  if(readStopPending())return false;
  size_t part=n>32?32:n;
  size_t got=Wire.requestFrom(address,part,true);
  if(got!=part){while(Wire.available())Wire.read();return false;}
  for(size_t i=0;i<part;++i)dst[i]=uint8_t(Wire.read());
  dst+=part;n-=part;
 }
 return true;
}
const char* rxError="NONE";
uint8_t lastStatus=0xff,lastCommand=0,sensorError=0;
size_t lastLength=0;uint32_t rxWait=0;
bool exchange(uint8_t cmd,const uint8_t* args,size_t argsLen,uint8_t* result,size_t* resultLen){
 rxError="NONE";lastStatus=0xff;lastCommand=0;sensorError=0;lastLength=0;rxWait=0;
 Wire.beginTransmission(address);
 Wire.write(0x55);Wire.write(uint8_t((argsLen+1)>>8));Wire.write(uint8_t(argsLen+1));Wire.write(cmd);
 if(argsLen)Wire.write(args,argsLen);
 int tx=Wire.endTransmission();
 if(tx!=0){rxError="I2C COMMAND WRITE FAILED";return false;}
 const uint32_t began=millis();
 bool discarded=false;
 while(uint32_t(millis()-began)<8000){
  serviceMotion();
  if(readStopPending())return false;
  uint8_t status=0xff;
  if(!readExact(&status,1) || (status!=0x53 && status!=0x63)){
   for(unsigned wait=0;wait<17;++wait){
    if(readStopPending())return false;
    serviceMotion();delay(1);
   }
   continue;
  }
  lastStatus=status;
  rxWait=millis()-began;
  uint8_t lengthBytes[2];
  if(!readExact(&lastCommand,1)){rxError="SHORT COMMAND BYTE";return false;}
  if(!readExact(lengthBytes,2)){rxError="SHORT LENGTH";return false;}
  lastLength=size_t(lengthBytes[0])|(size_t(lengthBytes[1])<<8);
  if(lastCommand!=cmd){
   // Accept one recognisable out-of-order reply only during stationary ranging.
   const bool previousMatrix=cmd==1 && !reading && lastCommand==2 && lastLength==128;
   const bool previousModeAck=cmd==2 && reading && lastCommand==1 && lastLength==0;
   if(following || discarded || status!=0x53 || !(previousMatrix || previousModeAck)){
    rxError="RESPONSE COMMAND MISMATCH";return false;
   }
   if(previousMatrix){
    uint8_t scratch[32];
    for(unsigned chunk=0;chunk<4;++chunk){
     if(!readExact(scratch,sizeof(scratch))){rxError="SHORT STALE MATRIX";return false;}
    }
   }
   discarded=true;
   Serial.println(previousMatrix ? "TOF SYNC | discarded previous matrix; waiting for mode reply" :
                                   "TOF SYNC | discarded previous mode reply; waiting for matrix");
   continue;
  }
  if(lastLength>*resultLen){rxError="RESPONSE EXCEEDS BUFFER";return false;}
  if(lastLength && !readExact(result,lastLength)){rxError="SHORT PAYLOAD";return false;}
  *resultLen=lastLength;
  if(status==0x63){sensorError=lastLength?result[0]:0;rxError="SENSOR FAILED STATUS";return false;}
  if((cmd==1 && lastLength!=0) || (cmd==2 && lastLength!=128)){
   rxError="UNEXPECTED REPLY LENGTH";return false;
  }
  return !readStopPending();
 }
 rxWait=millis()-began;
 rxError="RESPONSE READY TIMEOUT";return false;
}

void printRxError(){
 Serial.printf("RX ERROR: %s | addr=0x%02X status=0x%02X cmd=%u len=%u wait_ms=%lu sensor_code=%u\n",rxError,address,lastStatus,lastCommand,unsigned(lastLength),(unsigned long)rxWait,sensorError);
}

void holdLow(uint8_t pin){
 digitalWrite(pin,LOW);
 pinMode(pin,OUTPUT);
 digitalWrite(pin,LOW);
}

void stopDrive(Axis& a,const char* reason){
 if(!a.moving)return;
 const uint32_t elapsed=millis()-a.runAt;
 a.driveMs+=elapsed;
 a.netDriveMs+=a.lastDirection*int32_t(elapsed);
 a.budgetExceeded=a.budgetExceeded || budgetLimit(a);
 a.moving=false;
 a.stoppedAt=millis();
 a.lastStop=reason;
 a.lastRunMs=elapsed;
 if(strcmp(reason,"STEP COMPLETE")==0){a.observing=true;a.stepResultPending=true;}
 if(!ledcWrite(a.pin,0)){
  ledcDetach(a.pin);
  holdLow(a.pin);
  a.attached=false;
  following=false;
  a.lastStop="PWM FAULT";
  Serial.println("STOP | PWM FAULT");
 }
 // Log after output withdrawal, never before it.
 Serial.printf("MOTION STOP | t_ms=%lu axis=%s reason=%s run_ms=%lu total_ms=%lu net_ms=%ld\n",
  (unsigned long)a.stoppedAt,a.name,a.lastStop,(unsigned long)elapsed,
  (unsigned long)a.driveMs,(long)a.netDriveMs);
}

void stopFollow(const char* reason){
 for(Axis* ptr:{&pan,&tilt}){
  Axis& a=*ptr; stopDrive(a,reason);
  if(a.attached)ledcDetach(a.pin);
  a.attached=false;holdLow(a.pin);
  a.observing=false;a.stepResultPending=false;a.havePrior=false;
  a.locked=false;a.centerFrames=0;a.directionFrames=0;
 }
 following=false;
 Serial.printf("FOLLOW END | t_ms=%lu reason=%s\n",(unsigned long)millis(),reason);
}

void serviceAxis(Axis& a){
 if(!a.moving)return;
 const uint32_t now=millis();
 if(now-a.runAt>=a.plannedStepMs || now-a.renewedAt>=LEASE_MS ||
    budgetLimit(a,now-a.runAt)){

  const bool leaseLimit=now-a.renewedAt>=LEASE_MS;
  const bool netLimit=abs(a.netDriveMs+a.lastDirection*int32_t(now-a.runAt))>=int32_t(MAX_NET_MS);
  const bool totalLimit=a.driveMs+now-a.runAt>=MAX_TOTAL_MS;
  stopDrive(a,netLimit?"NET LIMIT":totalLimit?"TOTAL LIMIT":now-a.runAt>=a.plannedStepMs?"STEP COMPLETE":"LEASE EXPIRED");
  Serial.printf("STOP FLAGS | axis=%s LEASE=%d NET=%d TOTAL=%d WAIT_CENTER=%d\n",
   a.name,leaseLimit,netLimit,totalLimit,a.waitingForCenter);
 }
}

void serviceMotion(){
 serviceAxis(pan);serviceAxis(tilt);
 if(following && (pan.budgetExceeded || tilt.budgetExceeded))stopFollow("STOP | AXIS TIME LIMIT");
}

void beginRead(){
 if(reading || settling)return;
 unsigned count=0;
 for(uint8_t a=0x30;a<=0x33;++a){
  Wire.beginTransmission(a);
  if(Wire.endTransmission()==0){address=a;++count;}
 }
 if(count!=1){Serial.println("EXPECTED ONE SEN0628");return;}
 const uint8_t mode[]={0,0,0,8};
 uint8_t reply[128];
 size_t size=sizeof(reply);
 if(!exchange(1,mode,sizeof(mode),reply,&size)){if(!readStopPending())printRxError();return;}
 settlingAt=millis();
 settling=true;
 Serial.println("MODE ACK | WAIT 5s");
}

void followCommand(int command){
  switch(command){
   case 'X':case 'x':
    stopFollow("STOP | GPIO15/16 LOW");
    reading=false;
    settling=false;
    break;
   case 'B':case 'b':beginRead();break;
   case 'T':case 't':case 'F':case 'f':{
    if(following)break;
    if(!reading || pan.budgetExceeded || tilt.budgetExceeded || budgetLimit(pan) || budgetLimit(tilt)){
     Serial.println("FOLLOW REJECTED | CHECK READ OR LIMIT");break;
    }
    tiltOnly=(command=='T'||command=='t');
    bool ok=true;
    for(Axis* ptr:{&pan,&tilt}){
     Axis& a=*ptr;
     if(tiltOnly && a.pin==PAN){holdLow(PAN);continue;}
     a.attached=ledcAttach(a.pin,50,14);
     if(!a.attached || !ledcWrite(a.pin,0)){ok=false;break;}
     a.observing=false;a.stepResultPending=false;a.havePrior=false;
     a.waitingForCenter=false;a.locked=false;a.centerFrames=0;a.directionFrames=0;
     // Preserve last direction and stop timestamp across F/T/X.
    }
    if(!ok){stopFollow("STOP | PWM INIT FAULT");break;}
    following=true;
    Serial.println(tiltOnly?"TILT READY | WAIT FOR CENTER":"DUAL READY | WAIT FOR CENTER");
    break;
   }
   case '?':
    Serial.printf("v110 | READING=%d FOLLOW=%d MODE=%s\n",reading,following,tiltOnly?"TILT":"DUAL");
    for(Axis* ptr:{&pan,&tilt}){
     Axis& a=*ptr;
     Serial.printf("%s LOCK=%d PWM=%d MOVING=%d TOTAL_MS=%lu/%lu NET_MS=%ld/%lu WAIT_CENTER=%d LAST_STOP=%s LAST_RUN_MS=%lu STOP_AT_MS=%lu OBSERVING=%d WORSE_STEPS=%u\n",
      a.name,a.locked,a.attached,a.moving,(unsigned long)a.driveMs,(unsigned long)MAX_TOTAL_MS,(long)a.netDriveMs,(unsigned long)MAX_NET_MS,a.waitingForCenter,a.lastStop,(unsigned long)a.lastRunMs,(unsigned long)a.stoppedAt,a.observing,unsigned(a.worseningSteps));
    }
    break;
  }
}

void updateFollow(Axis& a,float coordinate){
 const uint32_t now=millis();
 if((a.budgetExceeded || budgetLimit(a))){stopFollow("STOP | TIME PROXY OR TOTAL LIMIT");return;}
 const float error=coordinate-CENTER;
 const float magnitude=fabsf(error);
 // A successful reply is not proof of a newly captured sensor frame.
 Axis& other=a.pin==PAN?tilt:pan;
 // Count consecutive usable reply directions during observation too. Never drive here.
 if(a.locked && !a.moving){
  if(magnitude<START_ERROR){a.directionFrames=0;}
  else{
   const int observed=error>0?1:-1;
   if(a.candidateDirection!=observed){a.candidateDirection=observed;a.directionFrames=0;}
   if(a.directionFrames<3)++a.directionFrames;
  }
 }
 const bool closing=a.havePrior && error*a.priorError>0 && fabsf(a.priorError)-magnitude>0.12f;
 a.priorError=error;
 a.havePrior=true;
 bool deferRepeat=false;
 bool secondWorsening=false;
 if(a.observing){
  const bool approached=error*a.lastDirection>0 && magnitude<fabsf(a.previousObservation)
                        && a.previousObservation*a.lastDirection>0;
  deferRepeat=a.stepResultPending && a.previousApproached && approached;
  a.previousObservation=error;
  a.previousApproached=approached;
  if(now-a.stoppedAt<OBSERVE_MS)return;
  a.observing=false;
  if(a.stepResultPending){
   a.stepResultPending=false;
   const float before=fabsf(a.stepError);
   const bool otherMoved=other.starts!=a.otherStartsAtStep;
   const bool worse=magnitude>before+0.35f;
   if(worse){if(a.worseningSteps<3)++a.worseningSteps;}else a.worseningSteps=0;
   Serial.printf("STEP RESULT | t_ms=%lu axis=%s before=%.2f after=%.2f worse=%u other_axis_started=%d reply=%lu req_ms=%lu rx_ms=%lu\n",
     (unsigned long)now,a.name,a.stepError,error,unsigned(a.worseningSteps),otherMoved,(unsigned long)replySequence,(unsigned long)requestAt,(unsigned long)receivedAt);
   secondWorsening=a.worseningSteps==2;
   if(a.worseningSteps>=3){stopFollow("STOP | ERROR WORSENING CHECK DIRECTION/TARGET");return;}
  }
 }
 // Initial acquisition still requires two central frames; no per-burst rearm.
 if(!a.locked){
  stopDrive(a,"WAIT CENTER");
  a.directionFrames=0;
  if(magnitude<=REARM_ERROR){
   if(++a.centerFrames>=2){
    a.locked=true;
    a.waitingForCenter=false;
    a.centerFrames=0;
    Serial.printf("CENTER LOCKED | axis=%s READY TO FOLLOW\n",a.name);
   }
  }else a.centerFrames=0;
  return;
 }
 if(magnitude<=HOLD_ERROR){
  stopDrive(a,"CENTER HOLD");
  a.directionFrames=0;
  return;
 }
 a.centerFrames=0;

 const int direction=error>0?1:-1;
 if(a.moving && direction!=a.lastDirection){
  stopDrive(a,"REVERSAL PAUSE");
  a.directionFrames=0;
  return;
 }
 if(!a.moving){
  if(magnitude<START_ERROR){a.directionFrames=0;return;}
  if(other.moving)return;
  const bool reversing=a.lastDirection && direction!=a.lastDirection;
  if(a.directionFrames<(reversing?3:2) || (a.lastDirection && direction!=a.lastDirection && now-a.stoppedAt<REVERSE_PAUSE_MS))return;
 }

 if(secondWorsening && direction==a.lastDirection){
  Serial.printf("DEFER WORSENING | t_ms=%lu axis=%s error=%.2f\n",(unsigned long)now,a.name,error);
  return;
 }
 if((deferRepeat || closing) && direction==a.lastDirection){
  Serial.printf("DEFER REPEAT | t_ms=%lu axis=%s error=%.2f\n",(unsigned long)now,a.name,error);
  return;
 }

 // Retain the observed starting pulse widths, with a small bounded speed adjustment.
 const int trim=int(fminf(10.0f,fmaxf(0.0f,(magnitude-START_ERROR)*5.0f)));
 // User changed gimbal mounting: invert only TILT electrical polarity.
 // Keep target direction for logs, reversal detection and signed time accounting.
 const int pulseDirection=a.pin==TILT?-direction:direction;
 const uint16_t pulseUs=pulseDirection>0?1425-trim:1550+trim;
 const uint32_t duty=(uint32_t(pulseUs)*16384u+10000u)/20000u;
 if(!ledcWrite(a.pin,duty)){stopFollow("STOP | PWM WRITE FAULT");return;}
 a.renewedAt=millis();
 if(!a.moving){
  // Limit first and reverse corrections to one PWM cycle. Duration is not an angle.
  a.plannedStepMs=(direction!=a.lastDirection || magnitude<2.0f)?20:STEP_MS;
  a.stepError=error;
  a.previousObservation=error;
  a.previousApproached=false;
  a.otherStartsAtStep=other.starts;
  ++a.starts;lastServed=a.pin;
  a.moving=true;
  a.runAt=a.renewedAt;
  const bool reversal=a.lastDirection && direction!=a.lastDirection;
  a.lastDirection=direction;
  a.locked=true;
  Serial.printf("DRIVE | t_ms=%lu axis=%s dir=%s reversal=%d pulse_us=%u error=%.2f\n",
                (unsigned long)a.runAt,a.name,a.pin==PAN?(direction>0?"LEFT":"RIGHT"):(direction>0?"DOWN":"UP"),reversal,unsigned(pulseUs),error);
 }
}

// Two short USB records per reply. Never wait for USB space or send during drive.
struct DepthTrace {
 uint16_t mm[64];
 uint32_t seq, received, dropped;
 uint8_t part=2;
 const char* decision;
} depthTrace;

void queueDepthTrace(const uint16_t* matrix,const char* decision){
 if(depthTrace.part<2)++depthTrace.dropped;
 memcpy(depthTrace.mm,matrix,sizeof(depthTrace.mm));
 depthTrace.seq=replySequence;
 depthTrace.received=receivedAt;
 depthTrace.decision=decision;
 depthTrace.part=0;
}

void serviceDepthTrace(){
 if(depthTrace.part>=2 || pan.moving || tilt.moving || Serial.available())return;
 constexpr char digits[]="0123456789abcdef";
 char line[224];
 if(Serial.availableForWrite()<int(sizeof(line)))return;
 int length=snprintf(line,sizeof(line),"DEPTH8 %lu %lu %u %lu %s ",
     (unsigned long)depthTrace.seq,(unsigned long)depthTrace.received,depthTrace.part,
     (unsigned long)depthTrace.dropped,depthTrace.decision);
 for(int i=0;i<32;++i){
  const uint16_t value=depthTrace.mm[32*depthTrace.part+i];
  for(int shift=12;shift>=0;shift-=4)line[length++]=digits[(value>>shift)&15];
 }
 line[length++]='\n';
 Serial.write((const uint8_t*)line,length);
 ++depthTrace.part;
}

void followTick(){
 serviceMotion();

 if(settling && millis()-settlingAt>=5000){
  settling=false;
  reading=true;
  Serial.println("READING 8x8 | F TO FOLLOW");
 }
 if(!reading || millis()-lastPoll<POLL_MS)return;
 lastPoll=millis();requestAt=lastPoll;
 uint8_t bytes[128];
 size_t size=sizeof(bytes);
 if(!exchange(2,nullptr,0,bytes,&size) || size!=sizeof(bytes)){
  if(readStopPending())return;
  stopFollow(!strcmp(rxError,"USER X")?"STOP | USER X DURING READ":"STOP | SENSOR READ INTERRUPTED");
  reading=false;
  if(strcmp(rxError,"USER X"))printRxError();
  return;
 }

 if(readStopPending())return;
 receivedAt=millis();++replySequence;
 uint16_t matrix[64];
 for(size_t i=0;i<64;++i)matrix[i]=uint16_t(bytes[2*i])|(uint16_t(bytes[2*i+1])<<8);
 const auto target=desk::detect(matrix,{100,285,55,8});
 queueDepthTrace(matrix,!target.valid?"NO_PATCH":target.cells>48?"LARGE_PATCH":"CANDIDATE");
 if(!target.valid || target.cells>48){
  pan.observing=tilt.observing=false;
  pan.havePrior=tilt.havePrior=false;
  stopDrive(pan,"NO TARGET");stopDrive(tilt,"NO TARGET");
  pan.stepResultPending=tilt.stepResultPending=false;
  pan.worseningSteps=tilt.worseningSteps=0;
  pan.centerFrames=tilt.centerFrames=0;
  pan.directionFrames=tilt.directionFrames=0;
  if(following)Serial.println("HOLD | NO TARGET");
  return;
 }
 Serial.printf("TARGET row=%.2f col=%.2f mm=%u cells=%u | %s\n",target.row,target.col,unsigned(target.mm),
               unsigned(target.cells),fabsf(target.col-CENTER)<=HOLD_ERROR?"PAN_CENTER":"PAN_OFFSET");
 if(!following || Serial.available())return;
 // Prefer the axis not most recently started; a non-ready axis cannot block the other.
 const bool tiltFirst=lastServed==PAN;
 if(tiltOnly){updateFollow(tilt,target.row);return;}
 if(tiltFirst){updateFollow(tilt,target.row);if(following)updateFollow(pan,target.col);}
 else{updateFollow(pan,target.col);if(following)updateFollow(tilt,target.row);}
}

// v015: verified LED levels + 1s unloaded motor, mutually exclusive active loads.
// Upload: external USB physically unplugged and OUT discharged; modules may stay.
// Assemble/check all modules only with BOTH supplies unplugged before upload.
// Serial P ONLY after external AHCT/strip/driver supply ON; supply NOT sensed.
// No hardware current limiting or guaranteed fix for earlier startup full-on.
#include <Arduino.h>
#include <Adafruit_NeoPixel.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <atomic>
#include "controller.h"

constexpr uint8_t DATA=4, IN1=5, IN2=6, STBY=7;
Adafruit_NeoPixel strip(30, DATA, NEO_GRB+NEO_KHZ800);
Controller control;
// Peripheral initialization survives STOP/disconnect; READY is only authorization.
bool stripInitialized=false;
struct Message { uint32_t epoch; char text[201]; };
QueueHandle_t messages=nullptr;
std::atomic<bool> linkUp{false}, urgentStop{false}, advertiseAgain{false};
std::atomic<uint32_t> epoch{0};
uint32_t animationAt=0;

void motorPinsOff() {
  digitalWrite(STBY,LOW); digitalWrite(IN1,LOW); digitalWrite(IN2,LOW);
}
void render() {
  if (!control.ready || control.motor) return;
  for (uint16_t i=0;i<30;++i) {
    uint8_t r,g,b; control.color(i,millis(),r,g,b);
    strip.setPixelColor(i,r,g,b);
  }
  strip.show(); // RMT owns DATA after first show and leaves it LOW at end of frame.
}
void stopAll() {
  motorPinsOff();
  ++epoch;
  reading=false; settling=false;
  stopFollow("GLOBAL STOP");
  while (Serial.available()) Serial.read();
  const bool powered=control.ready;
  control.stopAll(millis());
  if (powered) { strip.clear(); strip.show(); }
  if (!stripInitialized) digitalWrite(DATA,LOW);
  xQueueReset(messages);
}
void status() {
  const char* names[]={"SOLID","BREATHE","CHASE","RAINBOW"};
  Serial.printf("v110 READY=%d ON=%d MODE=%s RGB=%u,%u,%u BRIGHT=%u CAP=4/255 MOTOR=%d ARMED=%d COOLING=%d BLE=%d\n",
    control.ready,control.lightOn,names[control.mode],control.red,control.green,
    control.blue,control.brightness,control.motor,control.armed,control.cooling,linkUp.load());
}
class Connections : public BLEServerCallbacks {
  void onConnect(BLEServer*) override { ++epoch; linkUp=true; }
  void onDisconnect(BLEServer*) override {
    linkUp=false; ++epoch; urgentStop=true; advertiseAgain=true;
  }
} connections;
class Receiver : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* c) override {
    auto value=c->getValue();
    if (!value.length()) return;
    if (value.length()>200) { urgentStop=true; return; }
    Message m={}; m.epoch=epoch.load();
    memcpy(m.text,value.c_str(),value.length());
    // Embedded NUL is not a valid text command.
    if (strlen(m.text)!=value.length() || containsStop(m.text)) { urgentStop=true; return; }
    if (!linkUp.load() || xQueueSend(messages,&m,0)!=pdTRUE) urgentStop=true;
  }
} receiver;

// Returns true when the rest of the batch must be discarded.
bool command(String line) {
  line.trim(); line.toUpperCase();
  if (!line.length()) return false;
  if (line=="STOP" || line=="OFF" || line=="X") {
    stopAll(); Serial.println("STOP ALL | DISARMED | serial P required"); return true;
  }
  if (line=="PING") { Serial.println("PONG"); return false; }
  if (line=="STATUS") { status(); return false; }
  if ((reading || settling || following) && (line=="ON" || line=="MARM" || line=="MRUN")) {
    Serial.println("BUSY | sensor session active"); return true;
  }
  if (line=="MARM") {
    if (control.armMotor(millis())) Serial.println("MOTOR ARMED | one shot 1000ms | expires 15s");
    else Serial.println("ERR MOTOR ARM | require READY, lights OFF, no cooldown");
    return false;
  }
  if (line=="MRUN") {
    // Print only after stopping or on rejection; never print while enabled.
    if (!control.runMotor(millis())) { Serial.println("ERR MOTOR RUN | not armed/busy/cooldown"); return true; }
    digitalWrite(IN1,HIGH); digitalWrite(IN2,LOW); digitalWrite(STBY,HIGH);
    return true;
  }
  if (!control.ready) { Serial.println("ERR NOT READY | serial P after external power ON"); return false; }
  int r,g,b,n; char extra;
  if (line=="ON") { control.turnLightOn(millis()); }
  else if (line.startsWith("RGB ")) {
    if (sscanf(line.c_str(),"RGB %d %d %d %c",&r,&g,&b,&extra)!=3 ||
        r<0 || r>255 || g<0 || g>255 || b<0 || b>255) { Serial.println("ERR RGB"); return false; }
    control.red=r; control.green=g; control.blue=b;
  } else if (line.startsWith("BRIGHT ")) {
    if (sscanf(line.c_str(),"BRIGHT %d %c",&n,&extra)!=1 || n<0 || n>100) { Serial.println("ERR BRIGHT"); return false; }
    control.brightness=n;
  } else if (line.startsWith("MODE ")) {
    String mode=line.substring(5); mode.trim();
    if (mode=="SOLID") control.mode=Controller::SOLID;
    else if (mode=="BREATHE") control.mode=Controller::BREATHE;
    else if (mode=="CHASE") control.mode=Controller::CHASE;
    else if (mode=="RAINBOW") control.mode=Controller::RAINBOW;
    else { Serial.println("ERR MODE"); return false; }
  } else { Serial.println("ERR COMMAND"); return false; }
  control.armed=false;
  if (control.lightOn) control.lightAt=millis();
  render(); Serial.println("OK"); return false;
}

void setup() {
  holdLow(PAN); holdLow(TILT);
  Wire.begin(SDA_PIN,SCL_PIN,100000); Wire.setTimeOut(20);
  digitalWrite(STBY,LOW); pinMode(STBY,OUTPUT);
  digitalWrite(IN1,LOW); pinMode(IN1,OUTPUT);
  digitalWrite(IN2,LOW); pinMode(IN2,OUTPUT);
  digitalWrite(DATA,LOW); pinMode(DATA,OUTPUT);
  Serial.begin(115200); delay(1500);
  messages=xQueueCreate(4,sizeof(Message));
  if (!messages) { motorPinsOff(); while (true) delay(1000); }
  BLEDevice::init("AI-EGG-DESK");
  auto server=BLEDevice::createServer(); server->setCallbacks(&connections);
  auto service=server->createService("6e400001-b5a3-f393-e0a9-e50e24dcca9e");
  auto rx=service->createCharacteristic("6e400002-b5a3-f393-e0a9-e50e24dcca9e",BLECharacteristic::PROPERTY_WRITE);
  rx->setCallbacks(&receiver); service->start();
  auto advertising=BLEDevice::getAdvertising();
  advertising->addServiceUUID(service->getUUID()); advertising->setScanResponse(true); advertising->start();
  Serial.println("v110 BLE UNIFIED | LED CAP=4/255 | MOTOR=1000ms | active loads interlocked");
  Serial.println("DISARMED | MOTOR STBY LOW | GPIO4 LOW | serial P only AFTER external supply ON");
  Serial.println("Serial P=confirm power, X=stop/disarm, ?=status; BLE STOP/OFF, ON, RGB, BRIGHT, MODE, MARM, MRUN");
}

bool readStopPending() {
  if (urgentStop.load()) return true;
  if (Serial.available() && (Serial.peek()=='X' || Serial.peek()=='x')) {
    urgentStop=true;
    return true;
  }
  return false;
}

void loop() {
  serviceMotion();
  // Never lose a disconnect event even if the phone reconnects before this loop.
  if (urgentStop.exchange(false)) {
    stopAll(); Serial.println("STOP ALL | BLE stop/disconnect/input fault | DISARMED");
    return;
  }
  const uint8_t events=control.tick(millis());
  if (events&1) { motorPinsOff(); Serial.println("AUTO STOP | MOTOR STBY LOW | DISARMED MOTOR | COOLDOWN 10s"); }
  if (events&2) Serial.println("MOTOR ARM EXPIRED");
  if (events&4) { render(); Serial.println("AUTO OFF | LED idle 30s"); }
  if (Serial.available()) {
    const char c=Serial.read();
    if (c=='X' || c=='x') { stopAll(); Serial.println("STOP ALL | DISARMED"); return; }
    if (!control.motor) {
      if (c=='?') { status(); followCommand('?'); }
      else if (c=='B'||c=='b'||c=='F'||c=='f'||c=='T'||c=='t') {
        if(control.ready && !control.armed && !control.lightOn) followCommand(c);
        else Serial.println("FOLLOW REJECTED | require READY, lights off, motor disarmed");
      }
      else if ((c=='P' || c=='p') && !reading && !settling) {
        motorPinsOff(); xQueueReset(messages);
        if (!stripInitialized) {
          if (!strip.begin()) {
            stopAll(); Serial.println("ERR LED INIT | DISARMED"); return;
          }
          stripInitialized=true;
        }
        control.confirmPower(millis()); render();
        Serial.println("READY | supply not sensed; verify lights dark and motor stopped");
      }
    }
  }
  if (!control.motor && advertiseAgain.exchange(false) && !linkUp.load()) BLEDevice::startAdvertising();
  Message m;
  if (xQueueReceive(messages,&m,0)==pdTRUE) {
    if (control.motor || !linkUp.load() || m.epoch!=epoch.load()) return;
    String text(m.text); text.replace(';','\n'); unsigned start=0;
    for (unsigned i=0;i<=text.length();++i) {
      if (urgentStop.load()) return;
      if (i==text.length() || text[i]=='\n') {
        if (command(text.substring(start,i))) return;
        start=i+1;
      }
    }
  }
  if (!control.motor && control.ready && control.lightOn &&
      control.mode!=Controller::SOLID && uint32_t(millis()-animationAt)>=40) {
    animationAt=millis(); render();
  }
  if (!urgentStop.load()) followTick();
  if (urgentStop.exchange(false)) stopAll();
  if(!urgentStop.load())serviceDepthTrace();
  delay(1);
}
