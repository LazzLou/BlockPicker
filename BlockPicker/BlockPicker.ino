// Arduino Mega 2560 + PCA9685 at 0x40. Serial Monitor: 115200, Newline.
// Arm: 10-13. Optional manual gripper: 15.
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <stdlib.h>
#include <string.h>
#include "Cycle.h"

Adafruit_PWMServoDriver pwm(0x40);
Pose current={{0,90,0,0}}; // simulated upright pose for CHECK until enabled
bool driverOK=false, armed=false, stopped=false;
char input[80];
uint8_t length=0;
bool overlong=false;

void printPose(const Pose &p) {
  Point x=forward(p);
  Serial.print(F("Z correction mm: "));Serial.println(toolZOffset,1);
  Serial.print(F("Estimated XYZ MM: "));
  Serial.print(x.x,1);Serial.print(' ');Serial.print(x.y,1);Serial.print(' ');Serial.println(x.z,1);
  Serial.print(F("Pitch deg: "));Serial.println(pitchOf(p),1);
  Serial.print(F("Pulses 10 11 12 13 (us):"));
  for(uint8_t i=0;i<4;i++){Serial.print(' ');Serial.print(lroundf(pulseOf(i,p.q[i])));}
  Serial.println();
}

void help() {
  Serial.println(F("PLAN | HOVER | PICK x y dropX dropY (mm)"));
  Serial.println(F("CHECK x y z  | show a plan without moving (mm)"));
  Serial.println(F("ARM p10 p11 p12 p13  | enable at known current physical pose"));
  Serial.println(F("MOVE x y z   | move in mm after ARM"));
  Serial.println(F("OPEN | CLOSE  | C15 independent of ARM, 960 / 1340 us"));
  Serial.println(F("STATUS | HELP | ! (stop motion and hold last pulses)"));
}

bool moving=false;
int pendingGrip=0;
int lastGrip=0;

void writeGrip(int us) {
  if(!driverOK){Serial.println(F("ERR C15 PCA9685 unavailable"));return;}
  if(armed && us==GRIP_CLOSE_US && forward(current).z+toolZOffset-CLOSED_Z_OFFSET_MM<MIN_TCP_Z_MM-0.001f){
    Serial.println(F("ERR CLOSE: raise arm first; closed tip below table"));return;
  }
  // At 50 Hz, convert pulse width in microseconds to 12-bit PWM ticks.
  if(pwm.setPWM(GRIP_CHANNEL,0,(uint16_t)((us*4096L+10000L)/20000L))!=0){
    Serial.println(F("ERR GRIP PWM WRITE"));return;
  }
  lastGrip=us;
  toolZOffset=us==GRIP_CLOSE_US?CLOSED_Z_OFFSET_MM:0.0f;
  Serial.print(us==GRIP_OPEN_US?F("OK OPEN C15 "):F("OK CLOSE C15 "));
  Serial.print(us);Serial.println(F(" us"));
}

// Shared line buffer; command() has copied all numeric arguments before
// entering the planner. Never recursively call command() while busy.
bool readLine(char c,bool busy) {
  if(c=='!'){
    length=0;overlong=false;stopped=true;pendingGrip=0;
    Serial.println(F("HOLD"));return false;
  }
  if(c!='\n' && c!='\r'){
    if(length<sizeof(input)-1)input[length++]=c;else overlong=true;
    return false;
  }
  input[length]='\0';length=0;
  if(overlong){overlong=false;Serial.println(F("ERR LINE TOO LONG"));return false;}
  for(char *p=input;*p;p++)if(*p>='a' && *p<='z')*p-=32;
  if(!busy)return input[0]!=0;
  char *op=strtok(input," \t");
  if(!op)return false;
  int us=!strcmp(op,"OPEN")?GRIP_OPEN_US:(!strcmp(op,"CLOSE")?GRIP_CLOSE_US:0);
  if(stopped || !moving || !us || strtok(nullptr," \t")){
    Serial.println(F("BUSY: command rejected, resend when idle"));return false;
  }
  if(pendingGrip){Serial.println(F("BUSY: C15 queue full, command rejected"));return false;}
  pendingGrip=us;
  Serial.println(us==GRIP_OPEN_US?F("QUEUED OPEN after MOVE"):F("QUEUED CLOSE after MOVE"));
  return false;
}

// Drain serial input during planning and motion so ! can interrupt either.
bool stopRequested() {
  while(Serial.available())readLine((char)Serial.read(),true);
  return stopped;
}

void finishMotion(bool ok) {
  moving=false;
  if(pendingGrip){
    if(ok && !stopped)writeGrip(pendingGrip);
    else Serial.println(F("C15 queue cancelled"));
    pendingGrip=0;
  }
}

// Track the last commanded pose after all four writes succeed.
bool outputPose(const Pose &p) {
  if(!driverOK||!armed||!airPose(p))return false;
  for(uint8_t i=0;i<4;i++) {
    int us=(int)lroundf(pulseOf(i,p.q[i]));
    if(pwm.setPWM(CHANNEL[i],0,(uint16_t)((us*4096L+10000L)/20000L))!=0) {
      armed=false;
      Serial.println(F("ERR PWM WRITE. Pose uncertain; inspect before enabling again."));
      return false;
    }
  }
  current=p;
  return true;
}

bool moveTo(const Pose &target) {
  Pose from=current;
  // The quintic profile's peak slope is 1.875 times its average slope.
  float intervalSeconds=MOVE_INTERVAL_MS*0.001f;
  uint32_t n=(uint32_t)ceilf(1.875f*maxJointDelta(from,target)/(SPEED_DEG_S*intervalSeconds));
  if(!n)n=1;
  for(uint32_t k=1;k<=n;k++) {
    if(stopRequested())return false;
    unsigned long started=millis();
    float t=(float)k/n;
    float s=t*t*t*(10.0f+t*(-15.0f+6.0f*t));
    s=fmaxf(0.0f,fminf(s,1.0f));
    Pose step=k==n?target:interpolatePose(from,target,s);
    if(!outputPose(step))return false;
    while(millis()-started<MOVE_INTERVAL_MS) { if(stopRequested())return false;delay(1); }
  }
  return true;
}

bool number(const char *s,float &v) {
  char *end;
  v=(float)strtod(s,&end);
  return end!=s&&!*end&&isfinite(v);
}

bool waitGrip(unsigned long ms){
  unsigned long t=millis();
  while(millis()-t<ms){if(stopRequested())return false;delay(1);}
  return true;
}
// Use the same waypoints for descent and lift, with one gripper action.
bool runColumn(const Column &c,bool pick){
  for(int i=STEPS-1;i>=0;i--)if(!moveTo(c.q[i]))return false;
  if(!waitGrip(250))return false;
  int us=pick?GRIP_CLOSE_US:GRIP_OPEN_US;
  Serial.println(pick?F("GRASP"):F("RELEASE"));
  writeGrip(us);
  if(lastGrip!=us || !waitGrip(750))return false;
  for(int i=1;i<=STEPS;i++)if(!moveTo(c.q[i]))return false;
  return true;
}
// Hover preview skips both descents and gripper actions.
bool runCycle(const Cycle &c,bool hover){
  Serial.println(F("APPROACH"));
  if(!moveTo(c.pick.q[STEPS]))return false;
  if(hover){if(!waitGrip(2500))return false;}
  else if(!runColumn(c.pick,true))return false;
  Serial.println(F("TRANSFER"));
  if(!moveTo(c.drop.q[STEPS]))return false;
  if(hover){if(!waitGrip(2500))return false;}
  else if(!runColumn(c.drop,false))return false;
  Serial.println(F("RETURN"));
  return moveTo(c.home);
}
void cycleCommand(const char *op,const char **args){
  bool preview=!strcmp(op,"PLAN"),hover=!strcmp(op,"HOVER");
  if(!preview && (!armed || !driverOK || lastGrip!=GRIP_OPEN_US)){
    Serial.println(F("ERR ARM AND OPEN FIRST"));return;
  }
  float xy[4];
  for(int i=0;i<4;i++)if(!number(args[i],xy[i]) || fabsf(xy[i])>321){
    Serial.println(F("ERR XY"));return;
  }
  stopped=false;
  static Cycle c;
  float saved=toolZOffset;
  // Build both columns with the closed-tip model before sending any motion.
  toolZOffset=CLOSED_Z_OFFSET_MM;
  bool ok=buildCycle(c,xy,current,stopRequested);
  toolZOffset=saved;
  if(stopRequested() || !ok){
    Serial.println(F("ERR PLAN: stopped or no checked route"));return;
  }
  Serial.print(F("PITCH pick/drop "));Serial.print(pitchOf(c.pick.q[0]),1);
  Serial.print(' ');Serial.println(pitchOf(c.drop.q[0]),1);
  // PLAN reports the result without moving the arm.
  if(preview){Serial.println(F("PLAN OK"));return;}
  Serial.println(runCycle(c,hover)?F("CYCLE DONE"):F("ERR CYCLE HALTED; inspect arm and grip"));
}

void command(char *line) {
  const char *op=strtok(line," \t");
  if(!op)return;
  const char *args[4];uint8_t n=0;
  const char *token;
  while((token=strtok(nullptr," \t"))) {
    if(n==4){Serial.println(F("ERR TOO MANY ARGUMENTS"));return;}
    args[n++]=token;
  }
  if(!strcmp(op,"PING")&&!n){Serial.println(F("BLOCKPICKER 1"));return;}
  if((!strcmp(op,"PLAN")||!strcmp(op,"HOVER")||!strcmp(op,"PICK")) && n==4){
    cycleCommand(op,args);return;
  }
  if(!strcmp(op,"HELP")&&!n){help();return;}
  if(!strcmp(op,"STATUS")&&!n){
    Serial.println(armed?F("ARMED: commanded pose"):F("DISARMED: reference/last command; not measured"));
    Serial.print(F("Last C15 command us (0=none): "));Serial.println(lastGrip);
    printPose(current);return;
  }
  if(!strcmp(op,"ARM")&&n==4) {
    if(!driverOK||armed){Serial.println(F("ERR DRIVER MISSING OR ALREADY ARMED"));return;}
    float u[4];
    for(uint8_t i=0;i<4;i++) {
      if(!number(args[i],u[i])||floorf(u[i])!=u[i]||u[i]<MIN_PULSE_US[i]||u[i]>MAX_PULSE_US[i]){
        Serial.println(F("ERR ARM PULSE LIMIT"));return;
      }
    }
    Pose p=fromPulses(u);
    if(!airPose(p)){Serial.println(F("ERR ARM POSE OUTSIDE JOINT OR TABLE LIMITS"));return;}
    armed=true;
    if(outputPose(p)){Serial.println(F("ARMED"));printPose(current);}
    return;
  }
  if((!strcmp(op,"OPEN") || !strcmp(op,"CLOSE")) && !n) {
    writeGrip(!strcmp(op,"OPEN")?GRIP_OPEN_US:GRIP_CLOSE_US);
    return;
  }
  bool check=!strcmp(op,"CHECK"), move=!strcmp(op,"MOVE");
  if((check||move)&&n==3) {
    Point x;
    if(!number(args[0],x.x)||!number(args[1],x.y)||!number(args[2],x.z)||!validTarget(x)) {
      Serial.print(F("ERR ENTER FINITE XYZ IN MM (Z >= "));
      Serial.print(MIN_TCP_Z_MM,0);Serial.println(F(")"));return;
    }
    if(move&&!armed){Serial.println(F("ERR ARM REQUIRED. CHECK is available without ARM."));return;}
    stopped=false;moving=move;Plan target;
    bool found=choosePose(x,current,target,stopRequested);
    if(stopRequested() || !found) {
      finishMotion(false);
      Serial.println(stopped?F("STOPPED BEFORE MOVE"):F("ERR NO VALID POSE OR CHECKED ROUTE"));return;
    }
    Serial.println(check?F("CHECK OK: NO MOTION"):F("MOVING"));
    if(target.useVia){Serial.println(F("VIA:"));printPose(target.via);}
    Serial.println(F("TARGET:"));printPose(target.goal);
    if(move){
      bool ok=(!target.useVia || moveTo(target.via)) && moveTo(target.goal);
      finishMotion(ok);
      Serial.println(ok?F("DONE"):F("MOTION INTERRUPTED"));
    }
    return;
  }
  Serial.println(F("ERR COMMAND OR ARGUMENT COUNT. HELP lists commands."));
}

void setup() {
  Serial.begin(115200);Wire.begin();
  driverOK=pwm.begin();
  if(driverOK) {
    if(pwm.setPWM(GRIP_CHANNEL,0,4096)!=0)driverOK=false; // clear stale output
    pwm.setPWMFreq(50);
    for(uint8_t i=0;i<4;i++) if(pwm.setPWM(CHANNEL[i],0,4096)!=0)driverOK=false;
  }
  if(!driverOK)Serial.println(F("PCA9685 unavailable; CHECK only"));
  Serial.println(F("BLOCKPICKER 1 READY. ARM DISABLED. OPEN / CLOSE on C15. TYPE HELP."));
}

void loop() {
  while(Serial.available()) {
    if(readLine((char)Serial.read(),false))command(input);
  }
}
