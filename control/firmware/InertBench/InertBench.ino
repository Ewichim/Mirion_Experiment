// Mega 2560, FastAccelStepper 2.0.2. One operation at a time.
// BENCH6: M<axis>[L|H] measures between slow latches, ending at the requested end.
// Q<axis> re-latches the closer switch from within 20 mm after measurement.
// BENCH5 adds one experiment command, run entirely on the board so its timing
// does not depend on the serial link:
//   P<axis> <dwell mm> <park mm> <peak mm/s> <accel mm/s^2> <hold ms>
// The axis must already rest exactly at park. It ramps to dwell, holds, and
// ramps back to park, printing "T OUT|DWELL|RETURN|PARK <millis>" at each edge.
// Commission new speeds and accelerations with an inert load first.
#include <FastAccelStepper.h>
#include <math.h>
#include <ctype.h>
#include <stdlib.h>

FastAccelStepperEngine engine;
FastAccelStepper *motor[2];
const byte lowPin[]={52,50}, highPin[]={53,51};
const long travel[]={20466,21447};
long usableEnd[]={20466,21447};
const long margin=115; // round 5 mm inward
const float ppm=1600.0f/70;
long pos[2]={0,0}, target, remaining;
bool known[2]={false,false}, ready=false;
byte axis;
enum Mode { IDLE, MOVE_TO, SEEK, RELEASE, CLEARANCE, RELATCH, BACKOFF, RECOVER,
            NUDGE, RAMP, CROSSING, PROFILE };
// Ceilings for the P command. The 1-10 s AmBe and Cs-137 profiles need
// up to 889 mm/s peak and 2000 mm/s^2. The host enforces the same values.
const float maxProfileSpeed=1000, maxProfileAccel=2000;
long parkStep, dwellStep;
unsigned long holdMs, phaseAt;
byte stage; // PROFILE: 0 out, 1 dwell, 2 return
const long spanTolerance=22, slowZone=1372; // ~1 mm tolerance, 60 mm slow approach
long measured[2]={0,0};
enum Reference { LOW_ONLY, FIRST_END, SECOND_END, NEAREST };
Reference referenceMode=LOW_ONLY;
bool towardHigh=false;
Mode mode=IDLE;
int direction;
unsigned long lastPing, nextStep, started, queued;
unsigned long lastHold;
unsigned long moveDelay = 2500;
bool pending=false;
char line[64];
byte used=0;
bool discard=false;

bool low(byte i){ return digitalRead(lowPin[i]); }
bool high(byte i){ return digitalRead(highPin[i]); }
void report(){
  Serial.print(F("BENCH6 "));
  Serial.print(millis());
  Serial.print(mode==IDLE ? F(" IDLE") : F(" BUSY"));
  for(byte i=0;i<2;i++){
    Serial.print(' ');
    if(known[i]) Serial.print(pos[i]/ppm,3); else Serial.print('?');
    Serial.print(' '); Serial.print(low(i)); Serial.print(high(i));
  }
  Serial.println();
}
void fault(const __FlashStringHelper *why){
  if(mode==RAMP || mode==CROSSING || mode==PROFILE) motor[axis]->forceStopAndNewPosition(0);
  if(mode!=IDLE) known[axis]=false;
  mode=IDLE;
  Serial.print(F("FAULT ")); Serial.println(why);
  report();
}
void finish(){
  mode=IDLE;
  Serial.println(F("DONE"));
  report();
}
void beginOp(byte i, Mode m){
  axis=i; mode=m;
  if(m!=SEEK) referenceMode=LOW_ONLY;
  started=lastPing=millis(); nextStep=micros();
  remaining=travel[i]+margin;
  if(m!=MOVE_TO && m!=RAMP && m!=PROFILE) known[i]=false;
  if(m==RECOVER){
    direction=low(i)?1:-1;
    remaining=2*margin;
  }
  Serial.print(F("START ")); Serial.println(line);
  report();
}
void mark(const __FlashStringHelper *edge, unsigned long at){
  Serial.print(F("T ")); Serial.print(edge); Serial.print(' '); Serial.println(at);
}
// Reads " <number>" and advances s past it.
bool field(char *&s, float &value){
  if(*s!=' ') return false;
  char *start=++s, *end;
  value=strtod(start,&end);
  if(end==start || !isfinite(value)) return false;
  s=end;
  return true;
}
void profile(byte i){
  char *s=line+2;
  float dwell, park, speed, accel, hold;
  if(!field(s,dwell) || !field(s,park) || !field(s,speed) || !field(s,accel) || !field(s,hold) || *s){
    Serial.println(F("ERR syntax"));return;
  }
  float top=usableEnd[i]/ppm-5;
  if(dwell<5 || dwell>top || park<5 || park>top){Serial.println(F("ERR range"));return;}
  if(speed<5 || speed>maxProfileSpeed || accel<100 || accel>maxProfileAccel || hold<0 || hold>60000){
    Serial.println(F("ERR profile limits"));return;
  }
  parkStep=lround(park*ppm); dwellStep=lround(dwell*ppm);
  if(pos[i]!=parkStep){Serial.println(F("ERR not at park"));return;}
  if(dwellStep==parkStep){Serial.println(F("ERR stroke"));return;}
  holdMs=lround(hold);
  FastAccelStepper *m=motor[i];
  m->setCurrentPosition(pos[i]);
  if(m->setSpeedInHz(lround(speed*ppm)) || m->setAcceleration(lround(accel*ppm)) ||
     m->moveTo(dwellStep)!=MOVE_OK){
    Serial.println(F("ERR profile rejected"));return;
  }
  // Time the edge before printing, so serial output never delays the motion.
  phaseAt=millis(); stage=0;
  beginOp(i,PROFILE);
  mark(F("OUT"),phaseAt);
}
void handle(){
  if(!strcmp(line,"K")){
    if(mode==NUDGE) lastHold=millis();
    return;
  }
  if(!strcmp(line,"STOP")){
    if(mode==NUDGE) finish();
    return;
  }
  if(!strcmp(line,"X")){ known[0]=known[1]=false; fault(F("ABORT")); return; }
  if(!strcmp(line,"S")){
    lastPing=millis();
    if(ready) report(); else Serial.println(F("FAULT RESET REQUIRED"));
    return;
  }
  if(!ready || mode!=IDLE || pending){ Serial.println(F("ERR unavailable")); return; }
  bool jog=line[0]=='J';
  byte idx=(jog || line[0]=='Q' || line[0]=='H' || line[0]=='R' || line[0]=='C' || line[0]=='M' || line[0]=='U' || line[0]=='P')?1:0;
  if(!line[0] || (line[idx]!='A' && line[idx]!='B')){Serial.println(F("ERR axis"));return;}
  byte i=line[idx]=='B';
  if(motor[i]->isRunning()){Serial.println(F("ERR busy"));return;}
  if(motor[i]->areCommandsSuspended()) motor[i]->resumeCommands();
  if(low(1-i)||high(1-i)|| (low(i)&&high(i))){fault(F("LIMIT"));return;}
  if(line[0]=='R' && !line[2] && (low(i)||high(i))){beginOp(i,RECOVER); return;}
  if(low(i)||high(i)){known[i]=false; fault(F("LIMIT"));return;}
  if((line[0]=='H' && !line[2]) || (line[0]=='M' &&
     (!line[2] || ((line[2]=='H'||line[2]=='L') && !line[3])))){
    referenceMode=line[0]=='M'?FIRST_END:LOW_ONLY;
    towardHigh=referenceMode==FIRST_END && line[2]=='L';
    if(referenceMode==FIRST_END) measured[i]=0;
    beginOp(i,SEEK);return;
  }
  if(line[0]=='Q' && !line[2]){
    if(!known[i] || !measured[i]){Serial.println(F("ERR measure first"));return;}
    towardHigh=pos[i]*2>measured[i];
    long distance=towardHigh?measured[i]-pos[i]:pos[i];
    if(distance<0 || distance>459){Serial.println(F("ERR approach first"));return;}
    referenceMode=NEAREST;
    beginOp(i,SEEK);
    remaining=distance+spanTolerance+1;
    return;
  }
  if(line[0]=='U' && (line[2]=='+' || line[2]=='-') && !line[3] && !known[i]){
    direction=line[2]=='+'?1:-1;
    lastHold=millis();
    beginOp(i,NUDGE);
    return;
  }
  if(!known[i]){Serial.println(F("ERR home first"));return;}
  if(line[0]=='P'){profile(i);return;}
  float requested=0;
  moveDelay = i ? 8750UL : 2500UL;
  if(line[0]=='C' && !line[2]) target=travel[i]/2;
  else {
    if((idx && !jog)||line[idx+1]!=' '){Serial.println(F("ERR syntax"));return;}
    char *s=line+idx+2, *end;
    float mm=strtod(s,&end);
    if(s==end || !isfinite(mm)||fabs(mm)>1000){Serial.println(F("ERR number"));return;}
    // Per-command speed for absolute and jog moves. Homing and recovery use fixed speeds.
    if(*end==' '){
      char *speedText=end+1;
      float speed=strtod(speedText,&end);
      if(end==speedText || !isfinite(speed) || speed<5 || speed>200){
        Serial.println(F("ERR speed"));return;
      }
      moveDelay=ceil(1000000.0f/(ppm*speed));
      requested=speed;
    }
    if(*end){Serial.println(F("ERR syntax"));return;}
    float absolute=mm+(jog?pos[i]/ppm:0);
    if(absolute<5 || absolute>usableEnd[i]/ppm-5){Serial.println(F("ERR range"));return;}
    target=constrain(lround(absolute*ppm),margin,usableEnd[i]-margin);
  }
  if(requested>17 && target!=pos[i]){
    FastAccelStepper *s=motor[i];
    s->setCurrentPosition(pos[i]);
    beginOp(i,RAMP);
    if(s->setSpeedInHz((uint32_t)(requested*ppm)) ||
       s->setAcceleration(lround(500*ppm)) || s->moveTo(target)!=MOVE_OK){
      fault(F("RAMP rejected"));
    }
  } else beginOp(i,MOVE_TO);
}
void service(){
  if(pending){
    if(motor[axis]->isQueueRunning()){
      if(millis()-queued>100 && mode!=IDLE){ready=false;fault(F("QUEUE timeout reset required"));}
      return;
    }
    pending=false;
  }
  if(mode==IDLE){
    for(byte i=0;i<2;i++) if(low(i)||high(i)) known[i]=false;
    return;
  }
  byte i=axis;
  if(millis()-lastPing>1500 || millis()-started>260000UL){fault(F("TIMEOUT"));return;}
  bool lo=low(i), hi=high(i);
  if((lo&&hi)||low(1-i)||high(1-i)){fault(F("LIMIT"));return;}
  if(mode==RAMP || mode==CROSSING){
    if(lo||hi){fault(F("LIMIT"));return;}
    pos[i]=motor[i]->getCurrentPosition();
    if(!motor[i]->isRunning()){
      if(pos[i]!=target){fault(F("RAMP incomplete"));return;}
      if(mode==CROSSING){
        mode=SEEK; remaining=slowZone+spanTolerance+1; nextStep=micros();
      } else finish();
    }
    return;
  }
  if(mode==PROFILE){
    if(lo||hi){fault(F("LIMIT"));return;}
    pos[i]=motor[i]->getCurrentPosition();
    if(motor[i]->isRunning()) return;
    unsigned long now=millis();
    if(stage==0){
      if(pos[i]!=dwellStep){fault(F("PROFILE incomplete"));return;}
      stage=1; phaseAt=now; mark(F("DWELL"),now);
    } else if(stage==1){
      if(now-phaseAt<holdMs) return;
      if(motor[i]->moveTo(parkStep)!=MOVE_OK){fault(F("PROFILE rejected"));return;}
      stage=2; mark(F("RETURN"),now);
    } else {
      if(pos[i]!=parkStep){fault(F("PROFILE incomplete"));return;}
      mark(F("PARK"),now); finish();
    }
    return;
  }
  if((long)(micros()-nextStep)<0) return;
  if(mode==NUDGE){
    if(lo||hi){fault(F("LIMIT"));return;}
    if(millis()-lastHold>200){fault(F("HOLD expired"));return;}
  } else if(mode==RECOVER){
    if(direction>0?hi:lo){fault(F("OPPOSITE"));return;}
    if(!lo&&!hi){finish();return;}
  } else if(mode==MOVE_TO){
    if(lo||hi){fault(F("LIMIT"));return;}
    if(pos[i]==target){finish();return;}
    direction=target>pos[i]?1:-1;
  } else {
    bool hit=towardHigh?hi:lo;
    if(towardHigh?lo:hi){fault(F("OPPOSITE"));return;}
    // Check both contacts before resetting coordinates. A broken/open switch
    // well before the expected endpoint must never become a new reference.
    if((mode==SEEK || mode==RELATCH) && hit &&
       (referenceMode==SECOND_END || referenceMode==NEAREST)){
      long endStep=referenceMode==SECOND_END?travel[i]:measured[i];
      if(abs(pos[i]-(towardHigh?endStep:0))>spanTolerance){
        fault(F("SPAN mismatch"));return;
      }
    }
    if(mode==SEEK && hit){
      mode=RELEASE; remaining=2*margin;nextStep=micros()+30000;return;
    }
    if(mode==RELEASE && !hit){mode=CLEARANCE;remaining=23;}
    if(mode==CLEARANCE){
      if(hit){fault(F("UNSTABLE"));return;}
      if(remaining==0){mode=RELATCH;remaining=2*margin;nextStep=micros()+30000;return;}
    }
    if(mode==RELATCH && hit){
      if(referenceMode==SECOND_END){
        long span=towardHigh?pos[i]:travel[i]-pos[i];
        measured[i]=span;
        usableEnd[i]=min(span,travel[i]);
      }
      pos[i]=towardHigh?(referenceMode==FIRST_END?travel[i]:measured[i]):0;
      target=towardHigh?usableEnd[i]-margin:margin;
      // First HIGH reference uses nominal coordinates until LOW is measured.
      if(towardHigh && referenceMode==FIRST_END) target=travel[i]-margin;
      mode=BACKOFF;remaining=margin+spanTolerance;
    }
    if(mode==BACKOFF && pos[i]==target){
      if(hit){fault(F("STUCK"));return;}
      if(referenceMode==FIRST_END){
        referenceMode=SECOND_END; towardHigh=!towardHigh;
        target=towardHigh?travel[i]-slowZone:slowZone;
        mode=CROSSING;
        FastAccelStepper *m=motor[i];
        m->setCurrentPosition(pos[i]);
        if(m->setSpeedInHz(lround(200*ppm)) || m->setAcceleration(lround(500*ppm)) ||
           m->moveTo(target)!=MOVE_OK) fault(F("CROSSING rejected"));
        return;
      }
      if(referenceMode==SECOND_END){
        Serial.print(F("SPAN ")); Serial.print(i?'B':'A'); Serial.print(' '); Serial.println(measured[i]);
      }
      known[i]=true;finish();return;
    }
    bool approaching=mode==SEEK || mode==RELATCH;
    direction=(approaching==towardHigh)?1:-1;
  }
  if(remaining--<=0){fault(F("TRAVEL"));return;}
  stepper_command_s cmd={};
  cmd.ticks=(mode==SEEK) ? 12000 : 32000;
  cmd.steps=1; cmd.count_up=direction>0;
  AqeResultCode rc=motor[i]->addQueueEntry(&cmd,true);
  // A pause does not count as a step. Retry the identical single pulse.
  for(byte n=0;n<4 && rc==AQE_DIR_CHANGE_PAUSE_INJECTED;n++)
    rc=motor[i]->addQueueEntry(&cmd,true);
  if(rc!=AQE_OK){ready=false;fault(F("QUEUE reset required"));return;}
  queued=millis();pending=true;
  if(mode==MOVE_TO || mode==BACKOFF || referenceMode==SECOND_END || referenceMode==NEAREST) pos[i]+=direction;
  unsigned long spacing = (mode==SEEK) ? (i?4375UL:1250UL) : 10000UL;
  if(mode==NUDGE) spacing=i?4375UL:2500UL;
  if(mode==MOVE_TO) spacing=moveDelay;
  nextStep=micros()+spacing;
}
void setup(){
  Serial.begin(115200);
  engine.init();
  for(byte i=0;i<2;i++){
    pinMode(lowPin[i],INPUT_PULLUP);pinMode(highPin[i],INPUT_PULLUP);
    motor[i]=engine.stepperConnectToPin(i?6:7);
    if(!motor[i]){fault(F("PIN"));return;}
    motor[i]->setDirectionPin(i?5:8,true,10);
  }
  ready=true;
  report();
}
void loop(){
  for(byte n=0;n<32 && Serial.available();n++){
    char c=Serial.read();
    if(c=='\n'){
      line[used]=0;
      if(!discard && used) handle();
      discard=false;used=0;
    } else if(c!='\r'){
      if(c=='X'){known[0]=known[1]=false;fault(F("ABORT"));discard=true;}
      else if(used<sizeof(line)-1 && c>=32 && c<=126) line[used++]=c;
      else {discard=true;fault(F("INPUT"));}
    }
  }
  service();
}
