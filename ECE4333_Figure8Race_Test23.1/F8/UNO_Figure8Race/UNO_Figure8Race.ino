#include <Arduino.h>
// ECE4333 Figure-8 RACE build (from Test22), UV=60. Course project, Figure 8 Circuit Race:
//   start on the green light, line following around the figure 8 (3 laps, then the car stops at S),
//   traffic light on O-S (stop on red, go on green), STOP signs on E-O and C-O (stop at least 3 s),
//   obstacle avoidance / overtaking on the OUTSIDE of the loop, the moose S at corner B, no E-stop,
//   gyro + wheel-model pose, battery LED. The ESP32 EKF track localizer / SLAM run on the ESP32 (logged, not fed back).
// Target following (Assignment 5) is not in this build: it is not part of the race and its flash is used here.
#include <avr/pgmspace.h>
#include "MapConfig.h"
#include "Hardware.h"
#include "IntegerCommand.h"
#include "PoseEstimate.h"
#include "LineFollower.h"
#include "RoutePolicy.h"
#include "RaceRules.h"
#include "KeyIrLed.h"
#include "LinkTx.h"
#include "Overtake.h"
#include "PanServo.h"

PoseEstimate pose;LineFollower follower;RaceRules traffic;Overtake ovt;
// mode: 0 standby, 6 figure-8 race
uint8_t mode=0,blockReason=1;
bool settingsReady=false;int configReply=-1;int8_t pendingReply=-1;
int blackLow=600,blackHigh=1023,cruise=60,echoRS=0,echoDS=40;
uint8_t zeroRevision=0;uint16_t runNumber=0;
// STOP-sign parameters from the start command: slowPct = speed while a STOP sign is ahead, stopLine = map stop line before O (0 off)
uint8_t prevSg=0,slowPct=50,stopLine=20;
// race options from the start command: laps to drive (0 = no limit), feed the ESP32 track localizer back (N218)
uint8_t lapsTarget=3,behindN=0;int8_t seenR=-1,stuckR=-1;uint8_t nearN=0;bool nearOff=false,byNear=false;uint32_t stuckAt=0,nearT0=0,lostAt=0;int8_t lastU=0;float seenD=0; // seenR / seenD: range and odometer when the thing ahead was first seen
bool locFb=false,finished=false,behind=false; // behind: standing behind a robot
uint8_t pingSeq=0,pingSeen=0;
int lineL=0,lineM=0,lineR=0,rangeCm=-1,leftPWM=0,rightPWM=0;
uint32_t motorsOffSince=0;

// ---------- N230 sample ring (sampled on time, sent when the UART is free) ----------
struct Sample{uint32_t t;int32_t yaw10,distMm;uint16_t q;int16_t l,c,r,pl,pr,g10,u,x,y;uint8_t st,k,sm;};
static const uint8_t RING=5;Sample ring[RING];uint8_t ringHead=0,ringCount=0;
uint16_t sampleSeq=0;uint8_t eventMask=0;uint32_t lastSample=0;

bool black(int v){return v>=blackLow&&v<=blackHigh;}
// Hysteresis: become black only clearly inside the black range, become white only clearly outside.
bool blackL=false,blackM=false,blackR=false;
bool hyst(bool was,int v){
 if(blackLow>0){int t=blackLow+(was?-LINE_HYST:LINE_HYST);return v>=t&&v<=blackHigh;} // black = high readings
 int t=blackHigh+(was?LINE_HYST:-LINE_HYST);return v<=t;                              // black = low readings
}
int usRange(){return panAhead()?rangeCm:-1;} // ultrasonic distance straight ahead (-1 = no echo, or the camera / sensor is turned)
// ultrasonic reading with the servo at 'deg' (deg, + left): -2 while the servo is elsewhere or still turning
int usRangeAt(int8_t deg){return (panNow==deg&&uint32_t(millis()-panMoved)>FOLLOW_PAN_SETTLE_MS)?rangeCm:-2;}

// battery LED state
uint8_t battV10=0;uint32_t ledAt=0;

void motorOutput(int left,int right){
 left=constrain(left,-DRIVE_LIMIT,DRIVE_LIMIT);right=constrain(right,-DRIVE_LIMIT,DRIVE_LIMIT);
 digitalWrite(MOTOR_STBY,(left||right)?HIGH:LOW);
 digitalWrite(MOTOR_LEFT_DIR,left>=0?HIGH:LOW);digitalWrite(MOTOR_RIGHT_DIR,right>=0?HIGH:LOW);
 analogWrite(MOTOR_LEFT_PWM,abs(left));analogWrite(MOTOR_RIGHT_PWM,abs(right));
 if(!left&&!right&&(leftPWM||rightPWM))motorsOffSince=millis();
 leftPWM=left;rightPWM=right;
}
uint8_t motionBlockReason(int l,int r){
 if(l||r)return 0;
 if(!mode)return 1;
 if(!pose.gyro)return 10;
 if(pose.calibrating)return 2;
 if(mode==6){if(finished)return 13;if(traffic.waitingGreen())return 12;if(traffic.stopped())return 5;if(follower.state==LineFollower::FAIL)return 3;return 9;}
 return 9;
}
void standby(){follower.stop();traffic.reset();ovt.reset();mode=0;finished=false;behind=false;behindN=0;motorOutput(0,0);}
void startRun(bool waitGreen){
 runNumber++;mode=6;prevSg=0;pose.zero(millis());ovt.reset();finished=false;behind=false;behindN=0;nearOff=false;
 follower.cruise=cruise; // pivot, crossHold, maxTurn, wideSweep, blockCm, route: LineFollower defaults = MapConfig.h values
 follower.start(pose.yawDegrees,millis());
 traffic.reset();traffic.enabled=true;traffic.stops=traffic.reds=0;
 if(waitGreen){traffic.enter(RaceRules::WAIT_GREEN,millis());traffic.atStart=true;} // race start: stand at S until the light is green
 sampleSeq=0;ringCount=0;lastSample=0;
}

// ---------- serial protocol ----------
void reply(bool ok){pendingReply=ok?1:0;}
void command(char *text){
 IntegerCommand doc;
 if(!doc.begin(text)||!doc[PSTR("N")].isInt16())return;
 int n=doc[PSTR("N")],d=doc[PSTR("D1")].orDefault(0);
 if(n==204){ // colour frame from the ESP32: S frame id, V valid, R STOP-sign level (1 seen, 2 right in front), G green seen
  if(mode==6&&doc[PSTR("S")].isUInt16()&&(long)doc[PSTR("Z")]==traffic.zone)
   traffic.colour(doc[PSTR("S")],(long)doc[PSTR("V")]==1,(uint8_t)constrain((long)doc[PSTR("R")],0,2),(long)doc[PSTR("G")]==1,
    follower.state==LineFollower::FOLLOW||follower.state==LineFollower::CROSS,millis());
  return;
 }
 if(n==205||n==219||n==218)return; // STOP-sign AI result / frame copied / EKF track localizer (N218): logged by the ESP32 only.
 // (N218 feedback into the car was removed from this build: its ~0.4 KB of flash went to the servo-checked detour.)
 if(n==217){ // live speed from the web page (allowed while driving)
  if(d<40||d>DRIVE_LIMIT){reply(false);return;}
  cruise=d;follower.cruise=d;reply(true);return;
 }
 if(n==215||n==220||(n>=200&&n<=203)||n==214)return; // target following / other camera messages are not used by the race build
 if(n==213){ // gyro navigation 0/1, 1 also zeroes; 2 = zero only
  if(mode!=0||d<1||d>2){reply(false);return;}
  if(d){if(d==2)pose.startRecal(millis());else{pose.zero(millis());zeroRevision++;}} // 2: re-measure bias (1 s) then zero; ZR increments when done
  reply(true);return;
 }
 if(n==208){reply(false);return;}
 if(n==206){
  static const char K206[] PROGMEM="ID\0SC\0BL\0BH\0RA\0SA\0CT\0GS\0CS\0RS\0DS";
  int x[11];const char *k=K206;
  for(uint8_t i=0;i<11;i++){if(!doc[k].isInt16())return;x[i]=doc[k];k+=strlen_P(k)+1;}
  int id=x[0],bl=x[2],bh=x[3],gs=x[7],cs=x[8],rs=x[9],ds=x[10];
  if(mode!=0||id<1||id>30000||bl<0||bh>1023||bl>=bh||gs<0||gs>1||cs<50||cs>150||rs<0||rs>1||ds<0||ds>cs)return;
  // Used here: BL/BH line threshold, CS cruise PWM, GS gyro sign. RS/DS are echoed only.
  blackLow=bl;blackHigh=bh;cruise=cs;pose.gyroSign=gs?1.0f:-1.0f;echoRS=rs;echoDS=ds;settingsReady=true;configReply=id;return;
 }
 if(n==100||n==110){standby();reply(true);return;}
 if(n==101){
  if(d==0){standby();reply(true);return;}
  // A line run needs a working gyro: without it the old track cannot be rejected at corners.
  bool can=mode==0&&settingsReady&&!pose.calibrating;
  if(d==6&&can&&pose.gyro){
   // D2 1 = wait for the green light before driving off (race start). D4 start offset after O (cm), D5 speed % while a STOP
   // sign is ahead, D6 map stop line before O (cm, 0 off), D7 obstacle avoidance on/off, D13 detour side 2 = outside of the
   // loop (race rule) / 1 = right / 0 = left, D14 laps (0 = no limit), D15 (old localizer feedback: accepted, not used), D16 moose detour speed (PWM
   // 100-255 while going out and passing; the way back stays slower; missing = 160). The detour
   // distances are fixed in Overtake.h (D8-D12 from older ESP32 sketches are ignored). A value out of range refuses the start.
   static const char K101[] PROGMEM="D4\0D5\0D6\0D7\0D13\0D14\0D15\0D16";
   static const uint8_t DEF[8] PROGMEM={83,50,20,0,2,3,0,160},LO[8] PROGMEM={20,20,0,0,0,0,0,100},HI[8] PROGMEM={150,100,60,1,2,9,1,255};
   uint8_t v[8];const char *k=K101;
   for(uint8_t i=0;i<8;i++){long x=doc[k].orDefault(pgm_read_byte(&DEF[i]));if(x<pgm_read_byte(&LO[i])||x>pgm_read_byte(&HI[i])){reply(false);return;}v[i]=x;k+=strlen_P(k)+1;}
   follower.startOff=v[0];slowPct=v[1];stopLine=v[2];ovt.enabled=v[3];ovt.sideMode=v[4];lapsTarget=v[5];locFb=v[6];ovt.pwm=v[7];
   startRun(doc[PSTR("D2")].orDefault(0)==1);reply(true);return;
  }
  reply(false);return;
 }
 if(n==21||n==22||n==210)return; // status is sent periodically anyway
 reply(false);
}
char input[176];uint8_t inputPos=0;bool receiving=false;
void serialInput(){
 uint8_t budget=64;
 while(budget--&&Serial.available()){
  char c=Serial.read();if(c=='{'){inputPos=0;receiving=true;}
  if(!receiving)continue;
  if(inputPos>=sizeof(input)-1){receiving=false;continue;}
  input[inputPos++]=c;
  if(c=='}'){input[inputPos]=0;receiving=false;command(input);}
 }
}

// ---------- sensors ----------
void sensors(){
 lineL=analogRead(LINE_LEFT_PIN);lineM=analogRead(LINE_MIDDLE_PIN);lineR=analogRead(LINE_RIGHT_PIN);
 static uint32_t lastPing=0;
 if(millis()-lastPing>=100){
  lastPing=millis();digitalWrite(US_TRIG_PIN,LOW);delayMicroseconds(2);
  digitalWrite(US_TRIG_PIN,HIGH);delayMicroseconds(10);digitalWrite(US_TRIG_PIN,LOW);
  unsigned long duration=pulseIn(US_ECHO_PIN,HIGH,12000);rangeCm=duration?(int)(duration/58):-1;pingSeq++;
 }
 blackL=hyst(blackL,lineL);blackM=hyst(blackM,lineM);blackR=hyst(blackR,lineR);
 bool l=blackL,m=blackM,r=blackR;
 eventMask|=(l?1:0)|(m?2:0)|(r?4:0)|((l&&m&&r)?8:0);
}

// ---------- telemetry ----------
char tx[340];uint16_t txPos=0,txLen=0; // longest message (N221 with every field at its widest, 330 bytes) is checked by tests/link_test.cpp; the ESP32 accepts 352
uint8_t trafficState(){
 // TS shown by the web page: 0 OFF, 2 TRACK, 3 STOP sign ahead (slow), 4 STOP hold, 5 waiting for green, 7 CROSS, 8 FAULT
 if(mode!=6)return 0;
 if(traffic.st!=RaceRules::GO&&traffic.st!=RaceRules::DONE)return traffic.ts();
 switch(follower.state){case LineFollower::CROSS:return 7;case LineFollower::FAIL:return 8;default:return 2;}
}
// state-machine code logged with every sample (page: names and state-transition log)
// 0 standby, 1 track, 2 crossing, 3 corner turn, 4 line search, 5 STOP sign ahead: slow, 6 STOP hold, 7 red light: wait for green,
// 8 waiting behind an obstacle / robot, 9-11 obstacle avoidance (out, pass, return + join), 12 fault, 13 laps finished
uint8_t smState(){
 if(mode==0)return 0;
 if(finished)return 13;
 if(ovt.active())return ovt.state<=2?9:(ovt.state<=4?10:11); // obstacle avoidance: out, pass, return + join
 if(traffic.waitingGreen())return 7;
 if(behind)return 8;                // standing behind a robot on the line
 if(traffic.st==RaceRules::HOLD)return 6;
 if(traffic.slow())return 5;
 if(follower.state==LineFollower::FAIL)return 12;
 switch(follower.state){case LineFollower::CROSS:return 2;case LineFollower::TURN:return 3;case LineFollower::SEARCH:return 4;default:return 1;}
}
void takeSample(uint32_t now){
 if(ringCount==RING){ringHead=(ringHead+1)%RING;ringCount--;} // overwrite oldest
 Sample &s=ring[(ringHead+ringCount)%RING];ringCount++;
 s.q=sampleSeq++;s.t=now;s.l=lineL;s.c=lineM;s.r=lineR;s.pl=leftPWM;s.pr=rightPWM;
 s.g10=(int16_t)(pose.yawRate*10);s.yaw10=(int32_t)(pose.yawDegrees*10);s.distMm=(int32_t)(pose.dist*10);
 s.u=rangeCm;s.x=(int16_t)pose.x;s.y=(int16_t)pose.y;
 uint8_t fs=mode==6?(traffic.stopped()?6:follower.state):0;
 s.sm=smState()|(mode==6?(follower.seg<<4):0); // low nibble: state-machine code, high nibble: map segment
 s.st=(uint8_t)((mode<<4)|(pose.gyro?8:0)|fs); // bit3 = gyro working
 s.k=eventMask|follower.events;
 eventMask=0;follower.events=0;
}
bool startTx(int n){if(n>0&&n<(int)sizeof(tx)){txPos=0;txLen=n;return true;}return false;}
void scheduleTx(uint32_t now){
 static uint32_t lastStatus=0;
 if(txPos<txLen)return;
 if(configReply>=0){
  startTx(linkFmt(tx,sizeof(tx),PSTR("{\"N\":222,\"ID\":%d,\"OK\":1,\"CS\":%d,\"RS\":%d,\"DS\":%d}\n"),configReply,cruise,echoRS,echoDS));configReply=-1;return;
 }
 if(pendingReply>=0){startTx(linkFmt(tx,sizeof(tx),PSTR("{\"N\":211,\"OK\":%d}\n"),(int)pendingReply));pendingReply=-1;return;}
 bool statusDue=uint32_t(now-lastStatus)>=STATUS_MS||traffic.changed; // a traffic state change is reported at once (ESP32 starts the STOP AI)
 if(ringCount&&!traffic.changed&&!(statusDue&&uint32_t(now-lastStatus)>=STATUS_MS+250)){
  Sample &s=ring[ringHead];ringHead=(ringHead+1)%RING;ringCount--;
  // d=[q,t,L,C,R,PL,PR,gyro_rate*10,yaw*10,dist_mm,x_cm,y_cm,ultrasonic,state(mode*16+8*gyroOK+follow),mask, predicted: heading*10,x_cm,y_cm, state code]
  startTx(linkFmt(tx,sizeof(tx),PSTR("{\"N\":230,\"d\":[%u,%lu,%d,%d,%d,%d,%d,%d,%ld,%ld,%d,%d,%d,%u,%u,0,0,0,%u]}\n"),
   s.q,(unsigned long)s.t,s.l,s.c,s.r,s.pl,s.pr,s.g10,(long)s.yaw10,(long)s.distMm,s.x,s.y,s.u,(unsigned)s.st,(unsigned)s.k,(unsigned)s.sm)); // slots 15-17 (legacy prediction) are 0: the page rebuilds it from PWM
  return;
 }
 if(statusDue){
  lastStatus=now;traffic.changed=false;
  startTx(linkFmt(tx,sizeof(tx),PSTR("{\"N\":221,\"M\":%u,\"TS\":%u,\"ID\":%u,\"L\":%d,\"C\":%d,\"R\":%d,\"GY\":%u,\"UV\":%d,\"UT\":%lu,\"FC\":%u,\"PL\":%d,\"PR\":%d,\"RN\":%u,\"GN\":%u,\"ZR\":%u,\"IM\":%u,\"CB\":%u,\"SG\":%u,\"LP\":%u,\"LT\":%u,\"RD\":%u,\"OV\":%u,\"OD\":%u,\"Z\":%u,\"CV\":%d,\"SN\":%u,\"BV\":%u,\"A5\":0,\"US\":%d,\"BR\":%u}\n"),
   mode,trafficState(),traffic.req,lineL,lineM,lineR,(unsigned)pose.gyro,FIRMWARE_UV,(unsigned long)now,
   (unsigned)(mode==6?follower.fault:0),leftPWM,rightPWM,runNumber,1u,(unsigned)zeroRevision,(unsigned)pose.imuType,(unsigned)pose.calibrating,(unsigned)follower.seg,(unsigned)follower.lapsDone,(unsigned)lapsTarget,(unsigned)traffic.reds,(unsigned)(ovt.enabled?ovt.state+1:0),(unsigned)ovt.sideMode,(unsigned)traffic.zone,cruise,(unsigned)traffic.stops,(unsigned)battV10,rangeCm,(unsigned)blockReason));
 }
}
void pumpTx(){int a=Serial.availableForWrite();while(txPos<txLen&&a-->0)Serial.write(tx[txPos++]);}

void setup(){
 Serial.begin(LINK_BAUD);
 ledBegin();
 panBegin();   // camera straight ahead
 pinMode(MOTOR_STBY,OUTPUT);pinMode(MOTOR_LEFT_PWM,OUTPUT);pinMode(MOTOR_RIGHT_PWM,OUTPUT);
 pinMode(MOTOR_LEFT_DIR,OUTPUT);pinMode(MOTOR_RIGHT_DIR,OUTPUT);motorOutput(0,0);
 pinMode(US_TRIG_PIN,OUTPUT);pinMode(US_ECHO_PIN,INPUT);
 pose.begin(); // keep the car still for ~1 s after power-on (gyro bias)
 motorsOffSince=millis();
}
void loop(){
 uint32_t now=millis();
 serialInput();pumpTx();
 bool parked=mode==0&&!leftPWM&&!rightPWM&&uint32_t(now-motorsOffSince)>1000;
 pose.step(leftPWM,rightPWM,now,parked);
 sensors();serialInput();
 if(uint32_t(now-ledAt)>=1000){ledAt=now;battV10=batteryTenths();batteryLed(battV10);}

 int left=0,right=0;now=millis();
 if(mode==6&&!pose.gyro){ /* feedback lost: do not advance the controller or command the wheels */ }
 else if(mode==6){
  // ---- STOP-sign zone from the map: 2 on E-O and C-O until that stop is done, otherwise 0 ----
  // corner B: the moose stands just after it. The map moves to B-C once refYaw has settled, which can be after the car
  // is already at the moose: take B-C as soon as the gyro says the pivot at the end of A-B points along it
  if(follower.seg==MOOSE_SEG-1&&follower.toCorner()<15&&fabsf(wrap180(pose.yawDegrees-follower.routeHeading(MOOSE_SEG)-follower.hOff))<30)
   follower.setSeg(MOOSE_SEG,follower.distCm);
  uint8_t sg=follower.seg;
  { // the crossing O was reached on a STOP segment without a stop (sign not seen, map stop line not reached): stop now
   if(sg!=prevSg&&(prevSg==2||prevSg==6)&&traffic.enabled&&(traffic.st==RaceRules::GO||traffic.st==RaceRules::SLOW))traffic.hold(now);
   prevSg=sg;}
  traffic.segment(sg);
  traffic.setZone(routeFeature(sg,traffic.st==RaceRules::DONE,traffic.waitingGreen(),follower.toO(),stopLine)); // toO(): cm left on this segment
  bool fresh=pingSeq!=pingSeen;pingSeen=pingSeq;
  traffic.tick(now);
  if(traffic.zone==2)traffic.stopLine(follower.toO(),stopLine,now);
  if(follower.stopBand){follower.stopBand=false; // the black STOP line on E-O: stop on it (the red circle)
   if(traffic.enabled&&(traffic.st==RaceRules::GO||traffic.st==RaceRules::SLOW))traffic.hold(now);}
  if(lapsTarget&&follower.lapsDone>=lapsTarget&&!ovt.active())finished=true; // race distance done: stop at S
  if(finished||traffic.stopped())follower.hold(now); // stand still (finished / STOP sign / red light); the line follower resumes where it was
  else{
   follower.odo(pose.dist);            // odometer (true cm) once per step
   // the moose (race: on B-C ~0.25 of its length after corner B, the blue circle): the ultrasonic is used for avoidance only
   // in that window (MOOSE_WIN_CM after corner B); everywhere else nothing stops the car (no E-stop, nothing recorded)
   bool detour=ovt.active(),window=sg==MOOSE_SEG&&follower.segProg()<MOOSE_WIN_CM;
   // a robot ahead on the straight (not in the moose window): stand behind it, never pass
   if(fresh&&!detour&&!window){int u=usRange();float room=follower.toCorner()+(sg==3?40:-5); // A is a 30 deg kink: A-B is still ahead
    bool flw=follower.state==LineFollower::FOLLOW||follower.state==LineFollower::CROSS,cond;
    if(behind){cond=u>=FOLLOW_GO_CM||u>=room||(u<0&&(follower.toCorner()-lastU>FOLLOW_CORNER_CM||now-lostAt>FOLLOW_TURN_MS));
     if(u>0){lostAt=now;lastU=u;} // lost while it stood near a corner: it is turning there, out of the beam: give it
                                   // FOLLOW_TURN_MS to clear the corner
     // standing for something that never changes, for FOLLOW_STUCK_MS: it moves with the car (a wire in front of the
     // sensor), not a robot: drive on, and from now on only the "seen coming closer" rule can stop the car
     if(u>0&&(u<stuckR-4||u>stuckR+4)){stuckR=u;stuckAt=now;}else if(now-stuckAt>FOLLOW_STUCK_MS){cond=true;behindN=FOLLOW_N;nearOff=true;}}
    else{
     float trav=follower.distCm-seenD,closed=seenR-u;                    // it must have come closer as we drove
     if(u<=0||u>FOLLOW_SEE_CM||u>=room)seenR=-1;                       // nothing (or nothing on this straight) ahead
     else if(seenR<0||closed<-3||closed>trav+3){seenR=u;seenD=follower.distCm;closed=0;} // new / further / jumped closer
     byNear=closed<FOLLOW_CLOSE_CM;
     cond=flw&&seenR>0&&u<=FOLLOW_GAP_CM&&(!byNear||(!nearOff&&u<=FOLLOW_NEAR_CM)); // or right in front (after a corner)
    }
    if(!cond)behindN=0;else if(++behindN>=FOLLOW_N){behind=!behind;behindN=0;seenR=-1;stuckR=-1;stuckAt=now;
     // the near rule firing again and again (4 times in 20 s): an echo that stays with the car, not a robot
     if(behind&&byNear){if(now-nearT0>20000){nearT0=now;nearN=0;}if(++nearN>=4)nearOff=true;}}}
   if(window||detour)behind=false;
   if(behind){follower.hold(now);left=right=0;}
   else if(ovt.step(pose.yawDegrees,pose.yawRate,pose.dist,usRangeAt(ovt.pan),fresh,follower.state==LineFollower::FOLLOW||follower.state==LineFollower::CROSS,
              follower.lineHeading(),blackL||blackM||blackR,follower.outside(),window,
              follower.toCorner(),now,left,right))follower.hold(now);
   else{
    if(detour){follower.distCm-=ovt.extraCm*follower.odoK;follower.resume(pose.yawDegrees,ovt.H,now);} // side steps are not track progress
    // no E-stop / collision guard in the race build (as Test22): the obstacle logic above decides; STOP CAR on the page stops
    follower.step(blackL,blackM,blackR,now,pose.yawDegrees,pose.gyro,usRange(),left,right);
    uint8_t pct=traffic.slow()?slowPct:100; // slower towards a STOP sign
    if(pct<100&&left>=0&&right>=0){left=left*pct/100;right=right*pct/100;}
   }
  }
 }
 panSet(mode==6?ovt.pan:0); // camera + ultrasonic straight ahead, except while the moose detour looks at the moose
 blockReason=motionBlockReason(left,right);motorOutput(left,right);
 if(pose.calDone){pose.calDone=false;zeroRevision++;}
 uint32_t period=mode?SAMPLE_MS:IDLE_SAMPLE_MS;
 if(uint32_t(now-lastSample)>=period){lastSample=now;takeSample(now);}
 scheduleTx(now);pumpTx();
}
