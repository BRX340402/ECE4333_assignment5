#pragma once
#include <stdint.h>
#include <math.h>
#include "HeadingPD.h"
// Obstacle avoidance, figure-8 race build: THE MOOSE ONLY. It stands on B-C about 0.25 of its length after corner B
// (10-13 cm long, reaching 5-7 cm beyond the line on the outside). The sketch tells step() when the car is in that
// window (expected = B-C, first MOOSE_WIN_CM after corner B). Anywhere else the ultrasonic is not used for avoidance
// (no stops, no E-stop, nothing recorded): the map says no obstacle is there.
//
// Strategy (ultrasonic, hard-coded, full speed). lat / along = the car's offset from where it left the line (odometer +
// gyro): lat sideways towards the detour side, along the road. H = road heading (map heading + learned gyro offset).
//   IDLE      line following, servo (camera + ultrasonic) straight ahead. An echo within detectCm [45] while in the window
//             stops the car for one reading; a second one in a row: the moose. r0 = that range.
//   OUT_TURN  side = OUTSIDE of the loop (race rule). Seen at FAR_CM [35] or more: tight arc (inner wheel stopped) to
//             H + side*outDeg [30]. Closer (just after the corner B pivot it is only ~13-20 cm away, where a 30 deg path
//             would clip it): turn on the spot, 2 deg steeper per cm closer (up to MAX_OUT 64), and the servo turns to
//             the moose already (it needs ~350 ms to settle; the moose is passed soon).
//   OUT_DRIVE drive straight at pwm [MOOSE_PWM 160, page option 100-255], servo 90 deg towards the moose: the ultrasonic keeps measuring it, the
//             furthest echo along the road (endAlong) is where it ends. Until lat (+ what the turn back adds) >= latCm [22].
//   PASS      along the road, servo still on the moose. Beside it (two steady echoes, car within FIX_DEG of the road)
//             the echo gives the TRUE lat (moose side MOOSE_OUT_CM beyond the line): odometer / heading errors stop
//             adding up, and the car holds latCm from then on. Ends when the moose is no longer detected (NO_ECHO_N
//             readings) and the car is far enough past its end that the way back clears it: along >= endAlong +
//             RET_BACK_CM - (lat - latCm)*RET_SLOPE (further out = may turn back earlier). Never seen by the side
//             look: along >= r0 + 11 + MOOSE_LEN_CM + REAR_CM + CLEAR_CM. Never past passLimit (room before corner C
//             minus RET_ROOM_CM), even if the side echo never ends.
//   RET_DRIVE servo straight ahead again; back to the road at retDeg [30], slower (RET_PWM) so the line sensors catch the
//             tape without overrunning it. 45 deg instead if the car is clearly further out than planned (measured lat
//             > latCm + STEEP_LAT_CM) or 30 deg would end within STEEP_ROOM_CM of corner C. Ends when a line sensor
//             sees the tape, or (odometry) lat <= -RET_OVER_CM
//   JOIN_TURN tight arc back to H; then the line follower resumes on B-C.
// A step that cannot finish in time ends the detour: the line follower takes over (its search finds the line).
// Pure logic (no Arduino calls) so tests/overtake_test.cpp runs exactly this code on a PC.
struct Overtake{
 enum State:uint8_t{IDLE=0,OUT_TURN=1,OUT_DRIVE=2,ALIGN=3,PASS=4,RET_TURN=5,RET_DRIVE=6,JOIN_TURN=7};
 static const int SENSOR_FROM_AXLE=11,REAR_CM=8,CLEAR_CM=6,MOOSE_LEN_CM=15,SIDE_SEE_CM=40,SIDE_PAN=90,MOOSE_OUT_CM=6,RET_BACK_CM=2,STEEP_LAT_CM=4,STEEP_RET_DEG=45,FIX_DEG=30,CONE_DEG=12,HOLD_OUT=3,STEEP_ROOM_CM=35;static constexpr float TAN_RET=1.73f;static constexpr float RET_SLOPE=1.7f;
 static const int FAR_CM=35,MAX_OUT=64,RET_OVER_CM=8,MOOSE_PWM=160,RET_PWM=90,PIVOT_MIN=70,NO_ECHO_N=2,RET_ROOM_CM=50,ARC_DEG=6;static constexpr float LAG_S=0.15f,LAT_LEAD_K=10; // RET_ROOM: the way back
 // (~35 cm along at 30 deg) + finding the line, before the next corner
 static const uint16_t LEG_MS=6000,TURN_MS=2500,BLOCK_MAX_MS=8000;static const int RET_BLOCK_CM=15;
#ifdef OVT_SETTABLE
 int detectCm=45,outDeg=30,latCm=22,retDeg=30;
#else
 static const int detectCm=45,outDeg=30,latCm=22,retDeg=30;
#endif
 uint8_t pwm=MOOSE_PWM; // out / pass speed (page option, D16)
 bool enabled=true,fixed=false;uint8_t sideMode=2;  // 2 = outside of the loop (race rule), 1 = right, 0 = left
 State state=IDLE;int8_t side=-1,pan=0; // pan: servo angle wanted (deg, + left)
 int lastR=-99;float H=0,tgt=0,lat=0,along=0,lastD=0,detourD=0,d0=0,extraCm=0,endAlong=-1,passLimit=999,roomEnd=999;int r0=0;
 uint8_t hits=0,noEcho=0,outA=30;uint16_t ok=0,fails=0;uint32_t at=0,lastStep=0,blockUntil=0;uint16_t blocked=0;
 HeadingPD pd;
 bool active()const{return state!=IDLE;}
 static float norm(float a){return wrap180(a);}
 void reset(){state=IDLE;pan=0;hits=0;}
 void finish(bool good){state=IDLE;pan=0;hits=0;if(good)ok++;else fails++;}
 void enter(uint8_t s,float dist,uint32_t now){
  state=(State)s;at=now;d0=dist;noEcho=0;
  if(s==OUT_TURN||s==OUT_DRIVE)tgt=H+side*outA;else if(s==RET_DRIVE)tgt=H-side*(lat>latCm+STEEP_LAT_CM||along+lat*TAN_RET>roomEnd?STEEP_RET_DEG:retDeg);else tgt=H;
  if(s>=RET_DRIVE)pan=0;else if(s==OUT_DRIVE||outA>outDeg)pan=-side*SIDE_PAN; // close: the servo turns while the car
  // pivots (it needs SERVO_MS to settle, and the moose is passed soon)
 }
 // one control step. range: ultrasonic cm at the servo angle pan (-1 no echo, -2 servo still turning); fresh: a new
 // reading; following: the line follower is on the line; lineYaw: road heading; line: a line sensor sees tape;
 // outside: + left / - right of the track is outside the loop; expected: in the moose window; room: straight left
 // before the next corner (cm). Returns true while it drives the wheels (l, r).
 bool step(float yaw,float rate,float dist,int range,bool fresh,bool following,float lineYaw,bool line,int8_t outside,
           bool expected,float room,uint32_t now,int &l,int &r){
  l=r=0;uint32_t dt=now-lastStep;lastStep=now;
  if(range==-2)fresh=false;
  if(state==IDLE){
   if(!enabled||!expected||!following){hits=0;return false;}
   if(fresh){if(range>0&&range<=detectCm)hits++;else hits=0;}
   if(hits==1)return true;                                        // first echo: stand (motors off) for the confirming one
   if(hits<2)return false;
   hits=0;r0=range;H=lineYaw;side=sideMode==2?(outside<0?-1:1):(sideMode?-1:1);outA=r0>=FAR_CM?outDeg:outDeg+(FAR_CM-r0)*2;if(outA>MAX_OUT)outA=MAX_OUT;
   extraCm=lat=along=0;fixed=false;blocked=0;blockUntil=0;lastD=detourD=dist;endAlong=-1;passLimit=room-RET_ROOM_CM;roomEnd=room-STEEP_ROOM_CM;enter(OUT_TURN,dist,now);
  }
  {float ds=dist-lastD,a=yaw-H;lastD=dist;lat+=side*ds*fsinDeg(a);along+=ds*fsinDeg(a+90);extraCm=dist-detourD-along;}
  // on the way back (servo straight ahead): something within RET_BLOCK_CM in front (a robot on B-C) -> stand, the step
  // timer paused, for at most BLOCK_MAX_MS in all (then on: an echo that never goes away moves with the car)
  if(state>=RET_DRIVE&&fresh&&range>0&&range<=RET_BLOCK_CM)blockUntil=now+200;
  if(now<blockUntil&&blocked<BLOCK_MAX_MS){blocked+=dt;at+=dt;lastD=dist;return true;}
  float e=norm(tgt-yaw),ae=e<0?-e:e,run=dist-d0,lead=ae-(rate<0?-rate:rate)*LAG_S;uint32_t t=now-at; // lead: error left once the
  // turn already under way has run out (motor lag)
  if(t>=((state&1)?TURN_MS:LEG_MS)){finish(false);return false;}
  // the obstacle beside the car: every echo of the side look is a point of it; endAlong = the furthest one along the road
  if((state==OUT_DRIVE||state==PASS)&&pan&&fresh){
   if(range>0&&range<=SIDE_SEE_CM){noEcho=0;float psi=side*(yaw-H); // heading off the road, + towards the detour side
    float p=along+SENSOR_FROM_AXLE*fsinDeg(psi+90)+range*fsinDeg(psi);if(p>endAlong)endAlong=p;
    // sensor beside it, car within FIX_DEG of the road: the nearest echo in the cone (+-CONE_DEG) is the car's distance
    // from the moose's side, which stands MOOSE_OUT_CM beyond the line: the true lat (odometer / heading errors no
    // longer add up for the rest of the detour)
    // (two echoes in a row within 3 cm: a flat side, not its corner)
    float ap=psi<0?-psi:psi;int dr=range-lastR;lastR=range;
    if(state==PASS&&ap<FIX_DEG&&along>r0+2&&dr<=3&&dr>=-3)
    {lat=MOOSE_OUT_CM+range*fsinDeg(90-(ap>CONE_DEG?ap-CONE_DEG:0))-SENSOR_FROM_AXLE*fsinDeg(psi);fixed=true;}}
   else{lastR=-99;if(noEcho<255)noEcho++;}
  }
  switch(state){
   case OUT_TURN:if(lead<ARC_DEG)enter(OUT_DRIVE,dist,now);break;
   case OUT_DRIVE:    if(lat+LAT_LEAD_K*fsinDeg(side*(yaw-H))>=latCm)enter(PASS,dist,now);break; // the curve back to H adds a few cm
   case PASS:{ // the way back at 30 deg slides the car's near side along a line through its rear corner: that line must
    // pass above the moose's far corner. The further out (lat), the earlier the car may turn back.
    float back=RET_BACK_CM-(lat-latCm)*RET_SLOPE;if(back<-MOOSE_LEN_CM/3)back=-MOOSE_LEN_CM/3;
    float need=endAlong>0?endAlong+back:r0+SENSOR_FROM_AXLE+MOOSE_LEN_CM+REAR_CM+CLEAR_CM;
    {float c=(latCm-lat)*3,cm=fixed?20:HOLD_OUT;tgt=H+side*(c>cm?cm:c<-10?-10:c);} // out only a little
    // on the odometer alone (it errs both ways), fully once the side echo gave the true lat // hold lat beside it
    if((along>=need&&(endAlong<0||noEcho>=NO_ECHO_N))||along>=passLimit)enter(RET_DRIVE,dist,now);break;} // passLimit: also
    // when the side echo never ends (something that moves with the car, e.g. a wire in front of the sensor)
   case RET_DRIVE:if((line&&run>=3)||lat<=-RET_OVER_CM)enter(JOIN_TURN,dist,now);break;
   default:if(lead<10){finish(true);return false;}break; // JOIN_TURN: heading H on the line: the line follower resumes
  }
  // heading changes: a tight arc round the inner wheel (inner wheel stopped, outer wheel at speed: ~7 cm radius at any
  // speed, the car never stops); small errors: PD steering
  int v=state>=RET_DRIVE?RET_PWM:pwm;
  if(state==OUT_TURN&&outA>outDeg){pd.steer(e,rate,0,PIVOT_MIN,l,r);return true;} // close: on the spot first
  if(lead>ARC_DEG){if(e>0){l=0;r=v;}else{l=v;r=0;}}else pd.steer(e,rate,v,0,l,r);
  return true;
 }
};
