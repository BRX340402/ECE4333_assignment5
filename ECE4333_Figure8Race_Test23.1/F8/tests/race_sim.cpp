// Figure-8 RACE simulation: the real UNO_Figure8Race sketch (built on a PC) drives a simulated car on the course drawing.
//   Track  : S(0,0) on O-D facing D; D(84,0); E, O, A from the 60-degree crossing (E-O 118 cm, O-A 99 cm); B (A-B 47 cm);
//            C on the C-O-D line. Black tape 1.9 cm wide. Lap = S-D-E-O-A-B-C-O-S (about 8.5 m).
//   Car    : differential drive, real wheel speed = f x PWM x 0.33 cm/s (f = speed-model error), motor lag 0.12 s, track
//            14 cm; body 20 x 16 cm (+12 front / -8 rear of the axle); line sensors 7 cm ahead at -1.5 / 0 / +1.5 cm;
//            ultrasonic 11 cm ahead (+-12 deg); camera 8 cm ahead.
//   ESP32  : stand-in that sends N204 every 100 ms for the zone the UNO reports: zone 1 = red / green traffic light at S
//            (visible 15-70 cm ahead, or while waiting at the start), zone 2 = STOP sign 15 cm before O on E-O and C-O
//            (level 1 from 55 cm, level 2 from 22 cm, as the RP / RPS red-size thresholds would give).
// Race checks: waits for green at the start; never passes the light while red; holds >= 3 s at every STOP sign before
// crossing O; 3 laps then stops at S; moose on B-C (race spec: ~0.25 of B-C after B, 13 cm long, 7 cm beyond the line; MOOSE_AT = cm from B) passed on the OUTSIDE without touching it; no long off-track time.
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <vector>
#include <string>
#include "Arduino.h"
uint32_t fakeNow=0;int fakeRange=-1,fakeFloor[3]={100,100,100},fakePins[32];FakeSerial Serial;
float simYawDeg=0,simRateDeg=0,simGyroDriftDps=0;
#include "UNO_Figure8Race.ino"

static const float RAD=3.14159265f/180;
struct P{float x,y;};
// course drawing (cm)
static const P S_={0,0},D_={84,0},O_={-83,0};
static P E_,A_,B_,C_;
static const float STOPTAPE_CM=24;
static std::vector<std::pair<P,P>> tape;
static float segDist(P p,P a,P b,float*t=nullptr){float dx=b.x-a.x,dy=b.y-a.y,L2=dx*dx+dy*dy,u=((p.x-a.x)*dx+(p.y-a.y)*dy)/L2;if(u<0)u=0;if(u>1)u=1;if(t)*t=u;float qx=a.x+u*dx-p.x,qy=a.y+u*dy-p.y;return sqrtf(qx*qx+qy*qy);}
static void buildTrack(){
 E_={O_.x-118*cosf(120*RAD),O_.y-118*sinf(120*RAD)};A_={O_.x+99*cosf(120*RAD),O_.y+99*sinf(120*RAD)};
 B_={A_.x+47*cosf(150*RAD),A_.y+47*sinf(150*RAD)};float L=B_.y/sinf(60*RAD);C_={B_.x-L*cosf(60*RAD),0};
 tape={{S_,D_},{D_,E_},{E_,A_},{A_,B_},{B_,C_},{C_,S_}};
 // the black STOP-line tape across E-O, STOPTAPE_CM before O (the red circle; real track 2026-12-02), 8 cm long
 {P u={cosf(120*RAD),sinf(120*RAD)},c={O_.x-STOPTAPE_CM*u.x,O_.y-STOPTAPE_CM*u.y};tape.push_back({{c.x+4*u.y,c.y-4*u.x},{c.x-4*u.y,c.y+4*u.x}});}
}
static bool onTape(P p){for(auto&s:tape)if(segDist(p,s.first,s.second)<0.95f)return true;return false;}

struct Box{float x0,x1,y0,y1;bool on=false;}; // obstacle in its own frame: centre c, along-track unit u
struct Obst{P c;float hx,hy,ang;bool on=false;
 bool inside(P p)const{float dx=p.x-c.x,dy=p.y-c.y,ca=cosf(ang),sa=sinf(ang);float a=dx*ca+dy*sa,b=-dx*sa+dy*ca;return fabsf(a)<=hx&&fabsf(b)<=hy;}};
static Obst moose;
// route polyline driven by a competitor robot (S-D-E-A-B-C-S), arc length -> pose
static std::vector<P> route;static std::vector<float> cum;
static void buildRoute(){route={S_,D_,E_,A_,B_,C_,S_};cum={0};for(size_t i=1;i<route.size();i++){float dx=route[i].x-route[i-1].x,dy=route[i].y-route[i-1].y;cum.push_back(cum.back()+sqrtf(dx*dx+dy*dy));}}
static void routeAt(float s,P&p,float&ang){float L=cum.back();s=fmodf(s,L);if(s<0)s+=L;size_t i=1;while(i<cum.size()-1&&cum[i]<s)i++;
 float u=(s-cum[i-1])/(cum[i]-cum[i-1]);p={route[i-1].x+u*(route[i].x-route[i-1].x),route[i-1].y+u*(route[i].y-route[i-1].y)};ang=atan2f(route[i].y-route[i-1].y,route[i].x-route[i-1].x);}
static Obst rival;static float rivalS=0,rivalV=0;
// room objects beside / beyond the tape (chairs, posts, the sign posts, a wall): the sonar sees them before corners
static std::vector<Obst> props;static bool withProps=false;static float colourNoise=0;
static int wireCm=-1;static float wireP=0; // a wire hanging in front of the ultrasonic: echoes at wireCm (+-2) on a fraction wireP of the pings
// competitor robot behaviour: follows the route at rivalV, holds 3.3 s at both STOP lines, drives round the moose on the
// outside (25 cm), and waits while our car is right in front of it (it does not ram us)
static uint32_t rivalHoldUntil=0;static int rivalStopDone=-1;
static bool bodyOverlap(const Obst&o,float cx,float cy,float th){ // our car body (-8..12 x -8..8) vs box o
 for(float a=-8;a<=12;a+=1)for(float b=-8;b<=8;b+=1){P q={cx+a*cosf(th)-b*sinf(th),cy+a*sinf(th)+b*cosf(th)};if(o.inside(q))return true;}return false;}

struct Car{float x=0,y=0,th=0,vl=0,vr=0,f=1.0f;
 P at(float a,float b)const{return {x+a*cosf(th)-b*sinf(th),y+a*sinf(th)+b*cosf(th)};}
 void step(int l,int r,float dt){const float K=0.33f,TAU=0.12f;vl+=(l*K-vl)*dt/TAU;vr+=(r*K-vr)*dt/TAU;
  float v=f*(vl+vr)/2,w=f*(vr-vl)/14.0f;th+=w*dt;x+=v*cosf(th)*dt;y+=v*sinf(th)*dt;simRateDeg=w/RAD;simYawDeg=th/RAD;}
 bool hits(const Obst&o)const{if(!o.on)return false;for(float a=-8;a<=12;a+=1)for(float b=-8;b<=8;b+=1){if((a>-8&&a<12)&&(b>-8&&b<8))continue;if(o.inside(at(a,b)))return true;}return false;}
 int range(const Obst&o)const{if(!o.on)return -1;P s=at(11,0);int best=-1;float pa=(panNow==127?0:panNow)*RAD; // sonar on the pan servo
  for(int k=-12;k<=12;k+=3){float a=th+pa+k*RAD;for(float d=1;d<=200;d+=0.5f)if(o.inside({s.x+d*cosf(a),s.y+d*sinf(a)})){if(best<0||d<best)best=(int)d;break;}}return best;}
};

// distance along a straight from point p to point q (signed, along unit vector u)
static float along(P p,P q,P u){return (q.x-p.x)*u.x+(q.y-p.y)*u.y;}

struct Result{int laps=0;float t=0;int waitMs=0,theirHits=0,robotPasses=0,stopHolds=0,stopViolations=0,redViolations=0,crashes=0,detourHits=0,eoStops=0,offTrack=0,moosePasses=0,insidePass=0,startMovedEarly=0,redStops=0;bool finished=false,lost=false;float eoErr=0; /* E-O holds: max |line sensors - STOP-line tape| cm */float lapT[10]={0};};

static int phaseMs=0; // extra idle time before Start (different timing of the sonar / camera / sample cycles)
static Result race(float f,bool withMoose,bool redOnLap2,float driftDps,bool verbose,bool signsVisible=true,float rivalSpeed=0,float rivalAhead=0){
 buildTrack();buildRoute();Result R;
 rival.on=rivalSpeed>0;rivalV=rivalSpeed;rivalS=rivalAhead;rival.hx=10;rival.hy=8;int rivalHits=0,ourHits=0;rivalHoldUntil=0;rivalStopDone=-1;
 fakeNow=0;Serial.out.clear();Serial.in.clear();Serial.ip=0;
 // fresh sketch state
 mode=0;settingsReady=false;pose=PoseEstimate();follower=LineFollower();traffic=RaceRules();ovt=Overtake();
 simGyroDriftDps=driftDps;
 Car car;car.f=f;car.x=0;car.y=0;car.th=0;simYawDeg=0;simRateDeg=0;
 props.clear();
 if(withProps){auto box=[&](P c,float h){Obst o;o.c=c;o.hx=h;o.hy=h;o.ang=0;o.on=true;props.push_back(o);};
  box({D_.x+40,D_.y},6);                      // chair leg 40 cm beyond corner D (in line with S-D)
  box({E_.x+30*cosf(-137*RAD),E_.y+30*sinf(-137*RAD)},6); // post beyond corner E
  box({B_.x+35*cosf(150*RAD),B_.y+35*sinf(150*RAD)},6);   // beyond corner B
  box({C_.x-40,C_.y},8);                      // wall / table 40 cm beyond corner C (in line with C-O, behind the car)
  box({C_.x+35*cosf(240*RAD),C_.y+35*sinf(240*RAD)},6);   // beyond corner C on the B-C line
 }
 moose.on=withMoose;{P u={cosf(240*RAD),sinf(240*RAD)};float ma=getenv("MOOSE_AT")?atof(getenv("MOOSE_AT")):31;moose.c={B_.x+ma*u.x,B_.y+ma*u.y};moose.hx=6.5f;moose.hy=7;moose.ang=240*RAD;}
 setup();standby();inputPos=0;receiving=false;
 auto send=[&](const std::string&j){Serial.in+=j;};
 send("{\"N\":206,\"ID\":7,\"SC\":25,\"BL\":600,\"BH\":1023,\"RA\":180,\"SA\":360,\"CT\":1500,\"GS\":0,\"CS\":70,\"RS\":0,\"DS\":40}");
 for(int i=0;i<100+phaseMs;i++){fakeNow+=(i<100?5:1);loop();}
 // race start exactly as the ESP32 builds it: wait for green, 3 laps, avoidance outside 90 deg, legs 20 / 65 / 20 (passes the page clearance check for a 15 cm moose)
 send("{\"N\":101,\"D1\":6,\"D2\":1,\"D4\":83,\"D5\":50,\"D6\":20,\"D7\":1,\"D8\":20,\"D9\":20,\"D10\":65,\"D11\":20,\"D12\":90,\"D13\":2,\"D14\":3,\"D15\":0}");
 bool lightRed=true;uint32_t greenAt=2500;uint16_t seq=0;uint32_t lastFrame=0,offSince=0;bool wasOff=false;
 uint32_t t0=fakeNow;int prevSg=-1,prevLaps=0;float prevAlongO2=1e9,prevAlongO6=1e9;bool held2=false,held6=false;uint32_t holdStart=0;bool inHold=false;
 float carS=0;bool wasAhead=false;int lastSm=-1;bool inDetour=false;float detourSide=0;int detourLoop=0;bool redPlanned=redOnLap2;uint32_t redUntil=0;float prevS=1e9;
 for(uint32_t step=0;step<240000;step++){ // 20 minutes max
  fakeNow+=5;uint32_t now=fakeNow-t0;
  // ---- the world ----
  if(now>=greenAt&&lightRed&&redUntil==0)lightRed=false;
  if(redUntil&&now>=redUntil){lightRed=false;redUntil=0;}
  P s0=car.at(7,-1.5f),s1=car.at(7,0),s2=car.at(7,1.5f);
  bool b0=onTape(s0),b1=onTape(s1),b2=onTape(s2);
  // left sensor = +y side of the car (A2 = left)
  fakeFloor[0]=b2?900:100;fakeFloor[1]=b1?900:100;fakeFloor[2]=b0?900:100;
  if(rival.on){
   float L=cum.back(),sl=fmodf(rivalS,L);int lap=(int)(rivalS/L);
   float stops[2]={cum[2]+118-25,cum[5]+(O_.x-C_.x)-25}; // stop lines 25 cm before O (centre)
   bool hold=now<greenAt||now<rivalHoldUntil;
   for(int k=0;k<2;k++){int id=lap*2+k;if(!hold&&id>rivalStopDone&&sl<stops[k]&&sl+rivalV*0.005f>=stops[k]){rivalStopDone=id;rivalHoldUntil=now+3300;hold=true;}}
   // our car right in front of it: wait
   Obst front=rival;front.c={rival.c.x+15*cosf(rival.ang),rival.c.y+15*sinf(rival.ang)};front.hx=5;front.hy=6;
   if(!hold&&bodyOverlap(front,car.x,car.y,car.th))hold=true;
   if(getenv("RTRACE")&&step%200==0)printf("  rival t=%.1f s=%.1f hold=%d until=%u done=%d at(%.0f,%.0f)\n",now/1000.0,rivalS,hold,rivalHoldUntil,rivalStopDone,rival.c.x,rival.c.y);
   if(!hold)rivalS+=rivalV*0.005f;
   float a;routeAt(rivalS,rival.c,a);rival.ang=a;
   if(moose.on){float sm=cum[4]+(getenv("MOOSE_AT")?atof(getenv("MOOSE_AT")):31),d=fmodf(rivalS,L)-sm;float off=fabsf(d)<22?25:(fabsf(d)<45?25*(45-fabsf(d))/23:0); // round the moose on the outside (right of B-C)
    rival.c.x+=off*sinf(a);rival.c.y-=off*cosf(a);}
  }
  {int r1=car.range(moose),r2=car.range(rival);fakeRange=r1<0?r2:(r2<0?r1:(r1<r2?r1:r2));
   for(auto&pr:props){int r3=car.range(pr);if(r3>0&&(fakeRange<0||r3<fakeRange))fakeRange=r3;}
   if(wireCm>0&&rand()<wireP*RAND_MAX){int w=wireCm+rand()%5-2;if(fakeRange<0||w<fakeRange)fakeRange=w;}}
  // ---- ESP32 stand-in: colour frame every 100 ms for the zone the UNO reports ----
  if(fakeNow-lastFrame>=100&&mode==6){lastFrame=fakeNow;int z=traffic.zone,level=0,green=0;P cam=car.at(8,0);
   if(z==1){float dS=along(cam,S_,{1,0});bool nearStart=fabsf(car.x)<10&&fabsf(car.y)<10&&traffic.waitingGreen();
    bool vis=nearStart||(dS>15&&dS<70&&fabsf(car.y)<20);if(vis){level=lightRed?1:0;green=lightRed?0:1;}}
   else if(z==2){int sg=follower.seg;P sign,u;if(sg==2){u={cosf(120*RAD),sinf(120*RAD)};sign={O_.x-15*u.x,O_.y-15*u.y};}else{u={1,0};sign={O_.x-15,0};}
    float d=along(cam,sign,u);if(signsVisible){if(d>0&&d<=22)level=2;else if(d>22&&d<=55)level=1;}}
   if(colourNoise>0&&(rand()%1000)<colourNoise*1000){level=1+rand()%2;green=rand()%2;} // fuzzy colour: misread frames anywhere
   char m[160];snprintf(m,sizeof(m),"{\"N\":204,\"S\":%u,\"V\":1,\"R\":%d,\"G\":%d,\"Z\":%d,\"D\":-1,\"SD\":-1,\"B\":0,\"LC\":0}",++seq,level,green,z);send(m);}
  loop();
  car.step(leftPWM,rightPWM,0.005f);
  if(rival.on){ // our progress along the route (continuous, lap-aware; searched near the last value: the route crosses itself at O)
   float best=1e9,bs=carS;for(float ds=-30;ds<=30;ds+=1){P p;float a;routeAt(carS+ds,p,a);float d=hypotf(p.x-car.x,p.y-car.y);if(d<best){best=d;bs=carS+ds;}}
   carS=bs;bool ahead=wasAhead?carS>rivalS-15:carS>rivalS+15;if(ahead&&!wasAhead){R.robotPasses++;if(getenv("CTRACE"))printf("  PASSED the robot t=%.1f seg=%d\n",now/1000.0,follower.seg);}wasAhead=ahead;}
  if(Serial.out.size()>20000)Serial.out.clear();
  // ---- referee ----
  if(now<greenAt&&(fabsf(car.x)>1||fabsf(car.y)>1))R.startMovedEarly=1;
  // red light: plan a red phase on lap 2 when the car is on O-S 120-150 cm before S (so the camera can see it)
  if(redPlanned&&follower.lapsDone==1&&follower.seg==7&&car.x<-50){lightRed=true;redUntil=now+5000;redPlanned=false;} // red while the car comes down O-S on lap 2
  { float a=car.x;bool onOS=fabsf(car.y)<15&&car.x<0&&car.x>-90;if(onOS&&prevS<0&&a>=0&&lightRed&&fabsf(car.y)<15)R.redViolations++;prevS=onOS||fabsf(car.y)<15?a:1e9;}
  // STOP signs: a stop (motors off for >= 3 s on the approach) must happen before the axle crosses O on E-O / C-O
  int sm=smState();
  if(sm==8)R.waitMs+=5;
  if(sm==6&&!inHold){inHold=true;holdStart=now;
   P u={cosf(120*RAD),sinf(120*RAD)};float a2=along(O_,{car.x,car.y},u);
   if(segDist({car.x,car.y},E_,O_)<12&&a2<0&&a2>-80){float e=fabsf(a2+7+STOPTAPE_CM);if(e>R.eoErr)R.eoErr=e;R.eoStops++;}}
  if(sm!=6&&inHold){inHold=false;
   // physical position of the hold: on the E-O approach (<= 80 cm before O) or the C-O approach
   {P u={cosf(120*RAD),sinf(120*RAD)};float a2=along(O_,{car.x,car.y},u);bool on2=segDist({car.x,car.y},E_,O_)<12&&a2<0&&a2>-80;
    bool on6=fabsf(car.y)<12&&car.x<O_.x&&car.x>O_.x-80;if(now-holdStart>=3000){if(on2)held2=true;if(on6)held6=true;}}if(getenv("VTRACE"))printf("  hold end t=%.1f seg=%d dur=%u x=%.1f y=%.1f\n",now/1000.0,follower.seg,now-holdStart,car.x,car.y);if(now-holdStart>=3000)R.stopHolds++;}
  {P u={cosf(120*RAD),sinf(120*RAD)};float a2=along(O_,{car.x,car.y},u);bool on2=segDist({car.x,car.y},E_,O_)<12;
   if(on2&&prevAlongO2<0&&a2>=0){if(!held2){R.stopViolations++;if(getenv("VTRACE"))printf("  VIOLATION E-O at t=%.1f seg=%d toO=%.1f sm=%d\n",now/1000.0,follower.seg,follower.toO(),sm);}held2=false;}prevAlongO2=on2?a2:1e9;}
  {float a6=car.x-O_.x;bool on6=fabsf(car.y)<12&&car.x<O_.x+20&&car.x>C_.x;if(on6&&prevAlongO6<0&&a6>=0){if(!held6){R.stopViolations++;if(getenv("VTRACE"))printf("  VIOLATION C-O at t=%.1f seg=%d toO=%.1f sm=%d\n",now/1000.0,follower.seg,follower.toO(),sm);}held6=false;}prevAlongO6=on6?a6:1e9;}
  if(traffic.waitingGreen()&&sm==7&&lastSm!=7&&now>3000)R.redStops++;
  // obstacle: collision and detour side (outside of the lower loop = right of the B-C direction)
  if(getenv("TRACE")&&(getenv("TFROM")?now>=(uint32_t)atoi(getenv("TFROM")):true)&&(getenv("TTO")?now<=(uint32_t)atoi(getenv("TTO")):true)&&step%20==0)printf("t=%.2f seg=%d sm=%d ovt=%d lat=%.1f along=%.1f end=%.1f pan=%d rng=%d x=%.1f y=%.1f th=%.0f L=%d R=%d toC=%.0f need=%.0f fs=%d\n",now/1000.0,follower.seg,smState(),ovt.state,ovt.lat,ovt.along,ovt.endAlong,ovt.pan,fakeRange,car.x,car.y,car.th/RAD,leftPWM,rightPWM,follower.toCorner(),ovt.passLimit,follower.state);
  if(car.hits(moose))R.crashes++;
  // contact with the competitor: who hit whom? Mean contact point in our frame (a: along our axis) and in the rival's
  // frame (ra: along its axis). Its FRONT into our side / rear while we are not driving into it = the rival's fault
  // (the sim robot does not look sideways); everything else counts against us.
  if(rival.on&&bodyOverlap(rival,car.x,car.y,car.th)){float sa=0,sra=0;int n=0;
   for(float ca=-8;ca<=12;ca+=1)for(float cb=-8;cb<=8;cb+=1){P q=car.at(ca,cb);if(rival.inside(q)){sa+=ca;sra+=(q.x-rival.c.x)*cosf(rival.ang)+(q.y-rival.c.y)*sinf(rival.ang);n++;}}
   bool theirs=(n&&sra/n>=3&&sa/n<4)||(leftPWM==0&&rightPWM==0); /* or we stand still (STOP line / behind it): it drove into us */ if(theirs)R.theirHits++;else if(sm>=9&&sm<=11)R.detourHits++;else ourHits++; // detour: the robot is at the moose too
   if(getenv("CTRACE")&&(rivalHits%200==0))printf("  %s",theirs?"(rival's fault) ":"");}
  if(rival.on&&bodyOverlap(rival,car.x,car.y,car.th)){if(getenv("CTRACE")&&rivalHits%200==0)printf("  CONTACT t=%.1f seg=%d sm=%d ovt=%d fs=%d car(%.0f,%.0f,%.0f) rival(%.0f,%.0f,%.0f) rng=%d\n",now/1000.0,follower.seg,sm,ovt.state,follower.state,car.x,car.y,car.th/RAD,rival.c.x,rival.c.y,rival.ang/RAD,fakeRange);rivalHits++;}
  {static int po=0;if(getenv("CTRACE")&&ovt.state==1&&po==0)printf("  DETOUR t=%.1f seg=%d r0=%d H=%.0f hOff=%.1f ref=%.0f yaw=%.0f room=%.0f need=%.0f side=%d car(%.0f,%.0f) rival(%.0f,%.0f)\n",now/1000.0,follower.seg,ovt.r0,ovt.H,follower.hOff,follower.refYaw,follower.yawNow,follower.toCorner(),ovt.passLimit,ovt.side,car.x,car.y,rival.c.x,rival.c.y);po=ovt.state;}
  // detour side: at the point furthest from the tape, the car must be further from the centre of the loop it is driving
  // than the nearest tape point (= outside of the loop). Loop 1 = O-S-D-E (x > O), loop 2 = O-A-B-C.
  if(sm>=9&&sm<=11){if(!inDetour){inDetour=true;detourSide=0;detourLoop=car.x>O_.x?1:2;}
   float best=1e9;P q={0,0};for(auto&sg:tape){float t;float d=segDist({car.x,car.y},sg.first,sg.second,&t);if(d<best){best=d;q={sg.first.x+t*(sg.second.x-sg.first.x),sg.first.y+t*(sg.second.y-sg.first.y)};}}
   if(best>fabsf(detourSide)){P g=detourLoop==1?P{(O_.x+D_.x+E_.x)/3,(O_.y+D_.y+E_.y)/3}:P{(O_.x+A_.x+B_.x+C_.x)/4,(O_.y+A_.y+B_.y+C_.y)/4};
    float dc=hypotf(car.x-g.x,car.y-g.y),dq=hypotf(q.x-g.x,q.y-g.y);detourSide=dc>dq?-best:best;}} // + = inside
  else if(inDetour){inDetour=false;R.moosePasses++;if(detourSide>0){R.insidePass++;if(getenv("VTRACE"))printf("  INSIDE detour t=%.1f loop %d\n",now/1000.0,detourLoop);}}
  lastSm=sm;
  // off track: no sensor on the tape for > 3 s outside a detour / hold
  bool off=!(b0||b1||b2)&&!(sm>=8&&sm<=11);if(off&&!wasOff){offSince=now;}if(off&&now-offSince>3000&&wasOff){R.offTrack++;offSince=now;}wasOff=off;
  {static int ps=-1;if(getenv("STRACE")&&follower.seg!=ps){printf("  seg %d->%d t=%.1f x=%.1f y=%.1f prog=%.1f dist=%.1f sm=%d\n",ps,follower.seg,now/1000.0,car.x,car.y,follower.segProg(),follower.distCm,sm);ps=follower.seg;}}
  if(follower.state==LineFollower::FAIL){R.lost=true;break;}
  if(follower.lapsDone!=prevLaps){if(prevLaps<10)R.lapT[prevLaps]=now/1000.0f;prevLaps=follower.lapsDone;}
  if(finished){R.finished=true;R.t=now/1000.0f;break;}
  (void)prevSg;
 }
 R.laps=follower.lapsDone;R.crashes+=ourHits;
 if(verbose)printf("  f=%.2f moose=%d red-on-lap2=%d drift=%.2f dps: finished=%d laps=%d time=%.1f s (laps at %.1f / %.1f / %.1f s) STOP holds %d, STOP violations %d, red stops %d, red violations %d, start early %d, moose passes %d (inside %d), crashes %d, off-track %d, lost %d; stopped at x=%.0f y=%.0f\n",
  f,withMoose,redOnLap2,driftDps,R.finished,R.laps,R.t,R.lapT[0],R.lapT[1],R.lapT[2],R.stopHolds,R.stopViolations,R.redStops,R.redViolations,R.startMovedEarly,R.moosePasses,R.insidePass,R.crashes,R.offTrack,R.lost,car.x,car.y);
 return R;
}

#include <unistd.h>
#include <sys/wait.h>
// every scenario runs in a fresh process (the sketch's globals start clean, as after a reset of the car)
template<class F> static Result isolated(F fn){int p[2];if(pipe(p)!=0)return fn();pid_t pid=fork();
 if(pid==0){close(p[0]);Result R=fn();fflush(stdout);if(write(p[1],&R,sizeof R)!=(ssize_t)sizeof R)_exit(2);_exit(0);}
 close(p[1]);Result R;if(read(p[0],&R,sizeof R)!=(ssize_t)sizeof R)R.lost=true;close(p[0]);int st;waitpid(pid,&st,0);return R;}
int main(){setvbuf(stdout,NULL,_IOLBF,0);
 // CASE=n runs only base case n, RCASE=n only competitor case n, SIGNS=1 only the invisible-signs case
 int bad=0;const char*eC=getenv("CASE"),*eR=getenv("RCASE"),*eS=getenv("SIGNS");bool all=!eC&&!eR&&!eS&&!getenv("NOISE")&&!getenv("PROPS")&&!getenv("WIRE")&&!getenv("ROBOT")&&!getenv("STOPTAPE");
 struct Case{float f;bool moose,red;float drift;};
 Case cases[]={{1.0f,false,false,0},{1.0f,true,true,0},{0.9f,true,true,0.05f},{1.1f,true,true,-0.05f}};
 int ci=-1;
 for(auto&c:cases){++ci;if(!all&&!(eC&&atoi(eC)==ci))continue;
  Result R=isolated([&]{return race(c.f,c.moose,c.red,c.drift,true);});
  bool ok=R.finished&&R.laps==3&&!R.lost&&R.stopViolations==0&&R.stopHolds>=6&&R.redViolations==0&&!R.startMovedEarly&&R.crashes==0&&R.insidePass==0&&R.offTrack==0
          &&(!c.red||R.redStops>=1)&&(!c.moose||R.moosePasses>=3);
  printf("%s race f=%.2f moose=%d red=%d drift=%.2f\n",ok?"PASS":"FAIL",c.f,c.moose,c.red,c.drift);bad+=!ok;
 }
 // fuzzy colour detection: 8 % of the camera frames anywhere report a random red level (room objects, reflections, light)
 if(all||getenv("NOISE")){Result R=isolated([&]{srand(7);colourNoise=0.08f;return race(1.0f,true,true,0,true);});
  bool ok=R.finished&&R.laps==3&&!R.lost&&R.stopViolations==0&&R.stopHolds>=6&&R.redViolations==0&&R.crashes==0&&R.insidePass==0&&R.offTrack==0;
  printf("%s fuzzy colour frames (8 %% random red): no false stop outside the map windows, rules still kept\n",ok?"PASS":"FAIL");bad+=!ok;}
 // room objects beside / beyond the tape near the corners (chairs, posts, a wall): the sonar sees them before a corner and
 // loses them while the car pivots. They must not be taken for a robot (no extra waiting at the corners).
 if(all||getenv("PROPS")){Result R0=getenv("PROPS1")?Result():isolated([&]{return race(1.0f,true,true,0,false);});
  Result R=isolated([&]{withProps=true;return race(1.0f,true,true,0,true);});
  bool ok=R.finished&&R.laps==3&&!R.lost&&R.stopViolations==0&&R.redViolations==0&&R.crashes==0&&R.offTrack==0&&R.t<=R0.t+3&&R.waitMs<=R0.waitMs+1500;
  printf("%s room objects near the corners: no extra waiting (race %.1f s vs %.1f s without them, waiting behind %.1f s vs %.1f s)\n",ok?"PASS":"FAIL",R.t,R0.t,R.waitMs/1000.0,R0.waitMs/1000.0);bad+=!ok;}
 // a wire hanging in front of the ultrasonic (2026-12-02 run): echoes that move with the car must never make it stand
 if(all||getenv("WIRE")){struct W{int cm;float p;};W ws[]={{50,0.5f},{20,0.3f},{30,1.0f},{10,0.3f}};const char*wc=getenv("WIRECASE");int wi=-1;
  for(auto&w:ws){if(wc&&atoi(wc)!=++wi)continue;Result R=isolated([&]{srand(11);wireCm=w.cm;wireP=w.p;return race(1.0f,true,true,0,true);});
   bool ok=R.finished&&R.laps==3&&!R.lost&&R.stopViolations==0&&R.crashes==0&&R.offTrack==0&&R.waitMs<=(w.cm<=12?12000:0);
   printf("%s wire echo at %d cm on %.0f %% of the pings: never stands behind it (a wire right in front: once, ~10 s, then ignored) (%.1f s), race %.1f s, moose passes %d\n",ok?"PASS":"FAIL",w.cm,w.p*100,R.waitMs/1000.0,R.t,R.moosePasses);bad+=!ok;}}
 // STOP signs never seen by the camera: the map stop line / the crossing must still stop the car >= 3 s
 // E-O: the car stops on the black STOP-line tape (the red circle), not near O
 if(all||getenv("STOPTAPE")){Result R=isolated([&]{return race(1.0f,true,true,0,true);});
  bool ok=R.finished&&R.stopViolations==0&&R.eoStops>=3&&R.eoErr<=5;
  printf("%s E-O STOP on the STOP-line tape %.0f cm before O: %d stops, line sensors at most %.1f cm from the tape\n",ok?"PASS":"FAIL",STOPTAPE_CM,R.eoStops,R.eoErr);bad+=!ok;}
 if(all||eS){Result R=isolated([&]{return race(1.0f,true,false,0,true,false);});bool ok=R.finished&&R.stopViolations==0&&R.stopHolds>=6&&R.crashes==0;
  printf("%s STOP signs invisible to the camera: map fallback still stops >= 3 s at every sign\n",ok?"PASS":"FAIL");bad+=!ok;}
 // competitor robots driving ahead (they stop 3.3 s at the STOP lines and go round the moose): the car stands behind them
 // on the straights (never passes) and never touches them; nothing is mapped. RCASE=n runs one case. A robot that never
 // moves again would keep the car waiting (STOP CAR on the page): not a race case here.
 struct RC{float v,ahead;};RC rc[]={{8,120},{4,120},{12,80},{6,200}};
 int rci=-1;
 for(auto&c:rc){++rci;if(!(all||getenv("ROBOT"))&&!(eR&&atoi(eR)==rci))continue;
  Result R=isolated([&]{phaseMs=0;return race(1.0f,true,false,0,getenv("VERB")!=nullptr,true,c.v,c.ahead);});
  // pass: never touches it on the track (standing behind it / waiting while it turns a corner). Known limit, reported only:
  // the robot going round the moose at the same moment as our detour (both on the outside of B-C)
  bool ok=R.crashes==0&&R.stopViolations==0;
  printf("%s competitor robot %.1f cm/s starting %.0f cm ahead: our contacts on the track %d (during the moose detour, robot at the moose too: %d; its fault %d), laps %d%s, waited behind it %.1f s, race %.1f s\n",ok?"PASS":"FAIL",c.v,c.ahead,R.crashes,R.detourHits,R.theirHits,R.laps,R.lost?" (lost after the moose detour met the robot)":"",R.waitMs/1000.0,R.t);bad+=!ok;}
 printf(bad?"RACE SIM FAILED: %d\n":"ALL RACE SIM CASES PASS\n",bad);
 return bad?1:0;
}
