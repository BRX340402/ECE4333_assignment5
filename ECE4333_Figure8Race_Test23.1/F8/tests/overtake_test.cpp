// Host simulation of Overtake.h (the moose only, ultrasonic-triggered) on a straight road (B-C after corner B).
// Robot: differential drive, wheel speed = PWM * 0.33 cm/s, track 14 cm, first-order motor lag 0.12 s, body = 20 x 16 cm
// around the axle centre (+12 front, -8 rear), ultrasonic on the camera servo 11 cm ahead of the axle (+-12 deg cone,
// 100 ms pings, 350 ms servo settling), three line sensors 7 cm ahead of the axle, tape 2 cm wide along y = 0.
// Moose (race spec): 10-13 cm long on the line, reaching 5-7 cm beyond it on the detour side and 6 cm on the other side.
// The car either comes along the line or has just pivoted at corner B (moose face 12-25 cm from the sonar, car standing).
// Checks: no contact (body gap >= 2 cm), back on the line, the servo straight ahead until the moose is detected and then
// on the moose, the way the car leaves / rejoins (30 deg), how far along the road it gets (B-C must not be overrun).
// Build: g++ -std=c++11 -I ../UNO_Figure8Race overtake_test.cpp -o ovt && ./ovt
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <cstdint>
#include <initializer_list>
#define OVT_SETTABLE  // the PC test can sweep the angles; the race build has them fixed
#include "Overtake.h"

static const float K=0.33f,TRACK=14.0f,TAU=0.12f,DT=0.01f,RAD=3.14159265f/180;
struct Sim{
 float x=0,y=0,th=0,vl=0,vr=0,dist=0,f=1.0f;    // th radians, + = left; f = real speed / PWM-model speed
 float ox0,ox1,oy0,oy1;
 bool insideBox(float px,float py)const{return px>=ox0&&px<=ox1&&py>=oy0&&py<=oy1;}
 bool collides()const{
  for(float a=-8;a<=12;a+=1)for(float b=-8;b<=8;b+=16){float px=x+a*cosf(th)-b*sinf(th),py=y+a*sinf(th)+b*cosf(th);if(insideBox(px,py))return true;}
  for(float b=-8;b<=8;b+=1)for(float a=-8;a<=12;a+=20){float px=x+a*cosf(th)-b*sinf(th),py=y+a*sinf(th)+b*cosf(th);if(insideBox(px,py))return true;}
  return false;
 }
 int range(int pan=0)const{ // sonar on the camera pan servo, pan deg (+ left)
  float sx=x+11*cosf(th),sy=y+11*sinf(th);int best=-1;
  for(int k=-12;k<=12;k+=3){float a=th+pan*RAD+k*RAD;for(float d=1;d<=300;d+=0.5f){if(insideBox(sx+d*cosf(a),sy+d*sinf(a))){if(best<0||d<best)best=(int)d;break;}}}
  return best;
 }
 bool sensor(float lat)const{float py=y+7*sinf(th)+lat*cosf(th);return fabsf(py)<1.0f;}
 void step(int l,int r){vl+=(l*K-vl)*DT/TAU;vr+=(r*K-vr)*DT/TAU;float v=(vl+vr)/2,w=(vr-vl)/TRACK;th+=f*w*DT;x+=f*v*cosf(th)*DT;y+=f*v*sinf(th)*DT;dist+=v*DT;}
 float rateDeg()const{return f*(vr-vl)/TRACK/RAD;}
};
static void followLine(const Sim&s,int&l,int&r){float e=-(s.y*2.0f)-s.th/RAD;int u=(int)(e*1.5f);if(u>25)u=25;if(u<-25)u=-25;l=60-u;r=60+u;}

static float bodyGap(const Sim&s){float best=1e9;
 for(float a=-8;a<=12;a+=2)for(float b=-8;b<=8;b+=2){if(fabsf(a)<12&&a>-8&&fabsf(b)<8)continue;float px=s.x+a*cosf(s.th)-b*sinf(s.th),py=s.y+a*sinf(s.th)+b*cosf(s.th);
  float dx=px<s.ox0?s.ox0-px:(px>s.ox1?px-s.ox1:0),dy=py<s.oy0?s.oy0-py:(py>s.oy1?py-s.oy1:0);float d=sqrtf(dx*dx+dy*dy);if(d<best)best=d;}
 return best;}
static int gPwm=160; // detour speed (page option D16)
struct Res{bool collided,finished,panBefore,panOnMoose;float y,yaw,minGap,t,path,alongEnd,pastFace,outYaw,retYaw,maxLat;int r0;};
// gap: moose face distance from the sonar at the start; standing: the car starts from rest (just after the corner pivot)
static Res run(float gap,int len,int out,bool right,float f,float herr,bool standing){
 Sim s;s.f=f;Overtake o;o.pwm=gPwm;o.enabled=true;o.sideMode=2;int8_t outside=right?-1:1;float sd=outside;
 s.ox0=11+gap;s.ox1=s.ox0+len;if(sd<0){s.oy0=-out;s.oy1=6;}else{s.oy0=-6;s.oy1=out;}
 if(!standing){s.vl=s.vr=60*K;}
 Res R{};R.minGap=1e9;R.panBefore=true;uint32_t lastPing=0,panAt=(uint32_t)-1000,t0=0; /* servo straight, settled */int8_t lastPan=0;int rg=-1;float d0=0,x0=0;int prev=0;bool everOn=false;
 for(int i=0;i<30000;i++){
  uint32_t now=i*10;bool fresh=false;if(o.pan!=lastPan){lastPan=o.pan;panAt=now;}
  if(now-lastPing>=100){lastPing=now;rg=s.range(lastPan);fresh=true;}
  int rgUse=now-panAt>350?rg:-2;int l=0,r=0;float yaw=s.th/RAD;
  bool drv=o.step(yaw,s.rateDeg(),s.dist,rgUse,fresh,true,herr,s.sensor(-2)||s.sensor(0)||s.sensor(2),outside,true,gap+111,now,l,r); // room: C is ~94 cm past the moose's middle
  if(o.state!=prev){
   if(prev==0){t0=now;d0=s.dist;x0=s.x;R.r0=o.r0;}
   if(prev==Overtake::RET_DRIVE)R.retYaw=yaw;
   if(o.state==0){R.t=(now-t0)/1000.0f;R.path=s.dist-d0;R.alongEnd=s.x-x0;R.pastFace=s.x+12-s.ox0;}
   prev=o.state;
  }
  if((o.state==Overtake::OUT_TURN||o.state==Overtake::OUT_DRIVE)&&fabsf(yaw)>fabsf(R.outYaw))R.outYaw=yaw; // steepest way out
  if(o.state==0&&o.ok==0&&o.pan!=0)R.panBefore=false;
  if(o.state==Overtake::PASS&&o.pan==(int)(-sd*90))everOn=true;
  if(o.active()){float lt=fabsf(s.y);if(lt>R.maxLat)R.maxLat=lt;float g=bodyGap(s);if(g<R.minGap)R.minGap=g;}
  if(!drv&&(o.ok+o.fails==0)){if(!(standing&&i<1))followLine(s,l,r);}else if(!drv)followLine(s,l,r);
  s.step(l,r);
  if(s.collides()){R.collided=true;break;}
  if(o.ok+o.fails>0&&!drv&&s.x>s.ox1+50)break;
 }
 R.panOnMoose=everOn;R.finished=o.ok==1;R.y=s.y;R.yaw=s.th/RAD;return R;
}
static const float PAST_MAX=95;
// front of the car back on the line this far past the moose face at most: C is ~100 cm past it
int main(){
 int bad=0;
 // 1) the race cases: moose 10-13 cm long, 5-7 cm beyond the line, face 12-30 cm ahead (just after the corner pivot at B:
 //    0.25 of B-C), and 60 (coming along the line: first seen at detectCm), both sides, +-10 % speed (odometer error),
 //    road heading estimate +-5 deg. Pass: >= 2 cm clear of it (>= 1 cm for the 60 cm approach at the worst error mix:
 //    -10 % speed with the heading error towards the moose), back on the line by ~5 cm before corner C.
 if(getenv("PWM"))gPwm=atoi(getenv("PWM"));
 {int n=0,good=0;float worst=1e9,tmax=0,amax=0;
  for(float gap:{12.f,16.f,20.f,25.f,30.f,60.f})for(int len:{10,13})for(int out:{5,7})for(int sd=0;sd<2;sd++)for(float f:{0.9f,1.0f,1.1f})for(float he:{-5.f,0.f,5.f}){
   bool standing=gap<=25;Res R=run(gap,len,out,sd==1,f,he,standing);n++;
   bool g=!R.collided&&R.finished&&R.minGap>=(gap>45?1:2)&&fabsf(R.y)<6&&R.panBefore&&R.panOnMoose&&R.pastFace<=PAST_MAX;good+=g;
   if(R.minGap<worst)worst=R.minGap;if(R.t>tmax)tmax=R.t;if(R.pastFace>amax)amax=R.pastFace;
   if(getenv("ALL")||(!g&&(getenv("VERB")||n-good<6)))printf("  FAIL gap %.0f len %d out %d %s x%.2f herr %+.0f: collided %d back %d y %.1f closest %.1f servo before %d on moose %d back on line %.0f cm past its face\n",gap,len,out,sd?"right":"left",f,he,R.collided,R.finished,R.y,R.minGap,R.panBefore,R.panOnMoose,R.pastFace);}
  printf("%s moose avoidance: %d / %d cases clear it (closest %.1f cm), back on the line, servo straight until detected then on the moose; longest %.1f s, the car's front back on the line at most %.0f cm past the moose's face (C is ~100 cm past it)\n",good==n?"PASS":"FAIL",good,n,worst,tmax,amax);bad+=good!=n;}
 // 1b) faster detour (page option, PWM 200 / 255): never touches it and gets back on the line; it ends a little further
 //     on (reported: the worst error mix rejoins up to ~100 cm past the moose's face, i.e. at corner C)
 for(int pw:{200,255}){int n=0,good=0;float worst=1e9,amax=0;int keep=gPwm;gPwm=pw;
  for(float gap:{12.f,16.f,20.f,25.f,30.f,60.f})for(int len:{10,13})for(int out:{5,7})for(int sd=0;sd<2;sd++)for(float f:{0.9f,1.0f,1.1f})for(float he:{-5.f,0.f,5.f}){
   Res R=run(gap,len,out,sd==1,f,he,gap<=25);n++;bool g=!R.collided&&R.finished&&R.minGap>=1&&fabsf(R.y)<6;good+=g;
   if(R.minGap<worst)worst=R.minGap;if(R.pastFace>amax)amax=R.pastFace;}
  gPwm=keep;printf("%s detour at PWM %d: %d / %d cases clear it (closest %.1f cm) and get back on the line, at most %.0f cm past the moose's face\n",good==n?"PASS":"FAIL",pw,good,n,worst,amax);bad+=good!=n;}
 // 2) geometry: seen far enough (>= 35 cm): leaves at ~30 deg (arc), comes back at ~30 deg; seen just after the corner
 //    pivot (~14 cm): leaves steeper (pivot, ~60 deg: 30 deg would clip it), still comes back at ~30 deg
 {Res R=run(60,13,7,true,1.0f,0,false);float oy=R.outYaw;bool g=R.outYaw<-22&&R.outYaw>-40&&R.retYaw>18&&R.retYaw<40&&R.maxLat>=19&&R.maxLat<=28;
  Res Q=run(14,13,7,true,1.0f,0,true);bool g2=Q.r0<20&&Q.outYaw<-50&&Q.outYaw>-70&&Q.retYaw>18&&Q.retYaw<40&&Q.maxLat>=19&&Q.maxLat<=30;
  printf("%s moose 13 cm / 7 cm out, passed on the right: seen at %d cm: out at %.0f deg, %.0f cm beside the line, back at %+.0f deg, %.1f s; seen at %d cm (after the pivot): out at %.0f deg, %.0f cm beside, back at %+.0f deg, %.1f s\n",g&&g2?"PASS":"FAIL",R.r0,oy,R.maxLat,R.retYaw,R.t,Q.r0,Q.outYaw,Q.maxLat,Q.retYaw,Q.t);bad+=!(g&&g2);}
 // 3) trigger logic
 {Overtake o;int l,r;bool any=false;for(uint32_t t=0;t<3000;t+=10){any|=o.step(0,0,0,10,t%100==0,true,0,false,1,false,110,t,l,r);}
  printf("%s outside the moose window (expected = false): something at 10 cm never stops or turns the car\n",!any?"PASS":"FAIL");bad+=any;}
 {Overtake o;int l,r;bool turned=false;int stood=0;for(uint32_t t=0;t<3000;t+=10){int rg=(t>=500&&t<600)?15:-1;if(o.step(0,0,0,rg,t%100==0,true,0,false,1,true,110,t,l,r)&&l==0&&r==0)stood++;turned|=o.active();}
  printf("%s a single echo in the window only stops the car for one reading (%d ms), no turn\n",!turned&&stood>0&&stood<=11?"PASS":"FAIL",stood*10);bad+=turned||!stood||stood>11;}
 {Overtake o;int l,r;uint32_t t=0;for(;t<2000&&!o.active();t+=10)o.step(0,0,0,40,t%100==0,true,0,false,-1,true,110,t,l,r);
  bool g=o.active()&&o.state==Overtake::OUT_TURN&&o.pan==0&&o.side==-1&&o.r0==40&&o.outA==30;
  Overtake q;for(t=0;t<2000&&!q.active();t+=10)q.step(0,0,0,15,t%100==0,true,0,false,-1,true,110,t,l,r);
  bool g2=q.active()&&q.outA>50&&q.pan==90;
  printf("%s two readings at 40 cm in the window: arcs out 30 deg to the outside (right), servo still straight ahead; at 15 cm: pivots out %d deg, servo turns to the moose at once\n",g&&g2?"PASS":"FAIL",q.outA);bad+=!(g&&g2);}
 {Overtake o;o.enabled=false;int l,r;bool any=false;for(uint32_t t=0;t<3000;t+=10){any|=o.step(0,0,0,10,t%100==0,true,0,false,1,true,110,t,l,r);}
  printf("%s avoidance OFF: nothing happens\n",!any?"PASS":"FAIL");bad+=any;}
 printf(bad?"OVERTAKE TESTS FAILED: %d\n":"ALL OVERTAKE TESTS PASS\n",bad);
 return bad?1:0;
}
