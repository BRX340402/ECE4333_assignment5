// End-to-end serial link test: the real UNO sketch (built on a PC with Arduino stubs) receives the exact
// commands the ESP32 builds (/traffic-start, settings N206, STOP N100, colour frames N204) and its replies are checked.
// Build/run with run_all.sh (it swaps PoseEstimate.h / KeyIrLed.h for the stubs).
#include <cstdio>
#include <cassert>
#include <string>
#include <vector>
#include "Arduino.h"
uint32_t fakeNow=0;int fakeRange=-1,fakeFloor[3]={100,900,100},fakePins[32];FakeSerial Serial;
#include "UNO_Figure8Race.ino"

static int fails=0;
#define CHECK(c,msg) do{if(c)printf("PASS %s\n",msg);else{printf("FAIL %s\n",msg);fails++;}}while(0)

static void run(uint32_t ms){for(uint32_t t=0;t<ms;t+=5){fakeNow+=5;loop();}}
static void send(const std::string&j){Serial.in+=j;run(60);}
static bool replied(const char*s){return Serial.out.find(s)!=std::string::npos;}

// --- the ESP32 builders, copied from ESP32_Figure8Race.ino ---
struct Opt{const char*n;int lo,hi,v;};
static std::string trafficStart(int so,int slow,int line,int ovt,int trig,int out=15,int pass=10,int ret=15,int ang=90,int side=2,
                                int green=1,int laps=3,int locfb=0,int aspd=160){
 Opt o[]={{"so",20,150,so},{"slow",20,100,slow},{"line",0,60,line},{"ovt",0,1,ovt},{"trig",15,120,trig},
  {"out",5,60,out},{"pass",5,150,pass},{"ret",5,60,ret},{"ang",30,90,ang},{"side",0,2,side},{"laps",0,9,laps},{"locfb",0,1,locfb},{"aspd",100,255,aspd}};
 std::string j=std::string("{\"N\":101,\"D1\":6,\"D2\":")+std::to_string(green);
 for(int i=0;i<13;i++)j+=",\"D"+std::to_string(i+4)+"\":"+std::to_string(o[i].v);
 return j+"}";
}
static std::string colour(int seq,int level,int green,int zone){
 return "{\"N\":204,\"S\":"+std::to_string(seq)+",\"V\":1,\"R\":"+std::to_string(level)+",\"G\":"+std::to_string(green)+",\"Z\":"+std::to_string(zone)+",\"D\":-1,\"SD\":-1,\"B\":0,\"LC\":0}";
}
static std::string settings(int id){
 char c[150];snprintf(c,sizeof(c),"{\"N\":206,\"ID\":%d,\"SC\":%d,\"BL\":%d,\"BH\":%d,\"RA\":%d,\"SA\":%d,\"CT\":%d,\"GS\":%d,\"CS\":%d,\"RS\":%d,\"DS\":%d}",id,25,600,1023,180,360,1500,0,60,0,40);
 return c;
}

int main(){
 setup();run(500);
 CHECK(mode==0,"power-on: standby (only the web Start starts a run)");
 Serial.out.clear();send(settings(7));run(100);
 CHECK(settingsReady&&replied("\"N\":222,\"ID\":7,\"OK\":1"),"settings N206 accepted, N222 acknowledgement sent");

 std::string s=trafficStart(150,100,60,1,120,60,150,60,90,1,1,9,1,255); // widest values: buffer check
 CHECK(s.size()<sizeof(input)-1,"longest N101 fits the UNO input buffer");
 s=trafficStart(83,50,20,1,15,15,10,15,90,2,1,3,0);
 printf("  /traffic-start -> %s (%u chars, buffer %u)\n",s.c_str(),(unsigned)s.size(),(unsigned)sizeof(input));
 CHECK(s.size()<sizeof(input)-1,"N101 fits the UNO input buffer");
 Serial.out.clear();send(s);
 CHECK(mode==6&&replied("\"N\":211,\"OK\":1"),"figure-8 start accepted (mode 6, N211 OK)");
 CHECK(ovt.enabled&&ovt.detectCm==45&&ovt.outDeg==30&&ovt.latCm==22&&ovt.retDeg==30&&ovt.sideMode==2,
       "avoidance on, fixed moose detour (seen within 45 cm, 30 deg out, 22 cm beside the line on the OUTSIDE of the loop, 30 deg back) whatever the old D8-D12 say");
 CHECK(ovt.pwm==160,"moose detour speed D16 reaches the UNO (default 160)");
 CHECK(follower.startOff==83&&slowPct==50&&stopLine==20&&lapsTarget==3&&!locFb,"start offset / STOP slow % / stop line / 3 laps / localizer off reach the UNO");
 CHECK(traffic.waitingGreen()&&leftPWM==0&&rightPWM==0,"race start: the car waits at S for the green light (motors off)");
 run(1500);
 CHECK(leftPWM==0&&rightPWM==0&&traffic.zone==1,"still waiting without a green frame (zone 1 = traffic light)");
 CHECK(replied("\"N\":221,")&&replied("\"UV\":60")&&replied("\"A5\":0"),"N221 status telemetry (UV=60, race build A5:0)");
 CHECK(replied("\"OV\":1,\"OD\":2,"),"N221 reports avoidance on and the detour side (page: Car is using)");
 send(colour(1,1,1,1));run(200);
 CHECK(traffic.waitingGreen(),"red + green in the same frame: still waiting");
 send(colour(2,0,1,1));run(200);
 CHECK(traffic.waitingGreen(),"one green frame is not enough (a misread frame cannot start the car)");
 send(colour(2,0,1,1));run(200);
 CHECK(traffic.waitingGreen(),"a repeated frame (same sequence number) does not count");
 send(colour(3,0,1,1));run(200);
 send(colour(4,0,0,1));run(200);
 CHECK(traffic.waitingGreen(),"two green frames, then one without green: still waiting (green must be in 3 frames IN A ROW)");
 send(colour(5,0,1,1));run(100);send(colour(6,0,1,1));run(100);
 CHECK(traffic.waitingGreen(),"two green frames in a row: still waiting");
 send(colour(7,0,1,1));run(200);
 CHECK(!traffic.waitingGreen()&&leftPWM>0&&rightPWM>0,"third green frame in a row: the car drives off");
 {size_t p=Serial.out.rfind("{\"N\":230,\"d\":[");CHECK(p!=std::string::npos,"N230 samples while driving");
  if(p!=std::string::npos){size_t e=Serial.out.find(']',p);std::string d=Serial.out.substr(p+14,e-p-14);int n=1;for(char c:d)if(c==',')n++;
   printf("  N230 = %s\n",d.c_str());CHECK(n==19,"N230 still has 19 fields (web page format unchanged)");}}
 Serial.out.clear();send("{\"N\":100}");
 CHECK(mode==0&&leftPWM==0&&rightPWM==0&&!ovt.active(),"STOP CAR (N100): standby, motors off");

 Serial.out.clear();send(trafficStart(83,50,20,0,70,35));
 CHECK(mode==6&&!ovt.enabled,"avoidance OFF from the web check box");
 send("{\"N\":100}");
 Serial.out.clear();send(trafficStart(83,50,20,1,40,30,80,25,45,0,0,0,1));
 CHECK(mode==6&&ovt.detectCm==45&&ovt.outDeg==30&&ovt.retDeg==30&&ovt.latCm==22&&ovt.sideMode==0,"side setting reaches the UNO; moose detour stays fixed (seen within 45 cm, 30 deg out, 22 cm beside, 30 deg back)");
 CHECK(!traffic.waitingGreen()&&lapsTarget==0&&locFb,"no green wait, no lap limit, localizer feedback on");
 send("{\"N\":100}");
 // widest N221 (every field at its widest) must fit the 300-byte transmit buffer
 Serial.out.clear();send(trafficStart(150,100,60,1,120,60,150,60,90,1));
 {mode=6;leftPWM=-180;rightPWM=-180;rangeCm=-1;runNumber=65535;zeroRevision=255;cruise=180;battV10=255;traffic.req=65535;traffic.stops=255;traffic.reds=255;
  lineL=lineM=lineR=1023;ovt.state=Overtake::JOIN_TURN;uint32_t keepNow=fakeNow;fakeNow=4000000000UL;blockReason=13;follower.lapsDone=255;
  // the sketch's own scheduleTx() builds the status: transmitter idle, nothing else queued, a traffic change forces N221 now
  txPos=txLen=0;configReply=-1;pendingReply=-1;ringCount=0;traffic.changed=true;scheduleTx(fakeNow);
  int n=txLen;printf("  widest N221: %d bytes (buffer %u)\n",n,(unsigned)sizeof(tx));
  CHECK(n>0&&n<(int)sizeof(tx)-1&&n<352&&std::string(tx,n).find("\"N\":221")!=std::string::npos,"widest N221 fits the UNO transmit buffer and the ESP32 receive buffer (352)");
  txPos=txLen=0;
  mode=0;leftPWM=rightPWM=0;ovt.reset();fakeNow=keepNow;runNumber=1;}
 send("{\"N\":100}");

 Serial.out.clear();send("{\"N\":101,\"D1\":7,\"D2\":188,\"D3\":62,\"D4\":15,\"D5\":10}");
 CHECK(mode==0&&replied("\"N\":211,\"OK\":0"),"target following (mode 7) is refused: not part of the race build");
 CHECK(panNow==0&&OCR1B==(uint16_t)(1088+90L*3712/180),"camera servo pulse = straight ahead (1472 us)");
 Serial.out.clear();send(trafficStart(83,50,20,1,15,15,10,15,90,2,1,12,0));
 CHECK(mode==0&&replied("\"N\":211,\"OK\":0"),"laps > 9 refused");

 Serial.out.clear();send("{\"N\":102,\"D1\":1,\"D2\":100}");
 CHECK(mode==0&&leftPWM==0&&replied("\"N\":211,\"OK\":0"),"old manual drive command N102 is refused (manual driving removed)");
 Serial.out.clear();send("{\"N\":101,\"D1\":6,\"D4\":10}");
 CHECK(mode==0&&replied("\"N\":211,\"OK\":0"),"out-of-range start offset refused");

 printf(fails?"LINK TESTS FAILED: %d\n":"ALL LINK TESTS PASS\n",fails);
 return fails?1:0;
}
