#pragma once
#include <stdint.h>
// Figure-8 race traffic rules: STOP signs and the traffic light. Pure logic, no Arduino calls.
//
// Vision zones (the sketch computes them from the map, RoutePolicy.h, and reports them to the ESP32 in N221 "Z"):
//   zone 1 TRAFFIC LIGHT : segment O-S (driving towards the light) and the start while waiting for green
//   zone 2 STOP SIGN     : segments E-O and C-O (each has a STOP sign before O) until that stop is done
//   zone 0               : everywhere else - red is ignored
//
// Traffic light (zone 1). The ESP32 sends N204 R = 1 for a red light (red region >= RPL pixels), G = 1 for green:
//   GO / SLOW  -> WAIT_GREEN : red light in 2 frames in a row (a single misread frame is ignored)
//   WAIT_GREEN -> GO         : GREEN_FRAMES (3) frames IN A ROW with green and no red. The ESP32 reports green only for a
//                              green card / light at about 20-40 cm (big enough in the image), not a small green thing far away
//   WAIT_GREEN -> GO         : (not at the start) no light at all, neither red nor green, for LIGHT_LOST_MS: the 'red' was a
//                              misread colour, not the light; a real red light in view keeps the car waiting
//   The race start uses WAIT_GREEN too: the car stands at S until the light is green (no timeout there).
// STOP sign (zone 2). N204 R = 1 sign seen (slow down), R = 2 sign right in front (stop):
// The STOP-sign rule is EXACTLY the Test22 one (it completed the laps):
//   GO   -> SLOW : the sign is seen: drive at slowPct % of the speed
//   GO/SLOW -> HOLD : the sign is right in front (one frame, within STOP_WIN cm of the map stop line), or the map stop
//                     line is reached, or (sketch) the car reaches O without having stopped
// Colour cues are only used where the map expects them (zones above), so red objects elsewhere on the track can neither
// stop nor slow the car.
//   HOLD : stand still for STOP_HOLD_MS (3 s), then DONE. req (N221 ID) counts the holds:
//          the ESP32 runs its STOP-sign AI check on each new one (logged there only, it never shortens the hold).
//   DONE : this stop is finished; red is ignored until the car leaves the segment.
struct RaceRules{
 enum State:uint8_t{GO=0,SLOW=1,HOLD=2,DONE=3,WAIT_GREEN=4};
 static const uint32_t STOP_HOLD_MS=3000;  // hold time after the stop starts (Test22)
 static const uint8_t STOP_WIN=8;          // a big sign only stops the car within this distance of the map stop line
                                           // (Test22: 25; 2026-12-02: the stop must be AT the stop line, the red circle)
 static const uint8_t GREEN_FRAMES=3;
 static const uint16_t LIGHT_LOST_MS=5000; // waiting for green with no light in view this long: go on (not at the start)
 State st=GO;uint8_t zone=0,segSeen=255,greens=0,hits=0;bool enabled=true,changed=false,seqSeen=false;
 uint32_t at=0,lightAt=0;bool atStart=false;uint16_t req=0,seq=0;uint8_t stops=0,reds=0;
 float toO=999;uint8_t lineCm=0; // map position (cm before O) and map stop line, set every step
 void reset(){st=GO;atStart=false;seqSeen=false;segSeen=255;greens=0;changed=true;}
 void enter(State s,uint32_t now){st=s;at=lightAt=now;greens=hits=0;changed=true;if(s!=WAIT_GREEN)atStart=false;}
 bool stopped()const{return st==HOLD||st==WAIT_GREEN;}
 bool slow()const{return st==SLOW;}
 bool waitingGreen()const{return st==WAIT_GREEN;}
 // TS code for the ESP32 and the page: 2 track, 3 slowing for a STOP sign, 4 STOP hold, 5 waiting for green
 uint8_t ts()const{return st==HOLD?4:(st==SLOW?3:(st==WAIT_GREEN?5:2));}
 // the follower moved to another segment: a pending approach or a finished stop belongs to the old segment
 void segment(uint8_t s){if(s!=segSeen){segSeen=s;if(st==DONE||st==SLOW){st=GO;changed=true;}}}
 void setZone(uint8_t z){if(z!=zone){zone=z;changed=true;}}
 void hold(uint32_t now){enter(HOLD,now);req++;if(stops<255)stops++;}
 void waitGreen(uint32_t now){enter(WAIT_GREEN,now);if(reds<255)reds++;}
 // N204 colour frame. level: zone 1 -> 1 = red light; zone 2 -> 1 = STOP sign seen, 2 = right in front.
 // green: green light seen (zone 1). allow = line follower on a straight (not pivoting at a corner).
 void colour(uint16_t s,bool valid,uint8_t level,bool green,bool allow,uint32_t now){
  if(seqSeen&&s==seq)return;seq=s;seqSeen=true;
  if(!valid||!enabled)return;
  if(st==WAIT_GREEN){                      // any zone: only green without red releases the car
   if(level||green)lightAt=now;
   if(green&&!level){if(++greens>=GREEN_FRAMES)enter(GO,now);}  // green frames IN A ROW (any other frame starts the count again)
   else{greens=0;if(!atStart&&uint32_t(now-lightAt)>=LIGHT_LOST_MS)enter(GO,now);}
   return;
  }
  if(!allow)return;
  // (DONE too: a STOP hold made at O itself, when the map had already moved to O-S, ends as DONE on O-S - the red light
  // must still stop the car there)
  if(zone==1){if(!level)hits=0;else if(++hits>=2&&(st==GO||st==SLOW||st==DONE))waitGreen(now);return;}
  if(zone!=2)return;
  if(st==GO||st==SLOW){
   if(level>=2&&(!lineCm||toO<=lineCm+STOP_WIN))hold(now);   // Test22
   else if(level&&st==GO){st=SLOW;changed=true;}
  }
 }
 // map fallback: never pass the stop line of a STOP-sign approach without stopping
 void stopLine(float o,uint8_t l,uint32_t now){toO=o;lineCm=l;if(enabled&&l&&zone==2&&(st==GO||st==SLOW)&&o<=l)hold(now);}
 // called every step; the hold ends after STOP_HOLD_MS
 void tick(uint32_t now){
  if(st==HOLD&&uint32_t(now-at)>=STOP_HOLD_MS)enter(DONE,now);
 }
};
