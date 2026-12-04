#pragma once
#include <stdint.h>
// Vision zone from the map position (reported to the ESP32 in N221 "Z" so it only looks for what matters here):
// Colour detection is ON only in these three map windows (the red circles of the 2026-12-02 run + the start):
//   1 traffic light : waiting for green (start or a red light), or the last LIGHT_ZONE_CM of O-S before S while the car
//                     can still stop (more than LIGHT_COMMIT_CM to S)
//   2 STOP sign     : on E-O (2) and C-O (6) only the last STOP_ZONE_CM before the map stop line + the line itself to O,
//                     until that STOP is done
//   0 none          : everywhere else (no colour detection, nothing recorded)
static const uint8_t LIGHT_COMMIT_CM=20,LIGHT_ZONE_CM=60,STOP_ZONE_CM=40;
static inline uint8_t routeFeature(uint8_t seg,bool stopDone,bool waitingGreen,float toEnd,uint8_t lineCm){
 if(waitingGreen||(seg==7&&toEnd>=LIGHT_COMMIT_CM&&toEnd<=LIGHT_ZONE_CM))return 1;
 return ((seg==2||seg==6)&&!stopDone&&toEnd<=lineCm+STOP_ZONE_CM)?2:0;
}
