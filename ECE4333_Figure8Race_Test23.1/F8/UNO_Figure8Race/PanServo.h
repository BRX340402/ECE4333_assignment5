#pragma once
#include <Arduino.h>
#include "MapConfig.h"
// Camera pan servo on D10 (OC1B), driven by Timer1 directly: 50 Hz, 0.5 us steps. No Servo library (saves ~0.9 KB flash).
// Timer1 is free: the motor PWM pins D5 / D6 use Timer0. panDeg: + = look left of the car axis, 0 = straight ahead.
#define SERVO_PAN_PIN 10
int8_t panNow=127;uint32_t panMoved=0;
void panSet(int8_t deg){
 if(deg==panNow)return;
 panNow=deg;panMoved=millis();
 OCR1B=2944+PAN_DIR*deg*165/8;                     // 1472 us + 10.3 us/deg (the Servo library's 544-2400 us range), 2 ticks per us; |deg| <= 90
}
void panBegin(){
 pinMode(SERVO_PAN_PIN,OUTPUT);
 TCCR1A=_BV(COM1B1)|_BV(WGM11);TCCR1B=_BV(WGM13)|_BV(WGM12)|_BV(CS11);ICR1=39999; // fast PWM, TOP = ICR1: 20 ms
 panSet(0);
}
// ultrasonic (on the same bracket) counts only when it looks straight ahead and the servo has settled
bool panAhead(){return panNow==0&&uint32_t(millis()-panMoved)>FOLLOW_PAN_SETTLE_MS;}
