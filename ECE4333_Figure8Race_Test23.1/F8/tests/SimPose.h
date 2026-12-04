#pragma once
#include <Arduino.h>
// Pose for race_sim.cpp: the gyro reads the simulated car's true yaw (plus an optional bias drift), the distance comes
// from the same wheel-command model as PoseEstimate.h (PWM x 0.33 cm/s), so odometry errors appear exactly as on the car
// when the real speed differs from the model (sim factor f).
extern float simYawDeg,simRateDeg,simGyroDriftDps;
struct PoseEstimate{
 float x=0,y=0,heading=0,yawRate=0,yawDegrees=0,dist=0,gyroSign=1;
 bool calibrating=false,calDone=false,gyro=true;uint8_t imuType=1;
 float yaw0=0,drift=0;uint32_t last=0;
 void begin(){}
 void zero(uint32_t now){x=y=heading=dist=0;yaw0=simYawDeg;drift=0;yawDegrees=0;last=now;}
 void startRecal(uint32_t){calibrating=true;}
 void step(int l,int r,uint32_t now,bool){
  float dt=(now-last)*0.001f;if(dt<=0)return;last=now;
  drift+=simGyroDriftDps*dt;
  yawRate=simRateDeg+simGyroDriftDps;yawDegrees=simYawDeg-yaw0+drift;
  float v=(l*0.33f+r*0.33f)*0.5f,h=yawDegrees*PI/180;dist+=v*dt;x+=v*cosf(h)*dt;y+=v*sinf(h)*dt;heading=h;
 }
};
