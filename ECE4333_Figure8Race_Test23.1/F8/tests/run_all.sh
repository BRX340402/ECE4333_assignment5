#!/bin/bash
# Host tests for the Figure-8 race UNO firmware (run on a PC with g++):
#   overtake_test  no-scan obstacle avoidance, 2-D simulation: legs / turns = web values, page clearance check, +-15 % speed error
#   link_test      ESP32 -> UNO commands end to end through the real sketch (stubs for the hardware)
#   race_sim       the real sketch driving a simulated car on the figure-8 tape (line sensors, gyro, ultrasonic, camera frames)
set -e
cd "$(dirname "$0")"
OUT=$(mktemp -d)
g++ -std=c++11 -O2 -I ../UNO_Figure8Race overtake_test.cpp -o $OUT/ovt && $OUT/ovt | tail -1
# link test: the sketch with the gyro / LED drivers swapped for stubs
mkdir -p $OUT/uno && cp ../UNO_Figure8Race/* $OUT/uno/
sed -i 's/#include "PoseEstimate.h"/#include "PoseStub.h"/; s/#include "KeyIrLed.h"/#include "KeyStub.h"/' $OUT/uno/UNO_Figure8Race.ino
g++ -std=gnu++11 -O1 -w -I . -I stubs -I $OUT/uno link_test.cpp -o $OUT/link && $OUT/link
# race simulation: the sketch with the gyro / odometry from the simulated car
mkdir -p $OUT/sim && cp ../UNO_Figure8Race/* $OUT/sim/
sed -i 's/#include "PoseEstimate.h"/#include "SimPose.h"/; s/#include "KeyIrLed.h"/#include "KeyStub.h"/' $OUT/sim/UNO_Figure8Race.ino
# the simulated tape is the drawing (E-O 118, C-O ~150 cm); the race map has the lengths measured on the real track
# (E-O 95, C-O 121, odometer from the segment start): the simulated car gets a map that matches its own tape
sed -i 's/ROUTE_LEN\[8\] PROGMEM     = {0,148,95,99,47,125,121,0}/ROUTE_LEN[8] PROGMEM     = {0,148,118,99,47,125,150,0}/' $OUT/sim/MapConfig.h
grep -q '{0,148,118,99,47,125,150,0}' $OUT/sim/MapConfig.h || echo "race_sim: drawing lengths not applied"
g++ -std=gnu++11 -O2 -w -I . -I stubs -I $OUT/sim race_sim.cpp -o $OUT/race && $OUT/race
rm -rf $OUT
