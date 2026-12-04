#pragma once
#include <stdint.h>
#include <avr/pgmspace.h>
// ===== Test14 (Assignment 4 race build), based on Test13: every tunable value is collected here =====
// UNO<->ESP32 serial link. Must equal UNO_LINK_BAUD in ESP32_Assignment2/Config.h.
// If communication fails, set both to 9600 and raise SAMPLE_MS to 150.
static const long LINK_BAUD = 19200;
static const int  FIRMWARE_UV = 60;        // N221 "UV"; the Figure-8 race ESP32 sketch / web page require 60

// Data logging
static const uint16_t SAMPLE_MS = 100;      // N230 sample period while driving (10 Hz)
static const uint16_t IDLE_SAMPLE_MS = 200; // N230 period while stopped (live gyro readout on the page)
static const uint16_t STATUS_MS = 1000;     // N221 (web page status) period
static const uint16_t SENSOR_MS = 2000;     // N210 (battery/ultrasonic) period

// Driving (values not set by the web page)
static const int  PIVOT_PWM = 100;          // in-place turn at corners/search
static const uint16_t CROSS_HOLD_MS = 400;  // hold heading this long across the 60-degree crossing
static const int  MAX_CORNER_DEG = 200;     // corner pivot limit before falling back to search
static const int  WIDE_SEARCH_DEG = 170;    // last-resort sweep amplitude
// Competitor robot ahead on the line (outside the moose window): the car stands behind it (never passes) when an echo
// straight ahead is within FOLLOW_GAP_CM for FOLLOW_N readings in a row AND the car has watched it come closer while
// driving (first seen within FOLLOW_SEE_CM, then at least FOLLOW_CLOSE_CM nearer, never faster than our own travel + 3 cm:
// a jump or a reading further away starts the watch again). Something that moves with the car (a wire hanging in front of the sensor) or a
// jumping reading never qualifies. Drives on after FOLLOW_N readings beyond FOLLOW_GO_CM (or no echo). Only on the
// straight (the echo must be before the next corner) and only while following the line. Nothing is recorded in the map.
// Something right in front (<= FOLLOW_NEAR_CM, e.g. a robot just after a corner pivot) also stops the car at once; if such
// a stand never sees the range change for FOLLOW_STUCK_MS, or the near rule fires 4 times within 20 s, it was not a robot
// (an echo that moves with the car): the car drives on and the near rule is off for the rest of the run.
static const uint8_t FOLLOW_GAP_CM = 25, FOLLOW_GO_CM = 35, FOLLOW_SEE_CM = 60, FOLLOW_CLOSE_CM = 5, FOLLOW_NEAR_CM = 12, FOLLOW_N = 2;
static const uint16_t FOLLOW_STUCK_MS = 10000, FOLLOW_TURN_MS = 5000; // lost from the beam while it was within
static const uint8_t FOLLOW_CORNER_CM = 45;  // FOLLOW_CORNER_CM of the corner (range to corner): it turns there, wait FOLLOW_TURN_MS more
static const uint8_t MOOSE_SEG = 5, MOOSE_WIN_CM = 75; // the moose: B-C, within this far after corner B (expected ~0.25 of B-C):
                                             // the only place the ultrasonic is used for avoidance (Overtake.h)
static const int  CREEP_BLOCK_CM = 15;      // search will not creep forward if an obstacle is this close
// Fixed-route map (LineFollower route*). Set false for a different track; corners then use the
// sensors only and the STOP-sign / traffic-light zones (they come from the map) are not available.
static const bool ROUTE_HINT = true;

// ===== Test14 race map (Course project Figure 8) =====
// Corner names: C = lower right, D = upper left, E = upper right, A = kink below O, B = lower left, O = intersection.
// Driving direction (arrows in the figure): C -> O -> D -> E -> O -> A -> B -> C.
// START S: on O-D, in front of the traffic light, START_FROM_O_CM after O, facing D (yaw = 0 there).
// Route segments (index = follower.seg):
//   0 S-D   1 D-E   2 E-O (STOP sign 1 before O)   3 O-A   4 A-B   5 B-C (obstacle)   6 C-O (STOP sign 2 before O)   7 O-S (traffic light)
// Heading of each straight in degrees (+ = left, unwrapped from the start heading). From the drawing:
// 60 deg crossing, O-D 1.7 m, E-O 1.2 m -> corner D turns right 136.6 deg, E right 103.4 deg, A left 30, B left 90, C left 120.
static const int16_t ROUTE_HEADING[8] PROGMEM = {0,-137,-240,-240,-210,-120,0,0};
// Measured centre-line lengths (cm). Index 0 and 7 are derived from O-D and the start offset.
static const int16_t ROUTE_LEN[8] PROGMEM     = {0,148,95,99,47,125,121,0}; // E-O / C-O: odometer cm from where the map
  // starts the segment (after the corner pivot) to O, runs 1-7 of 2026-12-02 (16:33 log): E-O 92-97, C-O 118-124
// E-O has a black STOP-line tape across the line ~22 cm before O (the red circle; seen in every lap of that log, 70-78 cm
// into E-O). A crossing pattern on E-O STOPBAND_MIN_CM..STOPBAND_MAX_CM before the expected O is that line, not O: the
// car stops right there (if it has not stopped yet) and the map puts O STOPLINE_TO_O_CM further on. C-O has no such tape.
static const uint8_t STOPLINE_SEG = 2, STOPLINE_TO_O_CM = 22, STOPBAND_MIN_CM = 8, STOPBAND_MAX_CM = 45, STOPBAND_SKIP_CM = 10;
static const int16_t ROUTE_OD_CM = 167;       // O to D
static const int16_t START_FROM_O_CM = 83;    // default start point: middle of O-D (web page can change it)
static const int16_t ROUTE_O_WINDOW_CM = 25;  // the crossing signature counts as O only this close to where the map expects O
// Overtaking side = OUTSIDE of the loop being driven (+1 left, -1 right). Upper loop (right turns D, E): left.
// Lower loop (left turns A, B, C): right. Never on the inside.
static inline int8_t routeOutside(uint8_t seg){return (seg>=3&&seg<=6)?-1:1;}

// Pose model. Measured on the real car (Test10 run 2): corner C to corner D = 3.2 m in 20 s
// at PWM 34-50 -> about 0.33 cm/s per PWM. The map still fine-tunes the scale from complete straights.
static const float TRACK_WIDTH_CM = 14.0f;
static const float LEFT_CM_S_PER_PWM = 0.33f, RIGHT_CM_S_PER_PWM = 0.33f;
// Line sensors: hysteresis around the black threshold (ADC counts). A sensor riding the tape
// edge reads in between (Test10 run 2: left sensor 550-730 on a 600 threshold) and must not flicker.
static const int  LINE_HYST = 40;

// Figure-8 race build. 1 = the line search may creep forward a step between sweeps (LineFollower.h).
#define ASSIGNMENT5_BUILD 0

// Camera pan servo (camera + ultrasonic on one bracket, D10). Servo 90 = straight ahead. The race build keeps it straight
// ahead; PAN_DIR only matters for the servo direction convention (PanServo.h).
static const int8_t PAN_DIR = 1;
static const uint16_t FOLLOW_PAN_SETTLE_MS = 350; // ultrasonic readings taken while the servo turns are ignored
