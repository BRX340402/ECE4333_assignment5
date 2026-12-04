# ECE4333 – Figure-8 Race package (UNO UV = 60)

Built from Test22. Use this package on the figure-8 race day. The drag race is a separate package (`Drag/`, UNO UV = 70); the two UNO sketches cannot be mixed, and each ESP32 sketch refuses to start a UNO with the wrong UV.

| Folder | Upload to |
|---|---|
| `UNO_Figure8Race/` | Arduino UNO (board "Arduino Uno"). 30,266 bytes (94 %), RAM 529 bytes free |
| `ESP32_Figure8Race/` | M5Stack Wide ESP32-CAM: "ESP32 Dev Module" (or the esp32 board used before), **PSRAM enabled**, partition **Huge APP**. Needs the `Stop_Sign_Detection_inferencing` library, as in Test22 |
| `tests/` | PC tests (g++): `bash tests/run_all.sh`; page tests: `python3 tests/web/f8_page_test.py ESP32_Figure8Race/TrafficPage.h` (Playwright) |
| `tools/build_ui.py` | Run after editing `TrafficPage.h` (regenerates `TrafficPageGzip.h`) |

Wi-Fi: `ECE4333_A2_V2` / `12345678`, page `http://192.168.4.1`.

## Race requirements → what the code does

| Requirement | Implementation |
|---|---|
| Start on green, 100 % penalty for a red-light violation | The car waits at S (`WAIT_GREEN`) until the green card is shown: the ESP32 counts green only for a **card-sized** blob (about 20-40 cm from the camera: range ≤ 45 cm with a green calibration, otherwise ≥ 12 % of the image width, and ≥ 30 % of its box filled), and the UNO needs **3 such frames in a row** without red. Small green things further away in the room no longer start the car. On O-S a red light needs **2 frames in a row** to stop the car. |
| STOP at both signs ≥ 3 s | **Exactly the Test22 rule** (it completed the laps): a sign seen slows the car; a sign right in front (one frame, within **8 cm** of the map stop line; Test22: 25) or the **map stop line** (20 cm before O, localization: segment progress, odometer, crossing snap at O) stops it for 3.0 s. **On E-O the black STOP-line tape** (~22 cm before O) stops the car right on it. If the car reaches O on a STOP segment without having stopped, it stops there. |
| CV landmarks for localization / mapping, EKF bonus | ESP32 track EKF (`Localizer.h`: progress + odometer scale) and EKF-SLAM (`Slam.h`). The EKF-SLAM map gets a **STOP landmark at every STOP hold** (where the car stands: the stop line, the red circles) and an **obstacle landmark at every moose detour** (ultrasonic range straight ahead when the detour starts). The EKF runs and is logged on the ESP32; it is not fed back into the car (N218 removed for flash room). |
| Fuzzy colour must not disturb the run | Colour detection is **on only where the map expects it**: zone 1 = traffic light (waiting at S, and O-S 20-60 cm before S); zone 2 = STOP approach (E-O and C-O, from 40 cm before the stop line until that stop is done). Everywhere else the ESP32 does not look for colours, so nothing is recorded there. A sign stops the car only within 25 cm of the map stop line. Red is ignored everywhere else. The red light needs two frames in a row. A "red" with no light visible for 5 s (mid-race) is treated as a misread. Simulated with 8 % random red frames: no effect on the run. |
| Logs: position, heading, speed, timing, landmarks, mapped track | N230 at 10 Hz, N240/241 localizer, N250–253 SLAM. The page shows the map, lap times and state transitions, with CSV export. |
| Moose detour speed | Page option "Moose detour speed" (motor PWM 100-255, default 160) for going out and passing; the way back stays at 90. Tested at 160 / 200 / 255: no contact in any case; faster ends a little further on (worst error mix: back on the line ~97 cm (200) / ~100 cm (255) past the moose's face, corner C is ~100 cm past it). |
| Moose (30 % penalty), overtake with Bug on the OUTSIDE, no collision | **The moose is the only obstacle, on B-C about 0.25 of its length after corner B** (the blue circle; 10-13 cm long, 5-7 cm beyond the line). The ultrasonic is used for avoidance **only in that window** (first 75 cm of B-C). Ultrasonic, hard-coded, full-speed detour on the outside (below). |
| Competitor robot | **Followed, never passed, never mapped.** On the straights (outside the moose window) the car stands behind a robot and drives on when it has moved away (≥ 35 cm or gone). It stands only for something it has **seen come closer while driving** (first seen within 60 cm, then ≥ 5 cm nearer, never faster than its own travel), or something right in front (≤ 12 cm, e.g. just after a corner). A robot that disappears while it was at a corner (turning there) gets 5 s more. Nothing of this is recorded in any map (state 8 only appears in the state-time list). On the moose detour's way back the car stands if something is within 15 cm in front. |
| Off track > 3 s | Line follower plus map. The search never accepts the line we came in on backwards. |
| 3 laps, then stop at S | Laps setting (D14), default 3. |

## Web page (figure-8 build)
* The race options are always shown: **Wait for the green light at the start** (ticked), laps, stop line. In Test22 they only appeared after the car reported the race build.
* Obstacle avoidance has only an ON/OFF box. The detour is built into the car (no distances to type in).
* The "localizer feedback" tick-box is gone (see the CV landmarks row).
* Start options are rounded and kept inside the ESP32 ranges before they are sent (start 20-150, STOP-sign speed 20-100 %, stop line 0-60, laps 0-9; an empty box gets its default), so "Bad value for slow / laps" can no longer happen. The box shows the value actually sent.
* The CSV column for event bit 7 is now `ev_bit7_unused` (it was `ev_estop`; there is no E-stop).

## The moose: ultrasonic detour (`Overtake.h`)
Race spec: centre ~31 cm after B (0.25 of B-C), 10-13 cm long, reaching 5-7 cm beyond the line on the outside (right of B-C). Right after the corner B pivot its face is only ~13-20 cm in front of the sensor.
1. **Servo straight ahead** (camera + ultrasonic) while following the line. In the window, an echo within 45 cm stops the car for one reading (100 ms); a second echo in a row = the moose, range r0. As soon as the pivot at the end of A-B points along B-C (gyro), the map is on B-C, so the window is already open right after the corner.
2. **Out at full speed (PWM 160) on the outside.** Seen 35 cm or more away: a tight arc to **30°** off the road. Closer (the usual case after the pivot): 30° would clip it, so the car turns on the spot, 2° steeper per cm closer (13 cm → ~64°), and the servo already turns to the moose during that pivot (it needs ~350 ms to settle).
3. **Servo 90° towards the moose** while driving out and passing. Every echo is a point of the moose; the furthest one along B-C is its end. When the car is beside it (two steady echoes, car within 30° of the road), the echo gives the **true distance from the moose**: the car's lateral offset is corrected from it (odometer and heading errors no longer add up) and the car holds 22 cm beside the line.
4. **Back at 30°, slower (PWM 90)**, servo straight ahead again, as soon as the moose is no longer detected (2 readings) and the car is far enough past its end that the way back clears it (the further out, the earlier). If the measured offset is clearly more than planned (> 26 cm), or 30° would end within 35 cm of corner C, it comes back at 45° instead, so it cannot run past the end of B-C. The return ends when a line sensor sees the tape; a tight arc puts the car back along B-C and the line follower carries on (the detour's sideways distance is not counted as track progress).

2-D test (`overtake_test`, 432 cases: moose face 12-30 cm after the pivot or seen at 45 cm while driving, 10-13 cm long, 5-7 cm out, both sides, ±10 % speed / odometer error, road heading estimate ±5°): no contact, ≥ 2 cm clear (≥ 1.3 cm in the worst approach mix), back on the line at most 94 cm past the moose's face (C is ~100 cm past it; median 65). Simulated race: moose at 27-45 cm after B all pass. **Limit:** a moose whose face is closer than ~20 cm to the centre of corner B (centre < ~27 cm) is too close to pass without touching.

## No E-stop
Nothing in the car stops it on its own except the race rules (STOP signs, red light, laps done) the one-reading stand when the moose is first seen, and standing behind a robot ahead (above). The old forward collision guard (12 cm, 6 s) is removed, as in Test22. **STOP CAR on the page** still stops the car at any time.
* The Assignment 5 target-following / coloured-cone section is gone.

## Corners
The car pivots on the spot at every corner, as in Test22: the follower stops driving forward, turns until the next line is found, then drives on. That short stop is normal. Chairs, posts or walls near the corners are ignored (the ultrasonic only matters in the moose window).

## Calibrate before the race
1. **Servo direction:** during the moose detour the camera must turn TOWARDS the moose (to the left on B-C when the car passes on the right). If it turns the other way, flip `PAN_DIR` in `MapConfig.h`.
2. **Green card:** hold it 20-40 cm in front of the camera; the Camera tab shows `green_seen`. For a better range check, calibrate green with the card at a known distance.
3. **Gyro sign GS** (Setup tab): a left turn must increase the heading. The race build **no longer flips the sign by itself**. A wrong GS shows as fault 10 (YAW_WRONG) at the first corner.
4. Line sensors BL/BH on the real tape. Cruise PWM.
5. Camera: red RPL (traffic light), STOP width WST/SDC.
6. One practice lap. Check on the page that the STOP holds happen before O and that laps count. Then put the moose ~31 cm after B on B-C and watch the detour (one short stand, out on the right, camera on the moose, back at 30° without running past the line).

## Race-day checklist
Battery ≥ 7.6 V (LED green) · car still during power-on (gyro bias) · "Zero gyro" at S · UNO UV 60 shown · colour detection ON · start options: wait for green, 3 laps, avoidance ON, side = outside · STOP CAR between heats.

## Test results (this package)
* `overtake_test`: all pass: the moose detour (432 cases above); geometry (seen at 43 cm: out 30°, 23 cm beside, back 30°; seen at 13 cm after the pivot: out 62°, back 30°); trigger logic (outside the window nothing happens, a single echo stands one reading, avoidance OFF).
* `link_test`: all pass, including green: two green frames then one without → still waiting; three in a row → drives off.
* Page test (headless Chromium): green-start box visible, no detour inputs, Start post, no JavaScript errors. ESP32 sketch compiles.
* `race_sim` (the real sketch on a simulated figure 8): base case; moose + red light with speed factors 0.9 / 1.0 / 1.1 and gyro drift; STOP signs invisible; 8 % fuzzy colour frames; room objects near the corners: all pass. The simulated tape is the drawing (E-O 118, C-O ~150 cm), so the simulator uses the drawing lengths in its map; the race map has the lengths measured on the real track (below).
* Competitor robots (4-12 cm/s, they stop at the STOP lines and go round the moose): no contact on the track in any case.
* Wire hanging in front of the ultrasonic (echoes at 50 / 30 / 20 / 10 cm on 30-100 % of the pings): the car never stands for it (a 10 cm one: one stand of ~10 s, then it is recognised and ignored), STOP and moose still right.
* **Known limits:** a robot going round the moose at the same moment as our detour (both on the outside of B-C): contacts in the simulator, and once the car lost the line after it. A robot that stops for good in front of the car keeps it waiting (STOP CAR on the page). **Fix the wire in front of the ultrasonic** (tape it behind the sensor): an echo that moves with the car can hide a real robot, and one closer than the moose (≤ 45 cm) in the moose window starts the detour early.

## Map changes from the 2026-12-02 run (CSV)
* **STOP position:** the map had E-O 118 and C-O 150 cm (drawing). Measured in all 7 runs of the 16:33 log, from where the map starts the segment (after the corner pivot) to O: **E-O 92-97, C-O 118-124** odometer cm. Now E-O 95, C-O 121, so the map stop line (20 cm) is at the red circles, and the crossing is accepted as O only within 25 cm of where the map expects it.
* **E-O has a black STOP-line tape** ~22 cm before O (every lap of that log shows it, 70-78 cm into E-O). It used to be ignored (too early for O). Now a crossing pattern 8-45 cm before the expected O on E-O is the stop line: the car stops on it (if it has not stopped yet), and the map puts O 22 cm further on. The ESP32 localizer no longer takes it (or the corner patterns) for O: a crossing counts as O only when the UNO's map has just moved past O.
* **The camera** can stop the car at most 8 cm before the map stop line (was 25), so a big sign seen early no longer stops it short of the circle.
* **STOP signs on the map:** every STOP hold puts the sign at the stop line of its approach (E-O or C-O, the red circle). The camera no longer adds STOP landmarks of its own (their range from the sign width scattered them). The run 7 picture came from the **old ESP32 / page** (it still has the brown dashed line, removed on 2026-12-02): upload `ESP32_Figure8Race` too.
* **Bug fixed:** a STOP hold made at O itself (fallback, lap 1 of run 7 on C-O after the moose detour ended near corner C) ended as "done" on O-S, and the red light there would have been ignored. The light now stops the car in that case too.
* **Obstacle markers everywhere:** they came from the old "wait behind" events (the ultrasonic saw ~50 cm on many straights, most likely the hanging wire). Gone: only the moose detour is mapped; standing behind a robot is never mapped, and an echo that does not come closer as the car drives (a wire) never makes it stand.
* **Page:** the brown dashed "predicted (wheel model)" line and the feature-based map (gyro + kinematics) section are removed (they showed nothing the EKF map does not); the EKF map shows STOP signs and the moose.

## Compared with Test22
Same: line follower and corners (except: the gyro sign is no longer flipped automatically — a wrong GS shows as fault 10), map, STOP-sign rule (3.0 s, map stop line 20 cm; camera window 8 cm instead of 25, plus the E-O stop-line tape), lap counting, N230 log format, Wi-Fi / page. Different (on purpose): green-start / red-light rules, the moose detour (ultrasonic, only on B-C), robots followed only (stand behind, never mapped), no collision guard, measured E-O / C-O lengths, detour geometry fixed (no page inputs), UV 60. The folders have new names (`UNO_Figure8Race`, `ESP32_Figure8Race`), so they do not clash with the Test22 sketches in the Arduino sketchbook.
