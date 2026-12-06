# LineForge Simulator

A 2D line-following simulator that runs the **same logic as the robot's firmware**, copied into JavaScript.

Use it to test routes, junctions, gaps, sharp turns and settings before going to the real track. Nothing to install: it runs in the browser.

## Start it

Open `simulator/index.html` in Chrome or Edge (double-click it).

- **Space** = Start / Stop, **R** = Reset.
- `index.html?autostart` starts the robot as soon as the page opens.

## What you can do

| Tab | What it's for |
|---|---|
| **Live** | What the robot is doing now (same text as the app), the 8 QTR values after processing, side IR, motor PWM, speed, lap time, off-track count, counters |
| **Drive** | PID as value ÷ divider (exactly like the app), base / max speed, trims, plus curve speed, acceleration and D filter under *Show advanced settings* |
| **Rules** | Sharp turn recovery, spin speed, line colour, uneven-floor options, when the line ends |
| **Route** | Route mode, turn delay, route steps (Left, Right, Straight, U-turn, Finish), and the junction rule (always left / always right when route mode is off) |
| **Robot** | Your robot's measurements: wheel distance, sensor position, motor top speed, motor lag, dead band, motor mismatch, sensor noise |
| **Track** | Built-in tracks or **a picture of any track** (PNG/JPG). Text and thin grid lines in the picture are removed automatically |
| **Log** | The robot's messages (junctions, turns, route steps, laps, off-track) |

Settings use the app's names, units and IDs, so a value that works here can be typed into the app directly. Settings are remembered in the browser.

**Trail colours:**
- green = PID
- orange = sharp-turn spin
- blue = route turn
- purple = crossing a junction
- yellow = line gone, driving straight

## Built-in tracks

- **LFR Main Track (practice):** measured from the organisers' PDF (about ±25 mm). It has a dashed top line (28 mm dashes, 44 mm gaps), a cross on the right side, a small loop that crosses itself, two hairpins, zig-zags and two 90° corners. Recommended set-up:
  - Line colour: White line
  - Line gone for: **500 ms** (the default 50 ms U-turns at the dashed line)
  - Relative black: Off
  - Junction rule: **Off**, Competition route: **Off** (every junction on this track is crossed straight)
- **University track (completed from part):** the organisers sent only part of it and said the rest is symmetrical. The left half is copied from their picture (about ±15 mm); the right half mirrors it around the START box. **Guessed:** the bends at the bottom and the sharp V where the two lobes meet in the middle. Black line on white. One run goes from START back to the same box. Set-up:
  - Line colour: **Black line**; When the line ends: **Stop** (it stops in the box; the time is shown as LAP)
  - 40/48 and faster: no extra rule needed (sharp-turn recovery takes the V)
  - Slower (20/25, 30/35): IR count rule **IR left, 2, Turn left** with turn delay **300 ms**, otherwise it stops at the V
- **RoboCust 2026 Robo Race (24 × 16 ft):** the track from the RoboCust 2026 v2 rule book (Figure 5), measured from the picture in the PDF (about ±10 mm). Black line on white, 7315 × 4877 mm. Two robots race at once, each in its own mirror-image lane. The simulator robot starts at the **left START**, heading west, and runs to the **FINISH** bar in the middle at the bottom (LAP = time to the finish). Set Line colour = **Black line**. In the simulator (Kp 60, Kd 1): 30/35 takes about 111 s, 40/48 about 78 s, 60/70 about 50 s and 80/90 (Kp 90, Kd 2) about 37 s, all with no off-track. 20/25 is too slow to finish within 150 s.
- **Floor track (from photo):** traced from a photo of the black-tape track on the tiled floor, which was taken at an angle. The perspective was corrected with an estimated camera model. The scale assumes 22 mm tape, which gives about 1.82 × 3.66 m (a 6 × 12 ft arena), so sizes are about ±5 %. **Guessed (hidden by glare in the photo):** how the line joins the two small loops at the far end. One open run from START (S, top of the long left line) to FINISH (F). Set-up:
  - Line colour: **Black line**; When the line ends: **Stop**
  - 30/35 (Kp 45): full run, about 68 s in the simulator
  - 40/48 to 60/70: reaches the far loops (27–41 s) but can keep circling the small round loop. Use the route or the IR count rule to leave it.
  - 70/80: goes off track at the sharp zig-zag
- **Capital Youth Expo 2026 sample map:** rebuilt from the organisers' picture. The positions are estimates (about ±30 mm), the gap is about 60 mm, and it's a white 30 mm line on black. Clockwise route: **Straight** at the cross, **Left** at the T.
- **Test piece:** a cross, a gap, a 90° corner and a T.
- **Practice oval:** for PID and speed tuning.

## How it works

- `js/firmware.js`: the firmware's control logic, with the same function names and integer maths. It covers the 5 ms control loop, calibration scaling, white-line inversion, smoothing, relative black, PID with the D filter and kick protection, curve speed, acceleration, the start kick, trims, the side IR filter, junction detection, sharp turn, dead end and the route engine.
- `js/world.js`: the robot model:
  - two wheels, with a motor dead band and response time;
  - 8 QTR sensors that each read a small spot of the floor, with noise;
  - 2 digital side IR modules;
  - off-track and lap timing.
- `js/tracks.js`: built-in tracks and picture loading.
- `js/settings.js`: settings with the app's IDs and scales.
- `js/app.js`: the page.

## Tests

```
node simulator/test/run_tests.js
```

The tests check that the copied settings table and constants still match `ESP32S3_LFR_BT_NVS_LineForge_v2.ino`. They also drive scenarios on the built-in tracks:
- laps on the oval;
- the U-turn at the gap with "line gone for" = 50 ms;
- a full route lap of the sample map: cross → Straight, T → Left, no off-track.

## Limits (read this)

- **It is a copy of the firmware logic, not the firmware itself.** If the `.ino` logic changes, `js/firmware.js` must be updated by hand. The test catches changed settings and constants, but not changed logic.
- **PID and speed values found here are a starting point only.** The real robot has wheel slip, battery voltage drop, real sensor height and real motor differences. Do the final tuning on the real track.
- The default robot measurements are guesses. Enter your own on the **Robot** tab.
- Not simulated: BLE, NVS, the calibration routine (the simulator assumes a good calibration), the BOOT button and the heartbeat.

## Findings so far

Found with the simulator; check these on the real robot:

1. **Line gone for = 50 ms is too short for the sample map's gap.** The robot does a U-turn at the 60 mm gap. 500 ms crosses it at base speed 20 %.
2. **Side IR on a white-line track: fixed in the firmware.** Before, the IR modules reported the black floor as "black" all the time, and once the robot spun the wrong way at a gap. Now the firmware flips the IR reading together with the QTR whenever it follows a white line, so "active" always means "this IR sees the line". Check on the real track that the IR modules switch cleanly on white (sensitivity knob). If they don't, set both side-IR options to Off in the app.
3. On the sample map, without route mode, the robot can go the wrong way at the T (into the short stub), then do a U-turn and lose time. **Route mode** with **Straight** (cross) and **Left** (T) drives the lap correctly.
