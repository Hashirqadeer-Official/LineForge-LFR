# LineForge LFR — ESP32-S3 / BLE / QTR-8A

Native Android (Java, no third-party libraries) controller plus ESP32-S3 firmware for a line-following robot with a QTR-8A analog sensor array, two side IR sensors and a TB6612FNG motor driver.

The phone talks to the ESP32-S3's **built-in Bluetooth Low Energy** using the Nordic UART Service. No HC-05/HC-06 module and no internet connection are needed.

## Features

- **BLE connection:** scan, connect and automatic reconnect to `ESP32-S3 Line Follower`.
- **Live sensors:** the 8 QTR bars, line position (0 left · 3500 centre · 7000 right) and motor power, about 8 times per second.
- **PID and speed:** live PID tuning, base and max speed, all saved on the robot (NVS).
- **Speed on curves (off by default):** the PID cruising speed drops smoothly as the line moves off-centre, down to a set % of base speed, and returns on straights.
- **D filter (off by default):** Off / Light / Medium smoothing of the derivative part only. Independently of it, the derivative restarts without a kick when the line is lost or found again.
- **Acceleration (off by default):** after START, a sharp turn or a route turn, the cruising speed starts at 50 % and reaches full base speed in the set time. Steering, turns and STOP are never slowed. With speed on curves, the lower of the two limits is used.
- **Wheel balance:** a separate left and right motor trim, plus a 2-second "drive straight" test.
- **Calibration:** manual, auto spin or auto wiggle. The saved calibration is reused at power-on, and the previous one is kept if a new calibration fails.
- **Sensors in use:** switch off a broken QTR sensor; it is then ignored everywhere.
- **Uneven floor:** relative black (stretches each reading from lightest to darkest) and smoothing, so the line stays visible when the sensor height changes.
- **Sharp turn recovery:** uses the QTR edge, optionally helped by the side IR sensors. The spin always ends with the QTR.
- **Junction detection:** T, left T, right T, cross, corners and boxes, with optional IR confirmation and look-ahead. Each type has its own counter in the app.
- **Competition route:** programmable steps (left, right, straight, U-turn, finish), used only at junctions. With the side-IR option on, a side path must also be seen by that side's IR, so curves never use a step. Corners and curves are followed automatically.
- **Junction rule (route off, off by default):** always left or always right at every junction (falls back to straight, then the other side). 90° corners are left to PID / sharp-turn recovery. Useful when a track always turns the same way.
- **IR count rule (route off, off by default):** one turn at one place on the map: when the chosen side IR (left or right) reaches its Nth detection since START, turn left, turn right or U-turn there. Read the IR counter at that junction in a test run first.
- **Turning (Rules tab, top):** the spin speed and turn delay are shared by every rule that turns, so they are no longer inside one rule. Each rule's details are shown only while it is ON.
- **When the line ends:** U-turn (default), stop, next route step, or off.
- **White line on black floor:** normal, auto-detect or always inverted. The side IR sensors follow the same setting, so with a white line they report "line" over the white tape.
- **Live rule status:** what the robot is doing now and why, also written to the Log.
- **Plan B without a phone:** BOOT press 1 = manual calibration, press 2 = start, press 3 = stop.

## Build and install

**App (APK).** GitHub Actions (`.github/workflows/build-apk.yml`) runs the protocol test, builds the APK and publishes it with the firmware as a GitHub Release:
- A push to `main` that changes the app (`app/`, `tests/`, the Gradle files or this workflow) creates a preview Release `build-N`, where N is the next number. A push that only changes the firmware, the simulator or the docs builds nothing: flash the new `.ino` from the Arduino IDE (the app doesn't need reinstalling). The workflow can also be started by hand (Actions → Run workflow).
- A tag like `v1.2.0` creates a versioned Release.

Download the APK from **Releases**. The workflow builds debug-signed APKs, so Android may refuse to update over an older install. If so, uninstall the old app first; the robot's saved settings are not affected.

**Firmware.** Flash `ESP32S3_LFR_BT_NVS_LineForge_v2/ESP32S3_LFR_BT_NVS_LineForge_v2.ino` with Arduino-ESP32 core 3.x:
- Board: **ESP32S3 Dev Module**
- **USB CDC On Boot: Enabled**
- Serial monitor: 115200 baud over USB

**First run:**
1. Switch the robot on, open the app and tap **Scan**. You don't need to pair in Android settings first.
2. Calibrate on the **Calibrate** tab.
3. With the wheels lifted, test **START** and **STOP**.
4. On the **Drive** tab, use **Drive straight 2 s** to balance the wheels.

## Plan B: running without the phone

1. **Press 1, calibrate:** press and release **BOOT**. The LED turns white. Hold the sensors still over WHITE for 2 s, then slide the robot by hand across the black line for 5 s so every sensor crosses it.
2. The LED turns **green** (calibrated) or **red** (failed; press BOOT to try again). A failed BOOT calibration never runs.
3. **Press 2, start:** put the robot on the line and press BOOT again. After 1 s it follows the line using the PID, speed and rules saved on the robot from the app.
4. **Press 3, stop:** press BOOT at any time to stop (also during the calibration or the 1 s wait). After a stop, the next press calibrates again.

The stop acts on the first contact; button bounce is filtered, so one press is always exactly one action.

- **No app needed:** a BOOT run doesn't require the app's heartbeat. If the app is connected, its STOP, START or calibrate cancels a waiting BOOT start (then press 1 calibrates again).
- **If calibration fails:** the LED turns red and the robot doesn't start. ("Keep previous calibration" applies only to calibrations started from the app.)
- **Don't hold BOOT** while switching on or pressing RESET; that enters upload mode.

## Hardware and pins

| Part | GPIO |
|---|---|
| Left motor (TB6612 A): AIN1, AIN2, PWMA | 42, 41, 21 |
| Right motor (TB6612 B): BIN1, BIN2, PWMB | 40, 39, 47 |
| QTR-8A S1…S8 (analog) | 7, 15, 16, 17, 18, 8, 9, 10 |
| Side IR left / right (digital, HIGH = black) | 14 / 4 |
| RGB status LED | 48 (use 38 on DevKitC-1 v1.1) |
| BOOT button | 0 |
| OLED SSD1306 128×64 I²C (optional, shows "Team: Letsse" with a slow animation, plus base/max speed and Kp/Kd at the bottom right, mounted rotated 180°): SCL, SDA | 1, 2 |

**Mirrored mounting (handled in software).** On this robot the QTR array is mounted mirrored and the motor channels are swapped. The settings `P_SENSOR_FLIP` and `P_MOTOR_SWAP` (both on by default) correct this, so in the app **S1 = the robot's left** and "left motor" = the left wheel.

**Motor limits.** For line following the cruising speed is base × min(curve factor, ramp factor), so never above base. The PID correction is added and each wheel is clamped to max speed, then the wheel trim scales each wheel. A trim **above 100 %** can therefore push that wheel past max speed, so keep trims ≤ 100 % (lower the faster wheel) if max speed must be a hard limit. The sharp-turn spin speed is its own setting and is not limited by max speed.

**Electrical checklist:**
- Power the QTR-8A at 3.3 V so its outputs never exceed the ESP32-S3's input range.
- Hold TB6612FNG `STBY` HIGH and use a common ground for everything.
- If the app warns about a **brownout restart**, the battery voltage dropped when the motors started. Charge the battery, add a large capacitor, or power the ESP32 separately.

**RGB LED colours:**

| Colour | Meaning |
|---|---|
| Green | Calibrated |
| Orange | Not calibrated yet |
| White | Calibrating |
| Red | Calibration failed |

## BLE protocol

- **Nordic UART Service:** `6E400001-B5A3-F393-E0A9-E50E24DCCA9E`
  - RX `6E400002-…`: the phone writes commands here.
  - TX `6E400003-…`: the robot notifies replies here.
- **Commands** from the phone are always **2 binary bytes**: `[command, value]`.

| Cmd | Value | Meaning |
|---|---|---|
| 1 / 2 | 0–255 / 0–4 | Kp numerator / decimal divider |
| 3 / 4 | 0–255 / 0–4 | Ki numerator / decimal divider |
| 5 / 6 | 0–255 / 0–4 | Kd numerator / decimal divider |
| 7 | 0 / 1 / 2 | STOP / START / START that keeps running with the app in the background (no heartbeat needed; a lost BLE link still stops it; older firmware rejects 2) |
| 8 | 1 / 2 / 3 | Calibrate: manual / auto spin / auto wiggle |
| 9 | 0 | Status request |
| 10 | 1 | Heartbeat (every 600 ms while running; robot stops after 2.5 s without one) |
| 11 | 0 / 1 | Telemetry off / on (4 s lease, refreshed by the app) |
| 12 | 0 | Read saved calibration |
| 13 / 14 | 0–100 | Base / max speed % |
| 15 / 16 | 1–10 s / 10–100 % | Auto-calibration time / speed |
| 17 | bits | Rules: bit 0 sharp turn, bit 1 keep previous calibration, bit 2 route mode |
| 18 | 10–100 | Spin speed % (every turn in place: sharp turn, U-turn, route, junction and IR count rules) |
| 19 | 0 | Load the calibration saved in NVS |
| 20 / 21 | n / step | Route upload: length, then each step (`action << 4`): 1 left, 2 right, 3 straight, 4 U-turn, 7 finish (5 and 6, the old wait steps, were removed and now finish) |
| 22 | value | Turn delay, value × 10 ms |
| 23 / 24 | id / value | Select a setting / set it (settings table in the firmware, ids 1–44; 28 = junction rule (0 off, 1 always left, 2 always right), 38 = speed on curves, 39 = curve speed %, 40 = D filter, 41 = acceleration × 100 ms, 42–44 = IR count rule: side (0 off, 1 IR left, 2 IR right), detection number, action (1 left, 2 right, 3 U-turn)). The app only writes ids the robot reported in frame 0x54 |
| 26 | 0 | Send all settings (frame 0x54) |
| 27 | 0 | Reset counters |
| 28 | 1–10 | Wheel-balance test: drive straight for N seconds |

**Single-byte replies:**

| Byte | Meaning |
|---|---|
| `0x06` / `0x15` | ACK / NAK |
| `0xC1` / `0xC0` | Calibration OK / failed |
| `0xC2` | Saved calibration loaded |
| `0xD1` | Heartbeat timeout stop |
| `0xE1` | Route finished |
| `0xE0` | Route turn failed |
| `0xE2` | Line ended: stopped |

The legacy 9-byte `0xD0` status reply is still sent when telemetry is off.

**Framed replies.** Format: `A5 5A TYPE LEN SEQ PAYLOAD CRC8`. The CRC8 uses polynomial `0x07`, initial value 0, and covers TYPE through PAYLOAD.

| Type | Payload |
|---|---|
| `0x51` status (14 B) | Six PID fields; flags; reset reason (9 = brownout); base %; max %; rule flags; spin %; route length; turn delay / 10 |
| `0x52` sensors (16 B) | S1–S8 (0 white…255 black); position u16 LE (`0xFFFF` = lost); flags; L% and R% (int8); route index; route length; route state |
| `0x53` calibration (32 B) | White and black u16 LE for each sensor |
| `0x54` settings | One byte per setting id, starting at 1 |
| `0x55` counters (18 B) | IR-L u16; IR-R u16; junctions; left turns; right turns; gaps; IR/inverted flags; inversions; last junction type; junction sequence; current activity; turn memory; T; left T; right T; cross |

## Tests

`tests/ProtocolSelfTest.java` checks the frame parser: garbage recovery, CRC failures, fragmented BLE chunks, telemetry, calibration, settings and counters frames. It runs in GitHub Actions before the APK build.

## Safety and limitations

- The app sends STOP when it leaves the foreground, unless **Keep running in background** (Drive tab, off by default) was on at START. Closing the app always sends STOP. The firmware stops if the BLE link drops (except during a BOOT run) or if heartbeats stop (except during a BOOT run or a background run).
- Neither of these replaces a physical motor power switch.
- Junction, sharp-turn and uneven-floor behaviour depend on your track, speed and sensor height. Tune them on the real track.
