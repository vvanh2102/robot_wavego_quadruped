# WAVEGO Pro: architecture and gait control

This document works from the bottom up: **servo → calibration → inverse kinematics → posture → gait → commands**. A layer only works if the layer below it is correct.

It is based on reading the code in `src/` and has not been fully verified on the robot.

## Contents

1. [Overview](#1-overview)
2. [Layer 1: servos](#2-layer-1-servos)
3. [Layer 2: calibration](#3-layer-2-calibration)
4. [Layer 3: inverse kinematics (IK)](#4-layer-3-inverse-kinematics-ik)
5. [Layer 4: body posture](#5-layer-4-body-posture)
6. [Layer 5: gait](#6-layer-5-gait)
7. [Layer 6: program flow and commands](#7-layer-6-program-flow-and-commands)
8. [Storage](#8-storage)
9. [Building your own: order of work](#9-building-your-own-order-of-work)
10. [Function reference](#10-function-reference)
11. [Troubleshooting and reset](#11-troubleshooting-and-reset)
12. [Weak points in the current code](#12-weak-points-in-the-current-code)

---

## 1. Overview

The robot has 4 legs with 3 servos each (12 degrees of freedom). The ESP32 does the calculations and sends positions to the servos over a UART bus.

```text
Phone (web) ──────┐
PC / Pi (Serial) ─┼─> ESP32 ──UART 1 Mbps──> 12 bus servos
Remote (ESP-NOW) ─┘     │
                        ├── ICM20948 IMU (tilt)
                        ├── INA219 (battery)
                        ├── OLED, RGB LEDs, buzzer
                        └── LittleFS flash (configuration)
```

| File | Role |
|---|---|
| `src/main.cpp` | `setup`, `loop`, command dispatch |
| `src/BodyCtrl.cpp` | Servos, IK, gait, actions |
| `src/FilesCtrl.cpp` | Stores "missions" (command sequences) in flash |
| `src/Wireless.cpp` | WiFi, ESP-NOW |
| `src/Config.h` | Pins, `T` command codes |
| `src/devs.h` | IMU, battery measurement |

---

## 2. Layer 1: servos

Each servo has an **ID** and accepts a **position value**. All servos share one wire, and the ID says which servo a command is for.

- In this code, 511 is the middle of the travel, and `1024 units ≈ 300°`, so **1° ≈ 3.41 units**.
- A servo can report its actual position (`ReadPos`), which makes calibration by hand possible.
- `SyncWritePos` sends all 12 positions in one packet, so the legs move together.

### Joint table

Every 12-element array uses this order, including command 105.

| Index | Leg | Joint | Servo ID | Direction |
|---|---|---|---|---|
| 0 | Front left (leg 1) | front arm | 53 | +1 |
| 1 | Front left | rear arm | 52 | -1 |
| 2 | Front left | hip | 51 | -1 |
| 3 | Rear left (leg 2) | hip | 41 | +1 |
| 4 | Rear left | front arm | 42 | +1 |
| 5 | Rear left | rear arm | 43 | -1 |
| 6 | Front right (leg 3) | front arm | 23 | -1 |
| 7 | Front right | rear arm | 22 | +1 |
| 8 | Front right | hip | 21 | +1 |
| 9 | Rear right (leg 4) | hip | 31 | -1 |
| 10 | Rear right | front arm | 32 | -1 |
| 11 | Rear right | rear arm | 33 | +1 |

---

## 3. Layer 2: calibration

### Why calibration is needed

The math above this layer works in **angles**. A servo only understands **numbers**. A servo arm fits onto the shaft one spline tooth at a time, and it depends on who assembled it, so the same number can point each joint's arm in a different direction.

Calibration finds, for each joint, **the number that corresponds to 0°** (called `zero`):

```text
value sent to servo = angle(degrees) × 1024/300 × direction + zero
```

- `direction` (`ServoDirection`): servos on the two sides are mounted as mirror images, so for the same "raise the leg" motion one side counts up and the other counts down.
- `zero`: the 12 values of command 105, **different for every robot**.

Code: `allJointAngle` at `src/BodyCtrl.cpp:208`. The `map()` call there truncates to whole degrees, so the real resolution is 1°.

### What goes wrong with a bad calibration

- The robot stands tilted, with uneven legs.
- It walks crooked or falls, because the IK assumes the joints are at the correct angles.
- A joint gets driven past its mechanical limit: the servo strains, heats up and can be damaged.

Calibration does **not** change the gait or the code. A wrong command 105 only gives wrong zero values.

### Calibrating with the legs attached

The idea: put the robot in a **pose whose angles are known**, read the servo values, and work back to zero.

**Reference pose:** the two arms of each leg spread in a downward V, each at 45° from vertical; the leg assembly is vertical when seen from the front. The firmware can set this pose with `{"T":113,"leg":1,"x":12,"y":91,"z":19.15}` (repeat for legs 1 to 4).

**Working back to zero** from the reading `fb` (45° ≈ 153 units):

```text
zero = fb - angle × 1024/300 × direction
     = fb + offset

index:     0     1     2  3  4     5     6     7     8  9  10    11
offset:   -153  +153   0  0 -153  +153  +153  -153   0  0  +153  -153
```

**Procedure:**

1. Create a mission that releases torque and then reads the positions. (Since the firmware gained the `torqueReleased` flag, `{"T":102}` sent on its own also stays released, so you can send 102, pose the legs, then send 106 instead of using a mission.)
   ```json
   {"T":301,"name":"pose","intro":"calib"}
   {"T":303,"name":"pose","json":"{\"T\":102}"}
   {"T":303,"name":"pose","json":"{\"T\":106}"}
   ```
2. Support the robot level with its legs off the ground and run `{"T":308,"name":"pose","interval":60000,"loop":1}`.
3. Within 60 seconds, move all 4 legs into the reference pose by hand. Send nothing, because incoming Serial data cancels the mission.
4. Read the `{"T":-106,"fb":[...]}` line and compute `zero = fb + offset`.
5. Send `{"T":105,"set":[...]}`, then `{"T":111,"FB":0,"LR":0}` to turn torque back on. The robot must hold exactly the pose you just set.
6. Try standing with `{"T":114,"h":95}` and check that the body is level and the 4 legs are even.
7. Save: `{"T":304,"name":"boot","step":1,"json":"{\"T\":105,\"set\":[...]}"}`
8. Reboot with `{"T":600}`, check with `{"T":104}`, then delete the mission with `{"T":309,"name":"pose"}`.

Fine adjustment (1° ≈ 3.4 units):

| Leg | To raise the arms | To move the leg outward |
|---|---|---|
| Front left | index 0 up, index 1 down | index 2 down |
| Rear left | index 4 up, index 5 down | index 3 up |
| Front right | index 6 down, index 7 up | index 8 up |
| Rear right | index 10 down, index 11 up | index 9 down |

### Values measured on this robot (24 Dec 2026)

```json
{"T":105,"set":[389,671,730,356,371,678,635,412,376,718,713,387]}
```

**Not yet confirmed** by a standing test. The 8 arm values are fairly close to the sample set in `main.cpp`. The 4 hip values (index 2, 3, 8, 9) are far from 511, while the sample set keeps them near 511, so check that the hips are vertical before saving.

---

## 4. Layer 3: inverse kinematics (IK)

### Why it is needed

When walking, we think in terms of the **foot**: "move it 20 mm forward, lift it 9 mm". The servos need **angles**. IK converts a foot position into 3 joint angles. Without it, every pose would have to be found by trial and error.

### Coordinates of one leg

| Axis | Meaning |
|---|---|
| `x` | forward (+) / backward (-) |
| `y` | distance from the body **down** to the foot. Larger = leg more extended |
| `z` | outward from the body (+) |

### Splitting the 3D problem into 2D problems

A WAVEGO leg is a linkage, not 3 joints in series. The code solves it in turn:

```text
(x, y, z)
   │
   ├─ 1. wigglePlaneIK(z, y)        front view → hip angle, leg length L in the leg plane
   │
   ├─ 2. singleLegPlaneIK(x, L)     side view → rear arm angle, and position (X, Y) of the joint point
   │
   └─ 3. simpleLinkageIK(Y, X-s/2)  second linkage → angle alpha; front arm = 90 - alpha
```

Step 1 uses Pythagoras: the hip is `w = 19.15 mm` from the leg plane, so `L = sqrt(y² + z² - w²)`. The later steps apply the law of cosines to the triangles formed by the links.

| Constant (mm) | Meaning |
|---|---|
| `linkage_w` = 19.15 | Offset from hip to leg plane |
| `linkage_s` = 12.2 | Distance between the two servo shafts |
| `linkage_a`, `linkage_b` = 40 | Servo-driven link, guide link |
| `linkage_c` = 39.8153, `linkage_d` = 31.775 | Upper and lower part of the shank |
| `linkage_e` = 30.8076 | Foot |

A robot with different dimensions needs these measured and changed. `singleLegCtrl` (`src/BodyCtrl.cpp:411`) runs all 3 steps and writes the result to `GoalAngle[]`. It does **not** move the servos yet; `allJointAngle` has to be called.

---

## 5. Layer 4: body posture

Once each foot can be placed, controlling the body is just placing 4 feet at once. The feet stay put on the ground, so **the body moves opposite** to the change in foot position.

| Goal | How | Function |
|---|---|---|
| Higher / lower | change `y` on all 4 legs | `standUp` |
| Shift the center of mass | subtract the same amount from `x`, `z` | `standMassCenter` |
| Pitch | change `y` in opposite directions, front vs. rear | `pitchYawRoll` |
| Roll | change `y` in opposite directions, left vs. right | `pitchYawRoll` |
| Yaw | change `z` diagonally | `pitchYawRoll` |

All values should be **clamped** (`WALK_HEIGHT_MIN/MAX`, `WALK_SIDE_MAX`) so the IK stays within reach. Out of reach, `acos`/`asin` return `NaN`.

**Balancing** (`balancing`): reads the tilt acceleration from the IMU, accumulates a fraction of it (`BALANCE_P`) into pitch/roll, clamps to ±21, then calls `pitchYawRoll`.

**Smooth motion** (`besselCtrl`): interpolates along a cosine curve, starting and ending slowly. Jumping straight to the target causes jerks and draws more current.

---

## 6. Layer 5: gait

### The idea

Each leg repeats a closed path with two phases:

- **Stance:** the foot is on the ground and pushes backward, moving the body forward.
- **Swing:** the foot is lifted and brought quickly forward.

**Gait** = the path of one foot + the **phase offset** between the 4 legs.

### The phase clock

`GLOBAL_STEP` runs from 0 to 1 and repeats. Each pass of `loop()` adds `STEP_ITERATE = 0.02` (about 50 steps per cycle), then waits `STEP_DELAY = 5 ms`.

### Path of one foot (`singleGaitCtrl`, `src/BodyCtrl.cpp:501`)

Default settings: height 95, lift 9, stride 40, margin `WALK_ACC` 5, swing phase 25%.

| Phase `c` | `y` (mm) | Position along travel direction (mm) | Foot |
|---|---|---|---|
| 0 → 0.075 | 86 → 95 | starts at +25, moving back | lowering |
| 0.075 → 0.675 | 95 | keeps moving back | **pushing** |
| 0.675 → 0.75 | 95 → 86 | reaches -25 | lifting |
| 0.75 → 1 | 86 | -25 → +25 | **swinging forward** |

```text
  y = 86 (lifted)    ─── swing ───►
                  ╱                  ╲
  y = 95 (ground)    ◄─── stance ───
                   rear              front   (seen from the robot's right: push back, swing forward)
```

**Why `WALK_ACC` exists:** the 5 mm margin at each end lets the foot come down and lift while still moving backward, so it does not slam into or drag along the ground.

Direction: the distance `r` is split into `x = cos(direction)·r`, `z = sin(direction)·r`. Changing `directionAngle` gives diagonal or backward (180°) walking.

### Coordinating the 4 legs

**Diagonal (`simpleGait`, default):** legs 1 and 4 share a phase; legs 2 and 3 are offset by half a cycle.

```text
phase:      0        0.25       0.5       0.75        1
legs 1,4:   [======== stance ===============][ swing  ]
legs 2,3:   [== stance ==][ swing  ][===== stance =====]
```

At least one diagonal pair is always on the ground. It is fast, but with only 2 feet down it relies on momentum.

**Triangular (`triangularGait`):** the 4 legs are offset by 1/4 cycle, so only 1 leg is lifted at a time. It is more stable and slower. The code also shifts the center of mass (`WALK_MASS_ADJUST`) into the triangle of 3 supporting legs. Using it requires setting `GAIT_TYPE = 1` in the code; no command changes it.

**Turning in place:** the feet push sideways (±90°), with the two ends of the body going in opposite directions.

### Tuning the gait

| Parameter | Increasing it gives |
|---|---|
| `range` | longer, faster steps, more slipping |
| `lift` | higher steps that clear bumps, more rocking |
| `height` | taller body, higher center of mass, less stable |
| `extendedZ` | wider stance, more stable |
| `iterate` | faster cadence, rougher path |
| `delay` | slower cadence |

```json
{"T":115,"delay":5,"iterate":0.02}
{"T":116,"maxHeight":110,"minHeight":75,"height":95,"lift":9,"range":40,"acc":5,"extendedX":16,"extendedZ":25,"sideMax":30,"massAdjust":21}
```

Command 116 needs **all 10 parameters**; any missing one becomes 0. Change one parameter at a time to see its effect.

---

## 7. Layer 6: program flow and commands

```text
setup():  Serial → OLED → IMU → battery → LEDs → LittleFS → servo bus
          → run the "boot" mission (WiFi, zero) → ESP-NOW → web server

loop():   serialCtrl → server.handleClient → balancing OR robotCtrl
          → wireDebugDetect → battery report every 5 s ({"T":1001,...})

Commands: Serial / Web / ESP-NOW → jsonCmdReceiveHandler() → switch on "T"

Walking:  T:111 → inputCmd → robotCtrl → gaitTypeCtrl → simpleGait
          → singleGaitCtrl → singleLegCtrl → 3 IK functions → allJointAngle → servos
```

**Why "command" and "execution" are separate:** command 111 only stores the direction in `moveFB`, `moveLR`. `robotCtrl` carries it out one small step per loop pass, so the robot can take new commands while walking.

### Common commands

| `T` | Action | Example |
|---|---|---|
| 111 | Walk (FB, LR are -1, 0 or 1 only) | `{"T":111,"FB":1,"LR":0}` |
| 112 | 1 stay low, 2 handshake, 3 jump, 4 balancing on / 5 off | `{"T":112,"func":2}` |
| 113 | Place one foot | `{"T":113,"leg":1,"x":16,"y":90,"z":25}` |
| 114 | Stand at a height | `{"T":114,"h":95}` |
| 102 | Release torque until command 110, 111, 112 or 114 | `{"T":102}` |
| 104 / 105 | Read / set zero | see layer 2 |
| 106 | Read actual positions | `{"T":106}` |
| 302 | Show a mission | `{"T":302,"name":"boot"}` |
| 400 / 401 / 402 | Set / show WiFi / show IP | `{"T":402}` |
| 600 | Reboot | `{"T":600}` |

Over Serial: 115200 baud, each command ends with a newline. Over the web: join WiFi `WAVEGO` / `12345678` and open `http://192.168.4.1`.

**Things to watch when controlling it:**

- `robotCtrl` keeps resending the posture, so 101, 103, 108, 109 and 110 are overwritten almost at once. 113, 114 and 133 hold until the robot moves.
- 111 keeps running until `{"T":111,"FB":0,"LR":0}` is sent. **It does not stop when the connection drops.**
- During a handshake, jump or mission, web and Serial commands have to wait.
- Do not send 107 while the robot is standing: it saves the standing pose as zero.

---

## 8. Storage

| Data | Location | After power off |
|---|---|---|
| Zero sent with 105, gait settings from 115/116 | RAM | lost |
| `boot.mission` and other missions | Flash (LittleFS) | kept |
| WiFi settings stored by the library | Flash (NVS) | kept |
| Servo IDs | Memory inside each servo | kept |

At power-on, zero defaults to 511, then each line in `boot` is run. To keep a calibration, the `"T":105` line must be in `boot`. A normal code upload does not erase these files; `Erase All Flash` or command 399 does.

---

## 9. Building your own: order of work

Test each step before moving to the next.

| Step | Do | Done when |
|---|---|---|
| 1 | Drive 1 servo by ID and read its position back | The reading matches the value sent |
| 2 | Assign IDs and make the joint and direction table | A "raise the leg" command raises all 4 legs |
| 3 | Calibrate zero and save it to flash | 0° looks right and survives a reboot |
| 4 | Write the IK for 1 leg and test it on a computer first | Changing `y` moves the foot straight up and down |
| 5 | Stand on 4 legs, change height, pitch and roll | Body level, no foot off the ground |
| 6 | Run one foot's path with the robot supported | Pushes back, swings forward, no jerks |
| 7 | Combine phases into a diagonal gait, in the air and then on the ground | Walks straight |
| 8 | Turning, diagonal and backward walking | |
| 9 | IMU balancing, remote control, auto-stop on lost connection | |

A minimal gait skeleton:

```cpp
float phase = 0;                       // 0..1

void legTrajectory(float c, float &x, float &y) {
  const float H = 95, LIFT = 9, RANGE = 40, DUTY = 0.75;
  if (c < DUTY) {                      // stance: push from front to rear
    x = RANGE/2 - (c / DUTY) * RANGE;
    y = H;
  } else {                             // swing: lift and bring forward
    float s = (c - DUTY) / (1 - DUTY);
    x = -RANGE/2 + s * RANGE;
    y = H - LIFT * sin(s * PI);
  }
}

void walkStep() {
  const float offset[4] = {0.0, 0.5, 0.5, 0.0};   // diagonal gait
  for (int leg = 0; leg < 4; leg++) {
    float x, y;
    legTrajectory(fmod(phase + offset[leg], 1.0), x, y);
    solveIK(leg, x, y, Z_DEFAULT);                // layer 3
  }
  sendAllServos();                                // layers 1 + 2
  phase = fmod(phase + 0.02, 1.0);
}
```

This is simpler than the real code (no `WALK_ACC` margin, no `extendedX`) and is meant to show the principle.

---

## 10. Function reference

### `main.cpp`

| Function | What it does |
|---|---|
| `setup` / `loop` | Initialization / main loop |
| `handleRoot`, `webCtrlServer` | Web page, receives commands on `/js` |
| `serialCtrl` | Collects characters up to `\n` and parses the JSON |
| `jsonCmdReceiveHandler` | Dispatches commands from every source |
| `runStep`, `runMission` | Run one step / a stored command sequence |
| `wireDebugDetect` | G12 wired to 3V3: servos go to 511, used during assembly |
| `buzzerCtrl` | Sounds the buzzer |

### `BodyCtrl.cpp`

| Function | What it does |
|---|---|
| `init` | Opens the UART to the servos |
| `jointMiddle`, `releaseTorque`, `singleServoCtrl` | Go to 511 / release torque / drive one servo |
| `get/setJointsZeroPosArray` | Read / set zero |
| `getServoFeedback`, `setCurrentPosZero` | Read positions / take them as zero |
| `jointAngle`, `jointRad`, `moveTrigger` | Queue one joint in degrees / radians, then trigger |
| `allJointAngle` | Sends all 12 joints |
| `mapDouble` | Rescales a floating-point number |
| `wigglePlaneIK`, `singleLegPlaneIK`, `simpleLinkageIK`, `singleLegCtrl` | IK |
| `stand`, `standUp`, `standMassCenter` | Kinds of standing |
| `singleGaitCtrl`, `simpleGait`, `triangularGait`, `gaitTypeCtrl` | Gait |
| `inputCmd`, `robotCtrl` | Store / carry out the travel direction |
| `setInterpolationParams`, `setGaitParams` | Tune cadence / step shape |
| `pitchYawRoll`, `pitchYawRollHeightCtrl`, `balancing` | Body posture, balancing |
| `linearCtrl`, `besselCtrl` | Interpolation |
| `functionStayLow`, `functionHandshake`, `functionJump` | Actions |
| `ugvCtrl`, `ptCtrl` | Translate wheeled-vehicle / pan-tilt commands from the Pi |
| `massCenerAdjustTestLoop` | Test function, never called |

### `FilesCtrl.cpp`

| Function | What it does |
|---|---|
| `init`, `flash`, `scan` | Mount storage / format / list |
| `createMission`, `deleteMission`, `checkMission`, `missionContent` | Manage missions |
| `appendStep`, `insertStep`, `replaceStep`, `deleteStep`, `readStep` | Manage steps |
| `checkStepByType`, `findCmdByType`, `checkReplaceStep` | Find / replace by `T` |

### `Wireless.cpp` and the rest

| Function | What it does |
|---|---|
| `setWifiMode`, `setSTA`, `setAP` | WiFi (`setAP` is never called) |
| `getAPIP`, `getSTAIP`, `getRSSI_*` | IP address, signal strength |
| `espnowInit`, `setEspNowMode`, `OnDataRecv` | ESP-NOW. MAC filtering is off, so other devices can send commands |
| `sendEspNow*`, `addMacToPeer*`, `getMac`, `macToString`, `macStringToByteArray` | Sending, pairing, addresses |
| `RGBLight`, `ScreenCtrl` | LEDs, OLED |
| `InitICM20948`, `accXYZUpdate`, `InitINA219`, `InaDataUpdate` | IMU, battery |

---

## 11. Troubleshooting and reset

| What Serial shows | Meaning | Fix |
|---|---|---|
| `{"T":1001,...}` every 5 s | **Not hung** | Check WiFi: `{"T":402}`, `{"T":401}` |
| `device starting...` repeating, `Backtrace` | Crash and reboot loop | Step 3 below |
| `Brownout detector` | Supply voltage drop | Charge the battery, check for a jammed leg |
| LEDs change color, legs at middle, no response | G12 is wired to 3V3 | Remove the jumper |

- A single failed connection to your home WiFi makes the firmware delete the saved home WiFi.
- Serial data arriving while the robot boots makes the `boot` mission get skipped: WiFi does not start, and the web server will most likely crash.

**Reset, mildest first:**

1. Power cycle: loses everything not saved.
2. Delete the configuration. **Copy the `"T":105` line first**, since it holds the calibration.
   ```json
   {"T":302,"name":"boot"}
   {"T":309,"name":"boot"}
   {"T":600}
   ```
   After the reboot, zero is 511. On a robot not yet recalibrated the joints may strain, so **keep the robot off the ground**. `{"T":399}` deletes all missions.
3. Reboot loop with no response to commands: **do not** Erase All Flash straight away. First change `LittleFS.begin()` to `LittleFS.begin(true)` in `FilesCtrl.cpp` so it formats itself on failure, then enable `Erase All Flash`, upload, and disable it again. This also erases the calibration.

---

## 12. Weak points in the current code

Worth knowing when writing your own (not fixed in this repo):

| Problem | Consequence | Better |
|---|---|---|
| When `LittleFS.begin()` fails it calls `flash()`, but `flashStatus` is still `false` | No format, possible reboot loop | `LittleFS.begin(true)` |
| Command 105 does not check its data | A missing value becomes 0 and the joint moves very far | Require 12 values within range |
| Command 105 does not save itself | Forgetting to save loses the calibration | Save with confirmation |
| `checkReplaceStep` edits `boot` while `boot` is running | The line after the WiFi command may be skipped | Put 105 at step 1 |
| `singleGaitCtrl` takes `statusInput` as `uint8_t` | The value 1.5 used when turning is cut to 1 | Use `float` |
| No timeout on walk commands | The robot keeps going when the connection drops | Stop after a few hundred ms |
| IK does not check reach | `NaN` is sent to the servos | Limit the inputs |
| `delay()` inside actions | Stop commands are not received | State machine based on `millis()` |
| The IMU offset measured at boot (`autoOffsets`) is never applied: the code reads with `getAccRawValues`, and the Kalman filter is commented out | Sensor bias goes straight into balancing, so the body may hold a slight tilt | Read with `getCorrectedAccRawValues` (then power on on a flat surface and keep the robot still) |
