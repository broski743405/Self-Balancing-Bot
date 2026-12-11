# Ball-balancing platform — project context

A 3-leg (3-RRS) parallel platform that balances a ping pong ball in real time.
A camera finds the ball, a PID loop decides how the platform should tilt,
inverse kinematics converts that tilt into three horn angles, and an ESP32
drives three stepper motors to those angles.

This file is the ground truth for the project's current state, conventions and
design decisions. Read it fully before changing code.

---

## 1. How to work with me (learning mode)

I'm building this project to learn **inverse kinematics, quaternions, C++,
configuration design and code structure**, not just to get working code.
Please:

1. **Explain the why before the what.** For any change, say what problem it
   solves and what alternative you rejected.
2. **Derive math before coding it.** Show the derivation step by step, then
   check it with a worked numeric example (see the reference numbers in
   section 7.6), then write the code.
3. **Keep changes small and reviewable.** One concept per change. Don't
   refactor unrelated code silently; propose it instead.
4. **Let me try first when it's a good exercise.** Before implementing
   something instructive (a new formula, a test, a small class), offer to let
   me attempt it and then review my attempt.
5. **Connect code to concepts.** When touching a file, point out the C++ or
   design idea it demonstrates (const references, header-only classes,
   interfaces, RAII, `constexpr`, units in names, single source of truth).
6. **Verify, don't assume.** After math changes, compare against the reference
   numbers. After control changes, run the simulation (section 11).
7. **Don't undo past decisions without discussing them.** Section 10 records
   why things are the way they are.

---

## 2. System overview

```
Camera (60 fps)
  -> ball_tracker.h   : HSV threshold -> largest blob -> centroid -> homography -> mm
  -> ball_estimator.h : alpha-beta filter -> position + velocity
  -> ball_balancer.h  : predict ahead by kTotalLatencyS -> PID x, PID y
                        -> tilt vector (deg) -> circular limit -> Quat::fromTilt
  -> kinematics.h     : q_i = tilt.rotate(p_i) + h0 -> L = q_i - base_i -> horn angle alpha_i
  -> stepper_driver.h : alpha -> integer steps -> serial "P,s0,s1,s2"
  -> ESP32 firmware   : AccelStepper follows targets with speed/accel limits
  -> TMC2209 -> NEMA17 -> horn -> rod -> platform tilt -> ball rolls -> camera
```

There are two programs:

- **PC / Raspberry Pi program** (C++17, CMake, OpenCV): everything except the
  firmware. Single-threaded, paced by the camera.
- **ESP32 firmware** (Arduino framework, AccelStepper): homing, step
  generation, watchdog. Knows only steps and wiring; no calibration.

---

## 3. Hardware

| Part | Details |
|---|---|
| Microcontroller | ESP32 dev board, USB serial at 115200 baud |
| Drivers | 3x TMC2209, standalone STEP/DIR mode, MS1 = MS2 = VIO -> 1/16 microstepping |
| Motors | 3x Ender 3 NEMA17, 1.8 deg/step (200 full steps/rev) |
| Endstops | Ender 3 microswitches, C + NO wired between GPIO and GND |
| Motor power | Ender 3 24 V PSU, 100 uF electrolytic across VM/GND at each driver |
| Driver logic | VIO from ESP32 3.3 V; all grounds common |

**ESP32 pin map** (from `stepper_firmware.ino`):

| Signal | Motor 0 | Motor 1 | Motor 2 |
|---|---|---|---|
| STEP | GPIO 25 | GPIO 32 | GPIO 18 |
| DIR | GPIO 26 | GPIO 33 | GPIO 19 |
| Endstop | GPIO 21 | GPIO 22 | GPIO 23 |
| EN (shared, active LOW) | GPIO 27, 10 kOhm pull-up to 3.3 V | | |

Hardware rules: avoid GPIO 34–39 for switches (no internal pull-ups) and
0/2/12/15 (boot strapping). Never plug/unplug motors with drivers powered.
Driver current ~70% of motor rating, set via Vref per the module's datasheet.
Horns clamp to the 5 mm motor shafts (a grub screw alone slips).

---

## 4. Repository layout

| File | Responsibility |
|---|---|
| `main.cpp` | Startup order, camera-paced control loop, status printing, shutdown |
| `config.h` | **Every tunable number** (namespace `cfg`). Single source of truth for calibration |
| `common.h` | `Vec2`, `Vec3` (+, −, scalar *, dot, cross), `clampv`, `deg2rad`/`rad2deg`, `nowSeconds()`, `BallMeasurement` |
| `quaternion.h` | `Quat`: `fromTilt(tx, ty)` and `rotate(v)` only |
| `kinematics.h` | `PlatformKinematics`: geometry, home height, `inverse()`, `solveLeg()`, startup `valid()` sweep |
| `pid.h` | One PID axis: derivative on measurement, clamped integral |
| `ball_estimator.h` | Alpha-beta filter with outlier gating |
| `ball_balancer.h` | The control pipeline; owns "ball lost" logic |
| `ball_tracker.h` | OpenCV capture + detection. **The only file that uses OpenCV** |
| `actuator_driver.h` | `IActuatorDriver` interface, `ConsoleActuatorDriver`, POSIX `SerialPort` |
| `stepper_driver.h` | `SerialStepperDriver`: angles -> steps, homing handshake, streaming |
| `CMakeLists.txt` | C++17, Release by default, links OpenCV |
| `firmware/stepper_firmware/stepper_firmware.ino` | ESP32 firmware |

Total ≈ 1,060 lines. All PC code is header-only and included from `main.cpp`.

**PlatformIO note:** if the firmware lives in a PlatformIO project, rename the
`.ino` to `src/main.cpp`, add `#include <Arduino.h>` at the top (all functions
are already defined before use), and in `platformio.ini`:

```ini
build_unflags = -std=gnu++11
build_flags = -std=gnu++17
lib_deps = waspinator/AccelStepper
```

The PC-side files can't compile for the ESP32 (OpenCV, POSIX serial). Whether
to move the kinematics onto the ESP32 is an **open design question** (section 12).

---

## 5. Build and run (PC side)

```bash
mkdir build && cd build && cmake .. && make
./ball_balancer                        # dry run: prints horn angles, no hardware
./ball_balancer --serial /dev/ttyUSB0  # real hardware (ESP32-S3 may be /dev/ttyACM0)
```

Requires C++14 minimum (brace-init of structs with default member values,
`std::make_unique`); the project uses C++17. On Linux, add the user to the
`dialout` group for serial access.

**Startup order in `main.cpp`:** geometry check (`kin.valid()`) -> open camera
-> choose actuator backend -> home -> control loop. Failures before homing mean
no motor ever moves. The loop exits after 100 consecutive camera failures; on
exit it sends one "level" command, and the firmware holds the platform level.

---

## 6. Coordinate frames and sign conventions

- **Base frame:** origin at base centre, in the plane of the motor shafts, +z up.
- **Platform frame:** origin at platform centre, in the plane of the ball-joint
  centres. Joints have `p.z = 0` by this choice.
- **Units:** mm, seconds, degrees. Names carry units (`kRodLengthMm`,
  `alphaRad`, `kTotalLatencyS`).
- **Legs:** i = 0, 1, 2 at 90°, 210°, 330°. `base_[i]` = motor shaft at radius
  80; `plat_[i]` = ball joint at radius 70; `beta_[i]` = horn swing direction
  (= leg angle, horns point outward).
- **Horn angle alpha:** 0 = horizontal, positive = tip up.
- **Tilt vector (ax, ay) in degrees:** the direction the ball should
  accelerate. The platform normal leans toward (ax, ay) by |(ax, ay)|.
- **Camera calibration:** image y points down, platform y points up; the
  homography handles the flip.

---

## 7. Inverse kinematics (the core math)

### 7.1 Home height

Level platform, all horns horizontal. Each leg is a right triangle in its
vertical radial plane: horn tip at radius `r_b + a = 110`, joint at radius
`r_p = 70`, horizontal gap `d = −40`, rod `s = 90` is the hypotenuse:

```
h0 = sqrt(s² − d²) = sqrt(8100 − 1600) = 80.62 mm
```

Computed from the link lengths in the constructor, never stored separately.

### 7.2 Tilt as a quaternion

`Quat::fromTilt(tx, ty)` (radians): rotation by `theta = |(tx, ty)|` about the
horizontal axis `(−ty, tx, 0)/theta`:

```
w = cos(theta/2),   (x, y, z) = axis * sin(theta/2)
```

Rotating z-hat about that axis gives `(dx sin theta, dy sin theta, cos theta)`:
the normal leans exactly toward (dx, dy) by exactly theta, with zero twist
about vertical. At theta = 0 the code uses lim sin(theta/2)/theta = 1/2.

`rotate(v)` computes q v q* in the efficient form (u = (x, y, z)):

```
t  = 2 (u × v)
v' = v + w t + u × t
```

### 7.3 Joint positions

```
q_i = tilt.rotate(p_i) + (0, 0, h0)
```

`p_i` is fixed (platform frame); `q_i` is recomputed every frame (base frame).
Always absolute, never incremented from the previous frame.

### 7.4 Horn angle per leg (`solveLeg`)

`L = q_i − base_[i]` is the vector from motor shaft to ball joint (the
"virtual actuator" spanned by horn + rod).

Horn tip: `h = b + a·u`, `u = (cos alpha cos beta, cos alpha sin beta, sin alpha)`.
Rod constraint `|L − a u| = s`, squared and expanded:

```
2a·L.z · sin alpha + 2a·rho · cos alpha = |L|² − (s² − a²)
      e                   f                     g
rho = cos beta · L.x + sin beta · L.y     (L's outward reach in the leg plane)

alpha = asin(g/r) − atan2(f, e),   r = sqrt(e² + f²) = 2a|L|
```

Geometric meaning: `g/r = cos gamma` (law of cosines; gamma = angle between
horn and L at the shaft), so `asin(g/r) = 90° − gamma`; `atan2(f, e)` = L's
angle from vertical = 90° − elevation(L). Therefore:

```
alpha = elevation(L) − gamma
```

The 2a on e and f is bookkeeping from the expansion; only consistent scaling
matters (dividing e, f, g all by 2a gives the same alpha).

Checks in `solveLeg`: |g| > r -> unreachable (return false). Second assembly
branch `pi − asin(g/r) − atan2(f, e)` is not used (first branch gives alpha = 0
at home). Result wrapped with `std::remainder` and must lie in
`[kHornMinDeg, kHornMaxDeg] = [−35°, 60°]`.

### 7.5 Startup workspace check

`valid()` requires a finite home height and runs `inverse()` over 13
magnitudes from 0 to exactly `kMaxTiltDeg` × directions every 2°. Any failure
-> program refuses to start. This replaced a runtime "shrink and retry"
fallback.

### 7.6 Reference numbers (use these to verify math changes)

| Check | Expected |
|---|---|
| Home height | 80.62 mm |
| Leg 2, level | L = (−8.66, 5.00, 80.62), e = 4837.4, f = −600.0, g = −600.0, alpha = 0.00° |
| Leg 2, 6° tilt toward +x | q = (60.29, −35.00, 74.29), L = (−8.99, 5.00, 74.29), e = 4457.2, f = −617.3, g = −1575.7, asin = −20.50°, atan2 = −7.89°, **alpha = −12.61°** |
| 6° toward +x, joint heights | leg 0: 0, leg 1: +6.34, leg 2: −6.34 mm |
| 6° toward +y, joint heights | leg 0: +7.32, legs 1 and 2: −3.66 mm each |
| 12° sweep | all reachable; largest horn angle ≈ 32.3°; first failures near 13° (13.5° fails at direction 15°) |
| Quaternion vs old Euler, 12° diagonal | quaternion 12.000° at 45.00°; Euler was 11.978° at 45.32° with 0.63° twist; horn angles differ ≤ 0.22° |

### 7.7 Known approximation

The platform is modelled as rotating about a fixed centre at height h0. A real
3-RRS also shifts slightly sideways and twists (parasitic motion), error
≈ r·theta²/2 ≈ 1 mm at 10°. The ball loop absorbs it. Measure geometry
centre-to-centre of the ball joints.

---

## 8. Control

### 8.1 Plant model and gains

Hollow ball rolling without slip: `a = (3/5) g sin(theta)` ≈ **103 mm/s² per
degree** of tilt. A double integrator, so D is required for damping and I adds
overshoot (keep Ki small; tune PD first).

```
wn = sqrt(103 · Kp),   zeta = 103 · Kd / (2 wn)
Kp = 0.10 deg/mm, Kd = 0.06 deg/(mm/s)  ->  wn ≈ 3.2 rad/s, zeta ≈ 0.96
Ki = 0.02 deg/(mm·s), integral clamped to ±4°
```

### 8.2 PID (`pid.h`)

- D on measurement: `−Kd · velocity` from the estimator (no noisy
  differentiation, no setpoint kick).
- Integral stored in output units and clamped: the clamp is the anti-windup.
- Output clamped to ±`kMaxTiltDeg`. `update()` is two lines.

### 8.3 Estimator (`ball_estimator.h`)

Alpha-beta (fixed-gain constant-velocity Kalman): `alpha = 0.5`,
`beta = 0.167` (critical damping: beta = alpha²/(2 − alpha)). Residual
> 40 mm is rejected; 3 consecutive rejections re-initialize (the ball really
moved). `lastTime()` = time of last accepted sample.

### 8.4 Balancer (`ball_balancer.h`)

Per frame:

1. Valid measurement -> `est_.update()`.
2. Visible = initialized and `m.t − est_.lastTime() < 0.25 s`. Not visible ->
   `level()` (reset estimator + PIDs, command 0 tilt). Single owner of "ball lost".
3. Predict position at `m.t + kTotalLatencyS` (latency compensation).
4. PID x and y -> tilt vector (ax, ay).
5. Circular clamp to `kMaxTiltDeg` (exact true tilt limit thanks to quaternions).
6. `Quat::fromTilt` -> `inverse()`. On failure, hold the last command.
7. **Always** write horn angles (feeds the firmware watchdog).

No rate limiting on the PC side: the firmware's speed/acceleration are the
only motion limits.

### 8.5 Latency

`kTotalLatencyS = 0.050` ≈ camera (~35 ms) + stepper follower lag (~10 ms;
lag ≈ v/(2·accel), e.g. 200°/s at 10,000°/s²) + serial (~1 ms). Tuned as one
number: raise if the ball oscillates, lower if it's sluggish.

---

## 9. Vision and serial protocol

**Vision (`ball_tracker.h`):** BGR -> HSV -> `inRange` (orange: H 5–25,
S 120–255, V 120–255) -> morphological open (5×5 ellipse) -> largest contour
(≥ 40 px²) -> image-moment centroid -> perspective transform (4-point
homography from `kCalibPx` -> `kCalibMm`) -> valid if within 110 mm of centre.
Camera set to MJPG, 640×480, 60 fps, buffer size 1. `grab()` blocks for the
next frame and timestamps it at read time.

**Serial protocol** (ASCII lines, integer steps, 0 = horn horizontal):

| Direction | Message | Meaning |
|---|---|---|
| PC -> ESP32 | `L,<maxSpeed>,<accel>` | Limits in steps/s, steps/s² |
| PC -> ESP32 | `H,<off0>,<off1>,<off2>` | Home; switch position = off_i steps |
| PC -> ESP32 | `P,<s0>,<s1>,<s2>` | Absolute targets, sent every frame |
| PC -> ESP32 | `D` | Disable motors (manual use only) |
| ESP32 -> PC | `READY`, `HOMED`, `ERR,<reason>` | |

Steps = `round(kStepperSign[i] · alpha_deg · kStepsPerDeg)`,
`kStepsPerDeg = 200·16/360 ≈ 8.889`. Home offset at −40° = −356 steps.
Full speed 500°/s ≈ 4,444 steps/s per motor.

**PC side:** `SerialPort` opens non-blocking, waits 2 s (board resets on open),
flushes. `home()` sends `L` then `H`, waits up to 20 s for `HOMED`/`ERR`.
`write()` drains `ERR` lines without blocking. No `D` on exit (the platform
would drop).

**Firmware:** homing is a single slow pass (300 steps/s) of all three arms
together (one arm alone can bind the linkage), abort after 1500 steps, set
position = offsets, move to 0, reply `HOMED`. `P` ignored until homed.
Watchdog: no `P` for 500 ms -> `moveTo(0)` (repeated calls are free in
AccelStepper). Motors stay disabled until homing.

---

## 10. Design decisions log (don't reverse without discussion)

| Decision | Why |
|---|---|
| Steppers instead of servos | Finer resolution (0.1125° vs servo deadband), deterministic follower; requires homing |
| Interface carries horn angles, not hardware units | Actuator swap is a driver-only change |
| All calibration in `config.h`, firmware deals only in steps | Microsteps/signs/home angles can't disagree between two places |
| Single-threaded, camera-paced loop | Lower latency than a separate 100 Hz loop; firmware watchdog covers camera stalls |
| PID outputs tilt (deg), kinematics outputs horn angles | Gains are independent of linkage geometry |
| D on filtered velocity; integral clamp as anti-windup | Noise-free D; one anti-windup mechanism |
| One merged latency constant | The two delays only ever appeared as a sum |
| Startup workspace sweep instead of runtime fallback | Fail before moving, not mid-balance |
| Absolute q_i every frame | No drift from accumulated deltas |
| Quaternion tilt instead of Euler Ry·Rx | Exact tilt magnitude/direction, zero twist, no rotation-order choice |
| Header-only PC code | Small project, simple build; can split into .cpp later |
| Unused code removed | Fewer things to read and maintain |

**History:** servos -> Ender 3 steppers + ESP32 + TMC2209; a two-thread
100 Hz architecture -> single-threaded; several redundant rate limits, a
runtime IK fallback, dead code and two-pass homing were removed in a
simplification pass; Euler angles -> quaternions.

---

## 11. Verification status

**Verified (in a scratch simulation, not yet in the repo):**

- Closed-loop simulation: 35 ms camera delay, 60 fps, 10 ms actuation delay,
  a 0.5 s ball dropout and one injected 90 mm glare outlier. The ball
  recentres from (80, −50) mm in ≈1.5 s; the platform levels during the
  dropout; no jerk from the outlier; one actuator write per frame.
- `valid()` accepts 12°, rejects 13.5°.
- PC code compiles cleanly with `-Wall -Wextra` under C++17 and C++14
  (`ball_tracker.h` stubbed: OpenCV not installed there).
- Firmware compiles against stand-in Arduino/AccelStepper headers.

**Not yet verified:** `ball_tracker.h` against real OpenCV; anything on real
hardware.

---

## 12. Next steps and open questions

**Good first tasks (also good learning exercises):**

1. Add a `tests/` directory: a kinematics test asserting section 7.6's
   reference numbers, and the closed-loop simulation from section 11.
2. Build with real OpenCV and fix anything in `ball_tracker.h`.

**Hardware bring-up order:**

1. Serial Monitor at 115200, "Newline": expect `READY`; send `L,800,8000`;
   send `H,-356,-356,-356` and press each switch by hand -> `HOMED`; send
   `P,89,89,89` -> all horns rise ~10° (flip `kStepperSign` if not); stop
   sending -> watchdog levels after 0.5 s.
2. Mount switches, measure the real home angle -> `kHomeAngleDeg`.
3. Calibrate HSV thresholds and the 4-point homography.
4. Check tilt direction: commanded +x tilt must roll the ball toward +x.
5. Measure/tune `kTotalLatencyS`, then gains (PD first, then a little I).

**Open questions / possible extensions:**

- Move the kinematics onto the ESP32? (Changes the protocol; ESP32 has a
  single-precision FPU only.)
- Camera parallax: the ball centre sits ~20 mm above the plate; calibrate at
  ball-centre height or correct for tilt.
- Exact 3-RRS parasitic motion model.
- AS5600 encoders to detect missed steps.
- FastAccelStepper if step rates need to rise.
- Full Kalman filter using the commanded tilt as a known input.

---

## 13. Coding conventions

- C++17, `-Wall -Wextra` clean. Header-only PC code, `#pragma once`.
- All tunables in `cfg::` in `config.h` as `constexpr`; units in every name.
- Control code (`pid`, `estimator`, `kinematics`, `balancer`) must never
  include OpenCV or hardware headers; it must stay testable on any machine.
- One owner per responsibility (e.g. only the balancer decides "ball lost";
  only the firmware limits motion).
- Comments explain *why*, not *what*. Every derivation-backed function has its
  derivation summarised in a comment above it.
- No dead code: if nothing calls it, remove it.
- Reuse buffers in hot paths (e.g. OpenCV `Mat`s are class members).
