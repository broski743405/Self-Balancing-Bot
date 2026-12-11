#pragma once
// =============================================================================
// config.h — every tunable number lives here, so tuning never means hunting
// through logic code. Units: mm, seconds, degrees unless the name says _Rad.
// =============================================================================
#include <array>

namespace cfg {

// --------------------------------------------------------------------- Camera
// The control loop runs once per camera frame, so kCameraFps is the loop rate.
constexpr int kCameraIndex = 0;
constexpr int kFrameWidth  = 640;
constexpr int kFrameHeight = 480;
constexpr int kCameraFps   = 60;

// Total delay from the photo being taken to the platform reaching the commanded
// tilt: camera (~35 ms) + stepper follower lag (~10 ms) + serial (~1 ms).
// The ball is predicted this far ahead. Tune it as one number: if the ball
// oscillates, raise it a little; if it overshoots sluggishly, lower it.
constexpr double kTotalLatencyS = 0.050;

// HSV threshold for the ball (OpenCV hue range is 0-179). Orange ball default.
constexpr int kHsvLow[3]  = {5, 120, 120};
constexpr int kHsvHigh[3] = {25, 255, 255};
constexpr double kMinBallAreaPx = 40.0;            // reject specks of noise

// Pixel -> platform calibration: 4 marks at known platform positions (origin
// at centre, +x right, +y "up" in the image) and their pixel coordinates.
constexpr float kCalibPx[4][2] = {{220.f, 140.f}, {420.f, 140.f},
                                  {420.f, 340.f}, {220.f, 340.f}};
constexpr float kCalibMm[4][2] = {{-50.f,  50.f}, { 50.f,  50.f},
                                  { 50.f, -50.f}, {-50.f, -50.f}};

constexpr double kPlatformUsableRadiusMm = 110.0;  // detections outside = invalid
constexpr double kBallLostTimeoutS       = 0.25;   // no ball this long -> level

// ---------------------------------------------------------- Ball estimator
// Alpha-beta filter. For critical damping: beta = alpha^2 / (2 - alpha).
constexpr double kAlpha = 0.5;
constexpr double kBeta  = 0.167;
constexpr double kOutlierGateMm = 40.0;            // residual larger than this = suspicious
constexpr int    kMaxConsecutiveRejects = 3;       // then accept: the ball really moved

// --------------------------------------------------------- Geometry (3-RRS)
constexpr double kBaseRadiusMm      = 80.0;   // base centre -> motor shaft axis
constexpr double kPlatformRadiusMm  = 70.0;   // platform centre -> rod/platform joint
constexpr double kHornLengthMm      = 30.0;   // horn / crank on the motor shaft (link 1)
constexpr double kRodLengthMm       = 90.0;   // connecting rod (link 2)
constexpr bool   kHornPointsOutward = true;   // horn points away from centre at alpha = 0
constexpr std::array<double, 3> kLegAngleDeg = {90.0, 210.0, 330.0};

// Allowed horn angle range (alpha = 0 is horizontal, + is tip up).
// The minimum must stay ABOVE kHomeAngleDeg so normal motion never hits a switch.
constexpr double kHornMinDeg = -35.0;
constexpr double kHornMaxDeg =  60.0;

// ------------------------------------------------------- Steppers (Ender 3)
// Ender 3 NEMA17 1.8-degree motors, TMC2209 drivers in standalone STEP/DIR
// mode, driven by an ESP32 running firmware/stepper_firmware.ino.
// The PC converts horn angles to absolute step counts; the firmware only
// deals in steps, so ALL calibration lives in this file.
constexpr double kFullStepsPerRev = 200.0;     // 1.8 deg/step motors
constexpr double kMicrosteps      = 16.0;      // TMC2209: MS1 = MS2 = VIO -> 1/16
constexpr double kStepsPerDeg     = kFullStepsPerRev * kMicrosteps / 360.0;   // ~8.89

// +1 if positive steps RAISE the horn tip, -1 otherwise (or swap one coil pair).
constexpr std::array<double, 3> kStepperSign = {1.0, 1.0, 1.0};

// Horn angle at which each endstop triggers. Mount all three switches at the
// same angle so the homed pose is level. Measure once with a protractor.
constexpr std::array<double, 3> kHomeAngleDeg = {-40.0, -40.0, -40.0};

// The ONLY motion limits in the system (enforced by the firmware). Following
// a target moving at v deg/s lags by about v / (2 * accel) seconds.
constexpr double kStepperMaxSpeedDegPerS = 500.0;
constexpr double kStepperAccelDegPerS2   = 10000.0;
constexpr double kHomingTimeoutS         = 20.0;

// ------------------------------------------------------------------ Control
// PID maps ball position error [mm] -> desired platform tilt [deg].
// Physics (hollow ball rolling without slip): a = (3/5) g sin(theta)
//   ~= 103 mm/s^2 per degree of tilt.  With u = -Kp*x - Kd*v:
//   wn = sqrt(103*Kp),  zeta = 103*Kd / (2*wn)
// Kp = 0.10, Kd = 0.06  ->  wn ~= 3.2 rad/s, zeta ~= 0.96 (near critical).
constexpr double kKp = 0.10;    // deg per mm
constexpr double kKi = 0.02;    // deg per (mm*s)
constexpr double kKd = 0.06;    // deg per (mm/s)

// Magnitude limit of the tilt vector. At startup the kinematics checks that
// every tilt up to this is reachable; with the default geometry the first
// unreachable tilt is ~13 deg, so there is little headroom above 12.
constexpr double kMaxTiltDeg       = 12.0;
constexpr double kIntegralLimitDeg = 4.0;          // also the anti-windup

}  // namespace cfg
