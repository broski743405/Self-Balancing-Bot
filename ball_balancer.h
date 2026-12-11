#pragma once
// =============================================================================
// ball_balancer.h — the control pipeline, one call per camera frame:
//
//   measurement -> estimator -> predict ahead by kTotalLatencyS -> PID (x, y)
//   -> desired tilt [deg] -> magnitude limit -> inverse kinematics -> horn angles
//
// The PID works in "ball physics" space (mm -> degrees of tilt); the
// kinematics turns tilt into horn angles. Keeping these separate means the
// gains don't change when you change linkage geometry, and vice-versa.
// Motion limits are NOT applied here: the firmware's speed/acceleration
// limits are the single place that shapes actuator motion.
// No OpenCV here: this file can be unit-tested with fake measurements.
// =============================================================================
#include <array>
#include <cmath>

#include "actuator_driver.h"
#include "ball_estimator.h"
#include "common.h"
#include "config.h"
#include "kinematics.h"
#include "pid.h"

struct BalancerStatus {
    bool ballVisible = false;
    Vec2 pos, vel;                       // predicted position, velocity
    Vec2 tiltDeg;                        // tilt toward +x / +y
    std::array<double, 3> hornDeg{};     // commanded horn angles, 0 = horizontal
};

class BallBalancer {
public:
    BallBalancer(const PlatformKinematics& kin, IActuatorDriver& actuators)
        : kin_(kin), actuators_(actuators),
          pidX_({cfg::kKp, cfg::kKi, cfg::kKd}, cfg::kMaxTiltDeg, cfg::kIntegralLimitDeg),
          pidY_({cfg::kKp, cfg::kKi, cfg::kKd}, cfg::kMaxTiltDeg, cfg::kIntegralLimitDeg) {}

    void setSetpoint(double xMm, double yMm) { sp_ = {xMm, yMm}; }

    // Command a level platform and forget controller history.
    void level() {
        est_.reset();
        pidX_.reset();
        pidY_.reset();
        status_.ballVisible = false;
        applyTilt(0.0, 0.0);
    }

    // dt: time since the previous frame (> 0).
    void update(const BallMeasurement& m, double dt) {
        if (m.valid) est_.update(m.xMm, m.yMm, m.t);

        // Single owner of "ball lost": time since the last ACCEPTED sample.
        const bool visible = est_.initialized() && (m.t - est_.lastTime()) < cfg::kBallLostTimeoutS;
        if (!visible) { level(); return; }

        // Latency compensation: control the ball where it WILL be when the
        // platform actually moves, not where the frame saw it.
        const Vec2 p = est_.positionAt(m.t + cfg::kTotalLatencyS);
        const Vec2 v = est_.velocity();

        const double ux = pidX_.update(sp_.x - p.x, v.x, dt);
        const double uy = pidY_.update(sp_.y - p.y, v.y, dt);

        status_.ballVisible = true;
        status_.pos = p;
        status_.vel = v;
        applyTilt(ux, uy);
    }

    const BalancerStatus& status() const { return status_; }

private:
    // ax, ay: desired tilt [deg] in the direction the ball should accelerate.
    void applyTilt(double ax, double ay) {
        // Limit the tilt VECTOR (circular), so diagonals aren't steeper than axes.
        const double mag = std::hypot(ax, ay);
        if (mag > cfg::kMaxTiltDeg) {
            ax *= cfg::kMaxTiltDeg / mag;
            ay *= cfg::kMaxTiltDeg / mag;
        }

        // The normal leans exactly toward (ax, ay) by exactly |(ax, ay)|, so the
        // circular limit above is the platform's true maximum tilt.
        const Quat tilt = Quat::fromTilt(deg2rad(ax), deg2rad(ay));

        // The startup sweep in kinematics.valid() guarantees this succeeds for
        // any tilt within kMaxTiltDeg; if it ever fails, hold the last command.
        std::array<double, 3> alpha{};
        if (kin_.inverse(tilt, alpha)) {
            for (int i = 0; i < 3; ++i) hornCmdDeg_[i] = rad2deg(alpha[i]);
            status_.tiltDeg = {ax, ay};
        }
        actuators_.write(hornCmdDeg_);                // always write: feeds the firmware watchdog
        status_.hornDeg = hornCmdDeg_;
    }

    const PlatformKinematics& kin_;
    IActuatorDriver& actuators_;
    BallEstimator est_;
    PID pidX_, pidY_;

    Vec2 sp_;
    std::array<double, 3> hornCmdDeg_{0.0, 0.0, 0.0};   // homing leaves the platform level
    BalancerStatus status_;
};
