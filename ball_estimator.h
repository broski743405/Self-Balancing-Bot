#pragma once
// =============================================================================
// ball_estimator.h — turns noisy camera samples into a smooth position +
// velocity estimate that can be evaluated at any time.
//
// Alpha-beta is a fixed-gain, constant-velocity Kalman filter: two tuning
// knobs, trivially cheap, easy to reason about. The balancer decides when the
// ball is lost (using lastTime()) and calls reset().
// =============================================================================
#include <cmath>
#include "common.h"
#include "config.h"

class BallEstimator {
public:
    void reset() { init_ = false; rejects_ = 0; }
    bool initialized() const { return init_; }

    void update(double zx, double zy, double t) {
        if (!init_) { initialize(zx, zy, t); return; }
        const double dt = t - t_;
        if (dt <= 1e-4) return;                      // duplicate / out-of-order sample

        // Predict to the measurement time (constant velocity).
        const double px = x_.x + v_.x * dt;
        const double py = x_.y + v_.y * dt;
        const double rx = zx - px;
        const double ry = zy - py;

        // Outlier gate: a single wild detection (glare, hand in view) is ignored;
        // several in a row means the ball really jumped, so re-initialize.
        if (std::hypot(rx, ry) > cfg::kOutlierGateMm) {
            if (++rejects_ >= cfg::kMaxConsecutiveRejects) initialize(zx, zy, t);
            return;
        }
        rejects_ = 0;

        x_ = {px + cfg::kAlpha * rx, py + cfg::kAlpha * ry};
        v_ = {v_.x + (cfg::kBeta / dt) * rx, v_.y + (cfg::kBeta / dt) * ry};
        t_ = t;
    }

    Vec2 positionAt(double t) const {
        const double dt = t - t_;
        return {x_.x + v_.x * dt, x_.y + v_.y * dt};
    }
    Vec2   velocity() const { return v_; }
    double lastTime() const { return t_; }           // time of last ACCEPTED sample

private:
    void initialize(double zx, double zy, double t) {
        x_ = {zx, zy};
        v_ = {0.0, 0.0};
        t_ = t;
        rejects_ = 0;
        init_ = true;
    }

    bool init_ = false;
    int  rejects_ = 0;
    Vec2 x_, v_;
    double t_ = 0.0;
};
