#pragma once
// =============================================================================
// pid.h — one PID per axis (x and y are decoupled for small tilts).
//
//  * Derivative on MEASUREMENT: D uses the filtered ball velocity from the
//    estimator instead of differentiating a noisy camera error, and doesn't
//    "kick" when the setpoint changes.
//  * The integral is stored in output units (sum of ki*e*dt) and clamped.
//    That clamp is the anti-windup: the integral can never contribute more
//    than kIntegralLimitDeg of tilt.
// =============================================================================
#include "common.h"

class PID {
public:
    struct Gains {
        double kp = 0.0, ki = 0.0, kd = 0.0;
    };

    PID(const Gains& g, double outLimit, double integralLimit)
        : g_(g), outLimit_(outLimit), iLimit_(integralLimit) {}

    // error = setpoint - measurement, rate = d(measurement)/dt, dt > 0.
    // For a fixed setpoint d(error)/dt = -rate, hence the minus on the D term.
    double update(double error, double rate, double dt) {
        integral_ = clampv(integral_ + g_.ki * error * dt, -iLimit_, iLimit_);
        return clampv(g_.kp * error + integral_ - g_.kd * rate, -outLimit_, outLimit_);
    }

    void reset() { integral_ = 0.0; }

private:
    Gains  g_;
    double outLimit_;
    double iLimit_;
    double integral_ = 0.0;
};
