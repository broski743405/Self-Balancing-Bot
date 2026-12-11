#pragma once
// =============================================================================
// kinematics.h — platform tilt (quaternion) -> horn angle per leg.
//
// >>> Replace the body of solveLeg() with your own derivation if it differs.
// >>> The rest of the program only depends on the inverse() signature.
//
// Frames: origin at base centre, +z up. Leg i has its motor shaft at base_[i],
// a horn of length a sweeping in the vertical plane at azimuth beta_[i], and a
// rod of length s to the platform joint plat_[i] (platform frame).
//
//   horn tip  h = b + a*(cos(alpha)cos(beta), cos(alpha)sin(beta), sin(alpha))
//   constraint |q - h| = s   with  L = q - b
//   => e*sin(alpha) + f*cos(alpha) = g
//      e = 2aL.z,  f = 2a(cos(beta)L.x + sin(beta)L.y),  g = |L|^2 - (s^2 - a^2)
//   => alpha = asin(g / sqrt(e^2+f^2)) - atan2(f, e)
// (The other assembly branch is  pi - asin(...) - atan2(f, e).)
//
// Tilt is a unit quaternion (quaternion.h) built from a tilt vector (tx, ty):
// the platform normal leans toward (tx, ty) by exactly |(tx, ty)|, with no
// twist about vertical. A ball rolls the way the normal leans, so a tilt
// vector pointing toward +x rolls the ball toward +x.
//
// Approximation: the platform rotates about a fixed centre; the small sideways
// shift a real 3-RRS makes (~r*theta^2/2, ~1 mm at 10 deg) is ignored.
// =============================================================================
#include <array>
#include <cmath>
#include "common.h"
#include "config.h"
#include "quaternion.h"

class PlatformKinematics {
public:
    PlatformKinematics() {
        const double hornAz = cfg::kHornPointsOutward ? 0.0 : kPi;
        for (int i = 0; i < 3; ++i) {
            const double th = deg2rad(cfg::kLegAngleDeg[i]);
            base_[i] = {cfg::kBaseRadiusMm * std::cos(th), cfg::kBaseRadiusMm * std::sin(th), 0.0};
            plat_[i] = {cfg::kPlatformRadiusMm * std::cos(th), cfg::kPlatformRadiusMm * std::sin(th), 0.0};
            beta_[i] = th + hornAz;
        }
        // Home height = level platform with all horns horizontal (alpha = 0).
        const double hornRadial = cfg::kHornPointsOutward ? cfg::kHornLengthMm : -cfg::kHornLengthMm;
        const double d  = cfg::kPlatformRadiusMm - (cfg::kBaseRadiusMm + hornRadial);
        const double h2 = cfg::kRodLengthMm * cfg::kRodLengthMm - d * d;
        homeHeightMm_ = (h2 > 0.0) ? std::sqrt(h2) : std::nan("");
    }

    // Startup check: the home pose AND every tilt up to kMaxTiltDeg, in every
    // direction, must be reachable. This replaces any runtime fallback logic:
    // if the geometry and tilt limit don't fit together, the program refuses
    // to start instead of discovering it mid-balance.
    bool valid() const {
        if (!std::isfinite(homeHeightMm_)) return false;
        std::array<double, 3> a{};
        for (int k = 0; k <= 12; ++k) {                       // includes kMaxTiltDeg exactly
            const double mag = cfg::kMaxTiltDeg * k / 12.0;
            for (int dir = 0; dir < 360; dir += 2) {
                const Quat tilt = Quat::fromTilt(deg2rad(mag * std::cos(deg2rad(dir))),
                                                 deg2rad(mag * std::sin(deg2rad(dir))));
                if (!inverse(tilt, a)) return false;
            }
        }
        return true;
    }
    double homeHeightMm() const { return homeHeightMm_; }

    // Returns false if ANY leg is unreachable or out of horn range.
    // q_i = tilt.rotate(p_i) + (0, 0, h0): joint i in the base frame.
    bool inverse(const Quat& tilt, std::array<double, 3>& alphaRad) const {
        const Vec3 lift{0.0, 0.0, homeHeightMm_};
        for (int i = 0; i < 3; ++i) {
            const Vec3 q = tilt.rotate(plat_[i]) + lift;
            if (!solveLeg(i, q, alphaRad[i])) return false;
        }
        return true;
    }

private:
    // ---- REPLACE WITH YOUR OWN DERIVATION IF IT DIFFERS ----
    bool solveLeg(int i, const Vec3& q, double& alpha) const {
        const double a = cfg::kHornLengthMm;
        const double s = cfg::kRodLengthMm;
        const Vec3 L = q - base_[i];
        const double e = 2.0 * a * L.z;
        const double f = 2.0 * a * (std::cos(beta_[i]) * L.x + std::sin(beta_[i]) * L.y);
        const double g = L.dot(L) - (s * s - a * a);
        const double r = std::sqrt(e * e + f * f);
        if (r < 1e-9 || std::fabs(g) > r) return false;     // pose physically unreachable

        alpha = std::remainder(std::asin(g / r) - std::atan2(f, e), 2.0 * kPi);
        const double deg = rad2deg(alpha);
        return deg >= cfg::kHornMinDeg && deg <= cfg::kHornMaxDeg;
    }

    std::array<Vec3, 3>   base_{}, plat_{};
    std::array<double, 3> beta_{};
    double homeHeightMm_ = 0.0;
};
