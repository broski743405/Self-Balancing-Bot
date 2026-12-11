#pragma once
// =============================================================================
// quaternion.h — a unit quaternion q = (w, x, y, z) representing a rotation of
// angle theta about a unit axis u:
//
//     w = cos(theta/2),   (x, y, z) = u * sin(theta/2)
//
// Only what the balancer needs: build a pure tilt, and rotate a point.
// =============================================================================
#include <cmath>
#include "common.h"

struct Quat {
    double w = 1.0, x = 0.0, y = 0.0, z = 0.0;   // default = no rotation

    // A pure tilt: the platform normal leans toward the direction (tx, ty) by
    // the angle |(tx, ty)| (radians). The rotation axis is horizontal and
    // perpendicular to that direction, axis = (-ty, tx, 0) / |t|, so there is
    // never any twist about vertical and no rotation-order choice to make.
    //
    // Check: rotating z-hat about (-dy, dx, 0) by theta gives
    //   (dx*sin theta, dy*sin theta, cos theta)  — the normal leans toward (dx, dy).
    static Quat fromTilt(double txRad, double tyRad) {
        const double theta = std::hypot(txRad, tyRad);
        // sin(theta/2)/theta multiplies the unnormalized axis (-ty, tx); its
        // limit at theta -> 0 is 1/2, which avoids dividing by zero when level.
        const double k = (theta < 1e-12) ? 0.5 : std::sin(0.5 * theta) / theta;
        return {std::cos(0.5 * theta), -tyRad * k, txRad * k, 0.0};
    }

    // Rotate v by this quaternion: v' = q v q*, written in the efficient form
    //   t  = 2 (u x v)
    //   v' = v + w t + u x t          with u = (x, y, z)
    Vec3 rotate(const Vec3& v) const {
        const Vec3 u{x, y, z};
        const Vec3 t = u.cross(v) * 2.0;
        return v + t * w + u.cross(t);
    }
};
