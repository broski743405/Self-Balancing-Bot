#pragma once
// =============================================================================
// common.h — small shared types. Deliberately free of OpenCV and hardware so
// the control code can be compiled and unit-tested on any machine.
// =============================================================================
#include <algorithm>
#include <chrono>
#include <cmath>

constexpr double kPi = 3.14159265358979323846;
constexpr double deg2rad(double d) { return d * kPi / 180.0; }
constexpr double rad2deg(double r) { return r * 180.0 / kPi; }

template <typename T>
inline T clampv(T v, T lo, T hi) { return std::min(std::max(v, lo), hi); }

struct Vec2 {
    double x = 0.0, y = 0.0;
};

struct Vec3 {
    double x = 0.0, y = 0.0, z = 0.0;
    Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
    double dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }
    Vec3 cross(const Vec3& o) const {
        return {y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x};
    }
};

// One monotonic clock for the whole program (seconds since first call).
// steady_clock never jumps backwards, unlike system/wall time.
inline double nowSeconds() {
    static const auto t0 = std::chrono::steady_clock::now();
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
}

// One processed camera frame.
struct BallMeasurement {
    bool   valid = false;   // ball found and on the platform
    double xMm = 0.0;       // platform frame
    double yMm = 0.0;
    double t = 0.0;         // when the frame was read (nowSeconds clock)
};
