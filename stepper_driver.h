#pragma once
// =============================================================================
// stepper_driver.h — talks to firmware/stepper_firmware.ino over serial.
//
// Protocol (ASCII lines, all numbers are integer STEPS):
//   PC -> MCU  "L,<maxSpeed>,<accel>"     motion limits, steps/s and steps/s^2
//   PC -> MCU  "H,<off0>,<off1>,<off2>"   home all; switch position = off_i steps
//   PC -> MCU  "P,<s0>,<s1>,<s2>"         absolute targets, 0 = horn horizontal
//   PC -> MCU  "D"                        disable motors (manual use, e.g. Serial Monitor)
//   MCU -> PC  "READY" | "HOMED" | "ERR,<reason>"
//
// Integers keep the firmware trivial (no float parsing) and unambiguous.
// The firmware has a watchdog: if "P" lines stop for 500 ms it levels the
// platform, so a crashed PC program can't leave it tilted at full speed.
// =============================================================================
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>
#include <thread>

#include "actuator_driver.h"
#include "common.h"
#include "config.h"

#ifdef HAVE_POSIX_SERIAL
class SerialStepperDriver : public IActuatorDriver {
public:
    // No "D" is sent on exit: releasing the coils would let the platform drop.
    // The firmware watchdog keeps it level and held after the PC stops sending.
    explicit SerialStepperDriver(const std::string& port) : port_(port) {}

    bool isOpen() const { return port_.isOpen(); }

    bool home() override {
        char buf[96];
        int n = std::snprintf(buf, sizeof(buf), "L,%ld,%ld\n",
                              std::lround(cfg::kStepperMaxSpeedDegPerS * cfg::kStepsPerDeg),
                              std::lround(cfg::kStepperAccelDegPerS2 * cfg::kStepsPerDeg));
        if (!port_.writeLine(buf, static_cast<size_t>(n))) return false;

        n = std::snprintf(buf, sizeof(buf), "H,%ld,%ld,%ld\n",
                          toSteps(0, cfg::kHomeAngleDeg[0]),
                          toSteps(1, cfg::kHomeAngleDeg[1]),
                          toSteps(2, cfg::kHomeAngleDeg[2]));
        if (!port_.writeLine(buf, static_cast<size_t>(n))) return false;

        std::printf("Homing...\n");
        const double deadline = nowSeconds() + cfg::kHomingTimeoutS;
        while (nowSeconds() < deadline) {
            for (const auto& line : port_.readAvailableLines()) {
                if (line == "HOMED") { std::printf("Homed.\n"); return true; }
                if (line.rfind("ERR", 0) == 0) {
                    std::fprintf(stderr, "Homing failed: %s\n", line.c_str());
                    return false;
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        std::fprintf(stderr, "Homing timed out\n");
        return false;
    }

    bool write(const std::array<double, 3>& hornDeg) override {
        // Surface firmware complaints without ever blocking the control loop.
        for (const auto& line : port_.readAvailableLines())
            if (line.rfind("ERR", 0) == 0) std::fprintf(stderr, "[firmware] %s\n", line.c_str());

        char buf[64];
        const int n = std::snprintf(buf, sizeof(buf), "P,%ld,%ld,%ld\n",
                                    toSteps(0, hornDeg[0]), toSteps(1, hornDeg[1]),
                                    toSteps(2, hornDeg[2]));
        // Always send, even if unchanged: it also feeds the firmware watchdog.
        return port_.writeLine(buf, static_cast<size_t>(n));
    }

private:
    static long toSteps(int i, double hornDeg) {
        return std::lround(cfg::kStepperSign[i] * hornDeg * cfg::kStepsPerDeg);
    }

    SerialPort port_;
};
#endif
