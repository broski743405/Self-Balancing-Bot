// =============================================================================
// main.cpp — wiring and the control loop.
//
// Usage:
//   ./ball_balancer                       dry run, horn angles printed
//   ./ball_balancer --serial /dev/ttyUSB0 drive the ESP32 stepper firmware
//
// The loop is paced by the camera: grab a frame, update, send. One thread,
// no locks, and each frame is acted on the moment it arrives.
// =============================================================================
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <iostream>
#include <memory>
#include <string>
#include <thread>

#include "actuator_driver.h"
#include "ball_balancer.h"
#include "ball_tracker.h"
#include "common.h"
#include "config.h"
#include "kinematics.h"
#include "stepper_driver.h"

namespace {
std::atomic<bool> g_run{true};
void onSignal(int) { g_run = false; }   // only touch an atomic inside a signal handler
}  // namespace

int main(int argc, char** argv) {
    std::signal(SIGINT,  onSignal);
    std::signal(SIGTERM, onSignal);

    // ---- Geometry check (home pose + every tilt up to kMaxTiltDeg) before anything moves
    PlatformKinematics kin;
    if (!kin.valid()) {
        std::cerr << "Geometry check failed: the level pose or a tilt up to kMaxTiltDeg "
                     "is unreachable. Check config.h.\n";
        return 1;
    }
    std::printf("Home height: %.2f mm\n", kin.homeHeightMm());

    // ---- Camera first: no point homing the motors if there's nothing to see
    BallTracker tracker;
    if (!tracker.open()) return 1;

    // ---- Actuator backend
    std::unique_ptr<IActuatorDriver> actuators;
    if (argc >= 3 && std::string(argv[1]) == "--serial") {
#ifdef HAVE_POSIX_SERIAL
        auto s = std::make_unique<SerialStepperDriver>(argv[2]);
        if (!s->isOpen()) return 1;
        actuators = std::move(s);
#else
        std::cerr << "Serial backend not available on this platform\n";
        return 1;
#endif
    } else {
        actuators = std::make_unique<ConsoleActuatorDriver>();
    }

    // ---- Steppers don't know where they are at power-up
    if (!actuators->home()) return 1;

    BallBalancer balancer(kin, *actuators);
    balancer.setSetpoint(0.0, 0.0);

    double last = nowSeconds();
    double lastPrint = last;
    int cameraFailures = 0;

    std::cout << "Running. Ctrl-C to stop.\n";
    while (g_run) {
        BallMeasurement m;
        if (!tracker.grab(m)) {
            // Not sending while the camera is down lets the firmware watchdog level the platform.
            if (++cameraFailures > 100) { std::cerr << "Camera stopped delivering frames\n"; break; }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
            continue;
        }
        cameraFailures = 0;

        const double dt = clampv(m.t - last, 1e-3, 0.1);   // guard against stalls / first frame
        last = m.t;
        balancer.update(m, dt);

        if (m.t - lastPrint > 0.5) {
            const auto& s = balancer.status();
            std::printf("%s pos(%7.1f,%7.1f) vel(%7.1f,%7.1f) tilt(%5.2f,%5.2f) "
                        "horn(%6.1f,%6.1f,%6.1f) dt=%.1fms\n",
                        s.ballVisible ? "BALL " : "----- ",
                        s.pos.x, s.pos.y, s.vel.x, s.vel.y, s.tiltDeg.x, s.tiltDeg.y,
                        s.hornDeg[0], s.hornDeg[1], s.hornDeg[2], dt * 1000.0);
            lastPrint = m.t;
        }
    }

    // ---- Level once; the firmware moves there under its own limits and holds
    std::cout << "\nLevelling platform...\n";
    balancer.level();
    return 0;
}
