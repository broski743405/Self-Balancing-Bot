#pragma once
// =============================================================================
// actuator_driver.h — the boundary between control and hardware.
//
// The controller hands over HORN ANGLES (alpha, degrees, 0 = horizontal,
// + = tip up) — the direct output of the kinematics. Each driver converts to
// its own hardware units (step counts, servo PWM, ...). That's what makes the
// servo -> stepper swap a driver-only change.
// =============================================================================
#include <array>
#include <cstdio>
#include <string>
#include <vector>

#if defined(__unix__) || defined(__APPLE__)
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#define HAVE_POSIX_SERIAL 1
#endif

class IActuatorDriver {
public:
    virtual ~IActuatorDriver() = default;
    // Establish absolute position. Steppers must home; drivers that already
    // know where they are can keep the default.
    virtual bool home() { return true; }
    virtual bool write(const std::array<double, 3>& hornDeg) = 0;
};

// Dry-run backend: run vision + control with no hardware attached.
class ConsoleActuatorDriver : public IActuatorDriver {
public:
    bool write(const std::array<double, 3>& deg) override {
        if (++count_ % 50 == 0)
            std::printf("[horn] %7.2f %7.2f %7.2f deg\n", deg[0], deg[1], deg[2]);
        return true;
    }
private:
    unsigned long count_ = 0;
};

#ifdef HAVE_POSIX_SERIAL
// Raw, non-blocking serial port with line-based reading.
class SerialPort {
public:
    explicit SerialPort(const std::string& port, speed_t baud = B115200) {
        fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (fd_ < 0) { std::perror(("open " + port).c_str()); return; }

        termios tty{};
        if (tcgetattr(fd_, &tty) != 0) { std::perror("tcgetattr"); closePort(); return; }
        cfmakeraw(&tty);                        // no line editing / translation
        cfsetispeed(&tty, baud);
        cfsetospeed(&tty, baud);
        tty.c_cflag |= (CLOCAL | CREAD);
        tty.c_cc[VMIN]  = 0;
        tty.c_cc[VTIME] = 0;
        if (tcsetattr(fd_, TCSANOW, &tty) != 0) { std::perror("tcsetattr"); closePort(); return; }

        ::usleep(2000000);                      // most boards reset when the port opens
        tcflush(fd_, TCIOFLUSH);                // discard boot messages
    }
    ~SerialPort() { closePort(); }
    SerialPort(const SerialPort&) = delete;
    SerialPort& operator=(const SerialPort&) = delete;

    bool isOpen() const { return fd_ >= 0; }

    // Non-blocking: returns false if the whole line couldn't be queued.
    bool writeLine(const char* s, size_t n) {
        return fd_ >= 0 && ::write(fd_, s, n) == static_cast<ssize_t>(n);
    }

    // Collect any complete lines that have arrived, without waiting.
    std::vector<std::string> readAvailableLines() {
        std::vector<std::string> lines;
        if (fd_ < 0) return lines;
        char buf[128];
        ssize_t n;
        while ((n = ::read(fd_, buf, sizeof(buf))) > 0) {
            for (ssize_t i = 0; i < n; ++i) {
                if (buf[i] == '\n') { lines.push_back(pending_); pending_.clear(); }
                else if (buf[i] != '\r') pending_ += buf[i];
            }
        }
        return lines;
    }

private:
    void closePort() { if (fd_ >= 0) { ::close(fd_); fd_ = -1; } }
    int fd_ = -1;
    std::string pending_;
};
#endif
