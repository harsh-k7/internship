#include "CustomRS485DeviceSimulator.hpp"

#include <cerrno>
#include <cmath>
#include <cstring>
#include <iostream>
#include <stdexcept>

// POSIX serial / fd headers
#include <fcntl.h>
#include <sys/select.h>
#include <termios.h>
#include <unistd.h>

// ─── Helpers ─────────────────────────────────────────────────────────────────

static speed_t baud_to_speed(int baud) {
    switch (baud) {
        case 1200:   return B1200;
        case 2400:   return B2400;
        case 4800:   return B4800;
        case 9600:   return B9600;
        case 19200:  return B19200;
        case 38400:  return B38400;
        case 57600:  return B57600;
        case 115200: return B115200;
        default:
            throw std::invalid_argument(
                "CustomRS485DeviceSimulator: unsupported baud rate " +
                std::to_string(baud));
    }
}

/// Calculate 3.5-character silence window in microseconds.
/// 1 character = 10 bits (8N1).  We add a 2 ms OS-scheduling margin
/// so that a minimum of 2 ms is always observed.
static int calc_frame_gap_us(int baud) {
    double char_time_us = 10.0 * 1e6 / static_cast<double>(baud);
    int gap_us = static_cast<int>(std::ceil(3.5 * char_time_us));
    return std::max(gap_us, 2000);   // never less than 2 ms
}

// ─── Construction / Destruction ──────────────────────────────────────────────

CustomRS485DeviceSimulator::CustomRS485DeviceSimulator(std::string port, int baud)
    : port_(std::move(port))
    , baud_(baud)
    , frame_gap_us_(calc_frame_gap_us(baud))
{}

CustomRS485DeviceSimulator::~CustomRS485DeviceSimulator() {
    stop();
}

// ─── Rule management ─────────────────────────────────────────────────────────

void CustomRS485DeviceSimulator::add_rule(Frame command, Frame response) {
    rules_.emplace_back(std::move(command), std::move(response));
}

void CustomRS485DeviceSimulator::set_default_response(Frame response) {
    default_response_ = std::move(response);
}

// ─── Lifecycle ───────────────────────────────────────────────────────────────

void CustomRS485DeviceSimulator::start() {
    if (running_.load()) {
        throw std::runtime_error(
            "CustomRS485DeviceSimulator: already running on " + port_);
    }

    if (!open_port()) {
        throw std::runtime_error(
            "CustomRS485DeviceSimulator: failed to open " + port_ +
            " — " + std::strerror(errno));
    }

    running_.store(true);
    server_thread_ = std::thread(&CustomRS485DeviceSimulator::server_loop, this);

    std::cout << "[CustomRS485] Started on " << port_
              << " @ " << baud_ << " baud  ("
              << rules_.size() << " rule(s))"
              << "  frame_gap=" << frame_gap_us_ << " µs\n";
}

void CustomRS485DeviceSimulator::stop() {
    if (!running_.load()) return;

    running_.store(false);

    // Closing the fd interrupts the blocking select() / read() in server_loop.
    close_port();

    if (server_thread_.joinable()) {
        server_thread_.join();
    }

    std::cout << "[CustomRS485] Stopped on " << port_ << '\n';
}

bool CustomRS485DeviceSimulator::is_running() const {
    return running_.load();
}

// ─── Serial port helpers ─────────────────────────────────────────────────────

bool CustomRS485DeviceSimulator::open_port() {
    fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) return false;

    // Switch to blocking mode (O_NONBLOCK was only needed for open())
    int flags = ::fcntl(fd_, F_GETFL, 0);
    ::fcntl(fd_, F_SETFL, flags & ~O_NONBLOCK);

    termios tty{};
    if (::tcgetattr(fd_, &tty) != 0) {
        ::close(fd_);
        fd_ = -1;
        return false;
    }

    speed_t spd = baud_to_speed(baud_);
    ::cfsetispeed(&tty, spd);
    ::cfsetospeed(&tty, spd);

    // 8N1, raw mode
    ::cfmakeraw(&tty);
    tty.c_cflag |=  (CLOCAL | CREAD);
    tty.c_cflag &= ~CSTOPB;           // 1 stop bit
    tty.c_cflag &= ~CRTSCTS;          // no hardware flow control

    // VMIN=1, VTIME=0: read() blocks until at least 1 byte arrives.
    // Frame-end detection is handled by select() in server_loop, so we don't
    // need VTIME here — that saves us from the 500 ms fixed wait.
    tty.c_cc[VMIN]  = 1;
    tty.c_cc[VTIME] = 0;

    if (::tcsetattr(fd_, TCSANOW, &tty) != 0) {
        ::close(fd_);
        fd_ = -1;
        return false;
    }

    ::tcflush(fd_, TCIOFLUSH);
    return true;
}

void CustomRS485DeviceSimulator::close_port() {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

// ─── Rule matching ───────────────────────────────────────────────────────────

const CustomRS485DeviceSimulator::Frame*
CustomRS485DeviceSimulator::find_response(const Frame& buf) const {
    for (const auto& [cmd, resp] : rules_) {
        if (buf == cmd) return &resp;
    }
    return nullptr;
}

// ─── Helpers ─────────────────────────────────────────────────────────────────

static void print_frame(const char* label,
                        const CustomRS485DeviceSimulator::Frame& f)
{
    std::cout << label;
    for (uint8_t b : f)
        std::cout << ' ' << std::hex << std::uppercase << static_cast<int>(b);
    std::cout << std::dec << '\n';
}

static bool write_frame(int fd, const CustomRS485DeviceSimulator::Frame& f,
                        const char* label)
{
    ssize_t written = ::write(fd, f.data(), f.size());
    if (written < 0) {
        std::cerr << "[CustomRS485] Write error (" << label << "): "
                  << std::strerror(errno) << '\n';
        return false;
    }
    print_frame(label, f);
    return true;
}

// ─── Server loop ─────────────────────────────────────────────────────────────
//
// Frame-end detection strategy:
//   After each received byte we call select() with a timeout of 3.5 character
//   times (frame_gap_us_).  If select() times out — meaning the line has been
//   idle for at least 3.5 char times — the frame is considered complete and we
//   act on the accumulated buffer immediately.
//
//   This means:
//     • Known commands  → matched response fired the instant the last byte
//                         of the known frame arrives (rule check per byte).
//     • Unknown commands → default response fired within ~3.5 char times
//                          of the last byte, NOT after a fixed 500 ms wait.
// ─────────────────────────────────────────────────────────────────────────────

void CustomRS485DeviceSimulator::server_loop() {
    std::size_t max_cmd_len = 0;
    for (const auto& [cmd, resp] : rules_) {
        if (cmd.size() > max_cmd_len) max_cmd_len = cmd.size();
    }
    if (max_cmd_len == 0) max_cmd_len = 64;

    Frame buf;
    buf.reserve(max_cmd_len + 4);

    // Lambda: flush buf — check rules, otherwise send default, then clear.
    auto flush = [&]() {
        if (buf.empty()) return;

        if (const Frame* resp = find_response(buf)) {
            print_frame("[CustomRS485] RX:", buf);
            write_frame(fd_, *resp, "[CustomRS485] TX:");
        } else {
            print_frame("[CustomRS485] Unknown RX:", buf);
            if (!default_response_.empty())
                write_frame(fd_, default_response_, "[CustomRS485] Default TX:");
        }
        buf.clear();
    };

    while (running_.load()) {
        // ── Wait for data with a 3.5-char-time timeout ───────────────────
        // select() gives us the inter-frame silence detection we need.
        // If fd_ was closed by stop(), select() returns -1 (EBADF) → we exit.
        int cur_fd = fd_;   // snapshot in case close_port() races
        if (cur_fd < 0) break;

        fd_set fds;
        FD_ZERO(&fds);
        FD_SET(cur_fd, &fds);

        struct timeval tv;
        tv.tv_sec  = 0;
        tv.tv_usec = frame_gap_us_;

        int sel = ::select(cur_fd + 1, &fds, nullptr, nullptr, &tv);

        if (sel < 0) {
            // EBADF → fd was closed (stop() was called)
            if (!running_.load()) break;
            buf.clear();
            continue;
        }

        if (sel == 0) {
            // ── Timeout: 3.5-char silence detected → end of frame ────────
            flush();
            continue;
        }

        // ── Data available ────────────────────────────────────────────────
        uint8_t byte = 0;
        ssize_t n = ::read(cur_fd, &byte, 1);

        if (n < 0) {
            if (!running_.load()) break;
            buf.clear();
            continue;
        }
        if (n == 0) continue;   // shouldn't happen with VMIN=1 + select

        buf.push_back(byte);

        // Check rules on every byte so known-length frames respond immediately
        if (const Frame* resp = find_response(buf)) {
            print_frame("[CustomRS485] RX:", buf);
            write_frame(fd_, *resp, "[CustomRS485] TX:");
            buf.clear();
        }
        else if (buf.size() >= max_cmd_len) {
            // Full max-length frame with no match → respond now, don't wait
            print_frame("[CustomRS485] Unknown RX:", buf);
            if (!default_response_.empty())
                write_frame(fd_, default_response_, "[CustomRS485] Default TX:");
            buf.clear();
        }
        // Otherwise keep accumulating — select() will timeout if no more bytes
    }
}