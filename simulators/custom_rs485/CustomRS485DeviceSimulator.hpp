
#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

/**
 * @brief Minimal raw RS485 device simulator.
 *
 * Opens a serial port and listens for byte frames. When a known command frame
 * arrives it writes back the configured response. All unrecognised frames are
 * silently ignored — no Modbus RTU CRC logic is involved.
 *
 * Usage:
 *   CustomRS485DeviceSimulator sim("/dev/ttyV3", 9600);
 *   sim.add_rule(
 *       {0x5A,0xA5,0x04,0x83,0x33,0x05,0x01},          // command
 *       {0x5A,0xA5,0x06,0x83,0x33,0x05,0x01,0x01,0x3C} // response
 *   );
 *   sim.start();
 *   ...
 *   sim.stop();
 */
class CustomRS485DeviceSimulator {
public:
    using Frame = std::vector<uint8_t>;

    /**
     * @param port      Serial device path, e.g. "/dev/ttyV3"
     * @param baud      Baud rate, e.g. 9600
     */
    CustomRS485DeviceSimulator(std::string port, int baud);
    ~CustomRS485DeviceSimulator();

    // Non-copyable
    CustomRS485DeviceSimulator(const CustomRS485DeviceSimulator&)            = delete;
    CustomRS485DeviceSimulator& operator=(const CustomRS485DeviceSimulator&) = delete;

    /**
     * @brief Register a command → response rule.
     *
     * When the simulator receives exactly `command` bytes it replies with
     * `response`. Rules can be added before or after start().
     */
    void add_rule(Frame command, Frame response);

    /**
     * @brief Set a default response sent immediately when a received frame
     *        doesn't match any registered rule.
     *
     * Frame-end detection uses the Modbus 3.5-character silence window so the
     * response is sent within a few milliseconds, not 500 ms.
     */
    void set_default_response(Frame response);


    /// Start the background listening thread.
    void start();

    /// Stop the background thread and close the port.
    void stop();

    /// Returns true while the server thread is running.
    bool is_running() const;

private:
    // Configuration
    std::string port_;
    int         baud_;

    /// 3.5-character silence window in microseconds (frame-end detector).
    /// Computed once at construction from baud_; used by select() in the loop.
    int frame_gap_us_;

    // Rules: vector of (command, response) pairs.
    std::vector<std::pair<Frame, Frame>> rules_;

    Frame default_response_;

    // Runtime state
    int               fd_{-1};
    std::atomic<bool> running_{false};
    std::thread       server_thread_;

    // Background loop
    void server_loop();

    // Open / close the serial port
    bool open_port();
    void close_port();

    // Try to match the current accumulation buffer against a known rule.
    // Returns the matching response frame, or empty if no match.
    const Frame* find_response(const Frame& buf) const;
};
