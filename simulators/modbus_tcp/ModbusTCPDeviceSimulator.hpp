#pragma once

#include "../modbus_rtu/ModbusSlaveContext.hpp"
#include "ModbusTCPServerContext.hpp"

#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <thread>

/**
 * @brief Simulates a Modbus TCP slave device on a TCP socket.
 *
 * A background thread runs a listen → accept → receive/reply loop.
 * Any Modbus TCP master connecting to the configured IP:port can issue
 * read/write commands and this simulator will respond exactly as a real device.
 *
 * The server automatically re-accepts a new client after the previous one
 * disconnects, so it runs indefinitely until explicitly stopped.
 *
 * Register values can be read and updated at any time from any thread — all
 * public methods are thread-safe.
 *
 * Typical usage:
 * @code
 *   TcpConfig tcp_cfg {"0.0.0.0", 1502, 1};
 *
 *   RegisterConfig reg_cfg;
 *   reg_cfg.num_holding_registers = 100;
 *   reg_cfg.num_input_registers   = 255;
 *   reg_cfg.input_register_init_values = {{0, 2200}, {1, 1500}, {50, 100}};
 *
 *   ModbusTCPDeviceSimulator sim(tcp_cfg, reg_cfg);
 *   sim.start();
 *
 *   // Update a register from main thread at any time:
 *   sim.set_input_register(0, 2250);
 *
 *   // ... later
 *   sim.stop();
 * @endcode
 */
class ModbusTCPDeviceSimulator {
public:
    /**
     * @brief Construct the simulator.
     * @param tcp_config      IP, port, and unit-ID configuration.
     * @param register_config Register counts and optional sparse initial values.
     */
    ModbusTCPDeviceSimulator(const TcpConfig& tcp_config,
                             const RegisterConfig& register_config);

    /// Stops the server if it is still running.
    ~ModbusTCPDeviceSimulator();

    // Non-copyable, non-movable (owns a running thread)
    ModbusTCPDeviceSimulator(const ModbusTCPDeviceSimulator&) = delete;
    ModbusTCPDeviceSimulator& operator=(const ModbusTCPDeviceSimulator&) = delete;
    ModbusTCPDeviceSimulator(ModbusTCPDeviceSimulator&&) = delete;
    ModbusTCPDeviceSimulator& operator=(ModbusTCPDeviceSimulator&&) = delete;

    // ── Lifecycle ─────────────────────────────────────────────────────────

    /**
     * @brief Start the simulator server in a background thread.
     *
     * Binds the TCP socket and begins listening for Modbus requests.
     * @throws std::runtime_error if already running or bind fails.
     */
    void start();

    /**
     * @brief Stop the simulator server and join the background thread.
     *
     * Safe to call multiple times or if the server was never started.
     */
    void stop();

    /// Returns true if the server thread is actively running.
    bool is_running() const;

    // ── Thread-safe register access ───────────────────────────────────────

    /// @name Coils (1-bit, read/write)
    /// @{
    void set_coil(int address, bool value);
    bool get_coil(int address) const;
    /// @}

    /// @name Discrete Inputs (1-bit, read-only from master's perspective)
    /// @{
    void set_discrete_input(int address, bool value);
    bool get_discrete_input(int address) const;
    /// @}

    /// @name Holding Registers (16-bit, read/write)
    /// @{
    void set_holding_register(int address, uint16_t value);
    uint16_t get_holding_register(int address) const;
    /// @}

    /// @name Input Registers (16-bit, read-only from master's perspective)
    /// @{
    void set_input_register(int address, uint16_t value);
    uint16_t get_input_register(int address) const;
    /// @}

    // ── Register dump (prints to stdout) ──────────────────────────────────

    /// Print all coil values.
    void print_coils() const;
    /// Print all discrete input values.
    void print_discrete_inputs() const;
    /// Print all holding register values.
    void print_holding_registers() const;
    /// Print all input register values.
    void print_input_registers() const;

    // ── Optional callback ─────────────────────────────────────────────────

    /**
     * @brief Set a callback invoked after every successfully processed request.
     *
     * The callback receives the function code (e.g. 3 = read holding registers).
     * Useful for logging or test assertions.  Set to nullptr to disable.
     */
    void set_request_callback(std::function<void(int function_code)> callback);

private:
    /// The listen → accept → receive/reply loop executed in the background thread.
    void server_loop();

    ModbusSlaveContext     slave_ctx_;
    ModbusTCPServerContext server_ctx_;

    std::thread         server_thread_;
    std::atomic<bool>   running_{false};
    mutable std::mutex  mtx_;

    std::function<void(int)> request_callback_;
};
