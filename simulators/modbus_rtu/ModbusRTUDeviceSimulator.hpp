#pragma once

#include "ModbusSlaveContext.hpp"
#include "ModbusServerContext.hpp"

#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <thread>

/**
 * @brief Simulates a Modbus RTU slave device on a serial port.
 *
 * A background thread runs the standard modbus_receive / modbus_reply loop.
 * Any Modbus master connected to the other end of the serial link can issue
 * read/write commands and this simulator will respond exactly as a real device.
 *
 * Register values can be read and updated at any time from any thread — all
 * public methods are thread-safe.
 *
 * Typical usage:
 * @code
 *   SerialConfig serial_cfg {"/tmp/dev1_sim", 9600, 'N', 8, 1, 1};
 *
 *   RegisterConfig reg_cfg;
 *   reg_cfg.num_holding_registers = 100;
 *   reg_cfg.num_input_registers   = 255;
 *   reg_cfg.input_register_init_values = {{0, 2200}, {1, 1500}, {50, 100}};
 *
 *   ModbusRTUDeviceSimulator sim(serial_cfg, reg_cfg);
 *   sim.start();
 *
 *   // Update a register from main thread at any time:
 *   sim.set_input_register(0, 2250);
 *
 *   // ... later
 *   sim.stop();
 * @endcode
 */
class ModbusRTUDeviceSimulator {
public:
    /**
     * @brief Construct the simulator.
     * @param serial_config  Serial port and slave-ID configuration.
     * @param register_config  Register counts and optional sparse initial values.
     */
    ModbusRTUDeviceSimulator(const SerialConfig& serial_config,
                             const RegisterConfig& register_config);

    /// Stops the server if it is still running.
    ~ModbusRTUDeviceSimulator();

    // Non-copyable, non-movable (owns a running thread)
    ModbusRTUDeviceSimulator(const ModbusRTUDeviceSimulator&) = delete;
    ModbusRTUDeviceSimulator& operator=(const ModbusRTUDeviceSimulator&) = delete;
    ModbusRTUDeviceSimulator(ModbusRTUDeviceSimulator&&) = delete;
    ModbusRTUDeviceSimulator& operator=(ModbusRTUDeviceSimulator&&) = delete;

    // ── Lifecycle ─────────────────────────────────────────────────────────

    /**
     * @brief Start the simulator server in a background thread.
     *
     * Opens the serial connection and begins listening for Modbus requests.
     * @throws std::runtime_error if already running or connection fails.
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
    /// The receive/reply loop executed in the background thread.
    void server_loop();

    ModbusSlaveContext  slave_ctx_;
    ModbusServerContext server_ctx_;

    std::thread         server_thread_;
    std::atomic<bool>   running_{false};
    mutable std::mutex  mtx_;

    std::function<void(int)> request_callback_;
};
