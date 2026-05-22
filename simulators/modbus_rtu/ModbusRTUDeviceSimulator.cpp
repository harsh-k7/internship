#include "ModbusRTUDeviceSimulator.hpp"

#include <modbus.h>

#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <stdexcept>

// ─── Construction / Destruction ──────────────────────────────────────────────

ModbusRTUDeviceSimulator::ModbusRTUDeviceSimulator(
    const SerialConfig& serial_config,
    const RegisterConfig& register_config)
    : slave_ctx_(register_config)
    , server_ctx_(serial_config)
{
}

ModbusRTUDeviceSimulator::~ModbusRTUDeviceSimulator() {
    stop();
}

// ─── Lifecycle ───────────────────────────────────────────────────────────────

void ModbusRTUDeviceSimulator::start() {
    if (running_.load()) {
        throw std::runtime_error("ModbusRTUDeviceSimulator: server is already running");
    }

    server_ctx_.connect();

    // Set a byte-level timeout so modbus_receive() doesn't block forever.
    // This allows the server loop to periodically check the running_ flag.
    // 500ms is a good balance — responsive shutdown without busy-spinning.
    modbus_set_byte_timeout(server_ctx_.get_ctx(), 0, 500000);      // 500ms
    modbus_set_response_timeout(server_ctx_.get_ctx(), 0, 500000);  // 500ms

    running_.store(true);
    server_thread_ = std::thread(&ModbusRTUDeviceSimulator::server_loop, this);

    std::cout << "[ModbusRTUDeviceSimulator] Started on "
              << server_ctx_.get_config().port
              << " (slave ID " << server_ctx_.get_config().slave_id << ")"
              << std::endl;
}

void ModbusRTUDeviceSimulator::stop() {
    if (!running_.load()) return;

    running_.store(false);

    // Disconnect the context first to interrupt any blocking modbus_receive()
    server_ctx_.disconnect();

    if (server_thread_.joinable()) {
        server_thread_.join();
    }

    std::cout << "[ModbusRTUDeviceSimulator] Stopped" << std::endl;
}

bool ModbusRTUDeviceSimulator::is_running() const {
    return running_.load();
}

// ─── Thread-safe register access ─────────────────────────────────────────────

void ModbusRTUDeviceSimulator::set_coil(int address, bool value) {
    std::lock_guard<std::mutex> lock(mtx_);
    slave_ctx_.set_coil(address, value);
}

bool ModbusRTUDeviceSimulator::get_coil(int address) const {
    std::lock_guard<std::mutex> lock(mtx_);
    return slave_ctx_.get_coil(address);
}

void ModbusRTUDeviceSimulator::set_discrete_input(int address, bool value) {
    std::lock_guard<std::mutex> lock(mtx_);
    slave_ctx_.set_discrete_input(address, value);
}

bool ModbusRTUDeviceSimulator::get_discrete_input(int address) const {
    std::lock_guard<std::mutex> lock(mtx_);
    return slave_ctx_.get_discrete_input(address);
}

void ModbusRTUDeviceSimulator::set_holding_register(int address, uint16_t value) {
    std::lock_guard<std::mutex> lock(mtx_);
    slave_ctx_.set_holding_register(address, value);
}

uint16_t ModbusRTUDeviceSimulator::get_holding_register(int address) const {
    std::lock_guard<std::mutex> lock(mtx_);
    return slave_ctx_.get_holding_register(address);
}

void ModbusRTUDeviceSimulator::set_input_register(int address, uint16_t value) {
    std::lock_guard<std::mutex> lock(mtx_);
    slave_ctx_.set_input_register(address, value);
}

uint16_t ModbusRTUDeviceSimulator::get_input_register(int address) const {
    std::lock_guard<std::mutex> lock(mtx_);
    return slave_ctx_.get_input_register(address);
}

// ─── Register dump ───────────────────────────────────────────────────────────

void ModbusRTUDeviceSimulator::print_coils() const {
    std::lock_guard<std::mutex> lock(mtx_);
    slave_ctx_.print_coils();
}

void ModbusRTUDeviceSimulator::print_discrete_inputs() const {
    std::lock_guard<std::mutex> lock(mtx_);
    slave_ctx_.print_discrete_inputs();
}

void ModbusRTUDeviceSimulator::print_holding_registers() const {
    std::lock_guard<std::mutex> lock(mtx_);
    slave_ctx_.print_holding_registers();
}

void ModbusRTUDeviceSimulator::print_input_registers() const {
    std::lock_guard<std::mutex> lock(mtx_);
    slave_ctx_.print_input_registers();
}

// ─── Callback ────────────────────────────────────────────────────────────────

void ModbusRTUDeviceSimulator::set_request_callback(
    std::function<void(int function_code)> callback)
{
    std::lock_guard<std::mutex> lock(mtx_);
    request_callback_ = std::move(callback);
}

// ─── Server loop (runs in background thread) ────────────────────────────────

void ModbusRTUDeviceSimulator::server_loop() {
    uint8_t query[MODBUS_RTU_MAX_ADU_LENGTH];

    while (running_.load()) {
        // ── Receive ──────────────────────────────────────────────────────
        // modbus_receive() blocks until a full frame arrives OR the byte
        // timeout expires.  We do NOT hold the mutex here so that the main
        // thread can freely call set_*() / get_*() while we wait.
        int rc = modbus_receive(server_ctx_.get_ctx(), query);

        if (rc > 0) {
            // ── Valid request — lock, reply, unlock ──────────────────────
            std::lock_guard<std::mutex> lock(mtx_);

            int reply_rc = modbus_reply(
                server_ctx_.get_ctx(),
                query,
                rc,
                slave_ctx_.get_mapping()
            );

            if (reply_rc == -1) {
                std::cerr << "[ModbusRTUDeviceSimulator] Reply error: "
                          << modbus_strerror(errno) << std::endl;
            }

            // Extract function code from RTU frame:
            // [slave_id(1)] [function_code(1)] [data...] [crc(2)]
            int function_code = query[1];

            if (request_callback_) {
                request_callback_(function_code);
            }
        }
        else if (rc == -1) {
            // Check if this is a shutdown or a recoverable timeout
            if (!running_.load()) break;

            // ETIMEDOUT is expected due to our byte timeout — just loop back.
            // ECONNRESET is common when the master disconnects.
            if (errno != ETIMEDOUT
#ifdef ECONNRESET
                && errno != ECONNRESET
#endif
#ifdef EBADF
                && errno != EBADF
#endif
            ) {
                std::cerr << "[ModbusRTUDeviceSimulator] Receive error: "
                          << modbus_strerror(errno) << std::endl;
            }
        }
        // rc == 0: request for a different slave ID — silently ignore
    }
}
