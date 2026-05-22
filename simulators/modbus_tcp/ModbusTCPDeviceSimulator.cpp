#include "ModbusTCPDeviceSimulator.hpp"

#include <modbus.h>

#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <stdexcept>

#ifdef _WIN32
#include <winsock2.h>
#else
#include <sys/select.h>
#include <unistd.h>
#endif

// ─── Construction / Destruction ──────────────────────────────────────────────

ModbusTCPDeviceSimulator::ModbusTCPDeviceSimulator(
    const TcpConfig& tcp_config,
    const RegisterConfig& register_config)
    : slave_ctx_(register_config)
    , server_ctx_(tcp_config)
{
}

ModbusTCPDeviceSimulator::~ModbusTCPDeviceSimulator() {
    stop();
}

// ─── Lifecycle ───────────────────────────────────────────────────────────────

void ModbusTCPDeviceSimulator::start() {
    if (running_.load()) {
        throw std::runtime_error("ModbusTCPDeviceSimulator: server is already running");
    }

#ifndef _WIN32
    // If a specific IP is requested (not 0.0.0.0 or localhost), ensure the OS owns it
    // by adding it to the loopback interface, allowing us to spoof the PLC.
    const auto& ip = server_ctx_.get_config().ip;
    if (ip != "0.0.0.0" && ip != "127.0.0.1") {
        std::string cmd = "ip addr add " + ip + "/32 dev lo 2>/dev/null";
        std::system(cmd.c_str());
    }
#endif

    // Bind and begin listening on the TCP port.
    server_ctx_.listen(1);

    running_.store(true);
    server_thread_ = std::thread(&ModbusTCPDeviceSimulator::server_loop, this);

    std::cout << "[ModbusTCPDeviceSimulator] Listening on "
              << server_ctx_.get_config().ip
              << ":" << server_ctx_.get_config().port
              << " (unit ID " << server_ctx_.get_config().slave_id << ")"
              << std::endl;
}

void ModbusTCPDeviceSimulator::stop() {
    if (!running_.load()) return;

    running_.store(false);

    // Close the listen socket to unblock any pending accept() call.
    server_ctx_.close_listen_socket();
    // Close any active client connection to unblock receive().
    server_ctx_.disconnect();

    if (server_thread_.joinable()) {
        server_thread_.join();
    }

    std::cout << "[ModbusTCPDeviceSimulator] Stopped" << std::endl;
}

bool ModbusTCPDeviceSimulator::is_running() const {
    return running_.load();
}

// ─── Thread-safe register access ─────────────────────────────────────────────

void ModbusTCPDeviceSimulator::set_coil(int address, bool value) {
    std::lock_guard<std::mutex> lock(mtx_);
    slave_ctx_.set_coil(address, value);
}

bool ModbusTCPDeviceSimulator::get_coil(int address) const {
    std::lock_guard<std::mutex> lock(mtx_);
    return slave_ctx_.get_coil(address);
}

void ModbusTCPDeviceSimulator::set_discrete_input(int address, bool value) {
    std::lock_guard<std::mutex> lock(mtx_);
    slave_ctx_.set_discrete_input(address, value);
}

bool ModbusTCPDeviceSimulator::get_discrete_input(int address) const {
    std::lock_guard<std::mutex> lock(mtx_);
    return slave_ctx_.get_discrete_input(address);
}

void ModbusTCPDeviceSimulator::set_holding_register(int address, uint16_t value) {
    std::lock_guard<std::mutex> lock(mtx_);
    slave_ctx_.set_holding_register(address, value);
}

uint16_t ModbusTCPDeviceSimulator::get_holding_register(int address) const {
    std::lock_guard<std::mutex> lock(mtx_);
    return slave_ctx_.get_holding_register(address);
}

void ModbusTCPDeviceSimulator::set_input_register(int address, uint16_t value) {
    std::lock_guard<std::mutex> lock(mtx_);
    slave_ctx_.set_input_register(address, value);
}

uint16_t ModbusTCPDeviceSimulator::get_input_register(int address) const {
    std::lock_guard<std::mutex> lock(mtx_);
    return slave_ctx_.get_input_register(address);
}

// ─── Register dump ───────────────────────────────────────────────────────────

void ModbusTCPDeviceSimulator::print_coils() const {
    std::lock_guard<std::mutex> lock(mtx_);
    slave_ctx_.print_coils();
}

void ModbusTCPDeviceSimulator::print_discrete_inputs() const {
    std::lock_guard<std::mutex> lock(mtx_);
    slave_ctx_.print_discrete_inputs();
}

void ModbusTCPDeviceSimulator::print_holding_registers() const {
    std::lock_guard<std::mutex> lock(mtx_);
    slave_ctx_.print_holding_registers();
}

void ModbusTCPDeviceSimulator::print_input_registers() const {
    std::lock_guard<std::mutex> lock(mtx_);
    slave_ctx_.print_input_registers();
}

// ─── Callback ────────────────────────────────────────────────────────────────

void ModbusTCPDeviceSimulator::set_request_callback(
    std::function<void(int function_code)> callback)
{
    std::lock_guard<std::mutex> lock(mtx_);
    request_callback_ = std::move(callback);
}

// ─── Server loop (runs in background thread) ────────────────────────────────

void ModbusTCPDeviceSimulator::server_loop() {
    uint8_t query[MODBUS_TCP_MAX_ADU_LENGTH];

    while (running_.load()) {
        // ── Wait for a client connection ─────────────────────────────────
        // Use select() with a timeout so we can check the running_ flag
        // periodically instead of blocking forever in accept().
        int listen_fd = server_ctx_.get_listen_socket();
        if (listen_fd == -1) break;  // listen socket was closed (shutdown)

        fd_set fds;
        FD_ZERO(&fds);
        FD_SET(listen_fd, &fds);

        struct timeval tv;
        tv.tv_sec  = 0;
        tv.tv_usec = 500000;  // 500ms

        int sel = select(listen_fd + 1, &fds, nullptr, nullptr, &tv);
        if (sel <= 0) {
            // Timeout or error — loop back to check running_ flag
            continue;
        }

        // A client is ready to be accepted.
        try {
            server_ctx_.accept();
        } catch (const std::exception& e) {
            if (!running_.load()) break;
            std::cerr << "[ModbusTCPDeviceSimulator] Accept error: "
                      << e.what() << std::endl;
            continue;
        }

        std::cout << "[ModbusTCPDeviceSimulator] Client connected" << std::endl;

        // Set a response timeout so modbus_receive() doesn't block forever.
        modbus_set_response_timeout(server_ctx_.get_ctx(), 0, 500000);  // 500ms

        // ── Receive/reply loop for this client ───────────────────────────
        while (running_.load()) {
            int rc = modbus_receive(server_ctx_.get_ctx(), query);

            if (rc > 0) {
                // ── Valid request — lock, reply, unlock ──────────────────
                std::lock_guard<std::mutex> lock(mtx_);

                int reply_rc = modbus_reply(
                    server_ctx_.get_ctx(),
                    query,
                    rc,
                    slave_ctx_.get_mapping()
                );

                if (reply_rc == -1) {
                    std::cerr << "[ModbusTCPDeviceSimulator] Reply error: "
                              << modbus_strerror(errno) << std::endl;
                }

                // Extract function code from TCP frame:
                // [MBAP header(7)] [function_code(1)] [data...]
                // The MBAP header is: TID(2) + PID(2) + Length(2) + UnitID(1)
                int function_code = query[7];

                if (request_callback_) {
                    request_callback_(function_code);
                }
            }
            else if (rc == -1) {
                if (!running_.load()) break;

                // Client disconnected or timeout
                if (errno == ECONNRESET || errno == ECONNREFUSED
#ifdef EPIPE
                    || errno == EPIPE
#endif
                ) {
                    std::cout << "[ModbusTCPDeviceSimulator] Client disconnected"
                              << std::endl;
                    break;  // Go back to accepting a new client
                }

                // ETIMEDOUT is expected — just loop back
                if (errno != ETIMEDOUT
#ifdef EBADF
                    && errno != EBADF
#endif
                ) {
                    std::cerr << "[ModbusTCPDeviceSimulator] Receive error: "
                              << modbus_strerror(errno) << std::endl;
                }
            }
            else {
                // rc == 0: connection closed by client
                std::cout << "[ModbusTCPDeviceSimulator] Client disconnected"
                          << std::endl;
                break;
            }
        }

        // Disconnect current client, ready for next one
        server_ctx_.disconnect();
    }
}
