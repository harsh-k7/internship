#pragma once

#include <modbus.h>

#include <stdexcept>
#include <string>
#include <unistd.h>   // ::close()

/**
 * @brief Serial port configuration for the Modbus RTU connection.
 */
struct SerialConfig {
    std::string port;       ///< Serial port path, e.g. "/tmp/dev1_sim"
    int         baud_rate;  ///< Baud rate, e.g. 9600, 115200
    char        parity;     ///< 'N' (none), 'E' (even), 'O' (odd)
    int         data_bits;  ///< 5, 6, 7, or 8
    int         stop_bits;  ///< 1 or 2
    int         slave_id;   ///< Modbus slave address (1–247)
};

/**
 * @brief Owns the libmodbus RTU context (`modbus_t`).
 *
 * Handles creation, slave-ID assignment, connection, and teardown of the
 * serial Modbus context.  RAII-managed — the context is freed on destruction.
 */
class ModbusServerContext {
public:
    /**
     * @brief Create the RTU context from the given serial configuration.
     * @param config  Serial port parameters.
     * @throws std::runtime_error if the context cannot be created.
     */
    explicit ModbusServerContext(const SerialConfig& config)
        : ctx_(nullptr), config_(config)
    {
        ctx_ = modbus_new_rtu(
            config.port.c_str(),
            config.baud_rate,
            config.parity,
            config.data_bits,
            config.stop_bits
        );

        if (!ctx_) {
            throw std::runtime_error(
                "ModbusServerContext: failed to create RTU context on " + config.port
            );
        }

        if (modbus_set_slave(ctx_, config.slave_id) == -1) {
            modbus_free(ctx_);
            ctx_ = nullptr;
            throw std::runtime_error(
                "ModbusServerContext: failed to set slave ID " +
                std::to_string(config.slave_id)
            );
        }
    }

    ~ModbusServerContext() {
        disconnect();
        if (ctx_) {
            modbus_free(ctx_);
            ctx_ = nullptr;
        }
    }

    // Non-copyable, movable
    ModbusServerContext(const ModbusServerContext&) = delete;
    ModbusServerContext& operator=(const ModbusServerContext&) = delete;

    ModbusServerContext(ModbusServerContext&& other) noexcept
        : ctx_(other.ctx_), config_(std::move(other.config_)), connected_(other.connected_)
    {
        other.ctx_       = nullptr;
        other.connected_ = false;
    }

    ModbusServerContext& operator=(ModbusServerContext&& other) noexcept {
        if (this != &other) {
            disconnect();
            if (ctx_) modbus_free(ctx_);
            ctx_       = other.ctx_;
            config_    = std::move(other.config_);
            connected_ = other.connected_;
            other.ctx_       = nullptr;
            other.connected_ = false;
        }
        return *this;
    }

    /**
     * @brief Open the serial connection.
     * @throws std::runtime_error on failure.
     */
    void connect() {
        if (connected_) return;
        if (modbus_connect(ctx_) == -1) {
            throw std::runtime_error(
                "ModbusServerContext: connection failed on " + config_.port +
                " — " + modbus_strerror(errno)
            );
        }
        connected_ = true;
    }

    /// Close the serial connection (safe to call multiple times).
    /// We force-close the underlying fd ourselves so that any blocking
    /// modbus_receive() call in the server thread returns EBADF immediately
    /// instead of waiting for the configured byte timeout.
    void disconnect() {
        if (connected_ && ctx_) {
            // Grab the raw fd *before* modbus_close() potentially invalidates it.
            int fd = modbus_get_socket(ctx_);
            modbus_close(ctx_);
            if (fd >= 0) ::close(fd);   // <─ wakes any blocked read() instantly
            connected_ = false;
        }
    }

    bool is_connected() const { return connected_; }

    /// Raw libmodbus context pointer (used by the server loop).
    modbus_t*       get_ctx()       { return ctx_; }
    const modbus_t* get_ctx() const { return ctx_; }

    const SerialConfig& get_config() const { return config_; }

private:
    modbus_t*    ctx_;
    SerialConfig config_;
    bool         connected_ = false;
};
