#pragma once

#include <modbus.h>

#include <stdexcept>
#include <string>
#ifndef _WIN32
#  include <unistd.h>   // ::close()
#else
#  include <winsock2.h>
#endif

/**
 * @brief TCP connection configuration for the Modbus TCP server.
 */
struct TcpConfig {
    std::string ip;         ///< Listen address, e.g. "0.0.0.0" or "127.0.0.1"
    int         port;       ///< TCP port, e.g. 502 (standard) or 1502 (unprivileged)
    int         slave_id;   ///< Modbus unit identifier (1–247), 0 or 255 for broadcast
};

/**
 * @brief Owns the libmodbus TCP context (`modbus_t`).
 *
 * Handles creation, slave-ID assignment, bind/listen, and teardown of the
 * TCP Modbus context.  RAII-managed — the context is freed on destruction.
 *
 * After construction, call `listen()` to bind the socket, then `accept()`
 * to wait for a client connection.  `disconnect()` closes the accepted client
 * socket (but keeps the listen socket open for re-accepting).
 */
class ModbusTCPServerContext {
public:
    /**
     * @brief Create the TCP context from the given configuration.
     * @param config  IP address, port, and slave ID.
     * @throws std::runtime_error if the context cannot be created.
     */
    explicit ModbusTCPServerContext(const TcpConfig& config)
        : ctx_(nullptr), config_(config)
    {
        ctx_ = modbus_new_tcp(config.ip.c_str(), config.port);

        if (!ctx_) {
            throw std::runtime_error(
                "ModbusTCPServerContext: failed to create TCP context on " +
                config.ip + ":" + std::to_string(config.port)
            );
        }

        if (modbus_set_slave(ctx_, config.slave_id) == -1) {
            modbus_free(ctx_);
            ctx_ = nullptr;
            throw std::runtime_error(
                "ModbusTCPServerContext: failed to set slave ID " +
                std::to_string(config.slave_id)
            );
        }
    }

    ~ModbusTCPServerContext() {
        disconnect();
        close_listen_socket();
        if (ctx_) {
            modbus_free(ctx_);
            ctx_ = nullptr;
        }
    }

    // Non-copyable, movable
    ModbusTCPServerContext(const ModbusTCPServerContext&) = delete;
    ModbusTCPServerContext& operator=(const ModbusTCPServerContext&) = delete;

    ModbusTCPServerContext(ModbusTCPServerContext&& other) noexcept
        : ctx_(other.ctx_)
        , config_(std::move(other.config_))
        , listen_socket_(other.listen_socket_)
        , client_socket_(other.client_socket_)
    {
        other.ctx_           = nullptr;
        other.listen_socket_ = -1;
        other.client_socket_ = -1;
    }

    ModbusTCPServerContext& operator=(ModbusTCPServerContext&& other) noexcept {
        if (this != &other) {
            disconnect();
            close_listen_socket();
            if (ctx_) modbus_free(ctx_);

            ctx_           = other.ctx_;
            config_        = std::move(other.config_);
            listen_socket_ = other.listen_socket_;
            client_socket_ = other.client_socket_;

            other.ctx_           = nullptr;
            other.listen_socket_ = -1;
            other.client_socket_ = -1;
        }
        return *this;
    }

    /**
     * @brief Bind and listen on the configured IP:port.
     * @param max_connections  Maximum pending connections (default 1).
     * @throws std::runtime_error on failure.
     */
    void listen(int max_connections = 1) {
        if (listen_socket_ != -1) return;  // already listening

        listen_socket_ = modbus_tcp_listen(ctx_, max_connections);
        if (listen_socket_ == -1) {
            throw std::runtime_error(
                "ModbusTCPServerContext: listen failed on " +
                config_.ip + ":" + std::to_string(config_.port) +
                " — " + modbus_strerror(errno)
            );
        }
    }

    /**
     * @brief Accept a single client connection (blocks until a client connects).
     * @throws std::runtime_error on failure.
     */
    void accept() {
        if (listen_socket_ == -1) {
            throw std::runtime_error(
                "ModbusTCPServerContext: must call listen() before accept()"
            );
        }

        client_socket_ = modbus_tcp_accept(ctx_, &listen_socket_);
        if (client_socket_ == -1) {
            throw std::runtime_error(
                "ModbusTCPServerContext: accept failed — " +
                std::string(modbus_strerror(errno))
            );
        }
    }

    /// Close the accepted client connection (safe to call multiple times).
    /// We force-close the underlying fd ourselves so that any blocking
    /// modbus_receive() in the server thread wakes up immediately (EBADF)
    /// rather than waiting for the response timeout to expire.
    void disconnect() {
        if (client_socket_ != -1 && ctx_) {
            int fd = modbus_get_socket(ctx_);
            modbus_close(ctx_);
            if (fd >= 0) {
#ifdef _WIN32
                ::closesocket(fd);
#else
                ::close(fd);
#endif
            }
            client_socket_ = -1;
        }
    }

    /// Close the listening socket.
    void close_listen_socket() {
        if (listen_socket_ != -1) {
#ifdef _WIN32
            closesocket(listen_socket_);
#else
            ::close(listen_socket_);
#endif
            listen_socket_ = -1;
        }
    }

    bool has_client() const { return client_socket_ != -1; }

    /// Raw libmodbus context pointer (used by the server loop).
    modbus_t*       get_ctx()       { return ctx_; }
    const modbus_t* get_ctx() const { return ctx_; }

    int get_listen_socket() const { return listen_socket_; }
    int get_client_socket() const { return client_socket_; }

    const TcpConfig& get_config() const { return config_; }

private:
    modbus_t*  ctx_;
    TcpConfig  config_;
    int        listen_socket_ = -1;
    int        client_socket_ = -1;
};
