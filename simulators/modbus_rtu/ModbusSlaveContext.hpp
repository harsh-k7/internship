#pragma once

#include <modbus.h>

#include <cstdint>
#include <iomanip>
#include <iostream>
#include <map>
#include <stdexcept>
#include <string>

/**
 * @brief Configuration for the number and initial values of each register type.
 *
 * All registers default to 0. You only need to specify initial values for the
 * addresses you care about (sparse initialisation).
 *
 * Example:
 * @code
 *   RegisterConfig cfg;
 *   cfg.num_input_registers = 255;
 *   cfg.input_register_init_values = {
 *       {0,  2200},   // Voltage
 *       {1,  1500},   // Current
 *       {50, 100},    // SOC
 *   };
 * @endcode
 */
struct RegisterConfig {
    int num_coils              = 0;
    int num_discrete_inputs    = 0;
    int num_holding_registers  = 0;
    int num_input_registers    = 0;

    /// address → value (true/false)
    std::map<int, bool>     coil_init_values;
    /// address → value (true/false)
    std::map<int, bool>     discrete_input_init_values;
    /// address → value (0–65535)
    std::map<int, uint16_t> holding_register_init_values;
    /// address → value (0–65535)
    std::map<int, uint16_t> input_register_init_values;
};

/**
 * @brief Owns the Modbus register data store (`modbus_mapping_t`).
 *
 * This class allocates the mapping, applies sparse initial values, and exposes
 * getters / setters for every register type.  It is **not** thread-safe on its
 * own — the owning `ModbusRTUDeviceSimulator` provides synchronisation.
 */
class ModbusSlaveContext {
public:
    /**
     * @brief Construct the slave context and allocate the register map.
     * @param config  Register counts and optional sparse initial values.
     * @throws std::runtime_error if libmodbus allocation fails.
     */
    explicit ModbusSlaveContext(const RegisterConfig& config)
        : config_(config), mapping_(nullptr)
    {
        mapping_ = modbus_mapping_new(
            config.num_coils,
            config.num_discrete_inputs,
            config.num_holding_registers,
            config.num_input_registers
        );

        if (!mapping_) {
            throw std::runtime_error("ModbusSlaveContext: failed to allocate modbus_mapping_t");
        }

        apply_initial_values();
    }

    ~ModbusSlaveContext() {
        if (mapping_) {
            modbus_mapping_free(mapping_);
            mapping_ = nullptr;
        }
    }

    // Non-copyable, movable
    ModbusSlaveContext(const ModbusSlaveContext&) = delete;
    ModbusSlaveContext& operator=(const ModbusSlaveContext&) = delete;

    ModbusSlaveContext(ModbusSlaveContext&& other) noexcept
        : config_(std::move(other.config_)), mapping_(other.mapping_)
    {
        other.mapping_ = nullptr;
    }

    ModbusSlaveContext& operator=(ModbusSlaveContext&& other) noexcept {
        if (this != &other) {
            if (mapping_) modbus_mapping_free(mapping_);
            config_  = std::move(other.config_);
            mapping_ = other.mapping_;
            other.mapping_ = nullptr;
        }
        return *this;
    }

    // ── Raw mapping access (used by the server loop) ──────────────────────

    modbus_mapping_t* get_mapping() { return mapping_; }
    const modbus_mapping_t* get_mapping() const { return mapping_; }

    // ── Coils ─────────────────────────────────────────────────────────────

    void set_coil(int address, bool value) {
        validate_address("coil", address, config_.num_coils);
        mapping_->tab_bits[address] = value ? 1 : 0;
    }

    bool get_coil(int address) const {
        validate_address("coil", address, config_.num_coils);
        return mapping_->tab_bits[address] != 0;
    }

    // ── Discrete Inputs ───────────────────────────────────────────────────

    void set_discrete_input(int address, bool value) {
        validate_address("discrete_input", address, config_.num_discrete_inputs);
        mapping_->tab_input_bits[address] = value ? 1 : 0;
    }

    bool get_discrete_input(int address) const {
        validate_address("discrete_input", address, config_.num_discrete_inputs);
        return mapping_->tab_input_bits[address] != 0;
    }

    // ── Holding Registers ─────────────────────────────────────────────────

    void set_holding_register(int address, uint16_t value) {
        validate_address("holding_register", address, config_.num_holding_registers);
        mapping_->tab_registers[address] = value;
    }

    uint16_t get_holding_register(int address) const {
        validate_address("holding_register", address, config_.num_holding_registers);
        return mapping_->tab_registers[address];
    }

    // ── Input Registers ───────────────────────────────────────────────────

    void set_input_register(int address, uint16_t value) {
        validate_address("input_register", address, config_.num_input_registers);
        mapping_->tab_input_registers[address] = value;
    }

    uint16_t get_input_register(int address) const {
        validate_address("input_register", address, config_.num_input_registers);
        return mapping_->tab_input_registers[address];
    }

    // ── Register dump ─────────────────────────────────────────────────────

    /// Print all coil values to stdout.
    void print_coils() const {
        std::cout << "── Coils (" << config_.num_coils << ") ──" << std::endl;
        if (config_.num_coils == 0) {
            std::cout << "  (none configured)" << std::endl;
            return;
        }
        for (int i = 0; i < config_.num_coils; ++i) {
            std::cout << "  [" << std::setw(5) << i << "] "
                      << (mapping_->tab_bits[i] ? "ON" : "OFF") << std::endl;
        }
    }

    /// Print all discrete input values to stdout.
    void print_discrete_inputs() const {
        std::cout << "── Discrete Inputs (" << config_.num_discrete_inputs << ") ──" << std::endl;
        if (config_.num_discrete_inputs == 0) {
            std::cout << "  (none configured)" << std::endl;
            return;
        }
        for (int i = 0; i < config_.num_discrete_inputs; ++i) {
            std::cout << "  [" << std::setw(5) << i << "] "
                      << (mapping_->tab_input_bits[i] ? "ON" : "OFF") << std::endl;
        }
    }

    /// Print all holding register values to stdout.
    void print_holding_registers() const {
        std::cout << "── Holding Registers (" << config_.num_holding_registers << ") ──" << std::endl;
        if (config_.num_holding_registers == 0) {
            std::cout << "  (none configured)" << std::endl;
            return;
        }
        for (int i = 0; i < config_.num_holding_registers; ++i) {
            std::cout << "  [" << std::setw(5) << i << "] "
                      << std::setw(5) << mapping_->tab_registers[i] << std::endl;
        }
    }

    /// Print all input register values to stdout.
    void print_input_registers() const {
        std::cout << "── Input Registers (" << config_.num_input_registers << ") ──" << std::endl;
        if (config_.num_input_registers == 0) {
            std::cout << "  (none configured)" << std::endl;
            return;
        }
        for (int i = 0; i < config_.num_input_registers; ++i) {
            std::cout << "  [" << std::setw(5) << i << "] "
                      << std::setw(5) << mapping_->tab_input_registers[i] << std::endl;
        }
    }

private:
    RegisterConfig    config_;
    modbus_mapping_t* mapping_;

    /// Apply sparse initial values from the config to the allocated mapping.
    void apply_initial_values() {
        for (const auto& [addr, val] : config_.coil_init_values) {
            set_coil(addr, val);
        }
        for (const auto& [addr, val] : config_.discrete_input_init_values) {
            set_discrete_input(addr, val);
        }
        for (const auto& [addr, val] : config_.holding_register_init_values) {
            set_holding_register(addr, val);
        }
        for (const auto& [addr, val] : config_.input_register_init_values) {
            set_input_register(addr, val);
        }
    }

    /// Throw if an address is out of range.
    static void validate_address(const std::string& type, int address, int count) {
        if (address < 0 || address >= count) {
            throw std::out_of_range(
                "ModbusSlaveContext: " + type + " address " +
                std::to_string(address) + " out of range [0, " +
                std::to_string(count - 1) + "]"
            );
        }
    }
};
