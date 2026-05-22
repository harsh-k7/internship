#pragma once

#include "../simulators/custom_rs485/CustomRS485DeviceSimulator.hpp"
#include "../simulators/modbus_rtu/ModbusRTUDeviceSimulator.hpp"
#include "../simulators/modbus_tcp/ModbusTCPDeviceSimulator.hpp"

#include <atomic>
#include <cstdint>
#include <memory>
#include <random>
#include <thread>

/**
 * @brief Orchestrates three Modbus device simulators (BMS, PCS, PLC)
 *        plus one custom RS485 HMI device, and a background physics
 *        simulation thread.
 *
 * The physics thread updates BMS and PCS registers every ~1 second with
 * realistic, slowly-varying values that mimic a real battery-inverter site.
 * The PLC registers are only modified by external Modbus TCP write commands.
 *
 * Device configuration:
 *   - BMS : RS485 RTU on /dev/ttyV1,    19200 8N1, slave ID 0
 *   - PCS : RS485 RTU on /dev/ttyV2,    9600  8N1, slave ID 1
 *   - PLC : Modbus TCP on 192.168.1.5:502,          unit ID 1
 *   - HMI : Custom RS485 on /dev/ttyV3, 9600
 *             RX 5AA50483300501   → TX 5AA50683300501013C
 */
class SiteSimulator {
public:
    SiteSimulator();
    ~SiteSimulator();

    SiteSimulator(const SiteSimulator&)            = delete;
    SiteSimulator& operator=(const SiteSimulator&) = delete;

    /// Start all device simulators and the physics simulation thread.
    void start();

    /// Stop the physics thread and all device simulators.
    void stop();

    /// Returns true if the simulation is actively running.
    bool is_running() const;

private:
    // ── Device simulators ────────────────────────────────────────────────
    std::unique_ptr<ModbusRTUDeviceSimulator>   bms_;
    std::unique_ptr<ModbusRTUDeviceSimulator>   pcs_;
    std::unique_ptr<ModbusTCPDeviceSimulator>   plc_;
    std::unique_ptr<CustomRS485DeviceSimulator> hmi_;  ///< HMI on /dev/ttyV3

    // ── Physics simulation thread ────────────────────────────────────────
    std::thread        sim_thread_;
    std::atomic<bool>  running_{false};

    void simulation_loop();
    void update_bms_registers();
    void update_pcs_registers();
    void log_simulation_state() const;

    // ── Simulation state (internal physics model) ────────────────────────
    double soc_;                  // State of Charge (%)
    double pack_voltage_;         // V
    double current_;              // A  (positive = charge, negative = discharge)
    double base_temp_;            // °C — base cell temperature
    bool   charging_;             // current direction flag
    double total_capacity_;       // Ah (fixed at 100)
    double remaining_capacity_;   // Ah

    double cell_voltages_[16];    // individual cell voltages (V)
    double cell_temps_[4];        // cell probe temperatures (°C)
    double env_temp_;             // environment temperature (°C)
    double power_temp_;           // power-stage temperature (°C)

    double grid_voltage_;         // V  (AC)
    double grid_frequency_;       // Hz
    double load_voltage_;         // V  (AC)
    double load_frequency_;       // Hz

    // RNG
    std::mt19937 rng_;

    // Tick counter for time-dependent effects (sinusoidal drift, etc.)
    uint64_t tick_count_;
};
