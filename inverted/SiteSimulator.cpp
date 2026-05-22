#include "SiteSimulator.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>

// ═════════════════════════════════════════════════════════════════════════════
//  BMS register address constants
// ═════════════════════════════════════════════════════════════════════════════

namespace bms_addr {
    constexpr int BMS_IDENTITY = 5908;

    // ── Input register bases (FC 04) ─────────────────────────────────────
    constexpr int OVERALL_BASE = 0x1000;  // 4096  — 18 registers
    constexpr int CELL_BASE    = 0x1100;  // 4352  — 26 registers

    // Overall info offsets (added to OVERALL_BASE)
    constexpr int PACK_VOLTAGE         = 0;
    constexpr int CURRENT              = 1;
    constexpr int REMAINING_CAPACITY   = 2;
    constexpr int TOTAL_CAPACITY       = 3;
    constexpr int TOTAL_DISCHARGE_CAP  = 4;
    constexpr int SOC                  = 5;
    constexpr int SOH                  = 6;
    constexpr int CYCLE                = 7;
    constexpr int AVG_CELL_VOLTAGE     = 8;
    constexpr int AVG_CELL_TEMP        = 9;
    constexpr int MAX_CELL_VOLTAGE     = 10;
    constexpr int MIN_CELL_VOLTAGE     = 11;
    constexpr int MAX_CELL_TEMP        = 12;
    constexpr int MIN_CELL_TEMP        = 13;
    // offset 14 skipped
    constexpr int MAX_DISCHARGE_CURRENT = 15;
    constexpr int MAX_CHARGE_CURRENT    = 16;

    // ── Coil base (FC 01) ────────────────────────────────────────────────
    constexpr int ALERT_BASE = 0x1200;  // 4608  — 144 coils

    // System state coils (offsets from ALERT_BASE)
    constexpr int STATE_DISCHARGE = 64;
    constexpr int STATE_CHARGE    = 65;
    constexpr int STATE_FLOAT     = 66;
    constexpr int STATE_FULL      = 67;
    constexpr int STATE_STANDBY   = 68;
    constexpr int STATE_OFF       = 69;

    // FET status coils
    constexpr int FET_DISCHARGE    = 120;
    constexpr int FET_CHARGE       = 121;
    constexpr int FET_CURRENT_LIM  = 122;
    constexpr int FET_HEATING      = 123;

    // ── Holding registers (write commands) ───────────────────────────────
    constexpr int DISCHARGE_MOSFET_REG = 0x1510;  // 5392
    constexpr int CHARGE_MOSFET_REG    = 0x1511;  // 5393
}

// ═════════════════════════════════════════════════════════════════════════════
//  PCS register address constants
// ═════════════════════════════════════════════════════════════════════════════

namespace pcs_addr {
    constexpr int PCS_IDENTITY = 38;

    constexpr int LOAD_FREQUENCY = 192;
    constexpr int LOAD_VOLTAGE   = 157;
    constexpr int LOAD_CURRENT   = 179;
    constexpr int LOAD_POWER     = 178;
    constexpr int GRID_FREQUENCY = 79;
    constexpr int GRID_VOLTAGE   = 150;
    constexpr int GRID_CURRENT   = 160;
    constexpr int GRID_POWER     = 167;
}

// ═════════════════════════════════════════════════════════════════════════════
//  Helpers
// ═════════════════════════════════════════════════════════════════════════════

/// Encode a Celsius temperature into the BMS raw register format.
/// Decode formula:  °C = (raw − 2731) / 10.0
/// Encode formula:  raw = °C × 10 + 2731
static uint16_t encode_bms_temp(double celsius) {
    return static_cast<uint16_t>(std::round(celsius * 10.0 + 2731.0));
}

/// Encode a signed double as int16_t reinterpreted as uint16_t.
static uint16_t encode_signed(double value, double multiplier) {
    int16_t raw = static_cast<int16_t>(std::round(value * multiplier));
    return static_cast<uint16_t>(raw);
}

// ═════════════════════════════════════════════════════════════════════════════
//  Construction / Destruction
// ═════════════════════════════════════════════════════════════════════════════

SiteSimulator::SiteSimulator()
    : soc_(80.0)
    , pack_voltage_(51.5)
    , current_(-15.0)
    , base_temp_(25.0)
    , charging_(false)
    , total_capacity_(100.0)
    , remaining_capacity_(80.0)
    , grid_voltage_(230.0)
    , grid_frequency_(50.0)
    , load_voltage_(230.0)
    , load_frequency_(50.0)
    , rng_(std::random_device{}())
    , tick_count_(0)
{
    // Seed cell voltages
    double avg_cell = pack_voltage_ / 16.0;
    for (int i = 0; i < 16; ++i) cell_voltages_[i] = avg_cell;

    // Seed temperatures
    for (int i = 0; i < 4; ++i) cell_temps_[i] = base_temp_;
    env_temp_   = base_temp_ - 2.0;
    power_temp_ = base_temp_ + 5.0;

    // ── BMS ── RS485 RTU on /dev/ttyV1 19200 8N1, slave 0 ────────────
    SerialConfig bms_serial{"/dev/ttyV1", 19200, 'N', 8, 1, 0};

    RegisterConfig bms_regs;
    bms_regs.num_coils             = 4752;   // ALERT_BASE(0x1200=4608) + 144 coils  → last addr 4751
    bms_regs.num_input_registers   = 5909;   // BMS_IDENTITY(5908) is highest addr   → needs 5908+1
    bms_regs.num_holding_registers = 5394;   // CHARGE_MOSFET_REG(0x1511=5393)+1     → needs 5393+1

    bms_ = std::make_unique<ModbusRTUDeviceSimulator>(bms_serial, bms_regs);

    // ── PCS ── RS485 RTU on /dev/ttyV2, 9600 8N1, slave 1 ────────────
    SerialConfig pcs_serial{"/dev/ttyV2", 9600, 'N', 8, 1, 1};

    RegisterConfig pcs_regs;
    pcs_regs.num_holding_registers = 193;    // max addr 192

    pcs_ = std::make_unique<ModbusRTUDeviceSimulator>(pcs_serial, pcs_regs);

    // ── HMI ── Custom RS485 on /dev/ttyV3, 9600 baud ───────────────────
    //  Protocol: fixed-frame, no Modbus CRC.
    //  RX: 5A A5 04 83 33 05 01          (7 bytes)
    //  TX: 5A A5 06 83 33 05 01 01 3C    (9 bytes)
    hmi_ = std::make_unique<CustomRS485DeviceSimulator>("/dev/ttyV3", 115200);
    hmi_->add_rule(
        /* command  */ {0x5A, 0xA5, 0x04, 0x83, 0x30, 0x05, 0x01},
        /* response */ {0x5A, 0xA5, 0x06, 0x83, 0x30, 0x05, 0x01, 0x00, 0x00}
    );
    hmi_->set_default_response({0x5A, 0xA5, 0x03, 0x82, 0x4F, 0x4B});


    // ── PLC ── Modbus TCP on 192.168.1.5:502, unit 1 ────────────────────
    TcpConfig plc_tcp{"192.168.1.5", 502, 1};

    RegisterConfig plc_regs;
    plc_regs.num_holding_registers = 3;      // registers 0–2

    plc_ = std::make_unique<ModbusTCPDeviceSimulator>(plc_tcp, plc_regs);
}

SiteSimulator::~SiteSimulator() {
    stop();
}

// ═════════════════════════════════════════════════════════════════════════════
//  Lifecycle
// ═════════════════════════════════════════════════════════════════════════════

void SiteSimulator::start() {
    if (running_.load()) return;

    std::cout << "\n"
              << "╔══════════════════════════════════════════════════════╗\n"
              << "║          SiteSimulator  —  Starting Up               ║\n"
              << "╚══════════════════════════════════════════════════════╝\n"
              << std::endl;

    // Start all device simulators (each spawns its own server thread)
    bms_->start();
    pcs_->start();
    plc_->start();
    hmi_->start();

    // Write initial register values before any master connects
    update_bms_registers();
    update_pcs_registers();

    // Start the physics simulation thread
    running_.store(true);
    sim_thread_ = std::thread(&SiteSimulator::simulation_loop, this);

    std::cout << "[SiteSimulator] Physics simulation thread started (1 s tick)\n"
              << std::endl;
}

void SiteSimulator::stop() {
    if (!running_.load()) return;

    std::cout << "\n[SiteSimulator] Shutting down …" << std::endl;

    running_.store(false);

    // Wait for the physics thread first (max 100 ms — its sleep granularity).
    if (sim_thread_.joinable()) {
        sim_thread_.join();
    }

    // Stop all four device simulators IN PARALLEL.
    // Each stop() signals its thread, closes the fd/socket, then joins.
    // Doing this sequentially would stack their timeout waits (~500 ms × 4).
    // In parallel, total wait ≈ max(individual waits) ≈ 500 ms.
    std::thread t_bms([&] { bms_->stop(); });
    std::thread t_pcs([&] { pcs_->stop(); });
    std::thread t_plc([&] { plc_->stop(); });
    std::thread t_hmi([&] { hmi_->stop(); });

    t_bms.join();
    t_pcs.join();
    t_plc.join();
    t_hmi.join();

    std::cout << "[SiteSimulator] All devices stopped.\n" << std::endl;
}

bool SiteSimulator::is_running() const {
    return running_.load();
}

// ═════════════════════════════════════════════════════════════════════════════
//  Simulation loop  (background thread — 1 s watchdog-style tick)
// ═════════════════════════════════════════════════════════════════════════════

void SiteSimulator::simulation_loop() {
    // Noise distributions
    std::uniform_real_distribution<double> noise_small(-0.5, 0.5);
    std::uniform_real_distribution<double> noise_cell(-0.005, 0.005);   // ±5 mV
    std::uniform_real_distribution<double> noise_volt(-2.0, 2.0);       // ±2 V AC
    std::uniform_real_distribution<double> noise_freq(-0.1, 0.1);       // ±0.1 Hz

    while (running_.load()) {

        // ── 1. Update SOC ────────────────────────────────────────────────
        double delta_soc;
        if (charging_) {
            current_  = 10.0 + noise_small(rng_);      // positive = charging
            delta_soc = 0.05;
        } else {
            current_  = -(15.0 + noise_small(rng_));    // negative = discharging
            delta_soc = -0.1;
        }

        soc_ += delta_soc;
        soc_  = std::clamp(soc_, 0.0, 100.0);

        // Toggle direction at boundaries
        if (soc_ <= 20.0)  charging_ = true;
        if (soc_ >= 90.0)  charging_ = false;

        // ── 2. Pack voltage  (linear model: 44 V @ 0 % → 54.6 V @ 100 %)
        pack_voltage_ = 44.0 + (soc_ / 100.0) * 10.6;

        // ── 3. Remaining capacity ────────────────────────────────────────
        remaining_capacity_ = total_capacity_ * (soc_ / 100.0);

        // ── 4. Cell voltages  (pack / 16  ± 5 mV jitter) ────────────────
        double avg_cell_v = pack_voltage_ / 16.0;
        for (int i = 0; i < 16; ++i) {
            cell_voltages_[i] = avg_cell_v + noise_cell(rng_);
        }

        // ── 5. Temperatures  (sinusoidal drift + jitter) ────────────────
        double t = static_cast<double>(tick_count_);
        base_temp_ = 25.0 + 3.0 * std::sin(t * 0.01);

        for (int i = 0; i < 4; ++i) {
            cell_temps_[i] = base_temp_ + noise_small(rng_) * 0.3;
        }
        env_temp_   = base_temp_ - 2.0 + noise_small(rng_) * 0.2;
        power_temp_ = base_temp_ + 5.0 + noise_small(rng_) * 0.5;

        // ── 6. PCS / grid values ─────────────────────────────────────────
        grid_voltage_   = 230.0 + noise_volt(rng_);
        grid_frequency_ = 50.0  + noise_freq(rng_);
        load_voltage_   = 230.0 + noise_volt(rng_);
        load_frequency_ = 50.0  + noise_freq(rng_);

        // ── 7. Write registers ───────────────────────────────────────────
        update_bms_registers();
        update_pcs_registers();

        // ── 8. Periodic log (every 100 ticks) ────────────────────────────
        if (tick_count_ % 100 == 0) {
            log_simulation_state();
        }

        ++tick_count_;

        // ── 9. Sleep ~100 ms for responsive shutdown ──────
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

// ═════════════════════════════════════════════════════════════════════════════
//  BMS register update
// ═════════════════════════════════════════════════════════════════════════════

void SiteSimulator::update_bms_registers() {
    using namespace bms_addr;

    // ── Identity ─────────────────────────────────────────────────────────
    bms_->set_input_register(BMS_IDENTITY, 12594);

    const int OB = OVERALL_BASE;   // 0x1000 = 4096
    const int CB = CELL_BASE;      // 0x1100 = 4352
    const int AB = ALERT_BASE;     // 0x1200 = 4608

    // ── Overall info (input registers at 0x1000) ─────────────────────────
    bms_->set_input_register(OB + PACK_VOLTAGE,
        static_cast<uint16_t>(std::round(pack_voltage_ * 100.0)));

    bms_->set_input_register(OB + CURRENT,
        encode_signed(current_, 100.0));

    bms_->set_input_register(OB + REMAINING_CAPACITY,
        static_cast<uint16_t>(std::round(remaining_capacity_ * 100.0)));

    bms_->set_input_register(OB + TOTAL_CAPACITY,
        static_cast<uint16_t>(std::round(total_capacity_ * 100.0)));  // 10000

    bms_->set_input_register(OB + TOTAL_DISCHARGE_CAP, 500);          // 500 Ah lifetime

    bms_->set_input_register(OB + SOC,
        static_cast<uint16_t>(std::round(soc_ * 10.0)));

    bms_->set_input_register(OB + SOH, 980);                          // 98.0 %

    bms_->set_input_register(OB + CYCLE, 120);                        // 120 cycles

    // Average cell voltage
    double avg_cell_v = pack_voltage_ / 16.0;
    bms_->set_input_register(OB + AVG_CELL_VOLTAGE,
        static_cast<uint16_t>(std::round(avg_cell_v * 1000.0)));

    // Temperatures
    bms_->set_input_register(OB + AVG_CELL_TEMP,    encode_bms_temp(base_temp_));

    double max_cell_v = *std::max_element(cell_voltages_, cell_voltages_ + 16);
    double min_cell_v = *std::min_element(cell_voltages_, cell_voltages_ + 16);
    bms_->set_input_register(OB + MAX_CELL_VOLTAGE,
        static_cast<uint16_t>(std::round(max_cell_v * 1000.0)));
    bms_->set_input_register(OB + MIN_CELL_VOLTAGE,
        static_cast<uint16_t>(std::round(min_cell_v * 1000.0)));

    double max_cell_t = *std::max_element(cell_temps_, cell_temps_ + 4);
    double min_cell_t = *std::min_element(cell_temps_, cell_temps_ + 4);
    bms_->set_input_register(OB + MAX_CELL_TEMP, encode_bms_temp(max_cell_t));
    bms_->set_input_register(OB + MIN_CELL_TEMP, encode_bms_temp(min_cell_t));

    bms_->set_input_register(OB + MAX_DISCHARGE_CURRENT, 50);         // 50 A
    bms_->set_input_register(OB + MAX_CHARGE_CURRENT,    30);         // 30 A

    // ── Cell info (input registers at 0x1100) ────────────────────────────
    for (int i = 0; i < 16; ++i) {
        bms_->set_input_register(CB + i,
            static_cast<uint16_t>(std::round(cell_voltages_[i] * 1000.0)));
    }

    for (int i = 0; i < 4; ++i) {
        bms_->set_input_register(CB + 16 + i, encode_bms_temp(cell_temps_[i]));
    }

    // offsets 20–23 skipped
    bms_->set_input_register(CB + 24, encode_bms_temp(env_temp_));
    bms_->set_input_register(CB + 25, encode_bms_temp(power_temp_));

    // ── Alert coils (at 0x1200) ──────────────────────────────────────────

    // Clear all system state coils first
    for (int c : {STATE_DISCHARGE, STATE_CHARGE, STATE_FLOAT,
                  STATE_FULL, STATE_STANDBY, STATE_OFF}) {
        bms_->set_coil(AB + c, false);
    }

    // Set active state
    if (charging_) {
        bms_->set_coil(AB + STATE_CHARGE, true);
    } else {
        bms_->set_coil(AB + STATE_DISCHARGE, true);
    }

    // FETs — both ON by default
    bms_->set_coil(AB + FET_DISCHARGE,   true);
    bms_->set_coil(AB + FET_CHARGE,      true);
    bms_->set_coil(AB + FET_CURRENT_LIM, false);
    bms_->set_coil(AB + FET_HEATING,     false);
}

// ═════════════════════════════════════════════════════════════════════════════
//  PCS register update
// ═════════════════════════════════════════════════════════════════════════════

void SiteSimulator::update_pcs_registers() {
    using namespace pcs_addr;

    // ── Identity ─────────────────────────────────────────────────────────
    pcs_->set_holding_register(PCS_IDENTITY, 0);
    
    // Derive load power from battery DC side  (simple efficiency model)
    double dc_power    = std::abs(current_) * pack_voltage_;
    double load_power  = dc_power * 0.95;                       // 95 % inverter eff.
    double load_current = (load_voltage_ > 0.0)
                              ? load_power / load_voltage_
                              : 0.0;

    // Grid power — small residual exchange
    double grid_power   = load_power * 0.05;                    // ~5 % from grid
    double grid_current = (grid_voltage_ > 0.0)
                              ? grid_power / grid_voltage_
                              : 0.0;

    // Sign convention: load current follows charge/discharge direction
    if (!charging_) load_current = -load_current;

    pcs_->set_holding_register(LOAD_FREQUENCY,
        static_cast<uint16_t>(std::round(load_frequency_ * 100.0)));

    pcs_->set_holding_register(LOAD_VOLTAGE,
        static_cast<uint16_t>(std::round(load_voltage_ * 10.0)));

    pcs_->set_holding_register(LOAD_CURRENT,
        encode_signed(load_current, 100.0));

    pcs_->set_holding_register(LOAD_POWER,
        static_cast<uint16_t>(std::round(load_power)));

    pcs_->set_holding_register(GRID_FREQUENCY,
        static_cast<uint16_t>(std::round(grid_frequency_ * 100.0)));

    pcs_->set_holding_register(GRID_VOLTAGE,
        static_cast<uint16_t>(std::round(grid_voltage_ * 10.0)));

    pcs_->set_holding_register(GRID_CURRENT,
        encode_signed(grid_current, 100.0));

    pcs_->set_holding_register(GRID_POWER,
        static_cast<uint16_t>(std::round(grid_power)));
}

// ═════════════════════════════════════════════════════════════════════════════
//  Periodic console log
// ═════════════════════════════════════════════════════════════════════════════

void SiteSimulator::log_simulation_state() const {
    std::cout << std::fixed << std::setprecision(2)
              << "[SIM] tick=" << tick_count_
              << "  SOC=" << soc_ << "%"
              << "  V=" << pack_voltage_ << "V"
              << "  I=" << current_ << "A"
              << "  T=" << base_temp_ << "°C"
              << "  Grid=" << grid_voltage_ << "V/" << grid_frequency_ << "Hz"
              << (charging_ ? "  [CHARGING]" : "  [DISCHARGING]")
              << std::endl;
}
