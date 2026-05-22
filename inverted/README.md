# BMS Register and Commands - RS485 Modbus RTU Device
// ============================================================================
// Static key definitions
//
// Register map (decoded from BMS Modbus RTU commands):
//
// ── battery_overall_info (FC 04, 18 input registers at 0x1000 = 4096) ──
//
//   Parameter                   | Offset | Signed | Subtract | Divisor
//   ----------------------------|--------|--------|----------|--------
//   Pack Voltage (V)            |   0    |   no   |    0     | 100.0
//   Current (A)                 |   1    |  yes   |    0     | 100.0
//   Remaining Capacity (Ah)     |   2    |   no   |    0     | 100.0
//   Total Capacity (Ah)         |   3    |   no   |    0     | 100.0
//   Total Discharge Cap (Ah)    |   4    |   no   |    0     | 1.0
//   SOC (%)                     |   5    |   no   |    0     | 10.0
//   SOH (%)                     |   6    |   no   |    0     | 10.0
//   Cycle                       |   7    |   no   |    0     | 1.0
//   Avg Cell Voltage (V)        |   8    |   no   |    0     | 1000.0
//   Avg Cell Temperature (°C)   |   9    |   no   |  2731    | 10.0
//   Max Cell Voltage (V)        |  10    |   no   |    0     | 1000.0
//   Min Cell Voltage (V)        |  11    |   no   |    0     | 1000.0
//   Max Cell Temperature (°C)   |  12    |   no   |  2731    | 10.0
//   Min Cell Temperature (°C)   |  13    |   no   |  2731    | 10.0
//   (skip offset 14)            |        |        |          |
//   Max Discharge Current (A)   |  15    |   no   |    0     | 1.0
//   Max Charge Current (A)      |  16    |   no   |    0     | 1.0
//
// ── battery_cell_info (FC 04, 26 input registers at 0x1100 = 4352) ──
//
//   Cell 1–16 Voltage (V)       | 0–15   |   no   |    0     | 1000.0
//   Cell Temperature 1–4 (°C)   | 16–19  |   no   |  2731    | 10.0
//   (skip offsets 20–23)
//   Environment Temp (°C)       |  24    |   no   |  2731    | 10.0
//   Power Temperature (°C)      |  25    |   no   |  2731    | 10.0
//
// ── battery_alerts_info (FC 01, 144 coils at 0x1200 = 4608) ──
//
//   Coil index = ((start_position - 6) / 2) * 8 + bit_position
//
//   Coils  0–7   : Cell 1–8  voltage low alarm
//   Coils  8–15  : Cell 9–16 voltage low alarm
//   Coils 16–23  : Cell 1–8  voltage high alarm
//   Coils 24–31  : Cell 9–16 voltage high alarm
//   Coils 32–39  : Cell 1–8  temperature low alarm
//   Coils 40–47  : Cell 1–8  temperature high alarm
//   Coils 48–55  : Cell 1–8  equalization EC
//   Coils 56–63  : Cell 9–16 equalization EC
//   Coils 64–69  : System state codes
//                   64: Discharge, 65: Charge, 66: Floating Charge,
//                   67: Full Charge, 68: Standby, 69: Turn Off
//   Coils 72–79  : Voltage EC
//                   72: Cell high voltage alarm, 73: Cell over voltage protection,
//                   74: Cell low voltage alarm, 75: Cell under voltage protection,
//                   76: Pack high voltage alarm, 77: Pack over voltage protection,
//                   78: Pack low voltage alarm, 79: Pack under voltage protection
//   Coils 80–87  : Cells temperature EC
//                   80: Charge high temp alarm, 81: Charge over temp protection,
//                   82: Charge low temp alarm, 83: Charge under temp protection,
//                   84: Discharge high temp alarm, 85: Discharge over temp protection,
//                   86: Discharge low temp alarm, 87: Discharge under temp protection
//   Coils 88–94  : Environment & power temperature EC
//                   88: High env temp alarm, 89: Over env temp protection,
//                   90: Low env temp alarm, 91: Under env temp protection,
//                   92: High power temp alarm, 93: Over power temp protection,
//                   94: Cell temp low heating
//   Coils 96–102 : Current EC 1
//                   96: Charge current alarm, 97: Charge over current protection,
//                   98: Charge 2nd level current protection,
//                   99: Discharge current alarm, 100: Discharge over current protection,
//                   101: Discharge 2nd level current protection,
//                   102: Output short circuit protection
//   Coils 104–107: Current EC 2
//                   104: Output short latch-up, 106: 2nd charge latch-up,
//                   107: 2nd discharge latch-up
//   Coils 112–116: Residual capacity EC
//                   114: SOC alarm, 115: SOC protection, 116: Cell diff alarm
//   Coils 120–123: FET EC
//                   120: Discharge FET on, 121: Charge FET on,
//                   122: Current limiting FET on, 123: Heating on
//   Coils 128–135: Battery equalization state code
//                   128: Low SOC alarm, 129: Intermittent charge,
//                   130: External switch control, 131: Static standby & sleep,
//                   132: History data recording, 133: Under SOC protect,
//                   134: Active limited current, 135: Passive limited current
//   Coils 136–143: Hard fault EC
//                   136: NTC fault, 137: AFE fault, 138: Charge MOSFETs fault,
//                   139: Discharge MOSFETs fault, 140: Cell fault,
//                   141: Break line fault, 142: Key fault, 143: Aerosol alarm
//
// ── Write commands ──
//
//   Discharge MOSFET  → reg 0x1510, ON = 0xAA55, OFF = 0x55AA
//   Charge MOSFET     → reg 0x1511, ON = 0xAA55, OFF = 0x55AA
// ============================================================================


# PCS Register and Commands - RS485 Modbus RTU Device
// ============================================================================
// Static key definitions
//
// Register map (decoded from inverter Modbus RTU commands):
//
//   Parameter            | Register | Count | Signed | Formula
//   ---------------------|----------|-------|--------|----------
//   Load Frequency (Hz)  |   192    |   1   |   no   | x / 100.0
//   Load Voltage   (V)   |   157    |   1   |   no   | x / 10.0
//   Load Current   (A)   |   179    |   1   |  yes   | x / 100.0
//   Load Power     (W)   |   178    |   1   |   no   | x
//   Grid Frequency (Hz)  |    79    |   1   |   no   | x / 100.0
//   Grid Voltage   (V)   |   150    |   1   |   no   | x / 10.0
//   Grid Current   (A)   |   160    |   1   |  yes   | x / 100.0
//   Grid Power     (W)   |   167    |   1   |   no   | x
// ============================================================================

# PLC Register and Commands - Ethernet Modbus TCP Device
// ============================================================================
// Static key definitions
//
// Register map:
//
//   Parameter            | Register | Count | Signed | Formula
//   ---------------------|----------|-------|--------|----------
//   Grid Status          |   0      |   1   |   no   | x
//   Grid Status Copy     |   1      |   1   |   no   | x
//   Heartbeat            |   2      |   1   |   no   | x
// ============================================================================

# C++ Code
one time setup for each service inside each folder
1. git clone https://github.com/microsoft/vcpkg
2. cd vcpkg
3. ./bootstrap-vcpkg.sh

Now to build each service - 
1. cmake -B build -S . -G Ninja -DCMAKE_TOOLCHAIN_FILE=./vcpkg/scripts/buildsystems/vcpkg.cmake
2. cmake --build build

# Setup inverted sil service
1. sudo cp powertracesil-inverted-simulator.service /etc/systemd/system/powertracesil-inverted-simulator.service
2. sudo systemctl daemon-reload
3. sudo systemctl start powertracesil-inverted-simulator
4. sudo systemctl enable powertracesil-inverted-simulator
