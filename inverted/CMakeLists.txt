cmake_minimum_required(VERSION 3.15)
project(inverted LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ---------- Dependencies ----------

find_package(PkgConfig REQUIRED)
pkg_check_modules(MODBUS REQUIRED IMPORTED_TARGET libmodbus)

find_package(Threads REQUIRED)

# ---------- Executable ----------

add_executable(inverted
    inverted.cpp
    SiteSimulator.cpp
    ../simulators/modbus_rtu/ModbusRTUDeviceSimulator.cpp
    ../simulators/modbus_tcp/ModbusTCPDeviceSimulator.cpp
    ../simulators/custom_rs485/CustomRS485DeviceSimulator.cpp
)

target_include_directories(inverted PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../simulators
)

target_link_libraries(inverted PRIVATE
    PkgConfig::MODBUS
    Threads::Threads
)
