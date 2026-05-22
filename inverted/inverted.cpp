#include "SiteSimulator.hpp"

#include <csignal>
#include <iostream>

// ═════════════════════════════════════════════════════════════════════════════
//  Global pointer for signal handler access
// ═════════════════════════════════════════════════════════════════════════════

static SiteSimulator* g_simulator = nullptr;

static void signal_handler(int signum) {
    std::cout << "\n[inverted] Caught signal " << signum
              << " — initiating graceful shutdown …" << std::endl;
    if (g_simulator) {
        g_simulator->stop();
    }
}

// ═════════════════════════════════════════════════════════════════════════════
//  Entry point
// ═════════════════════════════════════════════════════════════════════════════

int main() {
    // Register signal handlers for graceful shutdown
    std::signal(SIGINT,  signal_handler);
    std::signal(SIGTERM, signal_handler);

    try {
        SiteSimulator simulator;
        g_simulator = &simulator;

        simulator.start();

        // Block the main thread until the simulation is stopped (via signal)
        while (simulator.is_running()) {
            std::this_thread::sleep_for(std::chrono::seconds(1));
        }

        g_simulator = nullptr;

    } catch (const std::exception& e) {
        std::cerr << "[inverted] Fatal error: " << e.what() << std::endl;
        return 1;
    }

    std::cout << "[inverted] Exited cleanly." << std::endl;
    return 0;
}
