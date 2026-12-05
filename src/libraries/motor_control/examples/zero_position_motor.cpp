#include <array>
#include <chrono>
#include <csignal>
#include <iomanip>
#include <iostream>
#include <thread>
#include <vector>

#include <motor_control/motor_bus.hpp>
#include <motor_control/transport_factory.hpp>

#include "zero_position_motor_config.hpp"

namespace {

volatile std::sig_atomic_t stop_requested = 0;

void handleSignal(int) {
    stop_requested = 1;
}

bool readyForEnable(const std::optional<motor_control::MotorState>& state) {
    return state && state->valid && state->online &&
           state->error_code == 0 && state->error_rank == 0;
}

bool busOperational(const motor_control::MotorBus& bus) {
    const auto health = bus.health();
    if (health.running && health.transport_open) {
        return true;
    }
    std::cerr << "CAN bus stopped: " << bus.lastError() << '\n';
    return false;
}

void printStates(const motor_control::MotorBus& bus) {
    std::cout << std::fixed << std::setprecision(3);
    for (const auto& config :
         motor_control::examples::zeroPositionMotorConfigs()) {
        const auto state = bus.getState(config.node);
        std::cout << "node=" << static_cast<int>(config.node);
        if (!state || !state->valid) {
            std::cout << " feedback=unavailable\n";
            continue;
        }
        std::cout << " online=" << state->online
                  << " pos=" << state->position_rad
                  << " vel=" << state->velocity_rad_s
                  << " error=" << static_cast<int>(state->error_code)
                  << " rank=" << static_cast<int>(state->error_rank) << '\n';
    }
}

}  // namespace

int main() {
    using namespace std::chrono_literals;
    using namespace motor_control;

    std::signal(SIGINT, handleSignal);
    std::signal(SIGTERM, handleSignal);

    const auto configs = examples::zeroPositionMotorConfigs();
    const auto command = examples::zeroPositionCommand();
    MotorBus bus(makeSocketCanTransport());
    for (const auto& config : configs) {
        if (!bus.addMotor(config)) {
            std::cerr << "Failed to register motor node "
                      << static_cast<int>(config.node) << '\n';
            return 1;
        }
    }

    if (bus.open(CanConfig{0, "can0", 1'000'000, 2ms}) != CanIoStatus::ok) {
        std::cerr << "CAN open failed: " << bus.lastError() << '\n';
        return 1;
    }

    std::vector<MotorBus::CommandUpdate> commands;
    commands.reserve(configs.size());
    for (const auto& config : configs) {
        commands.push_back({config.node, command});
    }

    bool enabled = false;
    auto next_status = std::chrono::steady_clock::now();
    while (!stop_requested) {
        if (!busOperational(bus) || !bus.setCommands(commands)) {
            std::cerr << "Failed to send zero-position command: "
                      << bus.lastError() << '\n';
            break;
        }

        bool all_ready = true;
        for (const auto& config : configs) {
            const auto state = bus.getState(config.node);
            all_ready = all_ready && readyForEnable(state);
            if (enabled && state &&
                (state->error_code != 0 || state->error_rank != 0 ||
                 !state->online)) {
                std::cerr << "Motor node " << static_cast<int>(config.node)
                          << " is no longer healthy.\n";
                all_ready = false;
            }
        }

        if (!enabled && all_ready) {
            for (const auto& config : configs) {
                if (!bus.enable(config.node)) {
                    std::cerr << "Failed to enable motor node "
                              << static_cast<int>(config.node) << '\n';
                    bus.disableAll();
                    bus.close();
                    return 1;
                }
            }
            enabled = true;
            std::cout << "All four motors enabled; moving to 0 rad.\n";
        } else if (enabled && !all_ready) {
            bus.disableAll();
            break;
        }

        const auto now = std::chrono::steady_clock::now();
        if (now >= next_status) {
            printStates(bus);
            next_status = now + 100ms;
        }
        std::this_thread::sleep_for(2ms);
    }

    bus.disableAll();
    bus.close();
    return stop_requested ? 0 : 1;
}
