#include <chrono>
#include <csignal>
#include <iomanip>
#include <iostream>
#include <optional>
#include <string>
#include <thread>

#include <motor_control/motor_bus.hpp>
#include <motor_control/transport_factory.hpp>

#include "monitor_motor_config.hpp"
#include "monitor_motor_status.hpp"

namespace {

// 信号处理函数只设置退出标志，CAN 资源由主线程统一释放。
volatile std::sig_atomic_t stop_requested = 0;

void handleSignal(int) {
    stop_requested = 1;
}

void printTemperature(const std::optional<double>& value) {
    // 协议中的无效温度编码会被解析为空值，避免显示成错误温度。
    if (value) {
        std::cout << *value;
    } else {
        std::cout << "unavailable";
    }
}

void printState(std::uint8_t node,
                const motor_control::MotorState& state) {
    std::cout << "node=" << static_cast<int>(node)
              << " online=" << state.online
              << " pos=" << state.position_rad << " rad"
              << " vel=" << state.velocity_rad_s << " rad/s"
              << " torque=" << state.torque_nm << " Nm"
              << " motor_temp=";
    printTemperature(state.motor_temperature_c);
    std::cout << " C mos_temp=";
    printTemperature(state.mos_temperature_c);
    std::cout << " C error=" << static_cast<int>(state.error_code)
              << " rank=" << static_cast<int>(state.error_rank) << '\n';
}

void printState(std::uint8_t node,
                const std::optional<motor_control::MotorState>& state) {
    if (!state || !state->valid) {
        std::cout << "node=" << static_cast<int>(node)
                  << " feedback unavailable\n";
        return;
    }
    printState(node, *state);
}

bool readyForFourMotorTest(
    const std::optional<motor_control::MotorState>& state) {
    return state && state->valid && state->online && state->error_code == 0;
}

bool addMotorConfig(motor_control::MotorBus& bus,
                    const motor_control::MotorConfig& config) {
    if (bus.addMotor(config)) {
        return true;
    }
    std::cerr << "Failed to register motor node "
              << static_cast<int>(config.node) << '\n';
    return false;
}

bool busOperational(const motor_control::MotorBus& bus) {
    const auto health = bus.health();
    if (!motor_control::examples::shouldStopMonitoring(health)) {
        return true;
    }

    const auto& statistics = health.statistics;
    std::cerr << "CAN monitor stopped: " << bus.lastError() << '\n'
              << "transmitted=" << statistics.transmitted_frames
              << " received=" << statistics.received_frames
              << " transport_errors=" << statistics.transport_errors
              << " worker_exceptions=" << statistics.worker_exceptions << '\n';
    return false;
}

}  // namespace

int main(int argc, char** argv) {
    using namespace std::chrono_literals;
    using namespace motor_control;

    // Linux 版本接收 SocketCAN 接口名，例如 can0 或 vcan0。
    if (argc != 2) {
        std::cerr << "Usage: monitor_motor <SocketCAN interface>\n";
        return 2;
    }

    // Ctrl+C 只请求退出，真正的关闭操作仍由主线程完成。
    std::signal(SIGINT, handleSignal);
    const auto& configs = examples::kMotorTestConfigs;
    MotorBus single_motor_bus(makeSocketCanTransport());
    if (!addMotorConfig(single_motor_bus, configs[0])) {
        return 1;
    }
    // SocketCAN 使用接口名选择设备；接口的 1 Mbps 波特率需提前在 Linux 中配置。
    if (single_motor_bus.open(CanConfig{0, argv[1], 1'000'000}) !=
        CanIoStatus::ok) {
        std::cerr << "CAN open failed: " << single_motor_bus.lastError()
                  << '\n';
        return 1;
    }

    // 监视程序从不调用 enable()；MotorBus 会周期发送安全失能帧。
    std::cout << "Phase 1: monitoring node 1 in DISABLED mode.\n";
    std::cout << std::fixed << std::setprecision(3);
    bool phase_one_ready = false;
    while (!stop_requested && !phase_one_ready) {
        if (!busOperational(single_motor_bus)) {
            single_motor_bus.close();
            return 1;
        }
        const auto state = single_motor_bus.getState(configs[0].node);
        printState(configs[0].node, state);
        phase_one_ready = readyForFourMotorTest(state);
        std::this_thread::sleep_for(100ms);
    }

    if (stop_requested) {
        single_motor_bus.close();
        return 0;
    }

    std::cout << "Node 1 feedback is valid and fault-free. Press Enter to "
                 "test all four motors, or Ctrl+C to exit.\n";
    std::string line;
    if (!std::getline(std::cin, line) || stop_requested) {
        single_motor_bus.close();
        return 0;
    }

    single_motor_bus.close();

    MotorBus four_motor_bus(makeSocketCanTransport());
    for (const auto& config : configs) {
        if (!addMotorConfig(four_motor_bus, config)) {
            four_motor_bus.close();
            return 1;
        }
    }
    if (four_motor_bus.open(CanConfig{0, argv[1], 1'000'000}) !=
        CanIoStatus::ok) {
        std::cerr << "CAN open failed: " << four_motor_bus.lastError() << '\n';
        four_motor_bus.close();
        return 1;
    }

    std::cout << "Phase 2: monitoring nodes 1-4 in DISABLED mode. Press "
                 "Ctrl+C to stop.\n";
    while (!stop_requested) {
        if (!busOperational(four_motor_bus)) {
            four_motor_bus.close();
            return 1;
        }
        for (const auto& config : configs) {
            printState(config.node, four_motor_bus.getState(config.node));
        }
        std::this_thread::sleep_for(100ms);
    }

    four_motor_bus.close();
    return 0;
}
