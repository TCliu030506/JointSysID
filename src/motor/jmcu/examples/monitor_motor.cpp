#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

#include <motor_control/motor_bus.hpp>
#include <motor_control/transport_factory.hpp>

namespace {

// 信号处理函数只修改简单标志，主循环检测到后再安全退出。
volatile std::sig_atomic_t stop_requested = 0;

void handleSignal(int) {
    stop_requested = 1;
}

int parseChannel(const char* text) {
    // Kvaser 通道号从 0 开始，必须是非负整数。
    std::size_t used = 0;
    const int channel = std::stoi(text, &used);
    if (text[used] != '\0' || channel < 0) {
        throw std::invalid_argument("channel must be a non-negative integer");
    }
    return channel;
}

void printTemperature(const std::optional<double>& value) {
    // 协议中的无效温度编码会被解析为空值，避免显示成错误温度。
    if (value) {
        std::cout << *value;
    } else {
        std::cout << "unavailable";
    }
}

}  // namespace

int main(int argc, char** argv) {
    using namespace std::chrono_literals;
    using namespace motor_control;

    // 本程序只接收一个参数：Kvaser 设备的 CAN 通道号。
    if (argc != 2) {
        std::cerr << "Usage: monitor_motor.exe <Kvaser channel>\n";
        return 2;
    }

    int channel = 0;
    try {
        channel = parseChannel(argv[1]);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 2;
    }

    // Ctrl+C 只请求退出，真正的关闭操作仍由主线程完成。
    std::signal(SIGINT, handleSignal);
    MotorBus bus(makeKvaserTransport());
    // 注册节点 2：控制帧 ID 为 0x002，反馈帧 ID 为 0x006；
    // 命令和反馈超过 20 ms 未更新时，安全状态机会保持或切换到失能。
    if (!bus.addMotor(MotorConfig{2, 0x002, 0x006, 20ms, 20ms})) {
        std::cerr << "Failed to register motor node 2\n";
        return 1;
    }
    // 打开指定 Kvaser 通道，当前固定使用 1 Mbps 标准 CAN。
    if (bus.open(CanConfig{channel, "can0", 1'000'000}) != CanIoStatus::ok) {
        std::cerr << "CAN open failed: " << bus.lastError() << '\n';
        return 1;
    }

    // 监视程序从不调用 enable()；MotorBus 会周期发送安全失能帧。
    std::cout << "Monitoring node 2 in DISABLED mode. Press Ctrl+C to stop.\n";
    std::cout << std::fixed << std::setprecision(3);
    while (!stop_requested) {
        const auto state = bus.getState(2);
        // valid 表示至少成功解析过一帧反馈；online 表示反馈仍在超时时间内。
        if (!state || !state->valid) {
            std::cout << "feedback unavailable\n";
        } else {
            std::cout << "online=" << state->online
                      << " pos=" << state->position_rad << " rad"
                      << " vel=" << state->velocity_rad_s << " rad/s"
                      << " torque=" << state->torque_nm << " Nm"
                      << " motor_temp=";
            printTemperature(state->motor_temperature_c);
            std::cout << " C mos_temp=";
            printTemperature(state->mos_temperature_c);
            std::cout << " C error=" << static_cast<int>(state->error_code)
                      << " rank=" << static_cast<int>(state->error_rank)
                      << '\n';
        }
        // 100 ms 仅是终端显示周期，不影响底层 2 ms CAN 发送周期。
        std::this_thread::sleep_for(100ms);
    }

    // close() 会先请求失能并发送最终安全帧，再关闭 CAN 通道。
    bus.close();
    return 0;
}
