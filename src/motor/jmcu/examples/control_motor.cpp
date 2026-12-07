#include <chrono>
#include <algorithm>
#include <conio.h>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

#include <motor_control/motor_bus.hpp>
#include <motor_control/transport_factory.hpp>

#include "control_motor_trajectory.hpp"
#include "torque_plot.hpp"

namespace {

// 必须显式输入安全确认参数，防止误运行程序后立即打开 CAN 通道。
constexpr const char* kSafetyGuard = "--i-understand-motor-will-move";
constexpr const char* kTrajectoryOption = "--trajectory";
constexpr double kMaximumKp = 500.0;
constexpr double kMaximumKd = 127.0;
constexpr double kMinimumTorqueNm = -200.0;
constexpr double kMaximumTorqueNm = 199.9;
constexpr double kMinimumPositionRad = -33.14;
constexpr double kTrajectoryTravelRad = 1.0;

int parseChannel(const char* text) {
    // Kvaser 通道号从 0 开始，必须是非负整数。
    std::size_t used = 0;
    const int channel = std::stoi(text, &used);
    if (text[used] != '\0' || channel < 0) {
        throw std::invalid_argument("channel must be a non-negative integer");
    }
    return channel;
}

double parseGain(const char* text, const char* name, double maximum) {
    std::size_t used = 0;
    const double value = std::stod(text, &used);
    if (text[used] != '\0' || !std::isfinite(value) ||
        value < 0.0 || value > maximum) {
        throw std::invalid_argument(
            std::string(name) + " must be between 0 and " +
            std::to_string(maximum));
    }
    return value;
}

double parseTorque(const char* text) {
    std::size_t used = 0;
    const double value = std::stod(text, &used);
    if (text[used] != '\0' || !std::isfinite(value) ||
        value < kMinimumTorqueNm || value > kMaximumTorqueNm) {
        throw std::invalid_argument(
            "torque_ff_nm must be between " +
            std::to_string(kMinimumTorqueNm) + " and " +
            std::to_string(kMaximumTorqueNm));
    }
    return value;
}

void printMotorState(const motor_control::MotorState& state,
                     double target_position_rad,
                     double target_velocity_rad_s,
                     double feedforward_torque_nm) {
    std::cout << std::fixed << std::setprecision(3)
              << "online=" << state.online
              << " target_pos=" << target_position_rad << " rad"
              << " pos=" << state.position_rad << " rad"
              << " position_error="
              << target_position_rad - state.position_rad << " rad"
              << " target_vel=" << target_velocity_rad_s << " rad/s"
              << " vel=" << state.velocity_rad_s << " rad/s"
              << " velocity_error="
              << target_velocity_rad_s - state.velocity_rad_s << " rad/s"
              << " torque_ff=" << feedforward_torque_nm << " Nm"
              << " torque=" << state.torque_nm << " Nm"
              << " motor_temp=";
    if (state.motor_temperature_c) {
        std::cout << *state.motor_temperature_c;
    } else {
        std::cout << "unavailable";
    }
    std::cout << " C mos_temp=";
    if (state.mos_temperature_c) {
        std::cout << *state.mos_temperature_c;
    } else {
        std::cout << "unavailable";
    }
    std::cout << " C state=" << static_cast<unsigned>(state.actual_state)
              << " error=" << static_cast<unsigned>(state.error_code)
              << " rank=" << static_cast<unsigned>(state.error_rank)
              << '\n';
}

}  // namespace

int main(int argc, char** argv) {
    using namespace std::chrono_literals;
    using namespace motor_control;

    // 默认保持当前位置；只有显式传入 --trajectory 才启动往复轨迹。
    const bool legacy_hold_mode =
        argc == 5 && std::string(argv[4]) == kSafetyGuard;
    const bool hold_mode = legacy_hold_mode ||
        (argc == 6 && std::string(argv[5]) == kSafetyGuard);
    const bool legacy_trajectory_enabled =
        argc == 6 && std::string(argv[4]) == kTrajectoryOption &&
        std::string(argv[5]) == kSafetyGuard;
    const bool trajectory_enabled = legacy_trajectory_enabled ||
        (argc == 7 && std::string(argv[5]) == kTrajectoryOption &&
         std::string(argv[6]) == kSafetyGuard);
    const bool torque_argument_provided =
        !legacy_hold_mode && !legacy_trajectory_enabled;
    // 参数不完整、顺序错误或未提供安全确认时，不会打开 CAN 通道。
    if (!hold_mode && !trajectory_enabled) {
        std::cerr << "Usage: control_motor.exe <Kvaser channel> <kp> <kd> "
                  << "<torque_ff_nm> " << kSafetyGuard << '\n'
                  << "   or: control_motor.exe <Kvaser channel> <kp> <kd> "
                  << "<torque_ff_nm> " << kTrajectoryOption << ' '
                  << kSafetyGuard << '\n';
        std::cerr << "Allowed range: kp=0.." << kMaximumKp
                  << ", kd=0.." << kMaximumKd
                  << ", torque_ff_nm=" << kMinimumTorqueNm << ".."
                  << kMaximumTorqueNm << '\n';
        std::cerr << "No CAN channel was opened.\n";
        return 2;
    }

    int channel = 0;
    double kp = 0.0;
    double kd = 0.0;
    double feedforward_torque_nm = 0.0;
    try {
        channel = parseChannel(argv[1]);
        kp = parseGain(argv[2], "kp", kMaximumKp);
        kd = parseGain(argv[3], "kd", kMaximumKd);
        if (torque_argument_provided) {
            feedforward_torque_nm = parseTorque(argv[4]);
        }
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        std::cerr << "No CAN channel was opened.\n";
        return 2;
    }

    MotorBus bus(makeKvaserTransport());
    // 注册节点 2：控制帧 ID 为 0x002，反馈帧 ID 为 0x006；
    // 命令和反馈看门狗均为 20 ms。
    if (!bus.addMotor(MotorConfig{2, 0x002, 0x006, 20ms, 20ms})) {
        std::cerr << "Failed to register motor node 2\n";
        return 1;
    }
    // 打开指定 Kvaser 通道，使用 1 Mbps 标准 CAN。
    if (bus.open(CanConfig{channel, "can0", 1'000'000}) != CanIoStatus::ok) {
        std::cerr << "CAN open failed: " << bus.lastError() << '\n';
        return 1;
    }

    // 最多等待 5 秒，只接受新鲜、在线且无故障的反馈。
    const auto feedback_deadline = std::chrono::steady_clock::now() + 5s;
    std::optional<MotorState> state;
    while (std::chrono::steady_clock::now() < feedback_deadline) {
        state = bus.getState(2);
        if (state && state->valid && state->online &&
            state->error_code == 0 && state->error_rank == 0) {
            break;
        }
        std::this_thread::sleep_for(10ms);
    }
    // 未满足反馈条件时保持失能并退出，禁止盲目下发使能命令。
    if (!state || !state->valid || !state->online ||
        state->error_code != 0 || state->error_rank != 0) {
        std::cerr << "No fresh, fault-free feedback received; motor remains disabled.\n";
        bus.close();
        return 1;
    }

    const double start_position_rad = state->position_rad;
    if (trajectory_enabled &&
        start_position_rad - kTrajectoryTravelRad < kMinimumPositionRad) {
        std::cerr << "Trajectory exceeds the minimum protocol position; "
                     "motor remains disabled.\n";
        bus.close();
        return 1;
    }

    motor_control::examples::TorquePlotWindow torque_plot;
    if (!torque_plot.start()) {
        std::cerr << "Torque plot window initialization failed; "
                     "motor remains disabled.\n";
        bus.close();
        return 1;
    }
    const auto plot_started_at = std::chrono::steady_clock::now();
    std::chrono::steady_clock::time_point last_plotted_feedback{};

    MotorCommand command{};
    // 始终从反馈的当前位置开始，避免使能瞬间产生位置阶跃。
    command.position_rad = start_position_rad - 0.8;
    command.velocity_rad_s = 0.0;
    command.torque_nm = feedforward_torque_nm;
    command.kp = kp;
    command.kd = kd;
    const auto trajectory_started_at = std::chrono::steady_clock::now();
    // 必须先写入有效命令，再显式请求使能。
    if (!bus.setCommand(2, command) || !bus.enable(2)) {
        std::cerr << "Enable prerequisites were not satisfied.\n";
        torque_plot.stop();
        bus.close();
        return 1;
    }

    std::cout << "Motor enabled with kp=" << kp << ", kd=" << kd
              << ", torque_ff=" << feedforward_torque_nm << " Nm.\n"
              << (trajectory_enabled
                      ? "Trajectory mode: current position to current position "
                        "- 0.2 rad, 8 s cycle.\n"
                      : "Hold mode: keeping the enable-time position.\n")
              << "Press Enter to disable and exit.\n";
    // 使能期间每 5 ms 刷新命令；反馈离线、出现故障或命令被拒绝时立即退出循环。
    auto next_status_print = std::chrono::steady_clock::now();
    bool user_requested_exit = false;
    for (;;) {
        state = bus.getState(2);
        const auto now = std::chrono::steady_clock::now();
        if (torque_plot.closeRequested()) {
            std::cout << "Torque plot closed; disabling.\n";
            break;
        }
        if (trajectory_enabled) {
            const auto trajectory_elapsed = now - trajectory_started_at;
            command.position_rad =
                motor_control::examples::reciprocatingPosition(
                    start_position_rad, trajectory_elapsed);
            // 将位置轨迹的解析速度同时下发，使 Kd 对速度跟踪误差起作用。
            command.velocity_rad_s =
                motor_control::examples::reciprocatingVelocity(
                    trajectory_elapsed);
        }
        if (!state) {
            std::cerr << "Safety stop: feedback missing; disabling.\n";
            break;
        }
        if (!state->online) {
            const auto feedback_age =
                std::chrono::duration_cast<std::chrono::milliseconds>(
                    now - state->received_at);
            std::cerr << "Safety stop: feedback timeout (last frame "
                      << feedback_age.count() << " ms ago); disabling.\n";
            break;
        }
        if (state->error_code != 0 || state->error_rank != 0) {
            std::cerr << "Safety stop: motor fault, error="
                      << static_cast<unsigned>(state->error_code)
                      << ", rank="
                      << static_cast<unsigned>(state->error_rank)
                      << "; disabling.\n";
            break;
        }
        if (state->received_at != last_plotted_feedback) {
            const double sample_time_s =
                std::chrono::duration<double>(
                    state->received_at - plot_started_at)
                    .count();
            torque_plot.append(
                std::max(0.0, sample_time_s), state->torque_nm);
            last_plotted_feedback = state->received_at;
        }
        if (!bus.setCommand(2, command)) {
            std::cerr << "Safety stop: command rejected, target_pos="
                      << command.position_rad << " rad, kp=" << command.kp
                      << ", kd=" << command.kd << "; disabling.\n";
            break;
        }
        if (now >= next_status_print) {
            printMotorState(
                *state, command.position_rad, command.velocity_rad_s,
                command.torque_nm);
            next_status_print = now + 100ms;
        }
        // 按 Enter 正常结束控制，随后执行显式失能。
        if (_kbhit() && _getch() == '\r') {
            user_requested_exit = true;
            break;
        }
        std::this_thread::sleep_for(5ms);
    }

    // 无论正常退出还是安全检查失败，都先失能再关闭 CAN 通道。
    bus.disable(2);
    bus.close();
    if (user_requested_exit) {
        std::cout << "Motor disabled. Close the torque plot window to exit.\n";
        while (!torque_plot.closeRequested()) {
            std::this_thread::sleep_for(20ms);
        }
    }
    torque_plot.stop();
    return 0;
}
