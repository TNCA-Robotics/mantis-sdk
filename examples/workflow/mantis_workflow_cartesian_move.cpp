// 示例功能：常用组合流程 —— 将末端 tool_0 沿 base_link 的 Z 方向抬高 5 mm（FK + IK + 关节运动 + FK 回验）。
// 执行流程：连接并读取当前状态 → FK 算当前位置并 Z+5 mm → IK 求最近关节解 → 申请会话下发目标 → 轮询到位 → FK 回验 → 保持并释放。
// 输出说明：输出笛卡尔目标位置 (m) 与到位后的实测 FK 残差 (m)；实际以关节空间执行，不保证严格直线或姿态不变。
// 运行要求：设备 READY、四轴力矩已使能且空载、路径无障碍、急停可用；第 1 个参数可覆盖默认 socket，Ctrl+C 结束。

#include <array>
#include <chrono>
#include <cmath>
#include <csignal>
#include <iostream>
#include <mantis/device.hpp>
#include <mantis/kinematics.h>
#include <thread>

using namespace std::chrono_literals;

// 收到 Ctrl+C (SIGINT) 或 SIGTERM 时置 0，便于提前中断等待并自动释放会话。
volatile std::sig_atomic_t running = 1;
void stop(int) {
  running = 0;
}

int main(int argc, char** argv) {
  // mantis::Device 在连接或 RPC 失败时会抛出异常，统一在最外层捕获。
  try {
    // 第 1 步：注册退出信号，并连接已运行的守护进程
    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);

    mantis::OpenOptions options;
    if (argc > 1) {
      options.socket_path = argv[1];
    }
    auto device = mantis::Device::open(options);

    // 第 2 步：检查设备处于 READY、反馈新鲜，且主机与设备硬件配置一致
    const auto initial = device.state();
    if (!initial.fresh() || initial.position_size() != 4 || initial.phase() != mantis::ipc::READY) {
      std::cerr << "条件不满足：需要设备处于 READY 且有新鲜的四轴位置反馈\n";
      return 1;
    }
    const auto config = device.configuration();
    if (!config.matches()) {
      std::cerr << "条件不满足：主机硬件配置与设备当前生效配置不匹配\n";
      return 1;
    }

    // 第 3 步：用当前前三轴关节角做正运动学（FK），将 tool_0 的 Z 坐标增加 5 mm（0.005 m）
    const double seed[3] = {initial.position(0), initial.position(1), initial.position(2)};
    MantisKinematicsPose target_pose{};
    if (mantis_kinematics_fk(config.link3(), seed, &target_pose) != MANTIS_KINEMATICS_OK) {
      std::cerr << "当前位置 FK 计算失败\n";
      return 1;
    }
    target_pose.position[2] += 0.005;

    // 第 4 步：以当前关节角为 seed 求最近逆解（IK），并限制单轴跳变不超过 0.15 rad（防分支跳变）
    double solution[3]{};
    if (mantis_kinematics_ik(config.link3(), target_pose.position, seed, solution) != MANTIS_KINEMATICS_OK) {
      std::cerr << "目标位置无可用逆解\n";
      return 1;
    }
    for (int i = 0; i < 3; ++i) {
      if (std::abs(solution[i] - seed[i]) > 0.15) {
        std::cerr << "逆解关节变化超过 0.15 rad，取消运动\n";
        return 1;
      }
    }

    // 组合完整四轴目标（前三轴用 IK 解，第 4 轴夹爪保持原位）
    const std::array<double, 4> target{solution[0], solution[1], solution[2], initial.position(3)};
    std::cout << "目标 tool_0 位置(m)：" << target_pose.position[0] << ' '
              << target_pose.position[1] << ' ' << target_pose.position[2] << '\n';

    // 第 5 步：申请 TRAJECTORY 会话并下发四轴关节目标（截止时间 +4 秒，原生速度 300、加速度 20）
    const auto session = device.acquire("mantis-example", mantis::ipc::TRAJECTORY, 5000);
    const auto submitted = mantis::monotonic_ns();
    const auto sequence = device.write(target, submitted + 4000000000ULL, 300, 20);

    // 第 6 步：轮询反馈等待到位（最多等待 3.5 秒），期间持续续约 keep_alive()
    const auto deadline = std::chrono::steady_clock::now() + 3500ms;
    bool arrived = false;
    while (running && std::chrono::steady_clock::now() < deadline) {
      const auto result = device.last_write_result();
      if (result.code() != mantis::ipc::OK) {
        std::cerr << "写入被拒绝：" << result.message() << '\n';
        return 1;
      }
      const auto state = device.state();
      if (!state.fresh() || state.fault().code() != mantis::ipc::OK ||
          state.position_size() != 4 || state.velocity_size() != 4) {
        std::cerr << "运动反馈过期或设备故障\n";
        return 1;
      }

      // 判定条件：指令已发出、采样时间晚于提交时刻、四轴位置误差 <= 0.015 rad 且速度 <= 0.05 rad/s
      arrived = state.session() == session && state.sent_sequence() >= sequence &&
                state.sample_mono_ns() > submitted;
      for (int i = 0; i < 4; ++i) {
        arrived = arrived && std::abs(state.position(i) - target[i]) <= 0.015 &&
                  std::abs(state.velocity(i)) <= 0.05;
      }
      if (arrived) {
        break;
      }

      device.keep_alive();
      std::this_thread::sleep_for(20ms);
    }
    if (!arrived) {
      std::cerr << "运动被中断或等待到位超时\n";
      return 1;
    }

    // 第 7 步：用实测关节角做一次 FK 回验，核对末端实际到达位置与目标的误差
    const auto state = device.state();
    const double actual_joints[3] = {state.position(0), state.position(1), state.position(2)};
    MantisKinematicsPose actual{};
    if (mantis_kinematics_fk(config.link3(), actual_joints, &actual) != MANTIS_KINEMATICS_OK) {
      std::cerr << "实测位置 FK 回验失败\n";
      return 1;
    }
    double squared_error = 0.0;
    for (int i = 0; i < 3; ++i) {
      squared_error += std::pow(actual.position[i] - target_pose.position[i], 2);
    }
    const double residual = std::sqrt(squared_error);
    std::cout << "已到位，FK 位置残差(m)=" << residual << '\n';
    if (residual > 0.01) {
      std::cerr << "实测 FK 位置残差超过 0.01 m\n";
      return 1;
    }

    // 第 8 步：执行保持并释放控制会话
    device.hold();
    device.release();
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "操作失败：" << e.what() << '\n';
    return 1;
  }
}
