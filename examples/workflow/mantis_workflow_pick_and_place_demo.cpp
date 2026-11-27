// 示例功能：常用组合流程 —— Gripper-A 的八步空载抓放多路点关节演示。
// 执行流程：连接并校验初始姿态与夹爪配置 → 申请 TRAJECTORY 会话 → 依次发送 8 组路点并等待到位 → 保持并释放。
// 输出说明：每完成一步输出步骤名与到位提示；空载路点完成不代表真实抓取成功检测。
// 运行要求：建议先在仿真下验证；真机须空载、READY、四轴力矩已使能且路径无障碍；第 1 个参数可覆盖默认 socket，Ctrl+C 结束。

#include <array>
#include <chrono>
#include <cmath>
#include <csignal>
#include <iostream>
#include <mantis/device.hpp>
#include <thread>

using namespace std::chrono_literals;

// 收到 Ctrl+C (SIGINT) 或 SIGTERM 时置 0，便于提前中断并释放会话。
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

    // 第 2 步：检查设备处于 READY、反馈新鲜，且当前配置为 GRIPPER_A_V1
    const auto initial = device.state();
    if (!initial.fresh() || initial.position_size() != 4 || initial.phase() != mantis::ipc::READY) {
      std::cerr << "条件不满足：需要设备处于 READY 且有新鲜的四轴位置反馈\n";
      return 1;
    }
    const auto config = device.configuration();
    if (!config.matches() || config.active_gripper_profile() != "GRIPPER_A_V1") {
      std::cerr << "条件不满足：本演示要求匹配且生效的 GRIPPER_A_V1 夹爪配置\n";
      return 1;
    }

    // 第 3 步：定义 8 步空载抓放路点（单位 rad，顺序：J1 底座、J2 肩、J3 肘、J4 夹爪）
    //   说明：实际抓取物体前需按现场重新示教点位，并自行补充接触与碰撞保护。
    const std::array<std::array<double, 4>, 8> targets{{
        {0.00, 0.00, 2.618, 0.60},   // 1. 张开夹爪
        {0.04, 0.00, 2.618, 0.60},   // 2. 接近拾取点上方
        {0.04, 0.06, 2.618, 0.60},   // 3. 下降到拾取位
        {0.04, 0.06, 2.618, 0.00},   // 4. 闭合夹爪（0 rad 为闭合端）
        {0.04, 0.00, 2.618, 0.00},   // 5. 抬升
        {-0.04, 0.00, 2.618, 0.00},  // 6. 水平转移至放置位
        {-0.04, 0.00, 2.618, 0.60},  // 7. 张开夹爪释放
        {0.00, 0.00, 2.618, 0.60}}}; // 8. 返回初始待命姿态
    const std::array<const char*, 8> labels{
        "张开夹爪", "接近拾取点", "下降", "闭合夹爪", "抬升", "转移", "张开释放", "返回"};

    // 确认初始前三轴位于起始点附近（各轴偏差 <= 0.10 rad），防止启动瞬间大幅甩动
    for (int i = 0; i < 3; ++i) {
      if (std::abs(initial.position(i) - targets.front()[i]) > 0.10) {
        std::cerr << "初始前三轴需接近 {0, 0, 2.618} rad（单轴偏差不超过 0.10 rad）\n";
        return 1;
      }
    }

    // 第 4 步：申请 TRAJECTORY 控制会话，按顺序逐个路点下发并等待到位
    const auto session = device.acquire("mantis-example", mantis::ipc::TRAJECTORY, 5000);

    for (std::size_t step = 0; step < targets.size(); ++step) {
      if (!running) {
        std::cerr << "抓放流程已中断\n";
        return 1;
      }

      // 下发当前步骤的四轴目标，并记录提交时间戳与序号
      device.keep_alive();
      const auto submitted = mantis::monotonic_ns();
      const auto sequence = device.write(targets[step], submitted + 4000000000ULL, 300, 20);

      // 轮询等待当前路点到位（最多等待 3.5 秒），期间保持续约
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

        arrived = state.session() == session && state.sent_sequence() >= sequence &&
                  state.sample_mono_ns() > submitted;
        for (int i = 0; i < 4; ++i) {
          arrived = arrived && std::abs(state.position(i) - targets[step][i]) <= 0.015 &&
                    std::abs(state.velocity(i)) <= 0.05;
        }
        if (arrived) {
          break;
        }

        device.keep_alive();
        std::this_thread::sleep_for(20ms);
      }

      if (!arrived) {
        std::cerr << "步骤 " << step + 1 << "（" << labels[step] << "）中断或等待到位超时\n";
        return 1;
      }
      std::cout << "步骤 " << step + 1 << "：" << labels[step] << " 已到位\n";
    }

    // 第 5 步：全部路点完成后执行保持并释放控制会话
    device.hold();
    device.release();
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "操作失败：" << e.what() << '\n';
    return 1;
  }
}
