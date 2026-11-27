// 示例功能：在 SERVO 模式下以约 50 Hz 连续流式下发 J1 小幅正弦位置目标。
// 执行流程：注册退出信号 → 连接并读取基准位置 → 校验摆动限位 → 申请 SERVO 会话 → 50 Hz 循环续约并 write() → 退出释放。
// 输出说明：J1 振幅 0.03 rad（约 1.7°）、周期 4 s、单帧有效期 500 ms；每 25 帧（约 0.5 s）打印一次目标角。
// 运行要求：设备处于 READY、四轴力矩已使能且空载、路径无障碍、急停可用；第 1 个参数可覆盖默认 socket，Ctrl+C 退出。

#include <array>
#include <chrono>
#include <cmath>
#include <csignal>
#include <iostream>
#include <mantis/device.hpp>
#include <thread>

using namespace std::chrono_literals;

// 收到 Ctrl+C (SIGINT) 或 SIGTERM 时置 0，让流式循环安全退出并释放会话。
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

    // 第 2 步：读取当前实测四轴位置作为正弦摆动的中心点，并检查 ±0.03 rad 不越限
    const auto initial = device.state();
    if (!initial.valid() || !initial.fresh() || initial.position_size() != 4) {
      std::cerr << "读取失败：需要新鲜且完整的四轴当前位置\n";
      return 1;
    }
    const std::array<double, 4> reference{
        initial.position(0), initial.position(1), initial.position(2), initial.position(3)};

    const auto info = device.info();
    if (reference[0] - 0.03 < info.joint_limits(0).min() ||
        reference[0] + 0.03 > info.joint_limits(0).max()) {
      std::cerr << "当前位置附近 ±0.03 rad 超出 J1 关节限位，取消运行\n";
      return 1;
    }

    // 第 3 步：申请 SERVO 实时流式控制会话（租约 5000 ms）
    device.acquire("mantis-example", mantis::ipc::SERVO, 5000);

    // 第 4 步：以约 50 Hz（每 20 ms 一帧）循环计算正弦目标并写入
    const auto started = mantis::monotonic_ns();
    unsigned samples = 0;
    while (running) {
      // 检查上一帧异步写入是否被拒绝，以及设备是否保持新鲜无故障
      const auto result = device.last_write_result();
      if (result.code() != mantis::ipc::OK) {
        std::cerr << "流式写入失败：" << result.message() << '\n';
        return 1;
      }
      const auto state = device.state();
      if (!state.fresh() || state.fault().code() != mantis::ipc::OK) {
        std::cerr << "反馈过期或设备故障，停止流式发送\n";
        return 1;
      }

      // 续约会话租约，防止超时自动保持
      device.keep_alive();

      // 计算当前时刻的 J1 正弦目标（振幅 0.03 rad，周期 4 秒），单帧截止时间设为 +500 ms
      const double seconds = (mantis::monotonic_ns() - started) / 1e9;
      auto target = reference;
      target[0] += 0.03 * std::sin(2.0 * std::acos(-1.0) * seconds / 4.0);
      device.write(target, mantis::monotonic_ns() + 500000000ULL, 300, 20);

      // 每 25 帧（约 0.5 秒）打印一次当前目标值，避免刷屏
      if (++samples % 25 == 0) {
        std::cout << "J1 目标(rad)=" << target[0] << '\n';
      }

      std::this_thread::sleep_for(20ms);
    }

    // 第 5 步：退出循环后释放控制会话（守护进程会自动让机械臂进入保持状态）
    device.release();
    std::cout << "会话已释放\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "操作失败：" << e.what() << '\n';
    return 1;
  }
}
