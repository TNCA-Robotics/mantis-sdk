// 示例功能：以约 10 Hz 循环读取四轴关节位置与速度。
// 执行流程：注册退出信号 → 连接守护进程 → 每 100 ms 读取一次 state() 并打印 J1~J4 位置与速度。
// 输出说明：J1~J4 依次为底座、肩、肘、夹爪；位置单位 rad，速度单位 rad/s；反馈过期或不完整时退出。
// 运行要求：mantis-hardwared 已启动；默认 socket 为 /run/tnca-mantis/hardware.sock，第 1 个参数可覆盖路径，Ctrl+C 退出。

#include <chrono>
#include <csignal>
#include <iostream>
#include <mantis/device.hpp>
#include <thread>

using namespace std::chrono_literals;

// 收到 Ctrl+C (SIGINT) 或 SIGTERM 时置 0，让主循环正常结束。
volatile std::sig_atomic_t running = 1;
void stop(int) {
  running = 0;
}

int main(int argc, char** argv) {
  // mantis::Device 在连接或 RPC 失败时会抛出异常，统一在最外层捕获。
  try {
    // 第 1 步：注册退出信号处理函数
    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);

    // 第 2 步：配置 UDS 路径并连接已运行的守护进程
    mantis::OpenOptions options;
    if (argc > 1) {
      options.socket_path = argv[1];
    }
    auto device = mantis::Device::open(options);

    // 第 3 步：以 10 Hz（每 100 ms 一次）循环读取后台推送缓存中的关节状态
    while (running) {
      const auto state = device.state();

      // 确认反馈有效、未过期且包含完整 4 轴位置与速度
      if (!state.valid() || !state.fresh() || state.position_size() != 4 || state.velocity_size() != 4) {
        std::cerr << "读取失败：当前四轴反馈不完整或已过期\n";
        return 1;
      }

      // 逐轴输出 J1~J4 位置与速度
      for (int i = 0; i < 4; ++i) {
        std::cout << "J" << i + 1 << " 位置(rad)=" << state.position(i)
                  << " 速度(rad/s)=" << state.velocity(i) << '\n';
      }

      std::this_thread::sleep_for(100ms);
    }
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "操作失败：" << e.what() << '\n';
    return 1;
  }
}
