// 示例功能：以约 10 Hz 循环监控设备生命周期阶段与反馈新鲜度。
// 执行流程：注册退出信号 → 连接守护进程 → 每 100 ms 读取一次 state() 并打印阶段与新鲜度标志。
// 输出说明：输出阶段名称（如 READY/CONTROLLED/HOLD/FAULT）、fresh 与 diagnostics_fresh（1 表示新鲜）。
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

    // 第 3 步：以 10 Hz（每 100 ms 一次）循环打印设备阶段和反馈健康度
    while (running) {
      const auto state = device.state();
      std::cout << "阶段=" << mantis::ipc::DevicePhase_Name(state.phase())
                << " 状态新鲜(fresh)=" << state.fresh()
                << " 诊断新鲜(diagnostics_fresh)=" << state.diagnostics_fresh() << '\n';
      std::this_thread::sleep_for(100ms);
    }
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "操作失败：" << e.what() << '\n';
    return 1;
  }
}
