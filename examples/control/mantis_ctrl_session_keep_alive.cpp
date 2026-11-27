// 示例功能：演示控制会话的申请（acquire）、周期续约（keep_alive）与释放（release）。
// 执行流程：注册退出信号 → 连接守护进程 → 申请 1000 ms 租约 → 每 250 ms 续约一次 → 退出时释放。
// 输出说明：输出会话编号和续约提示；库不会自动续约，超时不续约会被守护进程自动回收并保持。
// 运行要求：设备满足控制准入条件；本示例不发送运动目标，第 1 个参数可覆盖默认 socket，Ctrl+C 退出。

#include <chrono>
#include <csignal>
#include <iostream>
#include <mantis/device.hpp>
#include <thread>

using namespace std::chrono_literals;

// 收到 Ctrl+C (SIGINT) 或 SIGTERM 时置 0，让续约循环正常退出。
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

    // 第 2 步：申请 1000 ms 租约（TTL）的 TRAJECTORY 控制会话
    const auto session = device.acquire("mantis-example", mantis::ipc::TRAJECTORY, 1000);
    std::cout << "已取得会话=" << session << "，按 Ctrl+C 结束并释放\n";

    // 第 3 步：每 250 ms 调用一次 keep_alive() 刷新租约，保持会话持续有效
    while (running) {
      device.keep_alive();
      std::cout << "会话已续约\n";
      std::this_thread::sleep_for(250ms);
    }

    // 第 4 步：主动释放会话
    device.release();
    std::cout << "会话已释放\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "操作失败：" << e.what() << '\n';
    return 1;
  }
}
