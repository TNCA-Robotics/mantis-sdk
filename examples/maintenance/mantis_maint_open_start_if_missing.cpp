// 示例功能：演示 OpenPolicy::StartIfMissing —— 优先连接已有守护进程，不存在时自动拉起自有实例。
// 执行流程：组装 OpenOptions → 调用 Device::open() → 轮询等待进入 READY 阶段 → 退出时自动回收自有子进程。
// 输出说明：输出 socket 路径与就绪确认；若原本已有外部守护进程，退出时不会关闭外部进程。
// 运行要求：socket 父目录须归属当前用户且权限为 0700；可选传入 socket、守护进程路径、硬件 YAML、串口与运行时 YAML。

#include <chrono>
#include <iostream>
#include <mantis/device.hpp>
#include <thread>

using namespace std::chrono_literals;

int main(int argc, char** argv) {
  // mantis::Device 在连接、拉起子进程或 RPC 失败时会抛出异常，统一在最外层捕获。
  try {
    // 第 1 步：校验命令行参数数量（支持 0 个、1 个或 5 个位置参数）
    if (argc != 1 && argc != 2 && argc != 6) {
      std::cerr << "用法：" << argv[0]
                << " [SOCKET_PATH [HARDWARED HARDWARE_YAML SERIAL_PATH CONFIG_YAML]]\n";
      return 1;
    }

    // 第 2 步：配置 OpenPolicy::StartIfMissing 及按需拉起守护进程时的命令行参数
    mantis::OpenOptions options;
    options.policy = mantis::OpenPolicy::StartIfMissing;
    if (argc > 1) {
      options.socket_path = argv[1];
    }
    if (argc == 6) {
      options.hardwared = argv[2];
      options.hardwared_arguments = {
          "--hardware", argv[3], "--serial", argv[4], "--config", argv[5]};
    }

    // 第 3 步：打开设备连接（若目标 socket 不存在，SDK 会自动拉起 mantis-hardwared）
    auto device = mantis::Device::open(options);

    // 第 4 步：等待守护进程完成串口握手并进入 READY 阶段（最多等待 20 秒）
    const auto deadline = std::chrono::steady_clock::now() + 20s;
    while (device.state().phase() != mantis::ipc::READY &&
           std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(100ms);
    }

    // 第 5 步：确认已就绪且状态新鲜；程序退出时 device 析构会自动回收本进程拉起的守护进程
    const auto state = device.state();
    if (state.phase() != mantis::ipc::READY || !state.fresh()) {
      std::cerr << "等待 READY 超时，请检查串口、硬件 YAML 与启动日志\n";
      return 1;
    }
    std::cout << "socket=" << options.socket_path << " 已就绪\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "操作失败：" << e.what() << '\n';
    return 1;
  }
}
