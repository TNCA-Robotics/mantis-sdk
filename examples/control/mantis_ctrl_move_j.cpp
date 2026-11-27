// 示例功能：发送一次绝对四轴关节目标 {0.10, 0.0, 2.50, 0.0} rad。
// 执行流程：连接守护进程 → 申请 TRAJECTORY 会话 → write() 提交目标 → 等待 50 ms 核对结果 → 释放会话。
// 输出说明：输出目标已发送与指令序号；本示例只演示单次提交，释放会话后会触发保持，不等待运动到位。
// 运行要求：设备处于 READY、四轴力矩已使能、机械臂固定且路径无障碍、急停可用；第 1 个参数可覆盖默认 socket。

#include <array>
#include <chrono>
#include <iostream>
#include <mantis/device.hpp>
#include <thread>

using namespace std::chrono_literals;

int main(int argc, char** argv) {
  // mantis::Device 在连接或 RPC 失败时会抛出异常，统一在最外层捕获。
  try {
    // 第 1 步：配置 UDS 路径并连接已运行的守护进程
    mantis::OpenOptions options;
    if (argc > 1) {
      options.socket_path = argv[1];
    }
    auto device = mantis::Device::open(options);

    // 第 2 步：定义绝对关节目标（单位 rad，顺序：J1 底座、J2 肩、J3 肘、J4 夹爪）
    const std::array<double, 4> target{0.10, 0.0, 2.50, 0.0};

    // 第 3 步：申请 TRAJECTORY 控制会话（租约 5000 ms，独占写入权限）
    const auto session = device.acquire("mantis-example", mantis::ipc::TRAJECTORY, 5000);

    // 第 4 步：非阻塞单槽提交目标
    //   - deadline_mono_ns：当前单调时钟 + 4 秒（过期指令将被守护进程拒绝）
    //   - speed_native=300、acceleration_native=20：舵机原生速度与加速度参数
    const auto sequence = device.write(target, mantis::monotonic_ns() + 4000000000ULL, 300, 20);

    // 第 5 步：短暂等待 50 ms，检查目标是否已被串口发出且未被拒绝
    std::this_thread::sleep_for(50ms);
    const auto result = device.last_write_result();
    if (result.code() != mantis::ipc::OK) {
      std::cerr << "写入被拒绝：" << result.message() << '\n';
      return 1;
    }
    const auto sent = device.state();
    if (sent.session() != session || sent.sent_sequence() < sequence) {
      std::cerr << "50 ms 内尚未确认目标发送，请查询设备状态\n";
      return 1;
    }

    // 第 6 步：打印确认信息并释放控制会话
    std::cout << "目标已发送，序号=" << sequence << '\n';
    device.release();
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "操作失败：" << e.what() << '\n';
    return 1;
  }
}
