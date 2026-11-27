// 示例功能：保持机械臂前三轴（J1~J3）在当前实测位置不动，仅将夹爪（J4）目标设为 0.50 rad。
// 执行流程：连接守护进程 → 读取当前四轴位置 → 仅替换 J4 目标 → 申请会话 → write() 发送 → 释放会话。
// 输出说明：0 rad 表示夹爪闭合端，角度增大表示张开；释放会话会保持当前姿态，本示例不等待运动到位。
// 运行要求：设备处于 READY 且四轴力矩已使能、夹爪空载、急停可用；第 1 个参数可覆盖默认 socket。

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

    // 第 2 步：读取当前实测关节位置，用作前三轴的保持目标
    const auto state = device.state();
    if (!state.valid() || !state.fresh() || state.position_size() != 4) {
      std::cerr << "读取失败：需要新鲜且完整的四轴当前位置\n";
      return 1;
    }

    // 第 3 步：构造目标数组（顺序：J1 底座、J2 肩、J3 肘、J4 夹爪），仅修改 J4 为 0.50 rad
    std::array<double, 4> target{
        state.position(0), state.position(1), state.position(2), 0.50};

    // 第 4 步：申请 TRAJECTORY 控制会话（租约 5000 ms，独占写入权限）
    const auto session = device.acquire("mantis-example", mantis::ipc::TRAJECTORY, 5000);

    // 第 5 步：提交四轴目标
    //   - deadline_mono_ns：当前单调时钟 + 4 秒（超时未发送则自动丢弃）
    //   - speed_native=300、acceleration_native=20：舵机原生速度与加速度参数
    const auto sequence = device.write(target, mantis::monotonic_ns() + 4000000000ULL, 300, 20);

    // 第 6 步：短暂等待 50 ms，确认后台线程已把该目标发出且未被守护进程拒绝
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

    // 第 7 步：打印发送确认并释放控制会话
    std::cout << "夹爪目标已发送，序号=" << sequence << '\n';
    device.release();
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "操作失败：" << e.what() << '\n';
    return 1;
  }
}
