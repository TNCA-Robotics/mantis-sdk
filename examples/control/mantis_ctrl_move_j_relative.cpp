// 示例功能：以当前实测关节位置为基准，仅将底座关节（J1）正向微调 +0.02 rad。
// 执行流程：连接守护进程 → 读取当前位置 → 计算相对目标 → 申请会话 → write() 发送 → 释放会话。
// 输出说明：输出目标已发送与指令序号；适合真机小幅点动测试，释放会话后会触发保持，不等待运动到位。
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

    // 第 2 步：读取当前实测四轴位置作为增量运动的基准
    const auto state = device.state();
    if (!state.valid() || !state.fresh() || state.position_size() != 4) {
      std::cerr << "读取失败：需要新鲜且完整的四轴当前位置\n";
      return 1;
    }

    // 第 3 步：在当前位置基础上仅给 J1 增加 0.02 rad（约 1.15°），其余三轴保持不变
    std::array<double, 4> target{
        state.position(0) + 0.02, state.position(1), state.position(2), state.position(3)};

    // 第 4 步：申请 TRAJECTORY 控制会话（租约 5000 ms）
    const auto session = device.acquire("mantis-example", mantis::ipc::TRAJECTORY, 5000);

    // 第 5 步：下发相对运动目标（截止时间 +4 秒，舵机原生速度 300、加速度 20）
    const auto sequence = device.write(target, mantis::monotonic_ns() + 4000000000ULL, 300, 20);

    // 第 6 步：短暂等待 50 ms，确认目标已被发出且未被拒绝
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

    // 第 7 步：打印确认信息并释放控制会话
    std::cout << "相对目标已发送，序号=" << sequence << '\n';
    device.release();
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "操作失败：" << e.what() << '\n';
    return 1;
  }
}
