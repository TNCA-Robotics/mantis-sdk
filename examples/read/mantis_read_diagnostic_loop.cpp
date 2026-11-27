// 示例功能：以约 2 Hz 循环查看供电电压及五个物理舵机的缓存诊断信息。
// 执行流程：注册退出信号 → 连接守护进程 → 每 500 ms 读取一次 state().diagnostic() 并打印。
// 输出说明：输出电源电压 (V)、各舵机 ID（11~15）、温度 (℃) 与电机电流 (A)；读取频率不改变底层诊断周期。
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

    // 第 3 步：以 2 Hz（每 500 ms 一次）循环读取缓存中的诊断信息
    while (running) {
      const auto state = device.state();

      // 检查诊断缓存是否新鲜且包含全部 5 颗物理舵机（底座 11、双肩 12/13、肘 14、夹爪 15）
      if (!state.diagnostics_fresh() || state.diagnostic().servos_size() != 5) {
        std::cerr << "读取失败：当前诊断反馈不完整或已过期\n";
        return 1;
      }

      // 打印电源电压与逐个舵机的温度、电流
      const auto& diagnostic = state.diagnostic();
      std::cout << "电源电压(V)=" << diagnostic.voltage_v() << '\n';
      for (const auto& servo : diagnostic.servos()) {
        std::cout << "  舵机ID=" << servo.id() << " 温度(℃)=" << servo.temperature_c()
                  << " 电流(A)=" << servo.motor_current_a() << '\n';
      }

      std::this_thread::sleep_for(500ms);
    }
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "操作失败：" << e.what() << '\n';
    return 1;
  }
}
