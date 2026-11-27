// 示例功能：读取一次供电与五个物理舵机的诊断信息。
// 执行流程：连接守护进程 → 读取本地状态缓存 state() → 校验诊断新鲜度 → 打印电压、电流与各舵机状态。
// 输出说明：输出电源电压 (V)、总线电流 (A)，以及 5 颗舵机（ID 11~15）的温度 (℃) 与电流 (A)。
// 运行要求：mantis-hardwared 已启动；默认 socket 为 /run/tnca-mantis/hardware.sock，第 1 个参数可覆盖路径。

#include <iostream>
#include <mantis/device.hpp>

int main(int argc, char** argv) {
  // mantis::Device 在连接或 RPC 失败时会抛出异常，统一在最外层捕获。
  try {
    // 第 1 步：配置 UDS 路径并连接已运行的守护进程
    mantis::OpenOptions options;
    if (argc > 1) {
      options.socket_path = argv[1];
    }
    auto device = mantis::Device::open(options);

    // 第 2 步：读取最新状态缓存，确认诊断数据新鲜且包含全部 5 颗物理舵机
    const auto state = device.state();
    if (!state.diagnostics_fresh() || state.diagnostic().servos_size() != 5) {
      std::cerr << "读取失败：当前诊断反馈不完整或已过期\n";
      return 1;
    }

    // 第 3 步：打印供电监测数据与各舵机遥测信息
    const auto& diagnostic = state.diagnostic();
    std::cout << "电源电压(V)=" << diagnostic.voltage_v()
              << " 总线电流(A)=" << diagnostic.supply_current_a() << '\n';
    for (const auto& servo : diagnostic.servos()) {
      std::cout << "  舵机ID=" << servo.id() << " 温度(℃)=" << servo.temperature_c()
                << " 电流(A)=" << servo.motor_current_a() << '\n';
    }
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "操作失败：" << e.what() << '\n';
    return 1;
  }
}
