// 示例功能：使能全部四个关节的电机力矩（采用 HOLD_ACTUAL 策略，在当前位置锁紧不乱动）。
// 执行流程：连接守护进程 → 申请 MAINTENANCE 会话 → 调用 set_torque(true) → 释放会话。
// 输出说明：输出力矩使能命令已完成；实际力矩状态可通过诊断示例查看。
// 运行要求：机械臂与负载已可靠支撑且确认上力矩安全；第 1 个参数可覆盖默认 socket。

#include <iostream>
#include <mantis/device.hpp>

int main(int argc, char** argv) {
  // mantis::Device 在连接或 RPC 失败时会抛出异常，统一在最外层捕获。
  try {
    // 第 1 步：检查参数并连接已运行的守护进程
    if (argc > 2) {
      std::cerr << "用法：" << argv[0] << " [SOCKET_PATH]\n";
      return 1;
    }
    mantis::OpenOptions options;
    if (argc > 1) {
      options.socket_path = argv[1];
    }
    auto device = mantis::Device::open(options);

    // 第 2 步：申请 MAINTENANCE 维护会话（力矩开关仅允许在维护模式下执行）
    device.acquire("mantis-example", mantis::ipc::MAINTENANCE, 5000);

    // 第 3 步：下发力矩使能指令（true 对应底层 HOLD_ACTUAL 策略，在当前实测位置上锁）
    device.set_torque(true);
    std::cout << "四轴力矩使能命令已完成\n";

    // 第 4 步：释放维护会话
    device.release();
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "操作失败：" << e.what() << '\n';
    return 1;
  }
}
