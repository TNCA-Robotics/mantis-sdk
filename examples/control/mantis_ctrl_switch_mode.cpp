// 示例功能：演示标准控制模式切换流程（TRAJECTORY → SERVO）。
// 执行流程：连接守护进程 → 申请 TRAJECTORY 会话 → hold() 并确认停稳 → set_mode() 切到 SERVO → 释放会话。
// 输出说明：输出切换后的当前控制模式；注意模式仅在当前会话内有效，释放会话后即结束。
// 运行要求：设备满足控制准入条件且保持操作安全；第 1 个参数可覆盖默认 socket。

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

    // 第 2 步：先以 TRAJECTORY 模式申请控制会话（租约 5000 ms）
    device.acquire("mantis-example", mantis::ipc::TRAJECTORY, 5000);

    // 第 3 步：切换模式前必须先执行 hold()，并通过 get_state 确认已停稳（hold_confirmed）
    device.hold();
    mantis::ipc::Request request;
    request.mutable_get_state();
    if (!device.call(request).state().hold_confirmed()) {
      std::cerr << "模式切换失败：尚未收到保持确认(hold_confirmed)\n";
      return 1;
    }

    // 第 4 步：调用 set_mode(预期当前模式, 目标模式) 切换到 SERVO
    device.set_mode(mantis::ipc::TRAJECTORY, mantis::ipc::SERVO);

    // 第 5 步：重新查询状态验证切换结果，然后释放会话
    const auto state = device.call(request).state();
    std::cout << "当前控制模式=" << mantis::ipc::ControlMode_Name(state.mode()) << '\n';
    device.release();
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "操作失败：" << e.what() << '\n';
    return 1;
  }
}
