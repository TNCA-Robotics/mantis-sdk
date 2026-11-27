// 示例功能：向设备发送保持指令（hold），让机械臂在当前位置停稳。
// 执行流程：连接守护进程 → 申请 MAINTENANCE 会话 → 调用 hold() → 查询 hold_confirmed → 释放会话。
// 输出说明：输出保持已确认；保持后设备会进入 HOLD 阶段，再次运动前需先执行故障复位恢复 READY。
// 运行要求：守护进程已就绪且无其他客户端持有写会话；第 1 个参数可覆盖默认 socket。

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

    // 第 2 步：申请 MAINTENANCE 维护会话（租约 5000 ms）
    device.acquire("mantis-example", mantis::ipc::MAINTENANCE, 5000);

    // 第 3 步：下发保持指令，停止当前运动并锁住当前位置
    device.hold();

    // 第 4 步：通过 get_state RPC 同步确认守护进程已报告 hold_confirmed
    mantis::ipc::Request request;
    request.mutable_get_state();
    if (!device.call(request).state().hold_confirmed()) {
      std::cerr << "保持尚未确认，请稍后检查设备状态\n";
      return 1;
    }

    // 第 5 步：打印确认结果并释放维护会话
    std::cout << "保持已确认\n";
    device.release();
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "操作失败：" << e.what() << '\n';
    return 1;
  }
}
