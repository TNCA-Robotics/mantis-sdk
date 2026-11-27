// 示例功能：使用当前故障令牌（fault_nonce）执行一次故障/保持复位。
// 执行流程：连接守护进程 → 申请 MAINTENANCE 会话 → 查询当前 fault_nonce → 调用 reset_fault() → 释放会话。
// 输出说明：输出本次复位使用的 fault_nonce；复位后设备会尝试恢复至 READY，不会自动发送运动指令。
// 运行要求：已确认故障或保持原因已排除、机械臂活动空间安全；第 1 个参数可覆盖默认 socket。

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

    // 第 3 步：同步查询最新状态，读取当前故障令牌 fault_nonce
    //   每次新故障都会递增 fault_nonce，防止用过时的令牌误复位新发生的故障。
    mantis::ipc::Request request;
    request.mutable_get_state();
    const auto nonce = device.call(request).state().fault_nonce();

    // 第 4 步：提交复位指令并打印确认信息
    device.reset_fault(nonce);
    std::cout << "复位命令已完成，fault_nonce=" << nonce << '\n';

    // 第 5 步：释放维护会话
    device.release();
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "操作失败：" << e.what() << '\n';
    return 1;
  }
}
