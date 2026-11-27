// 示例功能：读取一次当前故障状态与复位令牌（fault_nonce）。
// 执行流程：连接守护进程 → 发送 get_state RPC → 打印故障码、故障原因和 fault_nonce。
// 输出说明：OK 表示当前无故障；非 OK 时可核对原因后使用 fault_nonce 调用 reset_fault 复位。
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

    // 第 2 步：通过 get_state RPC 向守护进程同步拉取最新状态（而非本地缓存）
    mantis::ipc::Request request;
    request.mutable_get_state();
    const auto state = device.call(request).state();

    // 第 3 步：打印故障码、描述以及用于故障复位的令牌 fault_nonce
    std::cout << "故障码=" << mantis::ipc::Code_Name(state.fault().code()) << '\n';
    std::cout << "故障原因=" << state.fault().message() << '\n';
    std::cout << "复位令牌(fault_nonce)=" << state.fault_nonce() << '\n';
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "操作失败：" << e.what() << '\n';
    return 1;
  }
}
