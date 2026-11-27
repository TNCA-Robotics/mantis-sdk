// 示例功能：读取一次设备激活状态（演示底层 Protobuf Request/Response 调用方式）。
// 执行流程：连接守护进程 → 构造 get_activation_status 请求 → 同步调用 call() → 打印结果。
// 输出说明：输出激活状态（当前版本默认返回 DISABLED）与 request_code。
// 运行要求：mantis-hardwared 已启动；未传参数时连接 /run/tnca-mantis/hardware.sock，第 1 个参数可覆盖路径。

#include <iostream>
#include <mantis/device.hpp>

int main(int argc, char** argv) {
  // mantis::Device 在连接或 RPC 失败时会抛出 mantis::Error（继承自 std::runtime_error），
  // 因此在最外层统一捕获并打印可读的中文错误原因。
  try {
    // 第 1 步：配置 UDS 路径并连接已运行的守护进程
    mantis::OpenOptions options;
    if (argc > 1) {
      options.socket_path = argv[1];
    }
    auto device = mantis::Device::open(options);

    // 第 2 步：构造底层 IPC 请求，并通过 device.call() 同步发送
    mantis::ipc::Request request;
    request.mutable_get_activation_status();
    const auto activation = device.call(request).activation();

    // 第 3 步：打印激活状态与请求码
    std::cout << "激活状态=" << mantis::ipc::ActivationState_Name(activation.state()) << '\n';
    std::cout << "request_code=" << activation.request_code() << '\n';
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "操作失败：" << e.what() << '\n';
    return 1;
  }
}
