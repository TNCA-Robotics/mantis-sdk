// 示例功能：通过维护通道发送一条白名单内的底层固件 JSON-v1 命令。
// 执行流程：检查参数 → 连接守护进程 → 申请 MAINTENANCE 会话 → 调用 maintenance() → 打印固件响应并释放。
// 输出说明：原样输出固件返回的 JSON 字符串；仅守护进程白名单内的低频维护指令允许通过此入口发送。
// 运行要求：设备已停稳且确认命令副作用；必须传入 SOCKET_PATH 和 JSON 两个参数。

#include <iostream>
#include <mantis/device.hpp>

int main(int argc, char** argv) {
  // mantis::Device 在连接或 RPC 失败时会抛出异常，统一在最外层捕获。
  try {
    // 第 1 步：检查必填参数（第 1 个为 socket 路径，第 2 个为固件 JSON 命令）
    if (argc != 3) {
      std::cerr << "用法：" << argv[0] << " SOCKET_PATH 'JSON'\n";
      std::cerr << "默认 socket：/run/tnca-mantis/hardware.sock\n";
      return 1;
    }

    // 第 2 步：连接已运行的守护进程
    mantis::OpenOptions options;
    options.socket_path = argv[1];
    auto device = mantis::Device::open(options);

    // 第 3 步：申请 MAINTENANCE 维护会话（底层维护命令仅允许在维护模式下执行）
    device.acquire("mantis-example", mantis::ipc::MAINTENANCE, 5000);

    // 第 4 步：发送固件 JSON 命令并打印返回内容（例如 '{"T":409,"cmd":0}' 会切换为串口控制源）
    const auto response = device.maintenance(argv[2]);
    std::cout << "固件响应：" << response << '\n';

    // 第 5 步：释放维护会话
    device.release();
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "操作失败：" << e.what() << '\n';
    return 1;
  }
}
