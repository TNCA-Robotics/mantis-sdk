// 示例功能：读取一次设备生命周期阶段、控制模式与会话状态。
// 执行流程：连接守护进程 → 发送 get_state RPC → 输出阶段、模式、当前会话编号与已发送指令序号。
// 输出说明：查询成功仅表示通信正常，是否允许运动需确认阶段为 READY 且无故障。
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

    // 第 2 步：通过 get_state RPC 同步拉取设备实时状态
    mantis::ipc::Request request;
    request.mutable_get_state();
    const auto state = device.call(request).state();

    // 第 3 步：打印阶段、控制模式、当前持有的会话 ID 及串口已发送目标序号
    std::cout << "阶段=" << mantis::ipc::DevicePhase_Name(state.phase())
              << " 控制模式=" << mantis::ipc::ControlMode_Name(state.mode()) << '\n';
    std::cout << "当前会话=" << state.session()
              << " 已发送序号(sent_sequence)=" << state.sent_sequence() << '\n';
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "操作失败：" << e.what() << '\n';
    return 1;
  }
}
