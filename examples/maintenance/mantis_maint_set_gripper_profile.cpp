// 示例功能：向固件持久化写入指定的夹爪型号配置（GRIPPER_A_V1 或 LEGACY_GRIPPER_V1）。
// 执行流程：检查参数 → 连接守护进程 → 申请 MAINTENANCE 会话 → 调用 set_gripper_profile() → 查询是否需重启 → 释放会话。
// 输出说明：输出已提交的夹爪型号与 restart_required（1 表示需要重新上电机械臂使新配置生效）。
// 运行要求：设备已停稳且已核实实物夹爪型号；必须传入 SOCKET_PATH 和 PROFILE 两个参数。

#include <iostream>
#include <mantis/device.hpp>

int main(int argc, char** argv) {
  // mantis::Device 在连接或 RPC 失败时会抛出异常，统一在最外层捕获。
  try {
    // 第 1 步：检查必填参数（第 1 个为 socket 路径，第 2 个为夹爪型号名称）
    if (argc != 3) {
      std::cerr << "用法：" << argv[0] << " SOCKET_PATH GRIPPER_A_V1|LEGACY_GRIPPER_V1\n";
      std::cerr << "默认 socket：/run/tnca-mantis/hardware.sock\n";
      return 1;
    }

    // 第 2 步：连接已运行的守护进程
    mantis::OpenOptions options;
    options.socket_path = argv[1];
    auto device = mantis::Device::open(options);

    // 第 3 步：申请 MAINTENANCE 维护会话（租约 5000 ms）
    device.acquire("mantis-example", mantis::ipc::MAINTENANCE, 5000);

    // 第 4 步：写入持久化夹爪型号，并查询固件是否要求重启生效
    device.set_gripper_profile(argv[2]);
    std::cout << "已提交夹爪型号：" << argv[2] << '\n';
    std::cout << "需要重启生效(restart_required)=" << device.info().restart_required() << '\n';

    // 第 5 步：释放维护会话
    device.release();
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "操作失败：" << e.what() << '\n';
    return 1;
  }
}
