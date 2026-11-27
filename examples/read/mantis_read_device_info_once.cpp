// 示例功能：读取一次固件信息、夹爪配置与四轴关节限位。
// 执行流程：连接守护进程 → 调用 info() → 输出产品/固件版本、夹爪型号及 J1~J4 弧度限位。
// 输出说明：关节限位单位为 rad；restart_required=1 表示新写入的夹爪配置需重启机械臂后生效。
// 运行要求：mantis-hardwared 已启动；未传参数时连接 /run/tnca-mantis/hardware.sock，第 1 个参数可覆盖路径。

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

    // 第 2 步：同步查询固件上报的设备静态信息
    const auto info = device.info();

    // 第 3 步：打印产品、固件版本与夹爪配置状态
    std::cout << "产品=" << info.product() << " 固件版本=" << info.firmware() << '\n';
    std::cout << "当前生效夹爪=" << info.active_gripper_profile()
              << " 已持久化夹爪=" << info.stored_gripper_profile() << '\n';
    std::cout << "需要重启生效(restart_required)=" << info.restart_required() << '\n';

    // 第 4 步：逐轴打印关节软限位（顺序：J1 底座、J2 肩、J3 肘、J4 夹爪）
    for (int i = 0; i < info.joint_limits_size(); ++i) {
      const auto& limit = info.joint_limits(i);
      std::cout << "J" << i + 1 << " 限位(rad)：" << limit.min() << " ~ " << limit.max() << '\n';
    }
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "操作失败：" << e.what() << '\n';
    return 1;
  }
}
