// 示例功能：读取一次主机硬件规格与夹爪配置匹配状态。
// 执行流程：连接守护进程 → 调用 configuration() → 输出 Link3 规格、相机与夹爪匹配信息。
// 输出说明：输出 Link3 名义长度 (mm)、相机型号、预期/实际夹爪配置以及是否匹配（1 表示匹配）。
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

    // 第 2 步：查询守护进程加载的硬件配置与设备当前生效配置的比对结果
    const auto config = device.configuration();

    // 第 3 步：打印硬件规格与夹爪匹配状态
    std::cout << "Link3 名义规格(mm)=" << config.link3() << " 相机=" << config.camera() << '\n';
    std::cout << "主机预期夹爪=" << config.expected_gripper_profile() << '\n';
    std::cout << "设备当前夹爪=" << config.active_gripper_profile()
              << " 配置匹配=" << config.matches() << '\n';
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "操作失败：" << e.what() << '\n';
    return 1;
  }
}
