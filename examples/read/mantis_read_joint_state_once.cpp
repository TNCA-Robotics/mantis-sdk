// 示例功能：读取一次四轴关节位置与速度。
// 执行流程：连接守护进程 → 调用 state() 获取最新缓存 → 校验反馈有效性与新鲜度 → 打印 J1~J4 数据。
// 输出说明：J1~J4 依次为底座、肩、肘、夹爪；位置单位 rad，速度单位 rad/s。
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

    // 第 2 步：读取最新状态缓存，并确认四轴位置与速度有效且未过期
    const auto state = device.state();
    if (!state.valid() || !state.fresh() || state.position_size() != 4 || state.velocity_size() != 4) {
      std::cerr << "读取失败：当前四轴反馈不完整或已过期\n";
      return 1;
    }

    // 第 3 步：按 J1~J4 顺序输出关节位置和速度
    for (int i = 0; i < 4; ++i) {
      std::cout << "J" << i + 1 << " 位置(rad)=" << state.position(i)
                << " 速度(rad/s)=" << state.velocity(i) << '\n';
    }
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "操作失败：" << e.what() << '\n';
    return 1;
  }
}
