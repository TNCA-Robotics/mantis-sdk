// 示例功能：离线演示固件 JSON-v1 协议的关节目标编码、快速状态解码与结果码映射。
// 执行流程：构造示例 DeviceInfo 限位 → 编码 T102 目标帧 → 解码 T1051 状态帧 → 映射 T210 响应结果。
// 输出说明：依次输出编码后的串口命令（自带换行）、解析出的反馈序号与四轴位置、映射后的 IPC 结果码。
// 运行要求：纯离线运行，无需机械臂或守护进程；内置限位仅作协议演示。

#include <array>
#include <iostream>
#include <mantis/protocol.hpp>

int main() {
  // mantis::protocol 在 JSON 解析失败或目标越限时可能抛出异常，统一在最外层捕获。
  try {
    // 第 1 步：构造一份本地 DeviceInfo（包含四轴限位与最大原生速度/加速度），供编码校验使用
    mantis::ipc::DeviceInfo info;
    const std::array<std::array<double, 2>, 4> limits{{
        {-3.141592653589793, 3.141592653589793},
        {-1.5707963267948966, 1.5707963267948966},
        {-0.7853981633974483, 3.141592653589793},
        {0.0, 2.15}}};
    for (const auto& bounds : limits) {
      auto* limit = info.add_joint_limits();
      limit->set_min(bounds[0]);
      limit->set_max(bounds[1]);
    }
    info.set_speed_max(4096);
    info.set_acc_max(254);

    // 第 2 步：将四轴弧度目标编码为固件串口 JSON-v1 命令（T102，返回值自带末尾换行符）
    const std::array<double, 4> target{0.0, 0.0, 2.618, 0.5};
    const auto command = mantis::protocol::targets(info, target, 300, 20);
    std::cout << "编码后的串口命令：" << command;

    // 第 3 步：解析一条固件快速反馈 JSON（T1051），提取序号与四轴实测弧度
    const auto feedback = mantis::protocol::fast_state(mantis::protocol::parse(
        R"({"T":1051,"n":42,"age":0,"v":1,"q":[0,0,2.618,0.5],"on":31,"se":0,"g":0})"));
    std::cout << "反馈序号=" << feedback.number << " 四轴位置(rad)：";
    for (double value : feedback.position) {
      std::cout << ' ' << value;
    }
    std::cout << '\n';

    // 第 4 步：将固件命令响应 JSON（T210）映射为统一的 IPC Result 结构
    const auto result = mantis::protocol::result(mantis::protocol::parse(
        R"({"T":210,"ok":true,"code":"OK"})"));
    if (result.code() != mantis::ipc::OK) {
      std::cerr << "固件返回错误：" << result.message() << '\n';
      return 1;
    }
    std::cout << "映射结果码=" << mantis::ipc::Code_Name(result.code())
              << " firmware_code=" << result.firmware_code() << '\n';
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "操作失败：" << e.what() << '\n';
    return 1;
  }
}
