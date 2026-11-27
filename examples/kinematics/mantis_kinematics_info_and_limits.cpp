// 示例功能：离线查询运动学库的 ABI 版本、支持模型数量及三轴关节软限位。
// 执行流程：校验 ABI 版本号 → 读取模型数量 → 分别查询 140 mm 与 200 mm Link3 的 J1~J3 限位。
// 输出说明：输出 ABI 版本、模型总数、Link3 规格 (mm) 以及 J1~J3 上下限 (rad)。
// 运行要求：构建时 MANTIS_BUILD_KINEMATICS=ON，直接运行即可（纯 C ABI，无异常抛出）。

#include <iostream>
#include <mantis/kinematics.h>

int main() {
  // 第 1 步：核对运行时动态库的 ABI 版本与编译期头文件版本是否一致
  const auto version = mantis_kinematics_abi_version();
  if (version != MANTIS_KINEMATICS_ABI_VERSION) {
    std::cerr << "运动学库 ABI 版本不匹配\n";
    return 1;
  }

  // 第 2 步：输出 ABI 版本和内置支持的机械臂规格数量
  std::cout << "ABI 版本=" << version
            << " 支持模型数量=" << mantis_kinematics_model_count() << '\n';

  // 第 3 步：逐个规格查询 J1~J3 关节限位（单位 rad）
  for (uint32_t link3 : {140u, 200u}) {
    MantisKinematicsJointLimits limits{};
    const auto status = mantis_kinematics_joint_limits(link3, &limits);
    if (status != MANTIS_KINEMATICS_OK) {
      std::cerr << "查询限位失败，状态码=" << status << '\n';
      return 1;
    }

    std::cout << "Link3(mm)=" << link3 << '\n';
    for (int i = 0; i < 3; ++i) {
      std::cout << "  J" << i + 1 << " 限位(rad)："
                << limits.lower[i] << " ~ " << limits.upper[i] << '\n';
    }
  }
  return 0;
}
