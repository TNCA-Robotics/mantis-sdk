// 示例功能：离线计算三轴关节角的正运动学（base_link → tool_0）。
// 执行流程：准备一组 J1~J3 关节角 → 分别对 140 mm 与 200 mm Link3 调用 mantis_kinematics_fk() → 打印位置与旋转矩阵。
// 输出说明：位置单位 m（在 base_link 坐标系中），旋转矩阵为行主序 3×3 矩阵；本示例纯本地计算，不连接设备。
// 运行要求：构建时 MANTIS_BUILD_KINEMATICS=ON，直接运行即可（纯 C ABI，无异常抛出）。

#include <iostream>
#include <mantis/kinematics.h>

int main() {
  // 第 1 步：准备输入的三轴关节角（顺序：J1 底座、J2 肩、J3 肘，单位 rad）
  const double joints[3] = {0.4, 0.2, 0.5};

  // 第 2 步：分别对 140 mm 和 200 mm 两种 Link3 名义规格执行正运动学求解
  for (uint32_t link3 : {140u, 200u}) {
    MantisKinematicsPose pose{};
    const auto status = mantis_kinematics_fk(link3, joints, &pose);
    if (status != MANTIS_KINEMATICS_OK) {
      std::cerr << "FK 求解失败，状态码=" << status << '\n';
      return 1;
    }

    // 第 3 步：输出 tool_0 原点位置 (m) 与 3×3 姿态旋转矩阵
    std::cout << "Link3(mm)=" << link3 << " tool_0 位置(m)："
              << pose.position[0] << ' ' << pose.position[1] << ' ' << pose.position[2] << '\n';
    std::cout << "旋转矩阵(行主序)：\n";
    for (int row = 0; row < 3; ++row) {
      std::cout << "  " << pose.rotation[row * 3] << ' ' << pose.rotation[row * 3 + 1]
                << ' ' << pose.rotation[row * 3 + 2] << '\n';
    }
  }
  return 0;
}
