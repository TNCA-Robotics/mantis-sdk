// 示例功能：离线求取目标末端位置在关节限位内的全部离散逆解。
// 执行流程：用 FK 生成一个可达目标位置 → 调用 mantis_kinematics_ik_all() 获取全部解 → 逐组打印 J1~J3。
// 输出说明：输出解数量及每组解的 J1~J3 角度 (rad)；同一位置对应的不同离散解其末端姿态可能不同。
// 运行要求：构建时 MANTIS_BUILD_KINEMATICS=ON，直接运行即可（纯 C ABI，无异常抛出）。

#include <iostream>
#include <mantis/kinematics.h>

int main() {
  // 第 1 步：给出一组参考关节角（rad），用于通过正解生成保证可达的目标点
  const double reference[3] = {0.4, 0.2, 0.5};

  for (uint32_t link3 : {140u, 200u}) {
    // 第 2 步：先算一次正运动学，得到该组关节角对应的 tool_0 目标位置 (m)
    MantisKinematicsPose target{};
    auto status = mantis_kinematics_fk(link3, reference, &target);
    if (status != MANTIS_KINEMATICS_OK) {
      std::cerr << "FK 求解失败，状态码=" << status << '\n';
      return 1;
    }

    // 第 3 步：调用全解逆运动学，枚举所有满足关节软限位的离散解（按字典序排列）
    MantisKinematicsIkSolutions solutions{};
    status = mantis_kinematics_ik_all(link3, target.position, &solutions);
    if (status != MANTIS_KINEMATICS_OK) {
      std::cerr << "IK 全解失败，状态码=" << status << '\n';
      return 1;
    }

    // 第 4 步：逐组打印找到的逆解
    std::cout << "Link3(mm)=" << link3 << " 可行解数量=" << solutions.count << '\n';
    for (uint32_t i = 0; i < solutions.count; ++i) {
      const auto& q = solutions.joints[i];
      std::cout << "  解 " << i + 1 << " (rad)：" << q[0] << ' ' << q[1] << ' ' << q[2] << '\n';
    }
  }
  return 0;
}
