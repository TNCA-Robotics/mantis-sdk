// 示例功能：离线求取最接近给定种子关节角（seed）的位置逆解，并用 FK 反验位置精度。
// 执行流程：FK 生成目标位置 → 调用 mantis_kinematics_ik() 按 seed 选最近解 → 用 FK 回代检查位置残差。
// 输出说明：输出最近解的 J1~J3 角度 (rad) 与 FK 回代位置残差 (m)，残差应不超过 1e-9 m。
// 运行要求：构建时 MANTIS_BUILD_KINEMATICS=ON，直接运行即可（纯 C ABI，无异常抛出）。

#include <cmath>
#include <iostream>
#include <mantis/kinematics.h>

int main() {
  // 第 1 步：准备参考关节角（用于生成目标点）和邻近种子角 seed（用于从多个逆解中挑出最近的一组）
  const double reference[3] = {0.4, 0.2, 0.5};
  const double seed[3] = {0.42, 0.18, 0.53};

  for (uint32_t link3 : {140u, 200u}) {
    // 第 2 步：通过正运动学算出目标 tool_0 位置 (m)
    MantisKinematicsPose target{};
    auto status = mantis_kinematics_fk(link3, reference, &target);
    if (status != MANTIS_KINEMATICS_OK) {
      std::cerr << "FK 求解失败，状态码=" << status << '\n';
      return 1;
    }

    // 第 3 步：调用最近逆解接口，选择与 seed 关节角差平方和最小的解
    double solution[3]{};
    status = mantis_kinematics_ik(link3, target.position, seed, solution);
    if (status != MANTIS_KINEMATICS_OK) {
      std::cerr << "IK 求解失败，状态码=" << status << '\n';
      return 1;
    }

    // 第 4 步：把逆解结果代回正运动学，计算与目标位置的欧氏距离残差
    MantisKinematicsPose actual{};
    status = mantis_kinematics_fk(link3, solution, &actual);
    if (status != MANTIS_KINEMATICS_OK) {
      std::cerr << "FK 回代验证失败，状态码=" << status << '\n';
      return 1;
    }
    double squared_error = 0.0;
    for (int i = 0; i < 3; ++i) {
      squared_error += std::pow(actual.position[i] - target.position[i], 2);
    }
    const double residual = std::sqrt(squared_error);

    // 第 5 步：打印逆解与位置残差，并确认精度满足 1e-9 m
    std::cout << "Link3(mm)=" << link3 << " 最近解(rad)："
              << solution[0] << ' ' << solution[1] << ' ' << solution[2] << '\n';
    std::cout << "  FK 回代位置残差(m)=" << residual << '\n';
    if (residual > 1e-9) {
      std::cerr << "位置残差超限\n";
      return 1;
    }
  }
  return 0;
}
