#include <mantis/kinematics.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#define CHECK(x)                                                            \
  do {                                                                      \
    if (!(x)) {                                                             \
      fprintf(stderr, "运动学 ABI 检查失败：%s，第 %d 行\n", #x, __LINE__); \
      return 1;                                                             \
    }                                                                       \
  } while (0)
int main(void) {
  CHECK(mantis_kinematics_abi_version() == MANTIS_KINEMATICS_ABI_VERSION);
  CHECK(mantis_kinematics_model_count() == 2);
  CHECK(mantis_kinematics_model_status(141) == MANTIS_KINEMATICS_MODEL_UNAVAILABLE);
  for (unsigned mm = 140; mm <= 200; mm += 60) {
    MantisKinematicsJointLimits limits;
    CHECK(mantis_kinematics_joint_limits(mm, &limits) == MANTIS_KINEMATICS_OK);
    CHECK(limits.lower[0] < -3.14 && limits.upper[1] > 1.57);
    const double q[3] = {0.4, 0.2, 0.5};
    double answer[3];
    MantisKinematicsPose pose;
    CHECK(mantis_kinematics_fk(mm, q, &pose) == MANTIS_KINEMATICS_OK);
    CHECK(mantis_kinematics_ik(mm, pose.position, q, answer) == MANTIS_KINEMATICS_OK);
    for (unsigned i = 0; i < 3; ++i)
      CHECK(fabs(answer[i] - q[i]) < 1e-10);
    MantisKinematicsIkSolutions solutions;
    CHECK(mantis_kinematics_ik_all(mm, pose.position, &solutions) == MANTIS_KINEMATICS_OK);
    CHECK(solutions.count >= 4 && solutions.count <= MANTIS_KINEMATICS_MAX_IK_SOLUTIONS);
    for (unsigned i = 0; i < solutions.count; ++i) {
      MantisKinematicsPose actual;
      CHECK(mantis_kinematics_fk(mm, solutions.joints[i], &actual) == MANTIS_KINEMATICS_OK);
      for (unsigned j = 0; j < 3; ++j)
        CHECK(fabs(actual.position[j] - pose.position[j]) < 1e-10);
    }
    MantisKinematicsPose saved = pose;
    double bad[3] = {NAN, 0, 0};
    CHECK(mantis_kinematics_fk(mm, bad, &pose) == MANTIS_KINEMATICS_INVALID_ARGUMENT);
    CHECK(memcmp(&saved, &pose, sizeof(pose)) == 0);
    CHECK(mantis_kinematics_fk(mm, NULL, &pose) == MANTIS_KINEMATICS_INVALID_ARGUMENT);
    CHECK(mantis_kinematics_fk(mm, q, NULL) == MANTIS_KINEMATICS_INVALID_ARGUMENT);
    CHECK(mantis_kinematics_ik(mm, NULL, q, answer) == MANTIS_KINEMATICS_INVALID_ARGUMENT);
    CHECK(mantis_kinematics_ik(mm, pose.position, NULL, answer) ==
          MANTIS_KINEMATICS_INVALID_ARGUMENT);
    CHECK(mantis_kinematics_ik(mm, pose.position, q, NULL) == MANTIS_KINEMATICS_INVALID_ARGUMENT);
    CHECK(mantis_kinematics_ik_all(mm, pose.position, NULL) == MANTIS_KINEMATICS_INVALID_ARGUMENT);
    CHECK(mantis_kinematics_joint_limits(mm, NULL) == MANTIS_KINEMATICS_INVALID_ARGUMENT);
    const double far[3] = {1, 1, 1};
    memcpy(answer, q, sizeof(answer));
    CHECK(mantis_kinematics_ik(mm, far, q, answer) == MANTIS_KINEMATICS_UNREACHABLE);
    CHECK(memcmp(answer, q, sizeof(answer)) == 0);
  }
  return 0;
}
