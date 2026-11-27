/**
 * @file kinematics.h
 * @brief 声明 Mantis 三关节解析运动学的稳定 C ABI。
 * @details 本接口提供 140 mm 与 200 mm Link3 型号的关节限位、正运动学和位置逆运动学；关节顺序固定为 J1~J3，角度单位为 rad，位置在 base_link 中表达且单位为 m。
 *
 * @brief Declares the stable C ABI for Mantis three-joint analytical kinematics.
 * @details This interface provides joint limits, forward kinematics, and position inverse kinematics for the 140 mm and 200 mm Link3 models. Joint order is fixed as J1 through J3, angles are in rad, and positions are expressed in base_link in m.
 */

#ifndef MANTIS_KINEMATICS_H
#define MANTIS_KINEMATICS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief C ABI 版本号。<br> C ABI version number. */
#define MANTIS_KINEMATICS_ABI_VERSION 1u
/** @brief 操作成功。<br> Operation succeeded. */
#define MANTIS_KINEMATICS_OK 0u
/** @brief link3_mm 不对应可用型号。<br> link3_mm does not identify an available model. */
#define MANTIS_KINEMATICS_MODEL_UNAVAILABLE 1u
/** @brief 指针为空或输入包含非有限数值。<br> A pointer is null or an input contains a non-finite value. */
#define MANTIS_KINEMATICS_INVALID_ARGUMENT 2u
/** @brief 输入关节越界或全部几何逆解超出关节限位。<br> Input joints exceed their limits or every geometric inverse solution violates a joint limit. */
#define MANTIS_KINEMATICS_JOINT_LIMIT 3u
/** @brief 目标位置在几何上不可达。<br> The target position is geometrically unreachable. */
#define MANTIS_KINEMATICS_UNREACHABLE 4u
/** @brief 运动学模型的关节数量。<br> Number of joints in the kinematics model. */
#define MANTIS_KINEMATICS_JOINT_COUNT 3u
/** @brief 单个位置最多返回的离散逆解数量。<br> Maximum number of discrete inverse solutions returned for one position. */
#define MANTIS_KINEMATICS_MAX_IK_SOLUTIONS 8u

/**
 * @struct MantisKinematicsPose
 * @brief tool_0 相对 base_link 的完整刚体位姿。
 * @details position 使用 m；rotation 为行主序 3×3 旋转矩阵，并满足 p_base = rotation * p_tool_0 + position。
 *
 * @brief Complete rigid pose of tool_0 relative to base_link.
 * @details position is in m; rotation is a row-major 3-by-3 rotation matrix satisfying p_base = rotation * p_tool_0 + position.
 */
typedef struct MantisKinematicsPose {
  double position[3];  /**< tool_0 原点在 base_link 中的 [x, y, z]，单位为 m。<br> [x, y, z] position of the tool_0 origin in base_link, in m. */
  double rotation[9];  /**< 从 tool_0 旋转到 base_link 的行主序矩阵。<br> Row-major matrix that rotates vectors from tool_0 into base_link. */
} MantisKinematicsPose;

/**
 * @struct MantisKinematicsJointLimits
 * @brief J1~J3 的闭区间关节限位。
 * @details lower[i] 与 upper[i] 分别为同一关节的最小和最大角度，单位为 rad。
 *
 * @brief Closed joint-limit intervals for J1 through J3.
 * @details lower[i] and upper[i] are the minimum and maximum angles of the same joint in rad.
 */
typedef struct MantisKinematicsJointLimits {
  double lower[3];  /**< J1~J3 下限，单位为 rad。<br> Lower limits for J1 through J3 in rad. */
  double upper[3];  /**< J1~J3 上限，单位为 rad。<br> Upper limits for J1 through J3 in rad. */
} MantisKinematicsJointLimits;

/**
 * @struct MantisKinematicsIkSolutions
 * @brief 一个目标位置的全部限位内离散逆解。
 * @details 有效解位于 joints[0] 至 joints[count-1]，每个解均按 J1~J3 排列并使用 rad；结果按关节角字典序排列。
 *
 * @brief All discrete in-limit inverse solutions for one target position.
 * @details Valid solutions occupy joints[0] through joints[count-1]. Each solution is ordered J1 through J3 in rad, and results are sorted lexicographically by joint angle.
 */
typedef struct MantisKinematicsIkSolutions {
  uint32_t count;  /**< joints 中的有效解数量，范围为 0~8。<br> Number of valid entries in joints, from 0 through 8. */
  double joints[MANTIS_KINEMATICS_MAX_IK_SOLUTIONS][3];  /**< 固定容量的逆解数组，每行按 J1~J3 排列。<br> Fixed-capacity solution array with each row ordered J1 through J3. */
} MantisKinematicsIkSolutions;

/**
 * @brief 查询运行库的 C ABI 版本。
 * @return MANTIS_KINEMATICS_ABI_VERSION 对应的无符号整数。
 *
 * @brief Query the C ABI version of the loaded library.
 * @return Unsigned integer corresponding to MANTIS_KINEMATICS_ABI_VERSION.
 */
uint32_t mantis_kinematics_abi_version(void);

/**
 * @brief 查询内置名义 Link3 型号数量。
 * @return 当前为 2，对应 140 mm 与 200 mm。
 *
 * @brief Query the number of built-in nominal Link3 models.
 * @return Currently 2, corresponding to 140 mm and 200 mm.
 */
uint32_t mantis_kinematics_model_count(void);

/**
 * @brief 检查名义 Link3 型号是否可用。
 * @param link3_mm 名义 Link3 长度，单位为 mm；支持 140 或 200。
 * @return 可用时返回 MANTIS_KINEMATICS_OK，否则返回 MANTIS_KINEMATICS_MODEL_UNAVAILABLE。
 *
 * @brief Check whether a nominal Link3 model is available.
 * @param link3_mm Nominal Link3 length in mm; 140 and 200 are supported.
 * @return MANTIS_KINEMATICS_OK when available, otherwise MANTIS_KINEMATICS_MODEL_UNAVAILABLE.
 */
uint32_t mantis_kinematics_model_status(uint32_t link3_mm);

/**
 * @brief 查询指定型号的 J1~J3 关节限位。
 * @param link3_mm 名义 Link3 长度，单位为 mm；支持 140 或 200。
 * @param out 成功时写入限位的有效可写指针。
 * @return 成功时返回 MANTIS_KINEMATICS_OK；型号不可用或 out 为空时返回对应错误码。
 * @note 失败时不改写 out。
 *
 * @brief Query J1-through-J3 joint limits for a model.
 * @param link3_mm Nominal Link3 length in mm; 140 and 200 are supported.
 * @param out Valid writable pointer receiving the limits on success.
 * @return MANTIS_KINEMATICS_OK on success; otherwise the corresponding code for an unavailable model or null out pointer.
 * @note out is not modified on failure.
 */
uint32_t mantis_kinematics_joint_limits(uint32_t link3_mm, MantisKinematicsJointLimits* out);

/**
 * @brief 计算零插入量模型从 base_link 到 tool_0 的正运动学。
 * @param link3_mm 名义 Link3 长度，单位为 mm；支持 140 或 200。
 * @param joints 指向三个有限且位于限位内的 J1~J3 关节角，单位为 rad。
 * @param out 成功时写入完整位姿的有效可写指针。
 * @return 成功时返回 MANTIS_KINEMATICS_OK，否则返回型号、参数或关节限位错误码。
 * @note 该接口等价于 mantis_kinematics_fk_with_insertion(link3_mm, 0, joints, out)，失败时不改写 out。
 *
 * @brief Compute forward kinematics from base_link to tool_0 for the zero-insertion model.
 * @param link3_mm Nominal Link3 length in mm; 140 and 200 are supported.
 * @param joints Pointer to three finite, in-limit J1-through-J3 angles in rad.
 * @param out Valid writable pointer receiving the complete pose on success.
 * @return MANTIS_KINEMATICS_OK on success; otherwise a model, argument, or joint-limit error code.
 * @note Equivalent to mantis_kinematics_fk_with_insertion(link3_mm, 0, joints, out); out is not modified on failure.
 */
uint32_t mantis_kinematics_fk(uint32_t link3_mm, const double joints[3], MantisKinematicsPose* out);

/**
 * @brief 枚举零插入量模型到目标位置的全部限位内逆解。
 * @param link3_mm 名义 Link3 长度，单位为 mm；支持 140 或 200。
 * @param position tool_0 原点在 base_link 中的有限 [x, y, z]，单位为 m。
 * @param out 成功时写入按字典序排列解集的有效可写指针。
 * @return 成功时返回 MANTIS_KINEMATICS_OK，否则返回型号、参数、不可达或关节限位错误码。
 * @note 逆解只约束位置；每个解的姿态由其正运动学唯一确定。失败时不改写 out。
 *
 * @brief Enumerate every in-limit inverse solution for a target position using the zero-insertion model.
 * @param link3_mm Nominal Link3 length in mm; 140 and 200 are supported.
 * @param position Finite [x, y, z] position of the tool_0 origin in base_link, in m.
 * @param out Valid writable pointer receiving lexicographically sorted solutions on success.
 * @return MANTIS_KINEMATICS_OK on success; otherwise a model, argument, unreachable, or joint-limit error code.
 * @note Inverse kinematics constrains position only; each solution's orientation is uniquely determined by its forward kinematics. out is not modified on failure.
 */
uint32_t mantis_kinematics_ik_all(uint32_t link3_mm, const double position[3], MantisKinematicsIkSolutions* out);

/**
 * @brief 选择零插入量模型中最接近 seed 的位置逆解。
 * @param link3_mm 名义 Link3 长度，单位为 mm；支持 140 或 200。
 * @param position tool_0 原点在 base_link 中的有限 [x, y, z]，单位为 m。
 * @param seed 三个有限且位于限位内的实际 J1~J3 参考角，单位为 rad。
 * @param out 成功时写入三个 J1~J3 解角的有效可写数组，单位为 rad。
 * @return 成功时返回 MANTIS_KINEMATICS_OK，否则返回型号、参数、不可达或关节限位错误码。
 * @note 使用实际角差平方和选择最近解，不对有限位关节执行周期绕回；失败时不改写 out。
 *
 * @brief Select the position inverse solution nearest to seed for the zero-insertion model.
 * @param link3_mm Nominal Link3 length in mm; 140 and 200 are supported.
 * @param position Finite [x, y, z] position of the tool_0 origin in base_link, in m.
 * @param seed Three finite, in-limit actual J1-through-J3 reference angles in rad.
 * @param out Valid writable array receiving three J1-through-J3 solution angles in rad on success.
 * @return MANTIS_KINEMATICS_OK on success; otherwise a model, argument, unreachable, or joint-limit error code.
 * @note Selection minimizes the sum of squared actual angle differences without periodic wraparound across bounded joints; out is not modified on failure.
 */
uint32_t mantis_kinematics_ik(uint32_t link3_mm, const double position[3], const double seed[3], double out[3]);

/**
 * @brief 使用设备管子插入量计算从 base_link 到 tool_0 的正运动学。
 * @param link3_mm 名义 Link3 长度，单位为 mm；型号与关节限位仍由 140 或 200 决定。
 * @param link3_insertion_mm 管子插入量，单位为 mm；有效长度为 link3_mm - link3_insertion_mm。
 * @param joints 指向三个有限且位于限位内的 J1~J3 关节角，单位为 rad。
 * @param out 成功时写入完整位姿的有效可写指针。
 * @return 成功时返回 MANTIS_KINEMATICS_OK，否则返回对应错误码。
 * @note 所有数组和输出指针必须指向大小足够且正确对齐的内存；失败时不改写 out。
 *
 * @brief Compute forward kinematics from base_link to tool_0 using a device-specific tube insertion.
 * @param link3_mm Nominal Link3 length in mm; the 140 or 200 model still determines joint limits.
 * @param link3_insertion_mm Tube insertion in mm; effective length is link3_mm minus link3_insertion_mm.
 * @param joints Pointer to three finite, in-limit J1-through-J3 angles in rad.
 * @param out Valid writable pointer receiving the complete pose on success.
 * @return MANTIS_KINEMATICS_OK on success; otherwise the corresponding error code.
 * @note Every array and output pointer must reference sufficiently large, correctly aligned memory; out is not modified on failure.
 */
uint32_t mantis_kinematics_fk_with_insertion(uint32_t link3_mm, double link3_insertion_mm, const double joints[3], MantisKinematicsPose* out);

/**
 * @brief 使用设备管子插入量枚举目标位置的全部限位内逆解。
 * @param link3_mm 名义 Link3 长度，单位为 mm；型号与关节限位仍由 140 或 200 决定。
 * @param link3_insertion_mm 管子插入量，单位为 mm；有效长度为 link3_mm - link3_insertion_mm。
 * @param position tool_0 原点在 base_link 中的有限 [x, y, z]，单位为 m。
 * @param out 成功时写入按字典序排列解集的有效可写指针。
 * @return 成功时返回 MANTIS_KINEMATICS_OK，否则返回对应错误码。
 * @note MANTIS_KINEMATICS_UNREACHABLE 表示几何不可达；MANTIS_KINEMATICS_JOINT_LIMIT 表示全部几何解越界。失败时不改写 out。
 *
 * @brief Enumerate every in-limit inverse solution for a target position using a device-specific tube insertion.
 * @param link3_mm Nominal Link3 length in mm; the 140 or 200 model still determines joint limits.
 * @param link3_insertion_mm Tube insertion in mm; effective length is link3_mm minus link3_insertion_mm.
 * @param position Finite [x, y, z] position of the tool_0 origin in base_link, in m.
 * @param out Valid writable pointer receiving lexicographically sorted solutions on success.
 * @return MANTIS_KINEMATICS_OK on success; otherwise the corresponding error code.
 * @note MANTIS_KINEMATICS_UNREACHABLE means geometrically unreachable; MANTIS_KINEMATICS_JOINT_LIMIT means every geometric solution violates a limit. out is not modified on failure.
 */
uint32_t mantis_kinematics_ik_all_with_insertion(uint32_t link3_mm, double link3_insertion_mm, const double position[3], MantisKinematicsIkSolutions* out);

/**
 * @brief 使用设备管子插入量选择最接近 seed 的位置逆解。
 * @param link3_mm 名义 Link3 长度，单位为 mm；型号与关节限位仍由 140 或 200 决定。
 * @param link3_insertion_mm 管子插入量，单位为 mm；有效长度为 link3_mm - link3_insertion_mm。
 * @param position tool_0 原点在 base_link 中的有限 [x, y, z]，单位为 m。
 * @param seed 三个有限且位于限位内的实际 J1~J3 参考角，单位为 rad。
 * @param out 成功时写入三个 J1~J3 解角的有效可写数组，单位为 rad。
 * @return 成功时返回 MANTIS_KINEMATICS_OK，否则返回对应错误码。
 * @note 使用实际角差平方和选择最近解，不跨越关节硬限位绕回；失败时不改写 out。
 *
 * @brief Select the inverse solution nearest to seed using a device-specific tube insertion.
 * @param link3_mm Nominal Link3 length in mm; the 140 or 200 model still determines joint limits.
 * @param link3_insertion_mm Tube insertion in mm; effective length is link3_mm minus link3_insertion_mm.
 * @param position Finite [x, y, z] position of the tool_0 origin in base_link, in m.
 * @param seed Three finite, in-limit actual J1-through-J3 reference angles in rad.
 * @param out Valid writable array receiving three J1-through-J3 solution angles in rad on success.
 * @return MANTIS_KINEMATICS_OK on success; otherwise the corresponding error code.
 * @note Selection minimizes the sum of squared actual angle differences without wrapping across hard joint limits; out is not modified on failure.
 */
uint32_t mantis_kinematics_ik_with_insertion(uint32_t link3_mm, double link3_insertion_mm, const double position[3], const double seed[3], double out[3]);

#ifdef __cplusplus
}
#endif

#endif
