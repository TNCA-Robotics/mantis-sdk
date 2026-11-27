//! Mantis 三关节解析运动学模型与几何求解器。
//!
//! Mantis three-joint analytical kinematics model and geometric solver.

use crate::{
    math::{self, Vector},
    Error, IkSolutions, JointLimits, Pose, MAX_IK_SOLUTIONS,
};
use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI, TAU};

// 几何来源为 mantis_description 的机械臂与夹爪 Xacro；保留 joint origin 完整精度，所有活动关节均绕自身 +Z 轴旋转。
// Geometry comes from the arm and gripper Xacro files in mantis_description; joint origins retain full precision and every active joint rotates about its local +Z axis.
const JOINT_1_XYZ: Vector = [0.0, 0.0, 0.048759270461044];
const JOINT_2_RPY: Vector = [-FRAC_PI_2, -FRAC_PI_2, 0.0];
const JOINT_3_XYZ: Vector = [0.236815132922094, 0.0300023995170449, 0.0];
const JOINT_3_RPY: Vector = [0.0, 0.0, FRAC_PI_2];
const TOOL_0_RPY: Vector = [0.0, -FRAC_PI_2, FRAC_PI_2];
const LIMITS: JointLimits = JointLimits {
    lower: [-PI, -FRAC_PI_2, -FRAC_PI_4],
    upper: [PI, FRAC_PI_2, PI],
};
// 这些容差只用于浮点舍入、限位端点归并及正解残差检查，不改变机械限位。
// These tolerances only handle floating-point rounding, limit-endpoint merging, and forward-solution residual checks; they do not alter mechanical limits.
const ROUND_OFF: f64 = 1e-12;
const POSITION_RESIDUAL: f64 = 1e-10;

#[derive(Clone, Copy, Debug)]
/// 由名义 Link3 型号与设备插入量确定的三关节解析运动学模型。
///
/// 关节顺序固定为 J1~J3；角度使用 rad，笛卡尔位置使用 m。模型值只包含几何参数，可复制且不维护运行状态。
///
/// Three-joint analytical kinematics model determined by the nominal Link3 model and device insertion.
///
/// Joint order is fixed as J1 through J3; angles use rad and Cartesian positions use m. The value contains geometry only, is copyable, and maintains no runtime state.
pub struct Model {
    tool_0_xyz: Vector,
}
impl Model {
    /// 使用零插入量创建名义 Link3 模型。
    ///
    /// `link3_mm` 使用 mm，支持 140 或 200；其他值返回 [`Error::ModelUnavailable`]。
    ///
    /// Create a nominal Link3 model with zero insertion.
    ///
    /// `link3_mm` is in mm; 140 and 200 are supported and other values return [`Error::ModelUnavailable`].
    pub fn new(link3_mm: u32) -> Result<Self, Error> {
        Self::with_insertion(link3_mm, 0.0)
    }

    /// 使用设备管子插入量创建 Link3 模型。
    ///
    /// 名义长度和插入量使用 mm，有效长度为 `link3_mm - link3_insertion_mm`；型号与关节限位仍由 140/200 名义规格确定。
    ///
    /// Create a Link3 model using a device-specific tube insertion.
    ///
    /// Nominal length and insertion use mm, with effective length `link3_mm - link3_insertion_mm`; the nominal 140/200 model still determines joint limits.
    pub fn with_insertion(link3_mm: u32, link3_insertion_mm: f64) -> Result<Self, Error> {
        if !matches!(link3_mm, 140 | 200) {
            return Err(Error::ModelUnavailable);
        }
        let extension = (link3_mm as f64 - link3_insertion_mm - 140.0) / 1000.0;
        Ok(Self {
            tool_0_xyz: [-0.003258, -0.175623 - extension, -0.000750],
        })
    }

    /// 返回 J1~J3 的闭区间机械限位，单位为 rad。
    ///
    /// Return closed mechanical limits for J1 through J3 in rad.
    pub fn joint_limits(&self) -> JointLimits {
        LIMITS
    }
    fn check_joints(&self, joints: Vector) -> Result<(), Error> {
        if !joints.iter().all(|v| v.is_finite()) {
            return Err(Error::InvalidArgument);
        }
        if (0..3).any(|i| joints[i] < LIMITS.lower[i] || joints[i] > LIMITS.upper[i]) {
            return Err(Error::JointLimit);
        }
        Ok(())
    }
    /// 计算从 `base_link` 到 `tool_0` 的完整正运动学。
    ///
    /// `joints` 按 J1~J3 排列并使用 rad。成功结果的位置使用 m，旋转矩阵将 `tool_0` 中的向量旋转到 `base_link`；非有限输入或越界分别返回 [`Error::InvalidArgument`] 或 [`Error::JointLimit`]。
    ///
    /// Compute complete forward kinematics from `base_link` to `tool_0`.
    ///
    /// `joints` is ordered J1 through J3 in rad. The successful result uses m for position and a rotation matrix from `tool_0` into `base_link`; non-finite input and limit violations return [`Error::InvalidArgument`] and [`Error::JointLimit`] respectively.
    pub fn forward(&self, joints: Vector) -> Result<Pose, Error> {
        self.check_joints(joints)?;
        let mut pose = Pose {
            position: [0.0; 3],
            rotation: math::IDENTITY,
        };
        let chain = [
            (JOINT_1_XYZ, [0.0; 3], joints[0]),
            ([0.0; 3], JOINT_2_RPY, joints[1]),
            (JOINT_3_XYZ, JOINT_3_RPY, joints[2]),
            (self.tool_0_xyz, TOOL_0_RPY, 0.0),
        ];
        for (xyz, rpy, angle) in chain {
            let offset = math::apply(pose.rotation, xyz);
            for (p, delta) in pose.position.iter_mut().zip(offset) {
                *p += delta;
            }
            pose.rotation = math::multiply(
                pose.rotation,
                math::multiply(math::rpy(rpy), math::rz(angle)),
            );
        }
        Ok(pose)
    }
    /// 枚举满足目标位置与机械限位的全部离散逆解。
    ///
    /// `position` 是 `tool_0` 原点在 `base_link` 中的 `[x, y, z]`，单位为 m。结果按关节角字典序排列；几何不可达返回 [`Error::Unreachable`]，几何解全部越界返回 [`Error::JointLimit`]。
    ///
    /// Enumerate every discrete inverse solution satisfying the target position and mechanical limits.
    ///
    /// `position` is the `[x, y, z]` position of the `tool_0` origin in `base_link`, in m. Results are sorted lexicographically by joint angle; geometric unreachability returns [`Error::Unreachable`] and all geometric solutions violating limits returns [`Error::JointLimit`].
    pub fn inverse_all(&self, position: Vector) -> Result<IkSolutions, Error> {
        if !position.iter().all(|v| v.is_finite()) {
            return Err(Error::InvalidArgument);
        }
        // joint_2 的固定旋转把局部 (X,Y,Z) 映射到 joint_1 坐标系的 (Y,Z,X)；a、b 构成平面二连杆，d 保留平面外偏移。
        // The fixed joint_2 rotation maps local (X,Y,Z) to (Y,Z,X) in the joint_1 frame; a and b form the planar two-link chain while d preserves the out-of-plane offset.
        let a = [JOINT_3_XYZ[0], JOINT_3_XYZ[1]];
        let b = [-self.tool_0_xyz[1], self.tool_0_xyz[0]];
        let d = self.tool_0_xyz[2];
        let length_a = a[0].hypot(a[1]);
        let length_b = b[0].hypot(b[1]);
        let alpha = a[1].atan2(a[0]);
        let beta = b[1].atan2(b[0]);
        let [x, y, z] = position;
        let height = z - JOINT_1_XYZ[2];
        let radius = x.hypot(y);
        let distance = radius.hypot(height);
        if radius < d.abs() - ROUND_OFF
            || distance > (length_a + length_b).hypot(d) + ROUND_OFF
            || distance < (length_a - length_b).hypot(d) - ROUND_OFF
        {
            return Err(Error::Unreachable);
        }
        // (x,y) = Rz(joint_1) · (u,d)，因此存在正、负两个有符号径向分支。
        // Because (x,y) = Rz(joint_1) · (u,d), both positive and negative signed-radial branches must be considered.
        let radial = ((radius - d.abs()) * (radius + d.abs())).max(0.0).sqrt();
        let cosine =
            (height * height + radial * radial - length_a * length_a - length_b * length_b)
                / (2.0 * length_a * length_b);
        if !(-1.0 - ROUND_OFF..=1.0 + ROUND_OFF).contains(&cosine) {
            return Err(Error::Unreachable);
        }
        let elbow = cosine.clamp(-1.0, 1.0).acos();
        let mut out = IkSolutions::default();
        for u in [radial, -radial] {
            let base = y.atan2(x) - d.atan2(u);
            for gamma in [elbow, -elbow] {
                // 平面方程为 (height,u) = R(joint_2) · (a + R(joint_3) · b)。
                // The planar equation is (height,u) = R(joint_2) · (a + R(joint_3) · b).
                let q3 = gamma + alpha - beta;
                let q2 = u.atan2(height)
                    - alpha
                    - (length_b * gamma.sin()).atan2(length_a + length_b * gamma.cos());
                for q1 in representatives(base, 0) {
                    for q2 in representatives(q2, 1) {
                        for q3 in representatives(q3, 2) {
                            let q = [q1, q2, q3];
                            let actual = self.forward(q)?.position;
                            if actual
                                .iter()
                                .zip(position)
                                .map(|(a, b)| (a - b).powi(2))
                                .sum::<f64>()
                                .sqrt()
                                > POSITION_RESIDUAL
                            {
                                continue;
                            }
                            if out.joints[..out.count as usize]
                                .iter()
                                .any(|p| (0..3).all(|i| (q[i] - p[i]).abs() <= ROUND_OFF))
                            {
                                continue;
                            }
                            // 两个径向分支 × 两个肘分支 × J1 两个限位端点，最多八解。
                            // Two radial branches times two elbow branches times two J1 limit endpoints yields at most eight solutions.
                            debug_assert!((out.count as usize) < MAX_IK_SOLUTIONS);
                            out.joints[out.count as usize] = q;
                            out.count += 1;
                        }
                    }
                }
            }
        }
        if out.count == 0 {
            return Err(Error::JointLimit);
        }
        out.joints[..out.count as usize].sort_by(|a, b| {
            a[0].total_cmp(&b[0])
                .then(a[1].total_cmp(&b[1]))
                .then(a[2].total_cmp(&b[2]))
        });
        Ok(out)
    }
    /// 选择与 `seed` 最接近的位置逆解。
    ///
    /// `seed` 按 J1~J3 排列并使用 rad，且必须为有限限位内角度。距离为三个有限位关节的实际角差平方和，不进行周期绕回；相同距离按 [`Model::inverse_all`] 的枚举顺序选择。
    ///
    /// Select the position inverse solution nearest to `seed`.
    ///
    /// `seed` is ordered J1 through J3 in rad and must contain finite in-limit angles. Distance is the sum of squared actual angle differences across the three bounded joints without periodic wraparound; ties follow [`Model::inverse_all`] enumeration order.
    pub fn inverse(&self, position: Vector, seed: Vector) -> Result<Vector, Error> {
        self.check_joints(seed)?;
        let solutions = self.inverse_all(position)?;
        let distance = |q: &Vector| {
            q.iter()
                .zip(seed)
                .map(|(q, s)| (q - s).powi(2))
                .sum::<f64>()
        };
        let mut best = solutions.joints[0];
        for q in &solutions.joints[1..solutions.count as usize] {
            if distance(q) < distance(&best) {
                best = *q;
            }
        }
        Ok(best)
    }
}
// 同时保留 -pi 和 +pi 两个有界端点，使最近解选择不会跨越硬限位绕回。
// Preserve both bounded endpoints -pi and +pi so nearest-solution selection never wraps across a hard limit.
fn representatives(angle: f64, joint: usize) -> impl Iterator<Item = f64> {
    let center = angle.rem_euclid(TAU);
    [-1.0, 0.0, 1.0].into_iter().filter_map(move |turn| {
        let q = center + turn * TAU;
        if q >= LIMITS.lower[joint] - ROUND_OFF && q <= LIMITS.upper[joint] + ROUND_OFF {
            Some(q.clamp(LIMITS.lower[joint], LIMITS.upper[joint]))
        } else {
            None
        }
    })
}
