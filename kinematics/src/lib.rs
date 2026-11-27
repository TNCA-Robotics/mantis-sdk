//! Mantis 从 `base_link` 到 `tool_0` 的三关节解析位置运动学与稳定 C ABI。
//!
//! 本 crate 支持 140 mm 与 200 mm 名义 Link3 型号以及设备管子插入量；关节顺序固定为 J1~J3，角度使用 rad，位置使用 m。C ABI 失败时返回稳定错误码并保持输出缓冲区不变。
//!
//! Three-joint analytical position kinematics and a stable C ABI for Mantis from `base_link` to `tool_0`.
//!
//! This crate supports the nominal 140 mm and 200 mm Link3 models plus device-specific tube insertion. Joint order is fixed as J1 through J3, angles use rad, and positions use m. C ABI failures return stable error codes without modifying output buffers.

mod math;
mod model;

/// 解析运动学模型的 Rust 接口。<br> Rust interface to the analytical kinematics model.
pub use model::Model;

/// 单个目标位置最多返回的离散逆解数量。<br> Maximum number of discrete inverse solutions returned for one target position.
pub const MAX_IK_SOLUTIONS: usize = 8;

/// 运动学操作的稳定错误分类，数值与 C ABI 宏一致。
///
/// Stable kinematics error categories whose numeric values match the C ABI macros.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Error {
    /// 名义 Link3 长度不对应内置型号。<br> The nominal Link3 length does not identify a built-in model.
    ModelUnavailable = 1,
    /// 指针为空或数值输入包含 NaN/无穷大。<br> A pointer is null or a numeric input contains NaN/infinity.
    InvalidArgument = 2,
    /// 输入关节越界或全部几何逆解超出关节限位。<br> Input joints exceed their limits or every geometric inverse solution violates a joint limit.
    JointLimit = 3,
    /// 目标位置在几何上不可达。<br> The target position is geometrically unreachable.
    Unreachable = 4,
}

/// `tool_0` 相对 `base_link` 的完整刚体位姿。
///
/// Complete rigid pose of `tool_0` relative to `base_link`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[repr(C)]
pub struct Pose {
    /// `tool_0` 原点在 `base_link` 中的 `[x, y, z]`，单位为 m。<br> `[x, y, z]` position of the `tool_0` origin in `base_link`, in m.
    pub position: [f64; 3],
    /// 将 `tool_0` 向量旋转到 `base_link` 的行主序 3×3 矩阵。<br> Row-major 3-by-3 matrix that rotates vectors from `tool_0` into `base_link`.
    pub rotation: [[f64; 3]; 3],
}

/// J1~J3 的闭区间关节限位，单位为 rad。
///
/// Closed joint-limit intervals for J1 through J3 in rad.
#[derive(Clone, Copy, Debug, PartialEq)]
#[repr(C)]
pub struct JointLimits {
    /// J1~J3 下限，单位为 rad。<br> Lower limits for J1 through J3 in rad.
    pub lower: [f64; 3],
    /// J1~J3 上限，单位为 rad。<br> Upper limits for J1 through J3 in rad.
    pub upper: [f64; 3],
}

/// 一个目标位置的全部限位内离散逆解。
///
/// All discrete in-limit inverse solutions for one target position.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[repr(C)]
pub struct IkSolutions {
    /// `joints` 中的有效解数量，范围为 0~8。<br> Number of valid entries in `joints`, from 0 through 8.
    pub count: u32,
    /// 固定容量解数组；有效行按 J1~J3 排列并使用 rad，且按关节角字典序排序。<br> Fixed-capacity solution array; valid rows are ordered J1 through J3 in rad and sorted lexicographically by joint angle.
    pub joints: [[f64; 3]; MAX_IK_SOLUTIONS],
}

/// 查询运行库的 C ABI 版本。
///
/// 返回值与 `MANTIS_KINEMATICS_ABI_VERSION` 一致。
///
/// Query the C ABI version of the loaded library.
///
/// The return value matches `MANTIS_KINEMATICS_ABI_VERSION`.
#[no_mangle]
pub extern "C" fn mantis_kinematics_abi_version() -> u32 {
    1
}

/// 查询内置名义 Link3 型号数量。
///
/// 当前返回 2，对应 140 mm 与 200 mm。
///
/// Query the number of built-in nominal Link3 models.
///
/// Currently returns 2 for 140 mm and 200 mm.
#[no_mangle]
pub extern "C" fn mantis_kinematics_model_count() -> u32 {
    2
}

/// 检查名义 Link3 型号是否可用。
///
/// `link3_mm` 使用 mm；支持 140 或 200。成功返回 0，否则返回 [`Error::ModelUnavailable`]。
///
/// Check whether a nominal Link3 model is available.
///
/// `link3_mm` is in mm; 140 and 200 are supported. Returns 0 on success or [`Error::ModelUnavailable`] otherwise.
#[no_mangle]
pub extern "C" fn mantis_kinematics_model_status(link3_mm: u32) -> u32 {
    Model::new(link3_mm).map_or_else(|e| e as u32, |_| 0)
}

/// 查询指定型号的 J1~J3 关节限位。
///
/// 成功时写入 `out` 并返回 0；失败时返回对应 [`Error`] 数值且保持输出不变。
///
/// Query J1-through-J3 joint limits for a model.
///
/// On success writes `out` and returns 0; on failure returns the corresponding [`Error`] value without modifying the output.
///
/// # 安全性
///
/// `out` 必须为空指针或指向一个大小足够、正确对齐且可写的 [`JointLimits`]。
///
/// # Safety
///
/// `out` must be null or point to sufficiently large, correctly aligned, writable storage for one [`JointLimits`].
#[no_mangle]
pub unsafe extern "C" fn mantis_kinematics_joint_limits(
    link3_mm: u32,
    out: *mut JointLimits,
) -> u32 {
    if out.is_null() {
        return Error::InvalidArgument as u32;
    }
    match Model::new(link3_mm) {
        Ok(m) => {
            out.write(m.joint_limits());
            0
        }
        Err(e) => e as u32,
    }
}

/// 计算零插入量模型从 `base_link` 到 `tool_0` 的正运动学。
///
/// `joints` 按 J1~J3 排列并使用 rad；成功时 `out` 使用 m 和行主序旋转矩阵。该函数等价于以 0 mm 调用 [`mantis_kinematics_fk_with_insertion`]。
///
/// Compute forward kinematics from `base_link` to `tool_0` for the zero-insertion model.
///
/// `joints` is ordered J1 through J3 in rad; on success `out` uses m and a row-major rotation matrix. This function is equivalent to calling [`mantis_kinematics_fk_with_insertion`] with 0 mm.
///
/// # 安全性
///
/// `joints` 必须为空指针或指向三个正确对齐、可读的 `f64`；`out` 必须为空指针或指向一个正确对齐、可写的 [`Pose`]。失败时不改写输出。
///
/// # Safety
///
/// `joints` must be null or point to three correctly aligned, readable `f64` values; `out` must be null or point to one correctly aligned, writable [`Pose`]. The output is not modified on failure.
#[no_mangle]
pub unsafe extern "C" fn mantis_kinematics_fk(
    link3_mm: u32,
    joints: *const f64,
    out: *mut Pose,
) -> u32 {
    mantis_kinematics_fk_with_insertion(link3_mm, 0.0, joints, out)
}

/// 使用设备管子插入量计算从 `base_link` 到 `tool_0` 的正运动学。
///
/// 名义长度和 `link3_insertion_mm` 使用 mm，有效长度为名义长度减插入量；型号与关节限位仍由 140/200 名义规格确定。
///
/// Compute forward kinematics from `base_link` to `tool_0` using a device-specific tube insertion.
///
/// Nominal length and `link3_insertion_mm` use mm, and effective length is nominal length minus insertion. The nominal 140/200 model still determines joint limits.
///
/// # 安全性
///
/// `joints` 必须为空指针或指向三个正确对齐、可读的 `f64`；`out` 必须为空指针或指向一个正确对齐、可写的 [`Pose`]。失败时不改写输出。
///
/// # Safety
///
/// `joints` must be null or point to three correctly aligned, readable `f64` values; `out` must be null or point to one correctly aligned, writable [`Pose`]. The output is not modified on failure.
#[no_mangle]
pub unsafe extern "C" fn mantis_kinematics_fk_with_insertion(
    link3_mm: u32,
    link3_insertion_mm: f64,
    joints: *const f64,
    out: *mut Pose,
) -> u32 {
    if joints.is_null() || out.is_null() {
        return Error::InvalidArgument as u32;
    }
    let joints = (joints as *const [f64; 3]).read();
    match Model::with_insertion(link3_mm, link3_insertion_mm).and_then(|m| m.forward(joints)) {
        Ok(p) => {
            out.write(p);
            0
        }
        Err(e) => e as u32,
    }
}

/// 枚举零插入量模型到目标位置的全部限位内逆解。
///
/// `position` 是 `tool_0` 原点在 `base_link` 中的 `[x, y, z]`，单位为 m。结果按关节角字典序排列；姿态由每个解的正运动学确定。
///
/// Enumerate every in-limit inverse solution for a target position using the zero-insertion model.
///
/// `position` is the `[x, y, z]` position of the `tool_0` origin in `base_link`, in m. Results are sorted lexicographically by joint angle; orientation is determined by each solution's forward kinematics.
///
/// # 安全性
///
/// `position` 必须为空指针或指向三个正确对齐、可读的 `f64`；`out` 必须为空指针或指向一个正确对齐、可写的 [`IkSolutions`]。失败时不改写输出。
///
/// # Safety
///
/// `position` must be null or point to three correctly aligned, readable `f64` values; `out` must be null or point to one correctly aligned, writable [`IkSolutions`]. The output is not modified on failure.
#[no_mangle]
pub unsafe extern "C" fn mantis_kinematics_ik_all(
    link3_mm: u32,
    position: *const f64,
    out: *mut IkSolutions,
) -> u32 {
    mantis_kinematics_ik_all_with_insertion(link3_mm, 0.0, position, out)
}

/// 使用设备管子插入量枚举目标位置的全部限位内逆解。
///
/// 名义长度和 `link3_insertion_mm` 使用 mm，有效长度为名义长度减插入量；`position` 使用 m。几何不可达返回 [`Error::Unreachable`]，全部几何解越界返回 [`Error::JointLimit`]。
///
/// Enumerate every in-limit inverse solution for a target position using a device-specific tube insertion.
///
/// Nominal length and `link3_insertion_mm` use mm, effective length is nominal length minus insertion, and `position` uses m. Geometric unreachability returns [`Error::Unreachable`]; all geometric solutions violating limits returns [`Error::JointLimit`].
///
/// # 安全性
///
/// `position` 必须为空指针或指向三个正确对齐、可读的 `f64`；`out` 必须为空指针或指向一个正确对齐、可写的 [`IkSolutions`]。失败时不改写输出。
///
/// # Safety
///
/// `position` must be null or point to three correctly aligned, readable `f64` values; `out` must be null or point to one correctly aligned, writable [`IkSolutions`]. The output is not modified on failure.
#[no_mangle]
pub unsafe extern "C" fn mantis_kinematics_ik_all_with_insertion(
    link3_mm: u32,
    link3_insertion_mm: f64,
    position: *const f64,
    out: *mut IkSolutions,
) -> u32 {
    if position.is_null() || out.is_null() {
        return Error::InvalidArgument as u32;
    }
    let position = (position as *const [f64; 3]).read();
    match Model::with_insertion(link3_mm, link3_insertion_mm).and_then(|m| m.inverse_all(position)) {
        Ok(s) => {
            out.write(s);
            0
        }
        Err(e) => e as u32,
    }
}

/// 选择零插入量模型中最接近 `seed` 的位置逆解。
///
/// 使用三个有限位关节的实际角差平方和，不跨越硬限位执行周期绕回；相同距离按全解枚举顺序选择。
///
/// Select the position inverse solution nearest to `seed` for the zero-insertion model.
///
/// Selection uses the sum of squared actual angle differences for the three bounded joints, without periodic wraparound across hard limits; ties follow all-solution enumeration order.
///
/// # 安全性
///
/// `position` 与 `seed` 必须各为空指针或指向三个正确对齐、可读的 `f64`；`out` 必须为空指针或指向三个正确对齐、可写的 `f64`。失败时不改写输出。
///
/// # Safety
///
/// `position` and `seed` must each be null or point to three correctly aligned, readable `f64` values; `out` must be null or point to three correctly aligned, writable `f64` values. The output is not modified on failure.
#[no_mangle]
pub unsafe extern "C" fn mantis_kinematics_ik(
    link3_mm: u32,
    position: *const f64,
    seed: *const f64,
    out: *mut f64,
) -> u32 {
    mantis_kinematics_ik_with_insertion(link3_mm, 0.0, position, seed, out)
}

/// 使用设备管子插入量选择最接近 `seed` 的位置逆解。
///
/// 名义长度和 `link3_insertion_mm` 使用 mm，`position` 使用 m，`seed` 和输出按 J1~J3 排列并使用 rad。
///
/// Select the position inverse solution nearest to `seed` using a device-specific tube insertion.
///
/// Nominal length and `link3_insertion_mm` use mm, `position` uses m, and `seed` and output are ordered J1 through J3 in rad.
///
/// # 安全性
///
/// `position` 与 `seed` 必须各为空指针或指向三个正确对齐、可读的 `f64`；`out` 必须为空指针或指向三个正确对齐、可写的 `f64`。失败时不改写输出。
///
/// # Safety
///
/// `position` and `seed` must each be null or point to three correctly aligned, readable `f64` values; `out` must be null or point to three correctly aligned, writable `f64` values. The output is not modified on failure.
#[no_mangle]
pub unsafe extern "C" fn mantis_kinematics_ik_with_insertion(
    link3_mm: u32,
    link3_insertion_mm: f64,
    position: *const f64,
    seed: *const f64,
    out: *mut f64,
) -> u32 {
    if position.is_null() || seed.is_null() || out.is_null() {
        return Error::InvalidArgument as u32;
    }
    let position = (position as *const [f64; 3]).read();
    let seed = (seed as *const [f64; 3]).read();
    match Model::with_insertion(link3_mm, link3_insertion_mm).and_then(|m| m.inverse(position, seed)) {
        Ok(q) => {
            (out as *mut [f64; 3]).write(q);
            0
        }
        Err(e) => e as u32,
    }
}

#[cfg(test)]
mod tests;
