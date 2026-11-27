//! hardwared 硬件身份与运行保护配置的严格 YAML 加载器。
//!
//! 配置必须是单个 `schema_version: 1` 映射；未知字段、类型错误、非有限数值和越界阈值会在守护进程启动前被拒绝。
//!
//! Strict YAML loader for hardwared identity and runtime-protection configuration.
//!
//! Configuration must be one `schema_version: 1` mapping. Unknown fields, type errors, non-finite values, and out-of-range thresholds are rejected before the daemon starts.

use crate::wire::ConfigurationState;
use std::{fs, path::Path};
use yaml_rust2::{Yaml, YamlLoader};

#[derive(Clone)]
/// 已验证的硬件配置与运行保护阈值，时间字段使用 ms，角度使用 rad。<br> Validated hardware configuration and runtime-protection thresholds; time fields use ms and angles use rad.
pub struct Config {
    pub hardware: ConfigurationState,
    pub state_timeout_ms: u64,
    pub request_timeout_ms: u64,
    pub diagnostic_period_ms: u64,
    pub diagnostic_timeout_ms: u64,
    pub host_init_timeout_ms: u64,
    pub arrival_tolerance_rad: f64,
    pub stop_velocity_rad_s: f64,
    pub stop_settle_ms: u64,
    pub shoulder_error_ticks: i32,
    pub max_temperature_c: f64,
    pub max_motor_current_a: f64,
    pub min_supply_voltage_v: f64,
    pub max_supply_voltage_v: f64,
    pub max_tracking_error_rad: f64,
    pub tracking_error_ms: u64,
}
impl Default for Config {
    fn default() -> Self {
        Self {
            hardware: ConfigurationState::default(),
            state_timeout_ms: 1000,
            request_timeout_ms: 1000,
            diagnostic_period_ms: 2000,
            diagnostic_timeout_ms: 5000,
            host_init_timeout_ms: 15000,
            arrival_tolerance_rad: 0.02,
            stop_velocity_rad_s: 0.05,
            stop_settle_ms: 100,
            shoulder_error_ticks: 40,
            max_temperature_c: 0.0,
            max_motor_current_a: 0.0,
            min_supply_voltage_v: 0.0,
            max_supply_voltage_v: 0.0,
            max_tracking_error_rad: 0.0,
            tracking_error_ms: 500,
        }
    }
}
fn document(text: &str) -> Result<Yaml, String> {
    let mut docs = YamlLoader::load_from_str(text).map_err(|e| e.to_string())?;
    if docs.len() != 1
        || docs[0].as_hash().is_none()
        || docs[0]["schema_version"].as_i64() != Some(1)
    {
        return Err("config must be a single mapping with schema_version 1".into());
    }
    Ok(docs.remove(0))
}
fn boolean(doc: &Yaml, key: &str, default: bool) -> Result<bool, String> {
    if doc[key].is_badvalue() {
        return Ok(default);
    }
    doc[key]
        .as_bool()
        .ok_or_else(|| format!("{key} must be a true/false boolean"))
}
impl Config {
    /// 解析硬件配置和可选运行配置；两个文档均要求 schema 版本 1。<br> Parse hardware configuration and optional runtime configuration; both documents require schema version 1.
    pub fn parse(hardware: &str, runtime: Option<&str>) -> Result<Self, String> {
        let h = document(hardware)?;
        let profile = match h["gripper"].as_str() {
            Some("gripper_a") => "GRIPPER_A_V1",
            Some("legacy_gripper") => "LEGACY_GRIPPER_V1",
            _ => return Err("unknown gripper configuration".into()),
        };
        let link = h["link3"].as_i64().ok_or("link3 must be an integer")?;
        let camera = h["camera"].as_str().ok_or("camera must be a string")?;
        if !matches!(link, 140 | 200)
            || !matches!(camera, "orbbec_astra_stereo_s_u3" | "realsense_d405")
        {
            return Err("invalid hardware configuration fields".into());
        }
        let mut c = Self {
            hardware: ConfigurationState {
                schema_version: 1,
                expected_gripper_profile: profile.into(),
                link3: link as u32,
                camera: camera.into(),
                startup_ready_pose_enabled: boolean(&h, "startup_ready_pose_enabled", true)?,
                simulation: boolean(&h, "simulation", false)?,
                ..Default::default()
            },
            ..Default::default()
        };
        let Some(text) = runtime else {
            return Ok(c);
        };
        let r = document(text)?;
        let mut keys = vec!["schema_version"];
        // 宏把字段白名单、类型检查和范围检查绑定到同一处，防止新增阈值绕过未知字段校验。
        // These macros bind the field allowlist, type checks, and range checks together so a new threshold cannot bypass unknown-field validation.
        macro_rules! integer {
            ($key:ident, $low:expr, $high:expr) => {{
                let key = stringify!($key);
                keys.push(key);
                if !r[key].is_badvalue() {
                    let v = r[key].as_i64().ok_or_else(|| format!("{key} must be an integer"))?;
                    if !($low..=$high).contains(&v) {
                        return Err(format!("config value out of range: {key}"));
                    }
                    c.$key = v as _;
                }
            }};
        }
        macro_rules! real {
            ($key:ident, $low:expr, $high:expr) => {{
                let key = stringify!($key);
                keys.push(key);
                if !r[key].is_badvalue() {
                    let v = r[key]
                        .as_f64()
                        .or_else(|| r[key].as_i64().map(|v| v as f64))
                        .ok_or_else(|| format!("{key} must be a number"))?;
                    if !v.is_finite() || !($low..=$high).contains(&v) {
                        return Err(format!("config value out of range: {key}"));
                    }
                    c.$key = v;
                }
            }};
        }
        integer!(state_timeout_ms, 50, 5000);
        integer!(request_timeout_ms, 100, 5000);
        integer!(diagnostic_period_ms, 500, 2000);
        integer!(diagnostic_timeout_ms, 1000, 5000);
        integer!(host_init_timeout_ms, 1000, 60000);
        integer!(stop_settle_ms, 40, 1000);
        integer!(tracking_error_ms, 50, 5000);
        integer!(shoulder_error_ticks, 1, 1000);
        real!(arrival_tolerance_rad, 0.001, 0.1);
        real!(stop_velocity_rad_s, 0.001, 0.5);
        real!(max_temperature_c, 0.0, 150.0);
        real!(max_motor_current_a, 0.0, 20.0);
        real!(min_supply_voltage_v, 0.0, 60.0);
        real!(max_supply_voltage_v, 0.0, 60.0);
        real!(max_tracking_error_rad, 0.0, 6.3);
        if c.diagnostic_timeout_ms <= c.diagnostic_period_ms
            || (c.max_supply_voltage_v != 0.0 && c.min_supply_voltage_v > c.max_supply_voltage_v)
        {
            return Err("invalid runtime threshold relationship".into());
        }
        for key in r.as_hash().unwrap().keys() {
            if !keys.contains(&key.as_str().ok_or("config key must be a string")?) {
                return Err(format!("unknown hardwared config key: {key:?}"));
            }
        }
        Ok(c)
    }
    /// 从文件系统读取并解析配置。<br> Read and parse configuration from the filesystem.
    pub fn load(hardware: &Path, runtime: Option<&Path>) -> Result<Self, String> {
        let h = fs::read_to_string(hardware).map_err(|e| format!("{}: {e}", hardware.display()))?;
        let r = runtime
            .map(fs::read_to_string)
            .transpose()
            .map_err(|e| e.to_string())?;
        Self::parse(&h, r.as_deref())
    }
}
