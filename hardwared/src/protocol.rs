//! Mantis json-v1 固件协议的严格、有界 Rust 编解码器。
//!
//! 固件响应在进入运行时状态机前检查大小、嵌套深度、字段类型、有限性、范围、数组顺序和设备身份；编码命令限制为 768 字节。
//!
//! Strict bounded Rust codec for the Mantis json-v1 firmware protocol.
//!
//! Firmware responses are checked for size, nesting depth, field types, finiteness, ranges, array order, and device identity before entering the runtime state machine. Encoded commands are limited to 768 bytes.

use crate::{failure, wire::*};
use serde_json::{json, Value};

type Parsed<T> = std::result::Result<T, String>;
/// 固件响应行最大字节数，不含 LF。<br> Maximum firmware-response line size excluding LF.
pub const RESPONSE_LIMIT: usize = 4096;
#[derive(Default)]
/// 有界 LF 分隔行接收器；非法或超长行持续丢弃至下一个 LF。<br> Bounded LF-delimited line receiver that discards an invalid or oversized line through the next LF.
pub struct LineReader {
    data: Vec<u8>,
    dropping: bool,
    pub dropped: u64,
}
impl LineReader {
    pub fn push(&mut self, byte: u8) -> Option<String> {
        if byte == b'\n' {
            let data = std::mem::take(&mut self.data);
            let dropped = std::mem::replace(&mut self.dropping, false);
            if dropped {
                self.dropped += 1;
                return None;
            }
            let data = data.strip_suffix(b"\r").unwrap_or(&data);
            if data.is_empty() {
                return None;
            }
            return Some(String::from_utf8_lossy(data).into_owned());
        }
        if !self.dropping {
            if (byte < 32 && byte != b'\t' && byte != b'\r') || self.data.len() >= RESPONSE_LIMIT {
                self.dropping = true;
                self.data.clear();
            } else {
                self.data.push(byte);
            }
        }
        None
    }
}
pub fn parse(text: &str) -> Parsed<Value> {
    if text.len() > RESPONSE_LIMIT {
        return Err("response too long".into());
    }
    let j: Value = serde_json::from_str(text).map_err(|e| e.to_string())?;
    fn depth(v: &Value, n: usize) -> bool {
        match v {
            Value::Object(m) => n < 6 && m.values().all(|v| depth(v, n + 1)),
            Value::Array(a) => n < 6 && a.iter().all(|v| depth(v, n + 1)),
            _ => true,
        }
    }
    if !j.is_object() || !depth(&j, 0) {
        return Err("expected a single JSON object with nesting depth <= 6".into());
    }
    Ok(j)
}
fn field<'a>(j: &'a Value, key: &str) -> Parsed<&'a Value> {
    j.get(key).ok_or_else(|| format!("missing field: {key}"))
}
fn number(j: &Value) -> Parsed<f64> {
    j.as_f64()
        .filter(|v| v.is_finite())
        .ok_or_else(|| "expected finite number".into())
}
pub fn integer(j: &Value, low: i64, high: i64) -> Parsed<i64> {
    let n = number(j)?;
    if n.fract() != 0.0 || n < low as f64 || n > high as f64 {
        return Err("integer field out of range".into());
    }
    Ok(n as i64)
}
fn u32v(j: &Value, key: &str) -> Parsed<u32> {
    Ok(integer(field(j, key)?, 0, u32::MAX as i64)? as u32)
}
fn i32v(j: &Value, key: &str) -> Parsed<i32> {
    Ok(integer(field(j, key)?, i32::MIN as i64, i32::MAX as i64)? as i32)
}
fn boolean(j: &Value, key: &str) -> Parsed<bool> {
    field(j, key)?
        .as_bool()
        .ok_or_else(|| format!("expected boolean: {key}"))
}
fn string(j: &Value, key: &str) -> Parsed<String> {
    field(j, key)?
        .as_str()
        .map(str::to_owned)
        .ok_or_else(|| format!("expected string: {key}"))
}
fn nullable(j: &Value, key: &str) -> Parsed<String> {
    if field(j, key)?.is_null() {
        Ok(String::new())
    } else {
        string(j, key)
    }
}
fn array(v: &Value, n: usize) -> Parsed<&Vec<Value>> {
    v.as_array()
        .filter(|a| a.len() == n)
        .ok_or_else(|| "invalid array length".into())
}
fn header(j: &Value, t: i64) -> Parsed<()> {
    if integer(field(j, "T")?, -1, 2000)? != t || !boolean(j, "ok")? || string(j, "code")? != "OK" {
        return Err("invalid response type or result".into());
    }
    Ok(())
}
fn limits(v: &Value, n: usize, raw: bool) -> Parsed<Vec<Limit>> {
    array(v, n)?
        .iter()
        .map(|pair| {
            let p = array(pair, 2)?;
            let min = number(&p[0])?;
            let max = number(&p[1])?;
            if min >= max
                || (raw && (min < 0.0 || max > 4095.0 || min.fract() != 0.0 || max.fract() != 0.0))
            {
                return Err("invalid limit format".into());
            }
            Ok(Limit { min, max })
        })
        .collect()
}
pub fn device_info(j: &Value) -> Parsed<DeviceInfo> {
    header(j, 606)?;
    let profile = nullable(j, "active_gripper_profile")?;
    let active = !profile.is_empty();
    Ok(DeviceInfo {
        product: string(j, "product")?,
        firmware: string(j, "firmware")?,
        protocol: string(j, "protocol")?,
        mapping: string(j, "mapping")?,
        build: string(j, "build")?,
        startup: integer(field(j, "startup")?, 0, 3)? as u32,
        host_init_pending: boolean(j, "host_init_pending")?,
        active_gripper_profile: profile,
        stored_gripper_profile: nullable(j, "stored_gripper_profile")?,
        restart_required: boolean(j, "restart_required")?,
        source: string(j, "source")?,
        capabilities: field(j, "capabilities")?
            .as_array()
            .ok_or("invalid capabilities field")?
            .iter()
            .map(|v| {
                v.as_str()
                    .map(str::to_owned)
                    .ok_or_else(|| "invalid capability name".to_owned())
            })
            .collect::<Parsed<_>>()?,
        joint_limits: limits(field(j, "joint_limits")?, if active { 4 } else { 0 }, false)?,
        raw_limits: limits(field(j, "raw_limits")?, if active { 5 } else { 0 }, true)?,
        max_frame: u32v(j, "max_frame")?,
        baud: u32v(j, "baud")?,
        speed_max: u32v(j, "speed_max")?,
        acc_max: u32v(j, "acc_max")?,
        jog_timeout_ms: u32v(j, "jog_timeout_ms")?,
        firmware_json: j.to_string(),
        ..Default::default()
    })
}
fn compatible_firmware(version: &str) -> bool {
    let core = version.split(['-', '+']).next().unwrap_or("");
    let mut parts = core.split('.');
    matches!(
        (parts.next(), parts.next(), parts.next(), parts.next()),
        (Some("1"), Some(minor), Some(patch), None)
            if !minor.is_empty()
                && minor.bytes().all(|b| b.is_ascii_digit())
                && !patch.is_empty()
                && patch.bytes().all(|b| b.is_ascii_digit())
    )
}
pub fn compatible(i: &DeviceInfo) -> Result {
    // 兼容性按 1.x 固件主版本、协议版本、单位映射、帧容量下限和必要能力判定，允许固件小版本与补丁升级。
    // Compatibility checks major firmware line 1.x, protocol, unit mapping, minimum frame capacity, and required capabilities so minor and patch firmware updates remain compatible.
    if i.product != "Mantis"
        || !compatible_firmware(&i.firmware)
        || i.protocol != "json-v1"
        || i.mapping != "mantis-urdf-v1"
        || i.baud != 115200
        || i.max_frame < 768
        || i.speed_max > 4096
        || i.acc_max > 254
        || ["host_init_handshake", "joint_rad", "raw5"]
            .iter()
            .any(|c| !i.capabilities.iter().any(|v| v == c))
    {
        let mut r = failure(
            Code::Incompatible,
            "requires a device compatible with 1.x/json-v1/mantis-urdf-v1",
        );
        r.source = "protocol".into();
        r
    } else {
        Result::default()
    }
}
/// T1051 快速状态的严格解析结果。<br> Strictly parsed T1051 fast-state result.
pub struct FastState {
    pub number: u32,
    pub age_ms: u32,
    pub valid: bool,
    pub online_mask: u32,
    pub grip: u32,
    pub position: Vec<f64>,
    pub shoulder_error: Option<i32>,
}
pub fn fast_state(j: &Value) -> Parsed<FastState> {
    if integer(field(j, "T")?, 0, 2000)? != 1051 || j.as_object().map(|m| m.len()) != Some(8) {
        return Err("invalid T1051 format".into());
    }
    let valid = integer(field(j, "v")?, 0, 1)? == 1;
    let mut position = Vec::new();
    for q in array(field(j, "q")?, 4)? {
        if valid {
            position.push(number(q)?);
        } else if !q.is_null() {
            return Err("invalid snapshot must have null joints".into());
        }
    }
    let se = field(j, "se")?;
    let s = FastState {
        number: u32v(j, "n")?,
        age_ms: u32v(j, "age")?,
        valid,
        online_mask: integer(field(j, "on")?, 0, 31)? as u32,
        grip: integer(field(j, "g")?, 0, 2)? as u32,
        position,
        shoulder_error: if se.is_null() {
            None
        } else {
            Some(integer(se, -65536, 65536)? as i32)
        },
    };
    if valid
        && (s.number == 0 || s.online_mask != 31 || s.age_ms > 150 || s.shoulder_error.is_none())
    {
        return Err("inconsistent T1051 validity fields".into());
    }
    Ok(s)
}
pub fn diagnostic(j: &Value, received: u64) -> Parsed<Diagnostic> {
    header(j, 1041)?;
    if string(j, "product")? != "Mantis" || string(j, "mapping")? != "mantis-urdf-v1" {
        return Err("invalid diagnostic device identity".into());
    }
    let task = field(j, "task")?;
    let mut d = Diagnostic {
        receive_mono_ns: received,
        sample_start_ms: u32v(j, "sample_start_ms")?,
        sample_end_ms: u32v(j, "sample_end_ms")?,
        age_ms: u32v(j, "age_ms")?,
        startup: integer(field(j, "startup")?, 0, 3)? as u32,
        phase: string(j, "phase")?,
        fault: string(j, "fault")?,
        fault_servo: u32v(j, "fault_servo")?,
        source: string(j, "source")?,
        stopped: boolean(j, "stopped")?,
        restarting: boolean(j, "restarting")?,
        storage_busy: boolean(j, "storage_busy")?,
        storage_code: string(j, "storage_code")?,
        storage_command: u32v(j, "storage_command")?,
        active_gripper_profile: nullable(j, "active_gripper_profile")?,
        task_name: string(task, "name")?,
        task_phase: integer(field(task, "phase")?, 0, 7)? as u32,
        task_step: u32v(task, "step")?,
        task_code: string(task, "code")?,
        task_boot: boolean(task, "boot")?,
        power_ok: boolean(j, "power_ok")?,
        voltage_v: number(field(j, "voltage_v")?)?,
        supply_current_a: number(field(j, "current_ma")?)? / 1000.0,
        power_age_ms: u32v(j, "power_age_ms")?,
        firmware_json: j.to_string(),
        ..Default::default()
    };
    for (i, s) in array(field(j, "servos")?, 5)?.iter().enumerate() {
        let id = u32v(s, "id")?;
        if id != i as u32 + 11 {
            return Err("invalid servo ordering".into());
        }
        d.servos.push(ServoDiagnostic {
            id,
            online: boolean(s, "online")?,
            position_raw: i32v(s, "position")?,
            speed_raw: i32v(s, "speed")?,
            load_raw: i32v(s, "load")?,
            current_raw: i32v(s, "current_raw")?,
            motor_current_a: number(field(s, "current_ma")?)? / 1000.0,
            voltage_raw: i32v(s, "voltage_raw")?,
            temperature_c: i32v(s, "temperature_c")?,
            mode: i32v(s, "mode")?,
            torque: i32v(s, "torque")?,
            sample_ms: u32v(s, "sample_ms")?,
            diagnostic_ms: u32v(s, "diagnostic_ms")?,
            diagnostics_ok: boolean(s, "diagnostics_ok")?,
        });
    }
    for v in array(field(j, "torque_enabled")?, 4)? {
        d.torque_enabled.push(if v.is_null() {
            -1
        } else {
            i32::from(v.as_bool().ok_or("invalid torque state type")?)
        });
    }
    if let Some(q) = j.get("replay_joints") {
        d.replay_joints = array(q, 4)?.iter().map(number).collect::<Parsed<_>>()?;
    }
    Ok(d)
}
pub fn result(j: &Value) -> Parsed<Result> {
    let ok = boolean(j, "ok")?;
    let code = string(j, "code")?;
    if ok != (code == "OK") {
        return Err("inconsistent response result".into());
    }
    let mapped = if ok {
        Code::Ok
    } else {
        match code.as_str() {
            "E_RANGE" => Code::OutOfRange,
            "E_BUSY" => Code::Busy,
            "E_STALE_STATE" => Code::StaleState,
            "E_STARTUP_LOCKED" | "E_SERVO_COMM" => Code::HardwareFault,
            "E_NOT_READY" | "E_STOPPED" => Code::NotReady,
            "E_CONTROL_SOURCE" => Code::ModeMismatch,
            "E_UNSUPPORTED" => Code::Unsupported,
            _ => Code::FirmwareError,
        }
    };
    Ok(Result {
        code: mapped as i32,
        source: "firmware".into(),
        firmware_code: code,
        firmware_command: j
            .get("T")
            .map(|v| integer(v, -1, 2000))
            .transpose()?
            .unwrap_or(-1) as i32,
        message: if ok { String::new() } else { j.to_string() },
        ..Default::default()
    })
}
pub fn encode(j: &Value) -> Parsed<String> {
    let s = j.to_string();
    if s.len() > 768 {
        return Err("command exceeds 768 bytes".into());
    }
    parse(&s)?;
    integer(field(j, "T")?, 0, 2000)?;
    Ok(s + "\n")
}
pub fn valid_targets(info: &DeviceInfo, q: &[f64]) -> bool {
    q.len() == 4
        && info.joint_limits.len() == 4
        && q.iter()
            .zip(&info.joint_limits)
            .all(|(q, l)| q.is_finite() && *q >= l.min && *q <= l.max)
}
pub fn targets(info: &DeviceInfo, q: &[f64], speed: u32, acceleration: u32) -> Parsed<String> {
    if !valid_targets(info, q) || speed > info.speed_max || acceleration > info.acc_max {
        return Err("targets or native velocity parameters exceed firmware limits".into());
    }
    encode(
        &json!({"T":102,"base":q[0],"shoulder":q[1],"elbow":q[2],"hand":q[3],"spd":speed,"acc":acceleration}),
    )
}
