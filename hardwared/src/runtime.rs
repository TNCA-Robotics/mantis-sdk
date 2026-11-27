//! hardwared 的设备生命周期、独占会话、串口事务和运行保护状态机。
//!
//! Runtime 在单线程事件循环中按顺序接收固件行、IPC 请求和单调时钟 tick。运动准入要求新鲜状态与诊断、匹配配置、健康固件和已使能力矩；失联、TTL 到期、截止时间过期或保护阈值触发都会进入安全停止/故障路径。
//!
//! Device-lifecycle, exclusive-session, serial-transaction, and runtime-protection state machine for hardwared.
//!
//! Runtime receives firmware lines, IPC requests, and monotonic-clock ticks in order within one event loop. Motion admission requires fresh state and diagnostics, matching configuration, healthy firmware, and enabled torque. Disconnects, TTL expiry, expired deadlines, and protection-threshold violations enter safe-stop or fault paths.

use crate::{config::Config, failure, protocol, response, wire::*};
use serde_json::{json, Value};
use std::{collections::VecDeque, io};

const MS: u64 = 1_000_000;
const STARTUP_POSE: [f64; 4] = [0.0, 0.0, 2.618, 0.0];
const SINGLE_TICK_DEADBAND_RAD: f64 = 0.002;
fn motion(mode: i32) -> bool {
    mode == ControlMode::Trajectory as i32 || mode == ControlMode::Servo as i32
}
fn firmware_fault(message: impl Into<String>) -> Result {
    Result {
        source: "firmware".into(),
        ..failure(Code::HardwareFault, message)
    }
}
fn exceeded(key: &str, actual: f64, threshold: f64) -> Result {
    Result {
        context_key: key.into(),
        observed_value: actual,
        threshold_value: threshold,
        config_schema_version: 1,
        ..failure(Code::HardwareFault, format!("runtime protection threshold exceeded: {key}"))
    }
}
#[derive(Clone, Copy, PartialEq)]
// Purpose 区分共享慢速串口槽的事务语义，使超时、取消和响应处理选择正确的安全路径。
// Purpose distinguishes transaction semantics in the shared low-rate serial slot so timeout, cancellation, and response handling choose the correct safety path.
enum Purpose {
    Info,
    Diagnostic,
    Handshake,
    Rpc,
    Resume,
    Recover,
    Stop,
}
struct Transaction {
    kind: i32,
    line: String,
    purpose: Purpose,
    peer: u64,
    id: u64,
    sent: u64,
    release: bool,
    canceled: bool,
}
impl Transaction {
    fn new(kind: i32, j: Value, purpose: Purpose) -> Self {
        Self {
            kind,
            line: protocol::encode(&j).expect("internal command format must be valid"),
            purpose,
            peer: 0,
            id: 0,
            sent: 0,
            release: false,
            canceled: false,
        }
    }
}
#[derive(Default)]
// 会话绑定 IPC 对端并使用严格递增序号；expires 是单调时钟绝对 ns，只有 KeepAlive 显式续约。
// A session is bound to one IPC peer and uses strictly increasing sequences; expires is absolute monotonic ns and only KeepAlive renews it explicitly.
struct Session {
    peer: u64,
    id: u64,
    sequence: u64,
    expires: u64,
    ttl: u32,
    mode: i32,
}
/// 单线程硬件安全状态机；调用方必须按事件循环顺序调用其方法。<br> Single-threaded hardware-safety state machine whose methods must be called in event-loop order.
pub struct Runtime {
    config: Config,
    info: DeviceInfo,
    state: State,
    session: Session,
    transaction: Option<Transaction>,
    target: Option<JointTargets>,
    hold_reply: Option<Transaction>,
    pub replies: Vec<(u64, u64, Response)>,
    last_target: Vec<f64>,
    last_target_at: u64,
    last_command_deadline: u64,
    tracking_since: u64,
    shutting_down: bool,
    online: bool,
    have_info: bool,
    initialized: bool,
    init_pose_sent: bool,
    stop_needed: bool,
    stop_ack: bool,
    handshake_check: bool,
    next_info: u64,
    next_diagnostic: u64,
    next_fast: u64,
    next_target: u64,
    fast_sent: u64,
    init_started: u64,
    settled_since: u64,
    hold_started: u64,
    nonce: u64,
    next_session: u64,
    last_slow_reply: u64,
    last_fast_reply: u64,
    info_backoff_ms: u64,
    recent_samples: VecDeque<(u64, Vec<f64>)>,
    non_json_logged: u32,
    malformed_streak: u32,
    shoulder_since: u64,
    recovering: bool,
    recovery_resume: bool,
    recovery_samples: u32,
    recovery_since: u64,
    stop_retry_at: u64,
}
impl Runtime {
    /// 使用已验证配置和随机种子创建离线初始状态。<br> Create the initial offline state from validated configuration and a random seed.
    pub fn new(config: Config, seed: u64) -> Self {
        let state = State {
            simulation: config.hardware.simulation,
            diagnostic: Some(Diagnostic::default()),
            ..Default::default()
        };
        Self {
            config,
            state,
            info: DeviceInfo::default(),
            session: Session::default(),
            transaction: None,
            target: None,
            hold_reply: None,
            replies: Vec::new(),
            last_target: vec![0.0; 4],
            last_target_at: 0,
            last_command_deadline: 0,
            tracking_since: 0,
            shutting_down: false,
            online: false,
            have_info: false,
            initialized: false,
            init_pose_sent: false,
            stop_needed: false,
            stop_ack: false,
            handshake_check: false,
            next_info: 0,
            next_diagnostic: 0,
            next_fast: 0,
            next_target: 0,
            fast_sent: 0,
            init_started: 0,
            settled_since: 0,
            hold_started: 0,
            nonce: seed,
            next_session: seed,
            last_slow_reply: 0,
            last_fast_reply: 0,
            info_backoff_ms: 250,
            recent_samples: VecDeque::new(),
            non_json_logged: 0,
            malformed_streak: 0,
            shoulder_since: 0,
            recovering: false,
            recovery_resume: false,
            recovery_samples: 0,
            recovery_since: 0,
            stop_retry_at: 0,
        }
    }
    fn diag(&self) -> &Diagnostic {
        self.state.diagnostic.as_ref().unwrap()
    }
    fn fresh(&self, now: u64) -> bool {
        self.state.valid
            && self.state.sample_mono_ns != 0
            && now >= self.state.sample_mono_ns
            && now - self.state.sample_mono_ns <= self.config.state_timeout_ms * MS
    }
    fn diagnostics_fresh(&self, now: u64) -> bool {
        let t = self.diag().receive_mono_ns;
        t != 0 && now >= t && now - t <= self.config.diagnostic_timeout_ms * MS
    }
    fn stationary(&self) -> bool {
        if self.state.velocity.len() != 4 || self.state.position.len() != 4 {
            return false;
        }
        if self.recent_samples.len() >= 2 {
            let (first_t, _) = self.recent_samples.front().unwrap();
            let (last_t, last_p) = self.recent_samples.back().unwrap();
            let (_, prev_p) = &self.recent_samples[self.recent_samples.len() - 2];
            let dt_s = last_t.saturating_sub(*first_t) as f64 / 1e9;
            let max_span =
                (self.config.stop_velocity_rad_s * dt_s).max(0.015);
            // 夹爪接触后的微动不影响机械臂停止确认；机械臂仍检查速度和有界位置窗口。
            // Small gripper motion after contact does not affect arm-stop confirmation; the arm still checks velocity and a bounded position window.
            return (0..3).all(|i| {
                let step = (last_p[i] - prev_p[i]).abs();
                let inst_ok = self.state.velocity[i].abs() <= self.config.stop_velocity_rad_s
                    || step <= 2.0 * SINGLE_TICK_DEADBAND_RAD;
                let mut lo = f64::INFINITY;
                let mut hi = f64::NEG_INFINITY;
                for (_, p) in &self.recent_samples {
                    lo = lo.min(p[i]);
                    hi = hi.max(p[i]);
                }
                inst_ok && (hi - lo) <= max_span
            });
        }
        self.state
            .velocity
            .iter()
            .take(3)
            .all(|v| v.abs() <= self.config.stop_velocity_rad_s)
    }
    fn safe_firmware(&self, allow_stopped: bool) -> bool {
        let d = self.diag();
        d.startup == 2
            && d.fault == "none"
            && (allow_stopped || !d.stopped)
            && !d.restarting
            && !d.storage_busy
            && d.source == "serial"
            && matches!(d.task_phase, 0 | 5)
            && d.active_gripper_profile == self.config.hardware.expected_gripper_profile
    }
    fn torque_enabled(&self) -> bool {
        self.diag().torque_enabled.len() == 4 && self.diag().torque_enabled.iter().all(|v| *v == 1)
    }
    pub fn snapshot(&self, now: u64) -> State {
        State {
            published_mono_ns: now,
            fresh: self.fresh(now),
            hold_confirmed: self.state.hold_confirmed && self.fresh(now) && self.stationary(),
            diagnostics_fresh: self.diagnostics_fresh(now),
            freshness_deadline_mono_ns: self.state.sample_mono_ns
                + self.config.state_timeout_ms * MS,
            diagnostic_deadline_mono_ns: self.diag().receive_mono_ns
                + self.config.diagnostic_timeout_ms * MS,
            session: self.session.id,
            mode: self.session.mode,
            session_expires_mono_ns: self.session.expires,
            accepted_sequence: self.session.sequence,
            ..self.state.clone()
        }
    }
    fn finish(&mut self, t: &Transaction, result: Result, json: Option<String>) {
        if t.peer != 0 {
            self.replies.push((
                t.peer,
                t.id,
                Response {
                    result: Some(result),
                    payload: json.map(response::Payload::FirmwareJson),
                },
            ));
        }
    }
    fn drop_session(&mut self) {
        if self.session.id != 0
            && self
                .transaction
                .as_ref()
                .is_some_and(|t| t.peer == self.session.peer)
        {
            if self.transaction.as_ref().unwrap().sent == 0 {
                let t = self.transaction.take().unwrap();
                self.finish(
                    &t,
                    failure(Code::InvalidSession, "session ended; unsent command canceled"),
                    None,
                );
            } else {
                self.transaction.as_mut().unwrap().canceled = true;
            }
        }
        self.session = Session::default();
        self.target = None;
        self.last_command_deadline = 0;
    }
    pub fn connected(&mut self, path: String, now: u64) {
        if let Some(t) = self.transaction.take() {
            self.finish(&t, failure(Code::IoError, "device connection re-established"), None);
        }
        if let Some(t) = self.hold_reply.take() {
            self.finish(&t, failure(Code::IoError, "hold confirmation interrupted by connection change"), None);
        }
        self.drop_session();
        self.info = DeviceInfo {
            device_path: path,
            ..Default::default()
        };
        self.have_info = false;
        self.online = true;
        self.initialized = false;
        self.init_pose_sent = false;
        self.stop_needed = false;
        self.stop_ack = false;
        self.handshake_check = false;
        self.init_started = 0;
        self.settled_since = 0;
        self.hold_started = 0;
        self.last_target_at = 0;
        self.last_command_deadline = 0;
        self.tracking_since = 0;
        self.fast_sent = 0;
        self.last_slow_reply = 0;
        self.last_fast_reply = 0;
        self.next_info = now;
        self.next_diagnostic = now;
        self.next_fast = now;
        self.next_target = now;
        self.info_backoff_ms = 250;
        self.recent_samples.clear();
        self.non_json_logged = 0;
        self.malformed_streak = 0;
        self.shoulder_since = 0;
        self.recovering = false;
        self.recovery_resume = false;
        self.recovery_samples = 0;
        self.recovery_since = 0;
        self.stop_retry_at = 0;
        self.state = State {
            phase: DevicePhase::Connecting as i32,
            simulation: self.config.hardware.simulation,
            diagnostic: Some(Diagnostic::default()),
            malformed_frames: self.state.malformed_frames,
            duplicate_samples: self.state.duplicate_samples,
            feedback_timeouts: self.state.feedback_timeouts,
            fault_nonce: self.state.fault_nonce,
            ..Default::default()
        };
    }
    pub fn disconnected(&mut self, reason: Result, now: u64) {
        self.online = false;
        if let Some(t) = self.transaction.take() {
            self.finish(&t, reason.clone(), None);
        }
        if let Some(t) = self.hold_reply.take() {
            self.finish(&t, reason.clone(), None);
        }
        self.drop_session();
        self.recent_samples.clear();
        self.state.valid = false;
        self.state.velocity.clear();
        self.state.hold_confirmed = false;
        self.state.fault = Some(reason);
        self.bump_nonce();
        self.state.phase = DevicePhase::Disconnected as i32;
        self.state.published_mono_ns = now;
    }
    fn bump_nonce(&mut self) {
        self.nonce = self.nonce.wrapping_add(1);
        self.state.fault_nonce = self.nonce;
    }
    fn hold(&mut self, now: u64) {
        self.target = None;
        self.last_command_deadline = 0;
        self.last_target_at = 0;
        self.tracking_since = 0;
        if self.hold_started == 0 {
            self.hold_started = now;
            self.stop_needed = true;
            self.stop_ack = false;
            self.settled_since = 0;
            self.state.hold_confirmed = false;
        }
        if self.state.phase() != DevicePhase::Fault {
            self.state.phase = DevicePhase::Hold as i32;
        }
    }
    fn set_fault(&mut self, reason: Result, now: u64, stop: bool) {
        self.recovering = false;
        if !self
            .state
            .fault
            .as_ref()
            .is_some_and(|r| r.code == reason.code && r.message == reason.message)
        {
            self.state.fault = Some(reason);
            self.bump_nonce();
        }
        self.state.phase = DevicePhase::Fault as i32;
        if stop && self.online {
            self.hold(now);
        } else {
            self.target = None;
        }
    }
    fn transient(&mut self, reason: Result, now: u64, stop: bool) {
        if self.state.phase() == DevicePhase::Fault {
            return;
        }
        if !self.recovering {
            self.recovery_resume = self.state.phase() != DevicePhase::Hold;
            self.recovery_samples = 0;
            self.recovery_since = now;
            self.state.fault = Some(reason);
            self.bump_nonce();
        }
        self.recovering = true;
        self.target = None;
        self.last_command_deadline = 0;
        self.last_target_at = 0;
        self.state.phase = DevicePhase::Hold as i32;
        if stop {
            self.hold(now);
        }
        self.next_diagnostic = self.next_diagnostic.min(now);
    }
    fn recover(&mut self, now: u64) {
        if !self.recovering || self.shutting_down || !self.fresh(now) ||
            !self.diagnostics_fresh(now) || !self.safe_firmware(true) ||
            self.recovery_samples < 3 || now - self.recovery_since < 150 * MS ||
            !self.state.shoulder_error_valid || self.state.shoulder_error_ticks.abs() > self.config.shoulder_error_ticks ||
            self.protection().code != 0 || protocol::compatible(&self.info).code != 0 {
            return;
        }
        // 通信恢复后先确认当前姿态保持，重新就绪时只接受新目标。
        // After communication recovery, confirm holding the measured pose first and accept only new targets once ready again.
        if self.hold_started == 0 {
            self.hold(now);
            return;
        }
        if !self.state.hold_confirmed || self.hold_reply.is_some() || self.transaction.is_some() {
            return;
        }
        if !self.recovery_resume {
            self.state.fault = None;
            self.recovering = false;
        } else {
            self.begin(Transaction::new(999, json!({"T":999}), Purpose::Recover));
        }
    }
    fn begin(&mut self, t: Transaction) {
        assert!(self.transaction.is_none(), "serial transaction conflict");
        self.transaction = Some(t);
    }
    fn receive_info(&mut self, j: &Value, now: u64) -> std::result::Result<(), String> {
        let mut info = protocol::device_info(j)?;
        info.device_path = self.info.device_path.clone();
        if self.have_info
            && self.initialized
            && (info.startup != 2 || (!self.info.host_init_pending && info.host_init_pending))
        {
            self.connected(info.device_path.clone(), now);
        }
        self.info = info;
        self.have_info = true;
        self.handshake_check = false;
        let compatible = protocol::compatible(&self.info);
        if compatible.code != 0 {
            self.set_fault(compatible, now, false);
            return Ok(());
        }
        if self.info.startup == 3 {
            self.set_fault(firmware_fault("firmware startup fault; maintenance and restart required"), now, false);
            self.next_diagnostic = now;
            return Ok(());
        }
        if self.info.startup < 2 {
            self.state.phase = DevicePhase::FirmwareStarting as i32;
            return Ok(());
        }
        if self.info.active_gripper_profile != self.config.hardware.expected_gripper_profile {
            self.set_fault(
                failure(
                    Code::ConfigurationMismatch,
                    "active gripper profile does not match deployment configuration",
                ),
                now,
                self.initialized,
            );
            return Ok(());
        }
        if self.info.joint_limits.len() != 4 || self.info.raw_limits.len() != 5 {
            self.set_fault(failure(Code::Incompatible, "firmware is missing active limits"), now, false);
            return Ok(());
        }
        if !self.initialized
            && !matches!(self.state.phase(), DevicePhase::Fault | DevicePhase::Hold)
        {
            self.state.phase = DevicePhase::BootWait as i32;
            self.next_diagnostic = now;
        }
        Ok(())
    }
    fn receive_diagnostic(&mut self, j: &Value, now: u64) -> std::result::Result<(), String> {
        let d = protocol::diagnostic(j, now)?;
        if self.initialized
            && self.diag().receive_mono_ns != 0
            && d.sample_end_ms.wrapping_sub(self.diag().sample_end_ms) >= 0x80000000
        {
            self.connected(self.info.device_path.clone(), now);
            return Ok(());
        }
        self.state.diagnostic = Some(d);
        if self.initialized && self.diag().startup != 2 {
            self.connected(self.info.device_path.clone(), now);
            return Ok(());
        }
        if self.diag().startup == 3 {
            self.set_fault(
                firmware_fault(format!("firmware fault: {}", self.diag().fault)),
                now,
                false,
            );
            return Ok(());
        }
        if self.initialized
            && !matches!(self.state.phase(), DevicePhase::Hold | DevicePhase::Fault)
            && !self.safe_firmware(false)
        {
            self.transient(
                failure(Code::NotReady, format!(
                    "firmware admission state changed: {}/{}",
                    self.diag().source,
                    self.diag().task_code
                )),
                now,
                true,
            );
            return Ok(());
        }
        if self.diag().startup == 2 {
            let r = self.protection();
            if r.code != 0 {
                if r.code() == Code::StaleState {
                    self.transient(r, now, true);
                } else {
                    self.set_fault(r, now, true);
                }
            }
        }
        Ok(())
    }
    fn protection(&self) -> Result {
        let d = self.diag();
        let c = &self.config;
        if c.max_temperature_c != 0.0 || c.max_motor_current_a != 0.0 {
            if d.servos.len() != 5 || d.age_ms > 150 {
                return failure(Code::StaleState, "runtime protection missing valid servo diagnostics");
            }
            for s in &d.servos {
                if !s.online || d.sample_end_ms.wrapping_sub(s.sample_ms) > 150 {
                    return failure(Code::StaleState, "runtime protection missing valid servo feedback");
                }
                if c.max_temperature_c != 0.0 && s.temperature_c as f64 > c.max_temperature_c {
                    return exceeded(
                        "max_temperature_c",
                        s.temperature_c as f64,
                        c.max_temperature_c,
                    );
                }
                if c.max_motor_current_a != 0.0 && s.motor_current_a.abs() > c.max_motor_current_a {
                    return exceeded(
                        "max_motor_current_a",
                        s.motor_current_a.abs(),
                        c.max_motor_current_a,
                    );
                }
            }
        }
        if c.min_supply_voltage_v != 0.0 || c.max_supply_voltage_v != 0.0 {
            if !d.power_ok || d.power_age_ms > 2000 {
                return failure(Code::StaleState, "runtime protection missing valid power measurements");
            }
            if c.min_supply_voltage_v != 0.0 && d.voltage_v < c.min_supply_voltage_v {
                return exceeded("min_supply_voltage_v", d.voltage_v, c.min_supply_voltage_v);
            }
            if c.max_supply_voltage_v != 0.0 && d.voltage_v > c.max_supply_voltage_v {
                return exceeded("max_supply_voltage_v", d.voltage_v, c.max_supply_voltage_v);
            }
        }
        Result::default()
    }
    fn receive_fast(&mut self, j: &Value, now: u64, wall: u64) -> std::result::Result<(), String> {
        let f = protocol::fast_state(j)?;
        self.last_fast_reply = now;
        self.fast_sent = 0;
        if !f.valid && self.initialized {
            self.recovery_samples = 0;
            self.shoulder_since = 0;
            // 无效帧不替换最后有效快照，其真实年龄继续增长并受断流期限约束。
            // An invalid frame never replaces the last valid snapshot; its true age keeps increasing under the stream-loss deadline.
            return Ok(());
        }
        self.state.firmware_age_ms = f.age_ms;
        self.state.online_mask = f.online_mask;
        self.state.grip_state = f.grip;
        self.state.shoulder_error_valid = f.shoulder_error.is_some();
        self.state.shoulder_error_ticks = f.shoulder_error.unwrap_or(0);
        if self.state.sample_mono_ns != 0 && f.number == self.state.sample_number {
            self.state.duplicate_samples += 1;
            if !f.valid {
                self.state.valid = false;
                self.state.position.clear();
                self.state.velocity.clear();
                self.recent_samples.clear();
            }
            return Ok(());
        }
        if self.state.sample_mono_ns != 0
            && f.number.wrapping_sub(self.state.sample_number) >= 0x80000000
        {
            self.connected(self.info.device_path.clone(), now);
            return Ok(());
        }
        let old_position = std::mem::take(&mut self.state.position);
        let old_velocity = std::mem::take(&mut self.state.velocity);
        let old_time = self.state.sample_mono_ns;
        let old_receive = self.state.receive_mono_ns;
        let old_valid = self.state.valid;
        self.state.receive_mono_ns = now;
        self.state.receive_system_ns = wall;
        self.state.sample_number = f.number;
        self.state.valid = f.valid;
        let mut t = now.saturating_sub(f.age_ms as u64 * MS);
        if f.valid && old_valid && old_time != 0 && t < old_time {
            // 固件整数 age_ms 与 USB 串口延迟抖动会使估算采样时刻短暂回退，保持单调且不超前于 now。
            // Integer firmware age_ms and USB latency jitter may move the estimated sample time backward briefly, so clamp it monotonic and no later than now.
            t = old_time.min(now);
        }
        self.state.sample_mono_ns = t;
        self.state.sample_system_ns = wall.saturating_sub(f.age_ms as u64 * MS);
        self.state.position = f.position;
        if f.valid && self.state.position.len() == 4 {
            self.recent_samples.push_back((t, self.state.position.clone()));
            let window = self.config.stop_settle_ms.max(100) * MS;
            while self.recent_samples.len() > 2
                && t.saturating_sub(self.recent_samples.front().unwrap().0) > window
            {
                self.recent_samples.pop_front();
            }
        } else {
            self.recent_samples.clear();
        }
        if f.valid && old_valid && old_position.len() == 4 {
            let dt = if t > old_time && t - old_time >= 5 * MS {
                Some(t - old_time)
            } else {
                let recv_dt = now.saturating_sub(old_receive);
                (recv_dt >= 5 * MS).then_some(recv_dt)
            };
            if let Some(dt) = dt.filter(|dt| *dt <= self.config.state_timeout_ms * MS) {
                self.state.velocity = self
                    .state
                    .position
                    .iter()
                    .zip(old_position)
                    .map(|(p, o)| (p - o) * 1e9 / dt as f64)
                    .collect();
            } else if old_velocity.len() == 4
                && now.saturating_sub(old_time) <= self.config.state_timeout_ms * MS
            {
                self.state.velocity = old_velocity;
            }
        }
        if self.have_info
            && self.info.startup == 2
            && f.shoulder_error
                .is_some_and(|v| v.abs() > self.config.shoulder_error_ticks)
        {
            self.recovery_samples = 0;
            if self.shoulder_since == 0 || now.saturating_sub(old_time) > self.config.state_timeout_ms * MS {
                self.shoulder_since = now;
            }
            if now - self.shoulder_since >= 300 * MS {
            self.transient(
                exceeded(
                    "shoulder_error_ticks",
                    f.shoulder_error.unwrap().abs() as f64,
                    self.config.shoulder_error_ticks as f64,
                ),
                now,
                true,
            );
            }
        } else {
            self.shoulder_since = 0;
            if f.valid {
                self.recovery_samples = self.recovery_samples.saturating_add(1);
            }
        }
        if self.hold_started != 0 && self.stop_ack && self.fresh(now) {
            if self.stationary() {
                if self.settled_since == 0 {
                    self.settled_since = now;
                }
            } else {
                if self.state.hold_confirmed {
                    self.hold_started = now;
                }
                self.settled_since = 0;
                self.state.hold_confirmed = false;
            }
            if self.settled_since != 0
                && now - self.settled_since >= self.config.stop_settle_ms * MS
            {
                self.state.hold_confirmed = true;
                if let Some(t) = self.hold_reply.take() {
                    self.finish(&t, Result::default(), None);
                    if t.release {
                        self.drop_session();
                    }
                }
            }
        }
        Ok(())
    }
    pub fn malformed(&mut self, now: u64) {
        self.state.malformed_frames += 1;
        self.malformed_streak = self.malformed_streak.saturating_add(1);
        if self.initialized && self.malformed_streak >= 5 {
            self.recovery_samples = 0;
            self.transient(failure(Code::StaleState, "consecutive malformed serial responses; awaiting valid feedback"), now, true);
        }
    }
    pub fn line(&mut self, text: &str, now: u64, wall: u64) {
        if self.handle_line(text, now, wall).is_err() {
            if text.trim_start().starts_with('{') {
                self.malformed(now);
            } else if !text.trim().is_empty() && self.non_json_logged < 20 {
                self.non_json_logged += 1;
                eprintln!("mantis-hardwared: non-JSON serial line: {text}");
            }
        } else {
            self.malformed_streak = 0;
        }
    }
    fn handle_line(&mut self, text: &str, now: u64, wall: u64) -> std::result::Result<(), String> {
        let j = protocol::parse(text)?;
        if let Some(event) = j.get("event") {
            let event = event.as_str().ok_or("invalid event format")?;
            if j["product"] != "Mantis" {
                return Err("invalid event format".into());
            }
            if matches!(event, "startup_ready" | "startup_failed") {
                self.connected(self.info.device_path.clone(), now);
                return Ok(());
            }
            if event == "task_started" && self.initialized {
                self.transient(failure(Code::NotReady, "waiting for local firmware task to release control"), now, true);
            }
            self.next_diagnostic = self.next_diagnostic.min(now);
            return Ok(());
        }
        let kind = match j.get("T") {
            Some(v) => v
                .as_i64()
                .filter(|v| (-1..=2000).contains(v))
                .ok_or("invalid response T type")? as i32,
            None => -1,
        };
        if kind == 1051 {
            if text.len() + 2 > 128 {
                return Err("T1051 exceeds 128 bytes".into());
            }
            return self.receive_fast(&j, now, wall);
        }
        let r = protocol::result(&j)?;
        let done = if self
            .transaction
            .as_ref()
            .is_some_and(|t| t.sent != 0 && (t.kind == kind || (t.kind == 104 && kind == 1041)))
        {
            self.transaction.take()
        } else {
            None
        };
        if r.code != 0 {
            if kind == 105 {
                self.fast_sent = 0;
            }
            if let Some(t) = done {
                self.finish(&t, r.clone(), Some(j.to_string()));
                match t.purpose {
                    Purpose::Stop => {
                        self.stop_ack = false;
                        self.transient(r.clone(), now, false);
                        self.stop_needed = true;
                        self.stop_retry_at = now + 250 * MS;
                    }
                    Purpose::Handshake | Purpose::Resume | Purpose::Recover => self.transient(r.clone(), now, true),
                    _ => (),
                }
            }
            if kind == 102 || kind < 0 {
                self.transient(r, now, true);
            }
            return Ok(());
        }
        if matches!(kind, 606 | 1041) {
            self.last_slow_reply = now;
        }
        if kind == 606 {
            self.receive_info(&j, now)?;
        }
        if kind == 1041 {
            self.receive_diagnostic(&j, now)?;
        }
        if let Some(t) = done {
            match t.purpose {
                Purpose::Handshake => {
                    if j.get("host_init_pending").and_then(Value::as_bool) != Some(false) {
                        return Err("invalid T608 acknowledgment format".into());
                    }
                    self.info.host_init_pending = false;
                    self.next_diagnostic = now;
                }
                Purpose::Stop => {
                    self.stop_ack = true;
                    self.next_diagnostic = now;
                }
                Purpose::Resume | Purpose::Recover => {
                    if t.canceled {
                        self.finish(
                            &t,
                            failure(Code::InvalidSession, "recovery response after session end did not reopen control"),
                            None,
                        );
                        self.hold(now);
                        self.stop_needed = true;
                    } else {
                        self.state.fault = None;
                        self.recovering = false;
                        self.recovery_samples = 0;
                        self.initialized = false;
                        if t.purpose == Purpose::Resume {
                            self.init_pose_sent = false;
                        }
                        self.init_started = 0;
                        self.hold_started = 0;
                        self.stop_ack = false;
                        self.state.hold_confirmed = false;
                        self.state.phase = DevicePhase::BootWait as i32;
                        self.next_diagnostic = now;
                        self.finish(&t, r, Some(j.to_string()));
                    }
                }
                Purpose::Rpc => {
                    self.finish(&t, r, Some(j.to_string()));
                    self.next_info = now;
                    self.next_diagnostic = now;
                    if matches!(t.kind, 607 | 600 | 604 | 501 | 502) {
                        self.initialized = false;
                        self.state.phase = DevicePhase::Hold as i32;
                        self.state.hold_confirmed = false;
                    }
                }
                _ => (),
            }
        }
        Ok(())
    }
    fn advance_startup(
        &mut self,
        now: u64,
        send: &mut impl FnMut(&str) -> io::Result<bool>,
    ) -> io::Result<()> {
        if self.shutting_down
            || !self.have_info
            || self.info.startup != 2
            || self.initialized
            || matches!(self.state.phase(), DevicePhase::Fault | DevicePhase::Hold)
            || protocol::compatible(&self.info).code != 0
        {
            return Ok(());
        }
        if !self.diagnostics_fresh(now) || !self.safe_firmware(true) || !self.fresh(now) {
            self.state.phase = DevicePhase::BootWait as i32;
            return Ok(());
        }
        if self.diag().stopped {
            self.state.phase = DevicePhase::BootWait as i32;
            // hardwared 正常停止后重连时，已启动固件可能保持 normal、stopped=true、fault=none；通过不产生运动的 T999 自动清除停止状态。
            // Reconnecting after a clean hardwared shutdown may leave booted firmware at normal, stopped=true, fault=none; clear that stopped state automatically with non-moving T999.
            if !self.info.host_init_pending
                && self.stationary()
                && self.state.shoulder_error_valid
                && self.state.shoulder_error_ticks.abs() <= self.config.shoulder_error_ticks
                && self.protection().code == 0
                && self.transaction.is_none()
                && self.next_diagnostic > now
            {
                self.begin(Transaction::new(999, json!({"T":999}), Purpose::Recover));
            }
            return Ok(());
        }
        if self.info.active_gripper_profile != self.config.hardware.expected_gripper_profile {
            return Ok(());
        }
        if !self.info.host_init_pending {
            self.initialized = true;
            self.state.phase = if self.session.id != 0 && motion(self.session.mode) {
                DevicePhase::Controlled
            } else {
                DevicePhase::Ready
            } as i32;
            self.last_target = self.state.position.clone();
            self.last_target_at = 0;
            return Ok(());
        }
        self.state.phase = DevicePhase::HostInit as i32;
        if self.init_started == 0 {
            self.init_started = now;
        }
        if self.config.hardware.startup_ready_pose_enabled && !self.init_pose_sent {
            if !self.torque_enabled() {
                return Ok(());
            }
            if protocol::valid_targets(&self.info, &STARTUP_POSE) {
                // 直接单点下发启动姿态（spd=0, acc=10），与旧版硬件层加减速一致，不做主机平滑也不死等 0.02 rad 到位超时。
                // Send the startup pose as one point (spd=0, acc=10), matching legacy hardware-layer acceleration without host smoothing or an unbounded wait for 0.02 rad arrival.
                let acc = 10u32.min(self.info.acc_max);
                if send(&protocol::targets(&self.info, &STARTUP_POSE, 0, acc).unwrap())? {
                    self.init_pose_sent = true;
                    self.last_target = STARTUP_POSE.to_vec();
                    self.last_target_at = now;
                }
            } else {
                self.init_pose_sent = true;
            }
            return Ok(());
        }
        if self.transaction.is_none() && !self.handshake_check {
            self.begin(Transaction::new(
                608,
                json!({"T":608,"complete":true}),
                Purpose::Handshake,
            ));
        }
        Ok(())
    }
    pub fn tick(
        &mut self,
        now: u64,
        send: &mut impl FnMut(&str) -> io::Result<bool>,
    ) -> io::Result<()> {
        if !self.online {
            return Ok(());
        }
        if self.session.id != 0 && now >= self.session.expires {
            self.hold(now);
            self.drop_session();
            if let Some(t) = self.hold_reply.take() {
                self.finish(&t, failure(Code::InvalidSession, "session expired"), None);
            }
        }
        if self.last_command_deadline != 0 && now >= self.last_command_deadline {
            self.transient(failure(
                Code::StaleCommand,
                "last control target deadline expired",
            ), now, true);
        }
        if (self.initialized || self.state.phase() == DevicePhase::HostInit)
            && self.state.phase() != DevicePhase::Fault
            && !self.recovering
        {
            if !self.fresh(now) {
                // 断流或反馈过期时先用 T606 探测固件是否已重启，避免盲发 T0 打断启动。
                // On stream loss or stale feedback, probe with T606 for a firmware restart before sending T0, avoiding interruption of boot.
                self.last_command_deadline = 0;
                self.transient(failure(Code::StaleState, "measured state snapshot stale"), now, false);
                self.next_info = now;
            } else if !self.diagnostics_fresh(now) {
                self.last_command_deadline = 0;
                self.transient(failure(Code::StaleState, "firmware runtime diagnostics stale"), now, false);
                self.next_info = now;
            }
        }
        if self.hold_started != 0
            && !self.state.hold_confirmed
            && now - self.hold_started > 2000 * MS
        {
            if let Some(t) = self.hold_reply.take() {
                self.finish(&t, failure(Code::Timeout, "hold not confirmed by measured standstill"), None);
            }
            // 保持确认可继续等待；RPC 超时不改变可恢复的 HOLD 状态。
            // HOLD confirmation may continue waiting; RPC timeout does not alter the recoverable HOLD state.
            if !self.stop_ack { self.stop_needed = true; }
        }
        if self.config.max_tracking_error_rad != 0.0
            && self.last_target_at != 0
            && self.fresh(now)
            && self.state.phase() == DevicePhase::Controlled
        {
            let error = self
                .state
                .position
                .iter()
                .zip(&self.last_target)
                .take(3)
                .map(|(p, t)| (p - t).abs())
                .fold(0.0, f64::max);
            if error > self.config.max_tracking_error_rad {
                if self.tracking_since == 0 {
                    self.tracking_since = now;
                }
                if now - self.tracking_since >= self.config.tracking_error_ms * MS {
                    self.set_fault(
                        exceeded(
                            "max_tracking_error_rad",
                            error,
                            self.config.max_tracking_error_rad,
                        ),
                        now,
                        true,
                    );
                }
            } else {
                self.tracking_since = 0;
            }
        }
        if self
            .transaction
            .as_ref()
            .is_some_and(|t| t.sent != 0 && now - t.sent >= self.config.request_timeout_ms * MS)
        {
            let t = self.transaction.take().unwrap();
            self.finish(&t, failure(Code::Timeout, "firmware synchronous response timed out"), None);
            if t.purpose == Purpose::Handshake {
                self.handshake_check = true;
                self.next_info = now;
            } else if matches!(t.purpose, Purpose::Rpc | Purpose::Resume | Purpose::Recover | Purpose::Stop) {
                self.transient(
                    failure(Code::Timeout, "firmware control command outcome unknown"),
                    now,
                    t.purpose != Purpose::Stop,
                );
                if t.purpose == Purpose::Stop {
                    self.stop_needed = true;
                    self.stop_retry_at = now + 250 * MS;
                }
            }
        }
        if self.fast_sent != 0 && now - self.fast_sent >= self.config.request_timeout_ms * MS {
            self.fast_sent = 0;
            self.state.feedback_timeouts += 1;
        }
        self.recover(now);
        if self.transaction.is_none() && self.stop_needed && now >= self.stop_retry_at {
            self.begin(Transaction::new(0, json!({"T":0}), Purpose::Stop));
        }
        let slow_slot = self.last_slow_reply == 0
            || self.last_fast_reply >= self.last_slow_reply
            || now - self.last_slow_reply >= self.config.request_timeout_ms * MS;
        if self.transaction.is_none() && now >= self.next_info && slow_slot {
            self.begin(Transaction::new(606, json!({"T":606}), Purpose::Info));
            self.next_info = now
                + if self.have_info && self.info.startup == 2 {
                    5000
                } else {
                    self.info_backoff_ms
                } * MS;
            self.info_backoff_ms = (self.info_backoff_ms * 2).min(2000);
        }
        if let Some(t) = self.transaction.as_mut() {
            if t.sent == 0 && send(&t.line)? {
                t.sent = now;
                if t.kind == 210 {
                    self.state.diagnostic.as_mut().unwrap().torque_enabled = vec![-1; 4];
                }
                if t.purpose == Purpose::Stop {
                    self.stop_needed = false;
                }
            }
        }
        if !self.have_info {
            return Ok(());
        }
        // 实测反馈按 20 Hz 查询，最多一个 T105 在途；50 Hz 控制目标和完整诊断独立调度。
        // Query measured feedback at 20 Hz with at most one T105 in flight; schedule 50 Hz control targets and full diagnostics independently.
        if self.fast_sent == 0 && now >= self.next_fast && send("{\"T\":105}\n")? {
            self.fast_sent = now;
            self.next_fast = now + 50 * MS;
        }
        if self.transaction.is_none() && now >= self.next_diagnostic && slow_slot {
            self.begin(Transaction::new(104, json!({"T":104}), Purpose::Diagnostic));
            self.next_diagnostic = now + self.config.diagnostic_period_ms * MS;
        }
        self.advance_startup(now, send)?;
        if let Some(t) = self.target.as_ref().filter(|_| now >= self.next_target) {
            if t.deadline_mono_ns <= now
                || !self.fresh(now)
                || self.state.phase() != DevicePhase::Controlled
            {
                self.hold(now);
                return Ok(());
            }
            // 接受目标后 T606 也可能更新限位，发送前再次应用当前限位。
            // T606 may update limits after target admission, so reapply current limits immediately before sending.
            let line = match protocol::targets(
                &self.info,
                &t.position,
                t.speed_native,
                t.acceleration_native,
            ) {
                Ok(line) => line,
                Err(e) => {
                    self.set_fault(failure(Code::OutOfRange, e), now, true);
                    return Ok(());
                }
            };
            if send(&line)? {
                self.last_target = t.position.clone();
                self.last_target_at = now;
                self.state.sent_sequence = t.control.as_ref().unwrap().sequence;
                self.target = None;
                self.next_target = now + 20 * MS;
            }
        }
        Ok(())
    }
    fn authorize(
        &mut self,
        peer: u64,
        c: Option<&SessionCommand>,
        now: u64,
    ) -> std::result::Result<(), Result> {
        // 先绑定对端、会话与 TTL，再检查严格递增序号；成功授权本身不会续约 TTL。
        // Bind peer, session, and TTL before checking the strictly increasing sequence; successful authorization alone does not renew TTL.
        let c = c.ok_or_else(|| failure(Code::InvalidSession, "missing control session"))?;
        if self.session.id == 0
            || self.session.peer != peer
            || self.session.id != c.session
            || now >= self.session.expires
        {
            return Err(failure(
                Code::InvalidSession,
                "control session does not belong to this connection or has expired",
            ));
        }
        if c.sequence <= self.session.sequence {
            return Err(failure(Code::StaleCommand, "control sequence must strictly increase"));
        }
        self.session.sequence = c.sequence;
        Ok(())
    }
    fn command(
        &mut self,
        peer: u64,
        id: u64,
        kind: i32,
        j: Value,
        purpose: Purpose,
    ) -> std::result::Result<(), Result> {
        if !self.have_info || protocol::compatible(&self.info).code != 0 {
            return Err(failure(Code::Incompatible, "firmware protocol incompatible"));
        }
        if self.transaction.is_some() || self.hold_reply.is_some() {
            return Err(failure(Code::Busy, "low-rate serial transaction in progress"));
        }
        let line = protocol::encode(&j).map_err(|e| failure(Code::InvalidArgument, e))?;
        self.begin(Transaction {
            kind,
            line,
            purpose,
            peer,
            id,
            sent: 0,
            release: false,
            canceled: false,
        });
        Ok(())
    }
    pub fn request(&mut self, peer: u64, id: u64, request: Request, now: u64) {
        match self.dispatch(peer, id, request, now) {
            Ok(Some(r)) => self.replies.push((peer, id, r)),
            Ok(None) => (),
            Err(e) => self.replies.push((peer, id, response(e))),
        }
    }
    fn dispatch(
        &mut self,
        peer: u64,
        id: u64,
        request: Request,
        now: u64,
    ) -> std::result::Result<Option<Response>, Result> {
        use request::Operation as Op;
        use response::Payload as P;
        let mut payload = None;
        match request
            .operation
            .ok_or_else(|| failure(Code::Unsupported, "unknown IPC operation"))?
        {
            Op::GetDeviceInfo(_) => {
                if !self.have_info {
                    return Err(failure(Code::NotReady, "T606 device info not yet received"));
                }
                payload = Some(P::DeviceInfo(self.info.clone()));
            }
            Op::GetConfigurationState(_) => {
                let mut c = self.config.hardware.clone();
                c.active_gripper_profile = self.info.active_gripper_profile.clone();
                c.matches =
                    self.have_info && c.active_gripper_profile == c.expected_gripper_profile;
                payload = Some(P::Configuration(c));
            }
            Op::GetState(_) => payload = Some(P::State(self.snapshot(now))),
            Op::GetActivationStatus(_) => {
                payload = Some(P::Activation(ActivationStatus {
                    state: ActivationState::Disabled as i32,
                    schema_version: 1,
                    ..Default::default()
                }))
            }
            Op::InstallActivationAuthorization(_) => {
                return Err(failure(Code::Unsupported, "activation state is DISABLED in this version"))
            }
            Op::AcquireSession(a) => {
                if a.client.is_empty()
                    || a.client.len() > 128
                    || !(100..=5000).contains(&a.ttl_ms)
                    || (!motion(a.mode) && a.mode != ControlMode::Maintenance as i32)
                {
                    return Err(failure(
                        Code::InvalidArgument,
                        "invalid client, mode, or ttl_ms",
                    ));
                }
                if self.shutting_down {
                    return Err(failure(Code::NotReady, "hardwared is shutting down"));
                }
                if self.session.id != 0 {
                    return Err(failure(Code::Busy, "exclusive write session already active"));
                }
                if !self.online || !self.have_info {
                    return Err(failure(Code::NotReady, "device info not ready"));
                }
                if a.mode == ControlMode::Maintenance as i32
                    && matches!(
                        self.state.phase(),
                        DevicePhase::HostInit
                            | DevicePhase::FirmwareStarting
                            | DevicePhase::Connecting
                    )
                {
                    return Err(failure(Code::NotReady, "startup phase not complete"));
                }
                let ready = self.state.phase() == DevicePhase::Ready
                    && self.fresh(now)
                    && self.diagnostics_fresh(now)
                    && self.safe_firmware(false);
                let clean_hold = self.state.phase() == DevicePhase::Hold
                    && self.state.hold_confirmed
                    && self.state.fault.is_none()
                    && self.fresh(now)
                    && self.diagnostics_fresh(now)
                    && self.safe_firmware(true);
                if a.mode != ControlMode::Maintenance as i32 && !(ready || clean_hold) {
                    return Err(failure(Code::NotReady, "device does not meet control admission requirements"));
                }
                self.next_session = self.next_session.wrapping_add(1).max(1);
                self.session = Session {
                    peer,
                    id: self.next_session,
                    sequence: 0,
                    expires: now + a.ttl_ms as u64 * MS,
                    ttl: a.ttl_ms,
                    mode: a.mode,
                };
                self.state.sent_sequence = 0;
                if motion(a.mode) && ready {
                    self.state.phase = DevicePhase::Controlled as i32;
                }
                payload = Some(P::Session(self.session.id));
            }
            Op::KeepAlive(c) => {
                self.authorize(peer, Some(&c), now)?;
                self.session.expires = now + self.session.ttl as u64 * MS;
            }
            Op::WriteJointTargets(t) => {
                self.authorize(peer, t.control.as_ref(), now)?;
                if !motion(t.mode) || t.mode != self.session.mode {
                    return Err(failure(Code::ModeMismatch, "target mode does not match session"));
                }
                if self.state.phase() != DevicePhase::Controlled
                    || !self.fresh(now)
                    || !self.diagnostics_fresh(now)
                    || !self.safe_firmware(false)
                    || !self.torque_enabled()
                {
                    return Err(failure(
                        Code::NotReady,
                        "control requires fresh state, valid diagnostics, and enabled torque",
                    ));
                }
                if t.deadline_mono_ns <= now || t.deadline_mono_ns > self.session.expires {
                    return Err(failure(
                        Code::StaleCommand,
                        "deadline must fall within the current session TTL",
                    ));
                }
                if !protocol::valid_targets(&self.info, &t.position)
                    || t.speed_native > self.info.speed_max
                    || t.acceleration_native > self.info.acc_max
                {
                    return Err(failure(Code::OutOfRange, "targets or native velocity parameters exceed firmware limits"));
                }
                // Runtime 只保留最新目标；上一个尚未发送的目标由本次提交覆盖，sent_sequence 仅在串口接受发送时推进。
                // Runtime retains only the newest target; this submission overwrites an older unsent target, and sent_sequence advances only when serial accepts a send.
                self.last_command_deadline = t.deadline_mono_ns;
                self.target = Some(t);
            }
            op @ (Op::Hold(_) | Op::ReleaseSession(_)) => {
                let release = matches!(op, Op::ReleaseSession(_));
                let c = match op {
                    Op::Hold(c) | Op::ReleaseSession(c) => c,
                    _ => unreachable!(),
                };
                self.authorize(peer, Some(&c), now)?;
                self.recovery_resume = false;
                if let Some(t) = self.transaction.as_mut() {
                    if t.purpose == Purpose::Recover { t.canceled = true; }
                }
                if self.hold_reply.is_some() {
                    return Err(failure(Code::Busy, "hold confirmation already in progress"));
                }
                if release
                    && self.session.mode == ControlMode::Maintenance as i32
                    && self.target.is_none()
                    && self.last_command_deadline == 0
                {
                    self.drop_session();
                } else if self.state.hold_confirmed && self.fresh(now) && self.stationary() {
                    if release {
                        self.drop_session();
                    }
                } else {
                    self.hold(now);
                    if !self.state.hold_confirmed {
                        self.hold_started = now;
                    }
                    self.hold_reply = Some(Transaction {
                        kind: 0,
                        line: String::new(),
                        purpose: Purpose::Stop,
                        peer,
                        id,
                        sent: 0,
                        release,
                        canceled: false,
                    });
                    return Ok(None);
                }
            }
            Op::SetControlMode(c) => {
                self.authorize(peer, c.control.as_ref(), now)?;
                if self.session.mode != c.expected_mode
                    || !motion(c.target_mode)
                    || !motion(self.session.mode)
                {
                    return Err(failure(Code::ModeMismatch, "device mode mismatch"));
                }
                let held_ok = self.state.phase() == DevicePhase::Hold
                    && self.state.hold_confirmed
                    && self.stationary();
                let controlled_ok = self.state.phase() == DevicePhase::Controlled
                    && self.state.fault.is_none()
                    && self.safe_firmware(false);
                if (!held_ok && !controlled_ok) || !self.fresh(now) {
                    return Err(failure(Code::NotReady, "mode switch requires active control or confirmed HOLD"));
                }
                self.target = None;
                self.last_command_deadline = 0;
                self.session.mode = c.target_mode;
            }
            Op::ResetFault(c) => {
                self.authorize(peer, c.control.as_ref(), now)?;
                if self.target.is_some() || self.last_command_deadline != 0 {
                    return Err(failure(Code::Busy, "request HOLD before recovery"));
                }
                if c.fault_nonce != self.state.fault_nonce {
                    return Err(failure(Code::StaleCommand, "fault_nonce has changed"));
                }
                if !self.fresh(now)
                    || !self.diagnostics_fresh(now)
                    || !self.safe_firmware(true)
                    || !self.stationary()
                    || !self.state.shoulder_error_valid
                    || self.state.shoulder_error_ticks.abs() > self.config.shoulder_error_ticks
                    || protocol::compatible(&self.info).code != 0
                    || self.protection().code != 0
                {
                    return Err(failure(Code::NotReady, "fault condition not cleared or device not stationary"));
                }
                self.command(peer, id, 999, json!({"T":999}), Purpose::Resume)?;
                return Ok(None);
            }
            Op::SetTorque(c) => {
                self.authorize(peer, c.control.as_ref(), now)?;
                if c.policy
                    != if c.enable {
                        TorquePolicy::HoldActual
                    } else {
                        TorquePolicy::Release
                    } as i32
                {
                    return Err(failure(Code::InvalidArgument, "torque policy does not match enable flag"));
                }
                if c.enable
                    && (!self.fresh(now)
                        || !self.diagnostics_fresh(now)
                        || !self.safe_firmware(true)
                        || !self.stationary()
                        || self.state.phase() == DevicePhase::Fault
                        || self.protection().code != 0)
                {
                    return Err(failure(
                        Code::NotReady,
                        "enabling torque requires fresh, stationary feedback",
                    ));
                }
                if self.target.is_some() || self.last_command_deadline != 0 {
                    return Err(failure(Code::Busy, "request HOLD before torque operation"));
                }
                self.command(
                    peer,
                    id,
                    210,
                    json!({"T":210,"cmd":if c.enable {1} else {0}}),
                    Purpose::Rpc,
                )?;
                return Ok(None);
            }
            Op::SetGripperProfile(c) => {
                self.authorize(peer, c.control.as_ref(), now)?;
                if self.session.mode != ControlMode::Maintenance as i32 {
                    return Err(failure(Code::ModeMismatch, "setting gripper profile requires a maintenance session"));
                }
                if !matches!(c.profile.as_str(), "GRIPPER_A_V1" | "LEGACY_GRIPPER_V1") {
                    return Err(failure(Code::InvalidArgument, "unknown gripper profile"));
                }
                self.command(
                    peer,
                    id,
                    607,
                    json!({"T":607,"gripper_profile":c.profile}),
                    Purpose::Rpc,
                )?;
                return Ok(None);
            }
            Op::Maintenance(c) => {
                self.authorize(peer, c.control.as_ref(), now)?;
                if self.session.mode != ControlMode::Maintenance as i32 {
                    return Err(failure(Code::ModeMismatch, "command requires a maintenance session"));
                }
                let j = protocol::parse(&c.firmware_json)
                    .map_err(|e| failure(Code::InvalidArgument, e))?;
                let t = protocol::integer(&j["T"], 0, 2000)
                    .map_err(|e| failure(Code::InvalidArgument, e))? as i32;
                if !matches!(t,200..=208|220..=231|401..=410|107|108|109|112|501|502|506|600..=605)
                {
                    return Err(failure(Code::Unsupported, "command is not allowed on the low-rate maintenance endpoint"));
                }
                self.command(peer, id, t, j, Purpose::Rpc)?;
                return Ok(None);
            }
            _ => return Err(failure(Code::Unsupported, "unknown IPC operation")),
        }
        Ok(Some(Response {
            result: Some(Result::default()),
            payload,
        }))
    }
    pub fn peer_closed(&mut self, peer: u64, now: u64) {
        if self.session.peer == peer {
            if motion(self.session.mode) {
                self.hold(now);
            }
            self.drop_session();
        }
        if self.hold_reply.as_ref().is_some_and(|t| t.peer == peer) {
            self.hold_reply = None;
        }
        if let Some(t) = self.transaction.as_mut().filter(|t| t.peer == peer) {
            if t.sent == 0 {
                self.transaction = None;
            } else {
                t.peer = 0;
            }
        }
    }
    pub fn shutdown(&mut self, now: u64) {
        self.shutting_down = true;
        if self.online && self.have_info && self.info.startup == 2 {
            self.hold(now);
        }
        self.drop_session();
    }
}
