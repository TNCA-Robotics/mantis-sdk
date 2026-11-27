use mantis_hardwared::{
    config::Config,
    runtime::Runtime,
    wire::{self, request::Operation, response::Payload, *},
};
use serde_json::{json, Value};
use std::collections::BTreeMap;

pub fn info(legacy: bool) -> Value {
    let pi = std::f64::consts::PI;
    json!({"T":606,"ok":true,"code":"OK","product":"Mantis","firmware":"1.0.0","protocol":"json-v1","mapping":"mantis-urdf-v1","build":"fixture","startup":2,"host_init_pending":true,
        "active_gripper_profile":if legacy {"LEGACY_GRIPPER_V1"} else {"GRIPPER_A_V1"},"stored_gripper_profile":null,"restart_required":false,"source":"serial",
        "capabilities":["joint_rad","raw5","host_init_handshake"],"joint_limits":[[-pi,pi],[-pi/2.0,pi/2.0],[-pi/4.0,pi],[0,if legacy {1.5} else {2.15}]],
        "raw_limits":[[0,4095],[1023,3071],[1023,3071],[512,3071],[if legacy {1070} else {1699},if legacy {2048} else {3200}]],"max_frame":768,"baud":115200,"speed_max":4096,"acc_max":254,"jog_timeout_ms":250})
}
pub fn diagnostic() -> Value {
    let servos: Vec<Value> = (11..=15).map(|id| json!({"id":id,"online":true,"position":2047,"speed":0,"load":0,"current_raw":10,"current_ma":65,"voltage_raw":120,"temperature_c":32,"mode":0,"torque":1,"sample_ms":1000,"diagnostic_ms":900,"diagnostics_ok":true})).collect();
    json!({"T":1041,"ok":true,"code":"OK","product":"Mantis","mapping":"mantis-urdf-v1","active_gripper_profile":"GRIPPER_A_V1","sample_start_ms":1000,"sample_end_ms":1005,"age_ms":5,"startup":2,"phase":"ready","fault":"none","fault_servo":0,"source":"serial","stopped":false,"restarting":false,"storage_busy":false,"storage_code":"OK","storage_command":0,
        "task":{"name":"boot","phase":5,"step":0,"code":"OK","boot":true},"torque_enabled":[true,true,true,true],"replay_joints":[0,0,2.618,0],"power_ok":true,"voltage_v":12.0,"current_ma":100,"power_age_ms":50,"servos":servos})
}
pub fn fast() -> Value {
    json!({"T":1051,"n":1,"age":0,"v":1,"q":[0,0,2.618,0],"on":31,"se":0,"g":0})
}
pub fn control(session: u64, sequence: u64) -> Option<SessionCommand> {
    Some(SessionCommand { session, sequence })
}
pub fn code(r: &Response) -> Code {
    r.result.as_ref().unwrap().code()
}
pub struct Rig {
    pub now: u64,
    pub runtime: Runtime,
    pub info: Value,
    pub diagnostic: Value,
    pub fast: Value,
    pub counts: BTreeMap<i64, usize>,
    pub sent: Vec<Value>,
    pub drop_handshake: bool,
    pub drop_fast: bool,
    pub drop_stop: u32,
    pub drop_diagnostic: bool,
    pub replies: BTreeMap<u64, Response>,
    pub id: u64,
}
impl Rig {
    pub fn new(pose: bool, temperature: f64) -> Self {
        let config = Config {
            max_temperature_c: temperature,
            hardware: ConfigurationState {
                schema_version: 1,
                expected_gripper_profile: "GRIPPER_A_V1".into(),
                startup_ready_pose_enabled: pose,
                ..Default::default()
            },
            ..Default::default()
        };
        let mut r = Self {
            now: 10_000_000_000,
            runtime: Runtime::new(config, 1234),
            info: info(false),
            diagnostic: diagnostic(),
            fast: fast(),
            counts: BTreeMap::new(),
            sent: Vec::new(),
            drop_handshake: false,
            drop_fast: false,
            drop_stop: 0,
            drop_diagnostic: false,
            replies: BTreeMap::new(),
            id: 0,
        };
        r.runtime.connected("pty".into(), r.now);
        r
    }
    pub fn state(&self) -> State {
        self.runtime.snapshot(self.now)
    }
    pub fn feed(&mut self, j: Value) {
        self.runtime
            .line(&j.to_string(), self.now, self.now + 1_000_000_000_000);
    }
    pub fn drain(&mut self) {
        for (_, id, r) in self.runtime.replies.drain(..) {
            self.replies.insert(id, r);
        }
    }
    pub fn tick(&mut self) {
        self.runtime
            .tick(self.now, &mut |s| {
                let j: Value = serde_json::from_str(s).unwrap();
                *self.counts.entry(j["T"].as_i64().unwrap()).or_default() += 1;
                self.sent.push(j);
                Ok(true)
            })
            .unwrap();
        self.drain();
    }
    pub fn step(&mut self, count: usize) {
        for _ in 0..count {
            self.now += 20_000_000;
            self.tick();
            for c in std::mem::take(&mut self.sent) {
                match c["T"].as_i64().unwrap() {
                    606 => self.feed(self.info.clone()),
                    104 if !self.drop_diagnostic => self.feed(self.diagnostic.clone()),
                    105 if !self.drop_fast => {
                        self.fast["n"] =
                            json!(self.fast["n"].as_u64().unwrap().wrapping_add(1) as u32);
                        self.feed(self.fast.clone());
                    }
                    608 => {
                        self.info["host_init_pending"] = json!(false);
                        if !self.drop_handshake {
                            self.feed(
                                json!({"T":608,"ok":true,"code":"OK","host_init_pending":false}),
                            );
                        }
                    }
                    t @ (0 | 999) => {
                        self.diagnostic["stopped"] = json!(t == 0);
                        if t == 0 && self.drop_stop > 0 { self.drop_stop -= 1; }
                        else { self.feed(json!({"T":t,"ok":true,"code":"OK"})); }
                    }
                    _ => (),
                }
            }
            self.drain();
        }
    }
    pub fn submit(&mut self, op: Operation, peer: u64) -> u64 {
        self.id += 1;
        self.runtime.request(
            peer,
            self.id,
            wire::Request {
                operation: Some(op),
            },
            self.now,
        );
        self.drain();
        self.id
    }
    pub fn call(&mut self, op: Operation, peer: u64) -> Response {
        let id = self.submit(op, peer);
        self.replies.remove(&id).expect("请求应立即返回")
    }
    pub fn acquire(&mut self, mode: ControlMode, ttl: u32) -> u64 {
        let r = self.call(
            Operation::AcquireSession(AcquireSession {
                client: "test".into(),
                mode: mode as i32,
                ttl_ms: ttl,
            }),
            1,
        );
        assert_eq!(code(&r), Code::Ok, "{r:?}");
        match r.payload.unwrap() {
            Payload::Session(s) => s,
            _ => panic!("需要会话"),
        }
    }
    pub fn count(&self, t: i64) -> usize {
        self.counts.get(&t).copied().unwrap_or(0)
    }
}
