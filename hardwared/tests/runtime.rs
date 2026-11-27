mod common;
use common::*;
use mantis_hardwared::{
    protocol,
    wire::{request::Operation as Op, *},
};
use serde_json::json;

#[test]
fn startup_gates_and_handshake() {
    let mut r = Rig::new(false, 0.0);
    r.info["startup"] = json!(1);
    r.step(40);
    assert_eq!(r.state().phase(), DevicePhase::FirmwareStarting);
    assert_eq!(r.count(608), 0);
    r.info["startup"] = json!(2);
    r.diagnostic["task"]["phase"] = json!(2);
    r.step(120);
    assert_eq!(r.state().phase(), DevicePhase::BootWait);
    assert_eq!(r.count(608), 0);
    r.diagnostic["task"]["phase"] = json!(5);
    r.step(80);
    assert_eq!(r.state().phase(), DevicePhase::Ready);
    assert_eq!(r.count(608), 1);
    assert_eq!(r.count(102), 0);
    for field in ["storage_busy", "restarting"] {
        let mut r = Rig::new(false, 0.0);
        r.info["host_init_pending"] = json!(false);
        r.diagnostic[field] = json!(true);
        r.step(30);
        assert_eq!(r.state().phase(), DevicePhase::BootWait);
    }
    // Initial boot with stopped=true still gates host_init; reconnecting to an already-booted
    // stopped firmware (e.g. after clean hardwared restart) automatically clears stopped via T999.
    {
        let mut r = Rig::new(false, 0.0);
        r.info["host_init_pending"] = json!(true);
        r.diagnostic["stopped"] = json!(true);
        r.step(30);
        assert_eq!(r.state().phase(), DevicePhase::BootWait);
        assert_eq!(r.count(999), 0);
        assert_eq!(r.count(102), 0);
    }
    {
        let mut r = Rig::new(false, 0.0);
        r.info["host_init_pending"] = json!(false);
        r.diagnostic["stopped"] = json!(true);
        r.step(60);
        assert_eq!(r.state().phase(), DevicePhase::Ready);
        assert_eq!(r.count(999), 1);
        assert_eq!(r.count(102), 0);
    }
    for phase in [1, 2, 3, 4, 6, 7] {
        let mut r = Rig::new(false, 0.0);
        r.diagnostic["task"]["phase"] = json!(phase);
        r.step(30);
        assert_eq!(r.state().phase(), DevicePhase::BootWait);
        assert_eq!(r.count(102), 0);
        assert_eq!(r.count(608), 0);
    }
}
#[test]
fn startup_pose_once_and_lost_confirmation() {
    let mut r = Rig::new(true, 0.0);
    r.fast["q"][2] = json!(1);
    r.drop_handshake = true;
    r.step(60);
    assert_eq!(r.state().phase(), DevicePhase::Ready);
    assert_eq!(r.count(102), 1);
    assert_eq!(r.count(608), 1);
    r.runtime.connected("pty".into(), r.now);
    r.step(30);
    assert_eq!(r.state().phase(), DevicePhase::Ready);
    assert_eq!(r.count(102), 1);
    assert_eq!(r.count(608), 1);
}
#[test]
fn incompatible_and_profile_mismatch() {
    for (field, value) in [
        ("firmware", json!("1.0.0")),
        ("firmware", json!("1.1.0")),
        ("firmware", json!("1.2.3")),
        ("firmware", json!("1.1.0-rc.1")),
        ("max_frame", json!(1024)),
    ] {
        let mut r = Rig::new(false, 0.0);
        r.info[field] = value;
        r.step(30);
        assert_eq!(r.state().phase(), DevicePhase::Ready);
    }
    for (field, value, code) in [
        (
            "active_gripper_profile",
            json!("LEGACY_GRIPPER_V1"),
            Code::ConfigurationMismatch,
        ),
        ("firmware", json!("2.0.0"), Code::Incompatible),
        ("firmware", json!("0.9.0"), Code::Incompatible),
        ("firmware", json!(""), Code::Incompatible),
        ("max_frame", json!(512), Code::Incompatible),
    ] {
        let mut r = Rig::new(true, 0.0);
        r.info[field] = value;
        r.step(30);
        assert_eq!(r.state().phase(), DevicePhase::Fault);
        assert_eq!(r.state().fault.unwrap().code(), code);
        assert_eq!(r.count(102), 0);
        assert_eq!(r.count(608), 0);
    }
}
#[test]
fn owner_sequence_mode_deadline_and_ttl() {
    let mut r = Rig::new(false, 0.0);
    r.step(20);
    let session = r.acquire(ControlMode::Trajectory, 1000);
    let t = JointTargets {
        control: control(session, 1),
        mode: ControlMode::Trajectory as i32,
        deadline_mono_ns: r.now + 100_000_000,
        position: vec![0.0, 0.0, 1.0, 0.0],
        speed_native: 600,
        acceleration_native: 20,
    };
    assert_eq!(
        code(&r.call(Op::WriteJointTargets(t.clone()), 2)),
        Code::InvalidSession
    );
    assert_eq!(code(&r.call(Op::WriteJointTargets(t.clone()), 1)), Code::Ok);
    assert_eq!(
        code(&r.call(Op::WriteJointTargets(t), 1)),
        Code::StaleCommand
    );
    r.step(6);
    assert_eq!(r.state().phase(), DevicePhase::Hold);
    assert_eq!(r.state().fault.unwrap().code(), Code::StaleCommand);
    r.step(14);
    assert_eq!(r.state().phase(), DevicePhase::Controlled);
    assert!(r.state().fault.is_none());
    let hold = r.submit(Op::Hold(control(session, 2).unwrap()), 1);
    r.step(12);
    assert_eq!(code(&r.replies[&hold]), Code::Ok);
    assert_eq!(
        code(&r.call(
            Op::SetControlMode(SetControlMode {
                control: control(session, 3),
                expected_mode: ControlMode::Trajectory as i32,
                target_mode: ControlMode::Servo as i32
            }),
            1
        )),
        Code::Ok
    );
    r.step(25);
    assert_eq!(r.state().session, 0);
}
#[test]
fn latest_target_and_send_deadline() {
    let mut r = Rig::new(false, 0.0);
    r.step(20);
    let session = r.acquire(ControlMode::Servo, 1000);
    for seq in 1..=3 {
        let t = JointTargets {
            control: control(session, seq),
            mode: ControlMode::Servo as i32,
            deadline_mono_ns: r.now + 100_000_000,
            position: vec![0.0, 0.0, seq as f64 / 10.0, 0.0],
            speed_native: 600,
            acceleration_native: 20,
        };
        assert_eq!(code(&r.call(Op::WriteJointTargets(t), 1)), Code::Ok);
    }
    r.tick();
    let commands: Vec<_> = r.sent.iter().filter(|j| j["T"] == 102).collect();
    assert_eq!(commands.len(), 1);
    assert_eq!(commands[0]["elbow"], 0.3);
    assert_eq!(r.state().sent_sequence, 3);
    let t = JointTargets {
        control: control(session, 4),
        mode: ControlMode::Servo as i32,
        deadline_mono_ns: r.now + 10_000_000,
        position: vec![0.0, 0.0, 0.0, 0.0],
        speed_native: 600,
        acceleration_native: 20,
    };
    assert_eq!(code(&r.call(Op::WriteJointTargets(t), 1)), Code::Ok);
    r.sent.clear();
    r.now += 11_000_000;
    r.tick();
    assert!(r.sent.iter().all(|j| j["T"] != 102));
}
#[test]
fn fresh_samples_required_for_hold_and_motion() {
    for duplicate in [false, true] {
        let mut r = Rig::new(false, 0.0);
        r.step(20);
        r.acquire(ControlMode::Trajectory, 5000);
        r.drop_fast = true;
        let time = r.state().sample_mono_ns;
        for _ in 0..60 {
            if duplicate {
                r.feed(r.fast.clone());
            }
            r.step(1);
        }
        assert!(!r.state().fresh);
        assert_eq!(r.state().sample_mono_ns, time);
        assert_eq!(r.state().phase(), DevicePhase::Hold);
        assert!(!r.state().hold_confirmed);
        r.drop_fast = false;
        r.step(80);
        assert_eq!(r.state().phase(), DevicePhase::Controlled);
        if duplicate {
            assert!(r.state().duplicate_samples > 0);
        }
    }
}
#[test]
fn faults_restart_and_disconnect_clear_control() {
    for event in 0..5 {
        let mut r = Rig::new(false, 0.0);
        r.step(20);
        r.acquire(ControlMode::Trajectory, 2000);
        match event {
            0 => {
                r.fast["se"] = json!(41);
                r.step(3);
                assert_eq!(r.state().phase(), DevicePhase::Controlled);
                r.step(18);
                assert_eq!(r.state().phase(), DevicePhase::Hold);
                r.fast["se"] = json!(0);
                r.step(20);
                assert_eq!(r.state().phase(), DevicePhase::Controlled);
            }
            1 => {
                r.feed(json!({"T":102,"ok":false,"code":"E_CONTROL_SOURCE"}));
                assert_eq!(r.state().phase(), DevicePhase::Hold);
                r.step(20);
                assert_eq!(r.state().phase(), DevicePhase::Controlled);
            }
            2 => {
                r.fast["n"] = json!(1);
                r.feed(r.fast.clone());
                assert_eq!(r.state().phase(), DevicePhase::Connecting);
                assert_eq!(r.state().session, 0);
            }
            3 => {
                r.runtime.peer_closed(1, r.now);
                r.step(12);
                assert!(r.state().hold_confirmed);
                assert_eq!(r.state().session, 0);
            }
            _ => {
                r.runtime.line("{broken", r.now, r.now);
                assert_eq!(r.state().phase(), DevicePhase::Controlled);
                assert_eq!(r.state().malformed_frames, 1);
            }
        }
    }
}
#[test]
fn protection_diagnostic_gap_recovers_without_clearing_real_protection() {
    let mut r = Rig::new(false, 40.0);
    r.step(20);
    r.diagnostic["servos"][0]["online"] = json!(false);
    r.feed(r.diagnostic.clone());
    assert_eq!(r.state().phase(), DevicePhase::Hold);
    assert_eq!(r.state().fault.unwrap().code(), Code::StaleState);
    r.step(20);
    assert_eq!(r.state().phase(), DevicePhase::Hold);
    r.diagnostic["servos"][0]["online"] = json!(true);
    r.feed(r.diagnostic.clone());
    r.step(30);
    assert_eq!(r.state().phase(), DevicePhase::Ready);
    assert!(r.state().fault.is_none());
    r.diagnostic["servos"][0]["temperature_c"] = json!(41);
    r.feed(r.diagnostic.clone());
    assert_eq!(r.state().phase(), DevicePhase::Fault);
}
#[test]
fn protection_blocks_reset_and_torque() {
    let mut r = Rig::new(false, 40.0);
    r.step(20);
    r.diagnostic["servos"][0]["temperature_c"] = json!(41);
    r.feed(r.diagnostic.clone());
    assert_eq!(r.state().phase(), DevicePhase::Fault);
    let fault = r.state().fault.unwrap();
    assert_eq!(fault.context_key, "max_temperature_c");
    assert_eq!(fault.observed_value, 41.0);
    let session = r.acquire(ControlMode::Maintenance, 1000);
    assert_eq!(
        code(&r.call(
            Op::ResetFault(ResetFault {
                control: control(session, 1),
                fault_nonce: r.state().fault_nonce
            }),
            1
        )),
        Code::NotReady
    );
    assert_eq!(
        code(&r.call(
            Op::SetTorque(SetTorque {
                control: control(session, 2),
                enable: true,
                policy: TorquePolicy::HoldActual as i32
            }),
            1
        )),
        Code::NotReady
    );
}
#[test]
fn unsent_command_canceled_on_expiration() {
    let mut r = Rig::new(false, 0.0);
    r.step(20);
    let session = r.acquire(ControlMode::Maintenance, 100);
    let id = r.submit(
        Op::SetTorque(SetTorque {
            control: control(session, 1),
            enable: false,
            policy: TorquePolicy::Release as i32,
        }),
        1,
    );
    assert!(!r.replies.contains_key(&id));
    r.now += 101_000_000;
    r.tick();
    assert_eq!(code(&r.replies[&id]), Code::InvalidSession);
    assert_eq!(r.count(210), 0);
}
#[test]
fn resume_response_after_owner_exit_does_not_reopen_control() {
    let mut r = Rig::new(false, 0.0);
    r.step(20);
    r.runtime.peer_closed(999, r.now);
    let session = r.acquire(ControlMode::Maintenance, 1000);
    let id = r.submit(
        Op::ResetFault(ResetFault {
            control: control(session, 1),
            fault_nonce: r.state().fault_nonce,
        }),
        1,
    );
    assert!(!r.replies.contains_key(&id));
    r.tick();
    assert_eq!(r.count(999), 1);
    r.runtime.peer_closed(1, r.now);
    r.feed(json!({"T":999,"ok":true,"code":"OK"}));
    r.tick();
    assert_eq!(r.state().phase(), DevicePhase::Hold);
    assert_eq!(r.state().session, 0);
    assert_eq!(r.count(0), 1);
}
#[test]
fn protocol_boundaries_and_units() {
    for legacy in [false, true] {
        let info = protocol::device_info(&info(legacy)).unwrap();
        assert_eq!(protocol::compatible(&info).code(), Code::Ok);
        for upper in [false, true] {
            let mut q: Vec<_> = info
                .joint_limits
                .iter()
                .map(|l| if upper { l.max } else { l.min })
                .collect();
            assert!(protocol::targets(&info, &q, 4096, 254).is_ok());
            q[0] += if upper { 1e-12 } else { -1e-12 };
            assert!(protocol::targets(&info, &q, 600, 20).is_err());
        }
        assert!(protocol::targets(&info, &[0.0, 0.0, 0.0, f64::NAN], 600, 20).is_err());
        assert!(protocol::targets(&info, &[0.0; 4], 4097, 20).is_err());
        let mut f = fast();
        f["q"][3] = json!(if legacy { 1.5002 } else { 2.1501 });
        assert!(protocol::fast_state(&f).unwrap().valid);
    }
    for text in ["[]", "{", "{}{}", "{\"T\":true}", "{\"x\":[[[[[[0]]]]]]}"] {
        assert!(protocol::parse(text)
            .and_then(|j| protocol::encode(&j))
            .is_err());
    }
    let mut f = fast();
    f["v"] = json!(0);
    f["q"] = json!([null, null, null, null]);
    f["se"] = json!(null);
    f["on"] = json!(27);
    assert!(!protocol::fast_state(&f).unwrap().valid);
    f["q"][0] = json!(0);
    assert!(protocol::fast_state(&f).is_err());
    for (key, value) in [("n", json!(true)), ("age", json!(151)), ("v", json!(true))] {
        let mut f = fast();
        f[key] = value;
        assert!(protocol::fast_state(&f).is_err());
    }
    let d = protocol::diagnostic(&diagnostic(), 123).unwrap();
    assert_eq!(d.servos[0].motor_current_a, 0.065);
    assert_eq!(d.supply_current_a, 0.1);
    let r = protocol::result(&json!({"ok":false,"code":"E_FRAME_TOO_LONG"})).unwrap();
    assert_eq!(r.firmware_command, -1);
    assert_eq!(r.code(), Code::FirmwareError);
    let mut reader = protocol::LineReader::default();
    for _ in 0..5000 {
        reader.push(b'x');
    }
    assert!(reader.push(b'\n').is_none());
    assert_eq!(reader.dropped, 1);
    let mut line = None;
    for b in b"{\"T\":606}\r\n" {
        if let Some(v) = reader.push(*b) {
            line = Some(v);
        }
    }
    assert_eq!(line.as_deref(), Some("{\"T\":606}"));
}

#[test]
fn feedback_polling_respects_twenty_hz_budget() {
    let mut r = Rig::new(false, 0.0);
    r.step(20);
    let before = r.count(105);
    r.step(50);
    let polls = r.count(105) - before;
    assert!((15..=20).contains(&polls));
}

#[test]
fn single_tick_quantization_jitter_remains_stationary() {
    let mut r = Rig::new(false, 0.0);
    r.step(20);
    let session = r.acquire(ControlMode::Trajectory, 2000);
    let id = r.submit(Op::Hold(control(session, 1).unwrap()), 1);
    for i in 0..12 {
        // 1 tick (~0.001534 rad) 交替量化抖动，但整体保持静止。
        r.fast["q"][1] = json!(if i % 2 == 0 { 0.0 } else { 0.0015 });
        r.step(1);
    }
    assert_eq!(code(&r.replies[&id]), Code::Ok);
    assert!(r.state().hold_confirmed);
    let reset_id = r.submit(
        Op::ResetFault(ResetFault {
            control: control(session, 2),
            fault_nonce: r.state().fault_nonce,
        }),
        1,
    );
    r.step(60);
    assert_eq!(code(&r.replies[&reset_id]), Code::Ok);
    assert_eq!(r.state().phase(), DevicePhase::Controlled);
}

#[test]
fn stale_state_probes_info_without_sending_stop_into_rebooting_firmware() {
    let mut r = Rig::new(false, 0.0);
    r.step(20);
    r.acquire(ControlMode::Trajectory, 2000);
    let stops_before = r.count(0);
    let info_before = r.count(606);
    r.drop_fast = true;
    r.info["startup"] = json!(1);
    r.step(60);
    assert_eq!(r.count(0), stops_before);
    assert!(r.count(606) > info_before);
}

#[test]
fn clean_hold_allows_reacquire_and_resume_after_release() {
    let mut r = Rig::new(false, 0.0);
    r.step(20);
    let first = r.acquire(ControlMode::Trajectory, 2000);
    let hold_id = r.submit(Op::Hold(control(first, 1).unwrap()), 1);
    r.step(10);
    assert_eq!(code(&r.replies[&hold_id]), Code::Ok);
    let rel_id = r.submit(Op::ReleaseSession(control(first, 2).unwrap()), 1);
    r.step(5);
    assert_eq!(code(&r.replies[&rel_id]), Code::Ok);
    assert_eq!(r.state().phase(), DevicePhase::Hold);
    assert_eq!(r.state().session, 0);
    let second = r.acquire(ControlMode::Trajectory, 2000);
    assert_eq!(r.state().phase(), DevicePhase::Hold);
    let reset_id = r.submit(
        Op::ResetFault(ResetFault {
            control: control(second, 1),
            fault_nonce: r.state().fault_nonce,
        }),
        1,
    );
    r.step(60);
    assert_eq!(code(&r.replies[&reset_id]), Code::Ok);
    assert_eq!(r.state().phase(), DevicePhase::Controlled);
}

#[test]
fn age_jitter_keeps_monotonic_sample_time_and_four_element_velocity() {
    let mut r = Rig::new(false, 0.0);
    r.step(20);
    r.fast["age"] = json!(1);
    r.step(2);
    let prev = r.state();
    assert_eq!(prev.velocity.len(), 4);
    // 固件 age 从 1 ms 跳到 30 ms 时，估算采样时间不应倒退，速度也不应被清空。
    r.fast["age"] = json!(30);
    r.step(1);
    let cur = r.state();
    assert!(cur.sample_mono_ns >= prev.sample_mono_ns);
    assert_eq!(cur.velocity.len(), 4);
    assert!(cur.velocity.iter().all(|v| v.is_finite()));
}

#[test]
fn malformed_burst_recovers_without_replaying_startup_pose() {
    let mut r = Rig::new(true, 0.0);
    r.step(30);
    for _ in 0..5 { r.runtime.line("{broken", r.now, r.now); }
    assert_eq!(r.state().phase(), DevicePhase::Hold);
    assert_eq!(r.state().malformed_frames, 5);
    r.step(30);
    assert_eq!(r.state().phase(), DevicePhase::Ready);
    assert!(r.state().fault.is_none());
    assert_eq!(r.count(102), 1);
}
#[test]
fn storage_busy_recovers_and_gripper_jitter_does_not_block_hold() {
    let mut r = Rig::new(false, 0.0);
    r.step(20);
    let session = r.acquire(ControlMode::Trajectory, 5000);
    r.diagnostic["storage_busy"] = json!(true);
    r.feed(r.diagnostic.clone());
    assert_eq!(r.state().phase(), DevicePhase::Hold);
    r.step(20);
    assert_eq!(r.state().phase(), DevicePhase::Hold);
    r.diagnostic["storage_busy"] = json!(false);
    r.feed(r.diagnostic.clone());
    for i in 0..25 {
        r.fast["q"][3] = json!(if i % 2 == 0 { 0.0 } else { 0.03 });
        r.step(1);
    }
    assert_eq!(r.state().phase(), DevicePhase::Controlled);
    assert_eq!(r.state().session, session);
}
#[test]
fn late_automatic_resume_cannot_override_explicit_hold() {
    let mut r = Rig::new(false, 0.0);
    r.step(20);
    let session = r.acquire(ControlMode::Trajectory, 5000);
    for _ in 0..5 { r.runtime.line("{broken", r.now, r.now); }
    while r.count(999) == 0 {
        r.step(1);
        if r.state().hold_confirmed { break; }
    }
    r.now += 200_000_000;
    r.tick();
    assert_eq!(r.count(999), 1);
    r.submit(Op::Hold(control(session, 1).unwrap()), 1);
    r.feed(json!({"T":999,"ok":true,"code":"OK"}));
    r.step(20);
    assert_eq!(r.state().phase(), DevicePhase::Hold);
    assert!(r.state().hold_confirmed);
}

#[test]
fn lost_stop_reply_retries_without_latching_fault() {
    let mut r = Rig::new(false, 0.0);
    r.step(20);
    let session = r.acquire(ControlMode::Trajectory, 5000);
    r.drop_stop = 1;
    let hold = r.submit(Op::Hold(control(session, 1).unwrap()), 1);
    r.step(90);
    assert_eq!(code(&r.replies[&hold]), Code::Ok);
    assert!(r.count(0) >= 2);
    assert_eq!(r.state().phase(), DevicePhase::Hold);
    assert!(r.state().hold_confirmed);
    assert!(r.state().fault.is_none());
}
#[test]
fn diagnostics_recover_and_hold_timeout_remains_recoverable() {
    let mut r = Rig::new(false, 0.0);
    r.step(20);
    r.drop_diagnostic = true;
    r.step(280);
    assert_eq!(r.state().phase(), DevicePhase::Hold);
    r.drop_diagnostic = false;
    r.step(100);
    assert_eq!(r.state().phase(), DevicePhase::Ready);
    let session = r.acquire(ControlMode::Trajectory, 5000);
    let hold = r.submit(Op::Hold(control(session, 1).unwrap()), 1);
    for i in 0..110 {
        r.fast["q"][0] = json!(if i % 2 == 0 { 0.0 } else { 0.05 });
        r.step(1);
    }
    assert_eq!(code(&r.replies[&hold]), Code::Timeout);
    assert_eq!(r.state().phase(), DevicePhase::Hold);
    r.fast["q"][0] = json!(0.0);
    r.step(20);
    assert!(r.state().hold_confirmed);
    assert_ne!(r.state().phase(), DevicePhase::Fault);
}
