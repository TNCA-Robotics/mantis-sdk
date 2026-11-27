use mantis_hardwared::{
    config::Config,
    ipc::{Channel, MAX_PACKET},
    wire::{envelope::Body, request::Operation, Empty, Envelope, Request, State},
};
use prost::Message;
use std::{
    io::{Read, Write},
    os::unix::net::UnixStream,
};

fn packet(message: &Envelope) -> Vec<u8> {
    let body = message.encode_to_vec();
    let mut bytes = (body.len() as u32).to_be_bytes().to_vec();
    bytes.extend(body);
    bytes
}
fn request(id: u64) -> Envelope {
    Envelope {
        schema_version: 1,
        request_id: id,
        body: Some(Body::Request(Request {
            operation: Some(Operation::GetState(Empty {})),
        })),
    }
}
#[test]
fn fragmented_and_coalesced_frames() {
    let (a, mut b) = UnixStream::pair().unwrap();
    let mut channel = Channel::new(a).unwrap();
    let bytes = packet(&request(1));
    let mut received = Vec::new();
    for chunk in bytes.chunks(2) {
        b.write_all(chunk).unwrap();
        channel
            .receive(|_, m| {
                received.push(m.request_id);
                Ok(())
            })
            .unwrap();
    }
    assert_eq!(received, [1]);
    let mut bytes = packet(&request(2));
    bytes.extend(packet(&request(3)));
    b.write_all(&bytes).unwrap();
    channel
        .receive(|_, m| {
            received.push(m.request_id);
            Ok(())
        })
        .unwrap();
    assert_eq!(received, [1, 2, 3]);
}
#[test]
fn malformed_lengths_and_protobuf_are_rejected() {
    for bytes in [
        0u32.to_be_bytes().to_vec(),
        ((MAX_PACKET + 1) as u32).to_be_bytes().to_vec(),
        vec![0, 0, 0, 1, 0xff],
    ] {
        let (a, mut b) = UnixStream::pair().unwrap();
        let mut channel = Channel::new(a).unwrap();
        b.write_all(&bytes).unwrap();
        assert!(channel.receive(|_, _| panic!("损坏消息不应分发")).is_err());
    }
}
#[test]
fn latest_stream_replaces_only_unsent_state() {
    let (a, mut b) = UnixStream::pair().unwrap();
    let mut channel = Channel::new(a).unwrap();
    let state = |n| Envelope {
        schema_version: 1,
        request_id: 0,
        body: Some(Body::State(State {
            sample_number: n,
            ..Default::default()
        })),
    };
    channel.queue(&state(1), true).unwrap();
    channel.queue(&state(2), true).unwrap();
    channel.queue(&request(5), false).unwrap();
    channel.queue(&state(3), true).unwrap();
    channel.flush().unwrap();
    let mut messages = Vec::new();
    for _ in 0..3 {
        let mut head = [0; 4];
        b.read_exact(&mut head).unwrap();
        let mut data = vec![0; u32::from_be_bytes(head) as usize];
        b.read_exact(&mut data).unwrap();
        messages.push(Envelope::decode(data.as_slice()).unwrap());
    }
    assert_eq!(messages[0], state(2));
    assert_eq!(messages[1], request(5));
    assert_eq!(messages[2], state(3));
}
#[test]
fn response_backlog_is_bounded() {
    let (a, _b) = UnixStream::pair().unwrap();
    let mut channel = Channel::new(a).unwrap();
    let message = Envelope {
        schema_version: 1,
        request_id: 1,
        body: Some(Body::State(State {
            position: vec![0.0; 4000],
            ..Default::default()
        })),
    };
    let mut accepted = 0;
    while channel.queue(&message, false).is_ok() {
        accepted += 1;
        assert!(accepted < 10);
    }
    assert!(accepted >= 1);
}
const HARDWARE: &str =
    "schema_version: 1\nlink3: 200\ngripper: gripper_a\ncamera: realsense_d405\n";
#[test]
fn configuration_types_ranges_and_defaults() {
    let c = Config::parse(HARDWARE, None).unwrap();
    assert!(c.hardware.startup_ready_pose_enabled);
    assert!(!c.hardware.simulation);
    assert_eq!(c.hardware.expected_gripper_profile, "GRIPPER_A_V1");
    for value in ["\"true\"", "1", "yes", "null"] {
        assert!(Config::parse(&format!("{HARDWARE}simulation: {value}\n"), None).is_err());
    }
    for extra in [
        "state_timeout_ms: 49",
        "request_timeout_ms: 2.5",
        "shoulder_error_ticks: 40.5",
        "diagnostic_period_ms: 1500\ndiagnostic_timeout_ms: 1000",
        "min_supply_voltage_v: 12\nmax_supply_voltage_v: 11",
        "max_temperature_c: .nan",
        "unknown: 1",
    ] {
        assert!(
            Config::parse(HARDWARE, Some(&format!("schema_version: 1\n{extra}\n"))).is_err(),
            "{extra}"
        );
    }
    assert!(Config::parse(&format!("{HARDWARE}---\nschema_version: 1"), None).is_err());
    let c = Config::parse(
        &format!("{HARDWARE}simulation: true\nstartup_ready_pose_enabled: false\n"),
        Some("schema_version: 1\nmax_temperature_c: 45\nshoulder_error_ticks: 40\n"),
    )
    .unwrap();
    assert!(c.hardware.simulation);
    assert!(!c.hardware.startup_ready_pose_enabled);
    assert_eq!(c.max_temperature_c, 45.0);
}
