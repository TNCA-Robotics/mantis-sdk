//! Mantis hardwared 的配置、传输、固件协议与安全运行时库。
//!
//! The configuration, transport, firmware-protocol, and safety-runtime library for Mantis hardwared.

pub mod config;
pub mod ipc;
pub mod linux;
pub mod protocol;
pub mod runtime;

pub mod wire {
    //! 由 `hardware.proto` 生成的 IPC schema 1 Rust 类型。<br> Rust types generated from IPC schema 1 in `hardware.proto`.
    include!(concat!(env!("OUT_DIR"), "/mantis.wire.v1.rs"));
}

/// 构造来源为 hardwared 的结构化失败结果。<br> Construct a structured failure result whose source is hardwared.
pub fn failure(code: wire::Code, message: impl Into<String>) -> wire::Result {
    wire::Result {
        code: code as i32,
        source: "hardwared".into(),
        message: message.into(),
        ..Default::default()
    }
}

/// 将结构化结果包装为无载荷响应。<br> Wrap a structured result in a response without a payload.
pub fn response(result: wire::Result) -> wire::Response {
    wire::Response {
        result: Some(result),
        payload: None,
    }
}
