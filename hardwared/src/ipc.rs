//! hardwared 的非阻塞、有界 Unix 域套接字 IPC 通道。
//!
//! 每个 Envelope 使用 4 字节网络序长度前缀；输入载荷最大 65536 字节，输出积压最大两个载荷，状态流消息可在尚未部分发送时由更新快照替换。
//!
//! Nonblocking bounded Unix-domain-socket IPC channel for hardwared.
//!
//! Each Envelope uses a four-byte network-order length prefix. Input payloads are limited to 65536 bytes, output backlog to two payloads, and an unsent state-stream message may be replaced by a newer snapshot.

use crate::{linux, wire::Envelope};
use prost::Message;
use std::{
    collections::VecDeque,
    io::{self, Read},
    os::{
        fd::{AsRawFd, RawFd},
        unix::net::UnixStream,
    },
};
/// 单个 Protobuf IPC 载荷上限。<br> Maximum size of one Protobuf IPC payload.
pub const MAX_PACKET: usize = 65536;
struct Output {
    bytes: Vec<u8>,
    stream: bool,
}
/// 单个客户端连接的增量分帧与非阻塞输出队列。<br> Incremental framing and nonblocking output queue for one client connection.
pub struct Channel {
    socket: UnixStream,
    input: Vec<u8>,
    output: VecDeque<Output>,
    offset: usize,
    queued: usize,
}
impl Channel {
    pub fn new(socket: UnixStream) -> io::Result<Self> {
        socket.set_nonblocking(true)?;
        Ok(Self {
            socket,
            input: Vec::new(),
            output: VecDeque::new(),
            offset: 0,
            queued: 0,
        })
    }
    pub fn fd(&self) -> RawFd {
        self.socket.as_raw_fd()
    }
    pub fn wants_write(&self) -> bool {
        !self.output.is_empty()
    }
    pub fn queue(&mut self, message: &Envelope, stream: bool) -> io::Result<()> {
        let size = message.encoded_len();
        if size == 0 || size > MAX_PACKET {
            return Err(io::Error::other("invalid IPC message length"));
        }
        let mut bytes = Vec::with_capacity(size + 4);
        bytes.extend_from_slice(&(size as u32).to_be_bytes());
        message.encode(&mut bytes).map_err(io::Error::other)?;
        // 只合并未部分发送的尾部状态，普通响应和已上线的帧保持不可变。
        // Coalesce only an unstarted trailing state; ordinary responses and frames already on the wire remain immutable.
        if stream
            && self.output.back().is_some_and(|v| v.stream)
            && (self.output.len() > 1 || self.offset == 0)
        {
            self.queued -= self.output.pop_back().unwrap().bytes.len();
        }
        if self.queued + bytes.len() > MAX_PACKET * 2 {
            return Err(io::Error::other("IPC consumer backlog exceeded"));
        }
        self.queued += bytes.len();
        self.output.push_back(Output { bytes, stream });
        Ok(())
    }
    pub fn flush(&mut self) -> io::Result<()> {
        let mut budget = MAX_PACKET;
        while budget != 0 {
            let Some(front) = self.output.front() else {
                break;
            };
            let size = (front.bytes.len() - self.offset).min(budget);
            match linux::send_socket(&self.socket, &front.bytes[self.offset..self.offset + size]) {
                Ok(0) => return Err(io::Error::new(io::ErrorKind::WriteZero, "IPC connection closed")),
                Ok(n) => {
                    self.offset += n;
                    budget -= n;
                }
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => break,
                Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                Err(e) => return Err(e),
            }
            if self.offset == front.bytes.len() {
                self.queued -= self.output.pop_front().unwrap().bytes.len();
                self.offset = 0;
            }
        }
        Ok(())
    }
    pub fn receive(
        &mut self,
        mut handle: impl FnMut(&mut Self, Envelope) -> io::Result<()>,
    ) -> io::Result<()> {
        let mut bytes = [0; 8192];
        let mut budget = MAX_PACKET;
        while budget != 0 {
            let count = match self.socket.read(&mut bytes[..8192.min(budget)]) {
                Ok(0) => return Err(io::Error::new(io::ErrorKind::UnexpectedEof, "IPC connection closed")),
                Ok(n) => n,
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => break,
                Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
                Err(e) => return Err(e),
            };
            budget -= count;
            self.input.extend_from_slice(&bytes[..count]);
            let mut consumed = 0;
            // 在 Protobuf 解码前验证长度，单次读取预算保证慢速或恶意客户端不会长期占用事件循环。
            // Validate length before Protobuf decoding; the per-call read budget prevents a slow or malicious client from monopolizing the event loop.
            while self.input.len() - consumed >= 4 {
                let size =
                    u32::from_be_bytes(self.input[consumed..consumed + 4].try_into().unwrap())
                        as usize;
                if size == 0 || size > MAX_PACKET {
                    return Err(io::Error::other("IPC length prefix out of range"));
                }
                if self.input.len() - consumed < size + 4 {
                    break;
                }
                let message = Envelope::decode(&self.input[consumed + 4..consumed + 4 + size])
                    .map_err(io::Error::other)?;
                consumed += size + 4;
                handle(self, message)?;
            }
            self.input.drain(..consumed);
        }
        Ok(())
    }
}
