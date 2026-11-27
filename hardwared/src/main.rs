//! Mantis hardwared 单线程事件循环入口。
//!
//! 主循环统一拥有监听套接字、串口、客户端通道和 Runtime 状态机，以严格顺序处理固件帧、IPC 请求、状态推送和超时；每个客户端只允许同 UID 且请求编号严格递增。
//!
//! Entry point for the single-threaded Mantis hardwared event loop.
//!
//! The main loop exclusively owns the listener, serial port, client channels, and Runtime state machine, processing firmware frames, IPC requests, state pushes, and timeouts in strict order. Every client must share the daemon UID and use strictly increasing request identifiers.

use mantis_hardwared::{
    config::Config,
    failure,
    ipc::Channel,
    linux::{self, Serial},
    protocol::LineReader,
    response,
    runtime::Runtime,
    wire::{self, envelope::Body, request::Operation, Code, Envelope},
};
use std::{collections::BTreeMap, env, io, os::fd::AsRawFd, path::PathBuf, sync::atomic::Ordering};

struct Peer {
    channel: Channel,
    rate: u32,
    next_state: u64,
    last_request: u64,
    dead: bool,
}
fn envelope(id: u64, r: wire::Response) -> Envelope {
    Envelope {
        schema_version: 1,
        request_id: id,
        body: Some(Body::Response(r)),
    }
}
fn replies(runtime: &mut Runtime, peers: &mut BTreeMap<u64, Peer>) {
    for (peer, id, r) in runtime.replies.drain(..) {
        if let Some(p) = peers.get_mut(&peer) {
            if p.channel.queue(&envelope(id, r), false).is_err() {
                p.dead = true;
            }
        }
    }
}
fn io_fault(e: io::Error) -> wire::Result {
    let mut r = failure(
        if matches!(e.raw_os_error(), Some(libc::EBUSY | libc::EWOULDBLOCK)) {
            Code::Busy
        } else {
            Code::IoError
        },
        e.to_string(),
    );
    r.source = "transport".into();
    r
}
fn run() -> Result<(), Box<dyn std::error::Error>> {
    let mut socket_path = PathBuf::from("/run/tnca-mantis/hardware.sock");
    let mut hardware_path = PathBuf::from("/etc/tnca-mantis/hardware.yaml");
    let mut serial_path = None;
    let mut runtime_path = None;
    let mut inherited = None;
    let mut parent = None;
    let mut args = env::args().skip(1);
    while let Some(arg) = args.next() {
        if arg == "--help" {
            println!("mantis-hardwared [--serial PATH] [--socket PATH] [--hardware FILE] [--config FILE]");
            return Ok(());
        }
        if arg == "--version" {
            println!("mantis-hardwared {} / IPC 1", env!("CARGO_PKG_VERSION"));
            return Ok(());
        }
        let value = args.next().ok_or("option requires a value")?;
        match arg.as_str() {
            "--serial" => serial_path = Some(PathBuf::from(value)),
            "--socket" => socket_path = value.into(),
            "--hardware" => hardware_path = value.into(),
            "--config" => runtime_path = Some(PathBuf::from(value)),
            "--lock-fd" => inherited = Some(value.parse::<i32>()?),
            "--parent-pid" => parent = Some(value.parse::<i32>()?),
            _ => return Err(format!("unknown option: {arg}").into()),
        }
    }
    let config = Config::load(&hardware_path, runtime_path.as_deref())?;
    let _lock = linux::instance_lock(&socket_path, inherited)?;
    linux::signals(parent)?;
    let (listener, _cleanup) = linux::listen(&socket_path)?;
    let mut listener = Some(listener);
    let mut serial = Serial::default();
    let mut lines = LineReader::default();
    let mut peers = BTreeMap::<u64, Peer>::new();
    let mut next_peer = 0;
    let mut runtime = Runtime::new(config, linux::seed()?);
    let mut reconnect_at = 0;
    let mut exit_at = 0;
    let mut retry_ms = 250;
    // 所有可变设备状态都留在本线程，避免并发回调绕过 Runtime 的状态转换与安全检查。
    // All mutable device state remains on this thread so concurrent callbacks cannot bypass Runtime transitions or safety checks.
    loop {
        let now = linux::monotonic_ns();
        if linux::STOPPING.load(Ordering::Relaxed) && exit_at == 0 {
            runtime.shutdown(now);
            exit_at = now + 600_000_000;
            listener = None;
        }
        if exit_at != 0 && now >= exit_at {
            break;
        }
        if exit_at == 0 && serial.fd() < 0 && now >= reconnect_at {
            let connection = (|| -> io::Result<PathBuf> {
                let path = match &serial_path {
                    Some(p) => p.clone(),
                    None => linux::discover_serial()?,
                };
                serial.open(&path)?;
                Ok(path)
            })();
            match connection {
                Ok(path) => {
                    lines = LineReader::default();
                    runtime.connected(path.to_string_lossy().into_owned(), now);
                    retry_ms = 250;
                }
                Err(e) => {
                    runtime.disconnected(io_fault(e), now);
                    reconnect_at = now + retry_ms * 1_000_000;
                    retry_ms = (retry_ms * 2).min(2000);
                }
            }
        }
        let mut fds = vec![
            libc::pollfd {
                fd: listener.as_ref().map_or(-1, AsRawFd::as_raw_fd),
                events: libc::POLLIN,
                revents: 0,
            },
            libc::pollfd {
                fd: serial.fd(),
                events: libc::POLLIN
                    | if serial.wants_write() {
                        libc::POLLOUT
                    } else {
                        0
                    },
                revents: 0,
            },
        ];
        let ids: Vec<u64> = peers.keys().copied().collect();
        for peer in peers.values() {
            fds.push(libc::pollfd {
                fd: peer.channel.fd(),
                events: libc::POLLIN
                    | if peer.channel.wants_write() {
                        libc::POLLOUT
                    } else {
                        0
                    },
                revents: 0,
            });
        }
        linux::poll(&mut fds)?;
        // 每轮限制接受数量与总对端数量，保证串口安全处理不会被连接洪泛饿死。
        // Bound accepts per iteration and total peers so connection floods cannot starve serial safety processing.
        if fds[0].revents & libc::POLLIN != 0 {
            for _ in 0..8 {
                if peers.len() >= 32 {
                    break;
                }
                match listener.as_ref().unwrap().accept() {
                    Ok((stream, _)) => {
                        if linux::same_uid(&stream).unwrap_or(false) {
                            let Ok(channel) = Channel::new(stream) else {
                                continue;
                            };
                            next_peer += 1;
                            peers.insert(
                                next_peer,
                                Peer {
                                    channel,
                                    rate: 0,
                                    next_state: 0,
                                    last_request: 0,
                                    dead: false,
                                },
                            );
                        }
                    }
                    Err(_) => break,
                }
            }
        }
        let serial_result = (|| -> io::Result<()> {
            if fds[1].revents & (libc::POLLERR | libc::POLLHUP | libc::POLLNVAL) != 0 {
                return Err(io::Error::other("serial port disconnected"));
            }
            if fds[1].revents & libc::POLLIN != 0 {
                let mut bytes = [0; 4096];
                match serial.read(&mut bytes) {
                    Ok(n) => {
                        for byte in &bytes[..n] {
                            let dropped = lines.dropped;
                            if let Some(line) = lines.push(*byte) {
                                runtime.line(&line, linux::monotonic_ns(), linux::system_ns());
                            }
                            if lines.dropped != dropped {
                                runtime.malformed(linux::monotonic_ns());
                            }
                        }
                    }
                    Err(e)
                        if matches!(
                            e.kind(),
                            io::ErrorKind::WouldBlock | io::ErrorKind::Interrupted
                        ) =>
                    {
                        ()
                    }
                    Err(e) => return Err(e),
                }
            }
            if fds[1].revents & libc::POLLOUT != 0 {
                serial.flush()?;
            }
            runtime.tick(linux::monotonic_ns(), &mut |line| serial.send(line))
        })();
        if let Err(e) = serial_result {
            serial.close();
            let now = linux::monotonic_ns();
            runtime.disconnected(io_fault(e), now);
            reconnect_at = now + 250_000_000;
        }
        replies(&mut runtime, &mut peers);
        for (i, id) in ids.into_iter().enumerate() {
            let Some(mut peer) = peers.remove(&id) else {
                continue;
            };
            let result = (|| -> io::Result<()> {
                if peer.dead
                    || fds[i + 2].revents & (libc::POLLERR | libc::POLLHUP | libc::POLLNVAL) != 0
                {
                    return Err(io::Error::other("IPC client disconnected"));
                }
                if fds[i + 2].revents & libc::POLLIN != 0 {
                    peer.channel.receive(|channel, message| {
                        let request_id = message.request_id;
                        if message.schema_version != 1
                            || !matches!(message.body, Some(Body::Request(_)))
                            || request_id == 0
                            || request_id <= peer.last_request
                        {
                            return channel.queue(
                                &envelope(
                                    request_id,
                                    response(failure(
                                        Code::Incompatible,
                                        "requires IPC schema 1, increasing request_id, and Request body",
                                    )),
                                ),
                                false,
                            );
                        }
                        peer.last_request = request_id;
                        let Some(Body::Request(request)) = message.body else {
                            unreachable!()
                        };
                        if let Some(Operation::StreamState(s)) = request.operation {
                            let r = if s.requested_rate > 100 {
                                failure(Code::InvalidArgument, "requested_rate must be in 0..100 Hz")
                            } else {
                                peer.rate = s.requested_rate;
                                peer.next_state = 0;
                                wire::Result::default()
                            };
                            channel.queue(&envelope(request_id, response(r)), false)?;
                        } else {
                            runtime.request(id, request_id, request, linux::monotonic_ns());
                            for (owner, reply_id, r) in runtime.replies.drain(..) {
                                if owner == id {
                                    channel.queue(&envelope(reply_id, r), false)?;
                                } else if let Some(p) = peers.get_mut(&owner) {
                                    if p.channel.queue(&envelope(reply_id, r), false).is_err() {
                                        p.dead = true;
                                    }
                                }
                            }
                        }
                        Ok(())
                    })?;
                }
                let now = linux::monotonic_ns();
                if peer.rate != 0 && now >= peer.next_state {
                    let event = Envelope {
                        schema_version: 1,
                        request_id: 0,
                        body: Some(Body::State(runtime.snapshot(now))),
                    };
                    peer.channel.queue(&event, true)?;
                    peer.next_state = now + 1_000_000_000 / peer.rate as u64;
                }
                peer.channel.flush()
            })();
            if result.is_err() {
                runtime.peer_closed(id, linux::monotonic_ns());
            } else {
                peers.insert(id, peer);
            }
            replies(&mut runtime, &mut peers);
        }
    }
    Ok(())
}
fn main() {
    if let Err(e) = run() {
        eprintln!("mantis-hardwared: {e}");
        std::process::exit(1);
    }
}
