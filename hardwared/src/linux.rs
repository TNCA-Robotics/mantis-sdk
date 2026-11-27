//! hardwared 使用的 Linux 时钟、信号、权限校验、UDS 和串口边界。
//!
//! 所有 `unsafe` 块都局限于稳定 Linux ABI 调用；文件描述符由 Rust 所有权类型持有，运行目录、锁文件、套接字和对端 UID 在使用前校验。
//!
//! Linux clock, signal, permission-validation, UDS, and serial boundaries used by hardwared.
//!
//! Every `unsafe` block is confined to stable Linux ABI calls. Rust ownership types hold file descriptors, and runtime directories, lock files, sockets, and peer UIDs are validated before use.

use std::{
    fs::{self, File, OpenOptions},
    io::{self, Read, Write},
    mem,
    os::{
        fd::{AsRawFd, FromRawFd, RawFd},
        unix::{
            fs::{DirBuilderExt, FileTypeExt, MetadataExt, OpenOptionsExt},
            net::{UnixListener, UnixStream},
        },
    },
    path::{Path, PathBuf},
    sync::atomic::{AtomicBool, Ordering},
};

pub static STOPPING: AtomicBool = AtomicBool::new(false);
extern "C" fn stop_signal(_: libc::c_int) {
    STOPPING.store(true, Ordering::Relaxed);
}
fn check(rc: libc::c_int) -> io::Result<()> {
    if rc < 0 {
        Err(io::Error::last_os_error())
    } else {
        Ok(())
    }
}
pub fn clock_ns(clock: libc::clockid_t) -> u64 {
    let mut t = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    // 两个固定的 Linux 时钟均受支持，地址指向完整的 timespec。
    // Both fixed Linux clocks are supported and the pointer references a complete timespec.
    unsafe {
        libc::clock_gettime(clock, &mut t);
    }
    t.tv_sec as u64 * 1_000_000_000 + t.tv_nsec as u64
}
pub fn monotonic_ns() -> u64 {
    clock_ns(libc::CLOCK_MONOTONIC)
}
pub fn system_ns() -> u64 {
    clock_ns(libc::CLOCK_REALTIME)
}
pub fn seed() -> io::Result<u64> {
    let mut bytes = [0; 8];
    File::open("/dev/urandom")?.read_exact(&mut bytes)?;
    Ok(u64::from_ne_bytes(bytes))
}
pub fn signals(parent: Option<i32>) -> io::Result<()> {
    // 处理器只写入原子标志；主循环负责清理设备与 socket。
    // The handler writes only an atomic flag; the main loop cleans up the device and socket.
    unsafe {
        let mut action: libc::sigaction = mem::zeroed();
        action.sa_sigaction = stop_signal as *const () as usize;
        libc::sigemptyset(&mut action.sa_mask);
        check(libc::sigaction(
            libc::SIGTERM,
            &action,
            std::ptr::null_mut(),
        ))?;
        check(libc::sigaction(libc::SIGINT, &action, std::ptr::null_mut()))?;
        if let Some(pid) = parent {
            if pid <= 1 {
                return Err(io::Error::other("invalid parent process"));
            }
            check(libc::prctl(libc::PR_SET_PDEATHSIG, libc::SIGTERM))?;
            if libc::getppid() != pid {
                return Err(io::Error::other("parent process has exited"));
            }
        }
    }
    Ok(())
}
pub fn runtime_directory(socket: &Path) -> io::Result<()> {
    if !socket.is_absolute() {
        return Err(io::Error::other("UDS path must be absolute"));
    }
    let dir = socket
        .parent()
        .ok_or_else(|| io::Error::other("UDS path is missing a parent directory"))?;
    match fs::DirBuilder::new().mode(0o700).create(dir) {
        Ok(()) => (),
        Err(e) if e.kind() == io::ErrorKind::AlreadyExists => (),
        Err(e) => return Err(e),
    }
    let m = fs::symlink_metadata(dir)?;
    if !m.is_dir() || m.uid() != unsafe { libc::geteuid() } || m.mode() & 0o077 != 0 {
        return Err(io::Error::other("runtime directory must be owned by the current user with mode 0700"));
    }
    Ok(())
}
pub fn instance_lock(socket: &Path, inherited: Option<RawFd>) -> io::Result<File> {
    runtime_directory(socket)?;
    let mut name = socket.as_os_str().to_os_string();
    name.push(".lock");
    let lock = if let Some(fd) = inherited {
        if fd < 3 {
            return Err(io::Error::other("invalid inherited instance lock fd"));
        }
        // 命令行传入的描述符所有权转交守护进程；此后由 File 关闭。
        // Ownership of the command-line descriptor transfers to the daemon and File closes it thereafter.
        let f = unsafe { File::from_raw_fd(fd) };
        let a = f.metadata()?;
        let b = fs::symlink_metadata(&name)?;
        if a.ino() != b.ino()
            || a.dev() != b.dev()
            || !b.is_file()
            || b.uid() != unsafe { libc::geteuid() }
        {
            return Err(io::Error::other("inherited instance lock mismatch"));
        }
        check(unsafe { libc::fcntl(fd, libc::F_SETFD, libc::FD_CLOEXEC) })?;
        f
    } else {
        OpenOptions::new()
            .read(true)
            .write(true)
            .create(true)
            .truncate(false)
            .mode(0o600)
            .custom_flags(libc::O_NOFOLLOW | libc::O_CLOEXEC)
            .open(name)?
    };
    check(unsafe { libc::flock(lock.as_raw_fd(), libc::LOCK_EX | libc::LOCK_NB) })?;
    Ok(lock)
}
fn probe(path: &Path) -> io::Result<()> {
    use std::os::unix::ffi::OsStrExt;
    let bytes = path.as_os_str().as_bytes();
    // sockaddr_un 和描述符只在本次系统调用期间借用。
    // sockaddr_un and the descriptor are borrowed only for this system call.
    unsafe {
        let mut addr: libc::sockaddr_un = mem::zeroed();
        addr.sun_family = libc::AF_UNIX as _;
        if bytes.len() >= addr.sun_path.len() || bytes.contains(&0) {
            return Err(io::Error::other("UDS path is invalid or too long"));
        }
        for (dst, src) in addr.sun_path.iter_mut().zip(bytes) {
            *dst = *src as _;
        }
        let raw = libc::socket(
            libc::AF_UNIX,
            libc::SOCK_STREAM | libc::SOCK_CLOEXEC | libc::SOCK_NONBLOCK,
            0,
        );
        if raw < 0 {
            return Err(io::Error::last_os_error());
        }
        let fd = File::from_raw_fd(raw);
        check(libc::connect(
            fd.as_raw_fd(),
            &addr as *const _ as *const libc::sockaddr,
            mem::size_of_val(&addr) as _,
        ))
    }
}
pub struct SocketPath(PathBuf);
impl Drop for SocketPath {
    fn drop(&mut self) {
        let _ = fs::remove_file(&self.0);
    }
}
pub fn listen(path: &Path) -> io::Result<(UnixListener, SocketPath)> {
    match fs::symlink_metadata(path) {
        Ok(m) => {
            if !m.file_type().is_socket() || m.uid() != unsafe { libc::geteuid() } {
                return Err(io::Error::other("UDS path is occupied by another object"));
            }
            match probe(path) {
                Err(e) if matches!(e.raw_os_error(), Some(libc::ENOENT | libc::ECONNREFUSED)) => (),
                _ => return Err(io::Error::other("UDS already has an active listener")),
            }
            fs::remove_file(path)?;
        }
        Err(e) if e.kind() == io::ErrorKind::NotFound => (),
        Err(e) => return Err(e),
    }
    let listener = UnixListener::bind(path)?;
    let cleanup = SocketPath(path.to_owned());
    listener.set_nonblocking(true)?;
    Ok((listener, cleanup))
}
pub fn same_uid(stream: &UnixStream) -> io::Result<bool> {
    unsafe {
        let mut cred: libc::ucred = mem::zeroed();
        let mut size = mem::size_of_val(&cred) as libc::socklen_t;
        check(libc::getsockopt(
            stream.as_raw_fd(),
            libc::SOL_SOCKET,
            libc::SO_PEERCRED,
            &mut cred as *mut _ as *mut _,
            &mut size,
        ))?;
        Ok(cred.uid == libc::geteuid())
    }
}
pub fn poll(fds: &mut [libc::pollfd]) -> io::Result<()> {
    let rc = unsafe { libc::poll(fds.as_mut_ptr(), fds.len() as _, 2) };
    if rc < 0 && io::Error::last_os_error().kind() != io::ErrorKind::Interrupted {
        return Err(io::Error::last_os_error());
    }
    Ok(())
}
pub fn send_socket(stream: &UnixStream, bytes: &[u8]) -> io::Result<usize> {
    let n = unsafe {
        libc::send(
            stream.as_raw_fd(),
            bytes.as_ptr() as *const _,
            bytes.len(),
            libc::MSG_NOSIGNAL,
        )
    };
    if n < 0 {
        Err(io::Error::last_os_error())
    } else {
        Ok(n as usize)
    }
}
#[derive(Default)]
/// 独占非阻塞串口及其单条有界输出进度。<br> Exclusive nonblocking serial port and progress for its single bounded output.
pub struct Serial {
    file: Option<File>,
    output: Vec<u8>,
    offset: usize,
}
impl Serial {
    pub fn fd(&self) -> RawFd {
        self.file.as_ref().map_or(-1, AsRawFd::as_raw_fd)
    }
    pub fn wants_write(&self) -> bool {
        !self.output.is_empty()
    }
    pub fn open(&mut self, path: &Path) -> io::Result<()> {
        self.close();
        let f = OpenOptions::new()
            .read(true)
            .write(true)
            .custom_flags(libc::O_NOCTTY | libc::O_NONBLOCK | libc::O_CLOEXEC)
            .open(path)?;
        let fd = f.as_raw_fd();
        // fd 由 f 持有；所有 ioctl 参数均为相应 Linux 接口要求的类型。
        // f owns the descriptor, and every ioctl argument uses the type required by the corresponding Linux interface.
        unsafe {
            check(libc::flock(fd, libc::LOCK_EX | libc::LOCK_NB))?;
            let mut tty: libc::termios = mem::zeroed();
            check(libc::tcgetattr(fd, &mut tty))?;
            libc::cfmakeraw(&mut tty);
            check(libc::cfsetispeed(&mut tty, libc::B115200))?;
            check(libc::cfsetospeed(&mut tty, libc::B115200))?;
            tty.c_cflag |= libc::CLOCAL | libc::CREAD;
            tty.c_cflag &= !(libc::CSTOPB | libc::PARENB | libc::CRTSCTS | libc::HUPCL);
            tty.c_cc[libc::VMIN] = 0;
            tty.c_cc[libc::VTIME] = 0;
            check(libc::tcsetattr(fd, libc::TCSANOW, &tty))?;
            let bits: libc::c_int = libc::TIOCM_DTR | libc::TIOCM_RTS;
            if libc::ioctl(fd, libc::TIOCMBIC, &bits) < 0
                && !matches!(
                    io::Error::last_os_error().raw_os_error(),
                    Some(libc::ENOTTY | libc::EINVAL)
                )
            {
                return Err(io::Error::last_os_error());
            }
            check(libc::ioctl(fd, libc::TIOCEXCL))?;
            libc::tcflush(fd, libc::TCIFLUSH);
        }
        self.file = Some(f);
        Ok(())
    }
    pub fn close(&mut self) {
        if let Some(f) = self.file.take() {
            unsafe {
                libc::ioctl(f.as_raw_fd(), libc::TIOCNXCL);
            }
        }
        self.output.clear();
        self.offset = 0;
    }
    pub fn read(&mut self, bytes: &mut [u8]) -> io::Result<usize> {
        self.file
            .as_mut()
            .ok_or_else(|| io::Error::other("serial port not connected"))?
            .read(bytes)
    }
    pub fn send(&mut self, line: &str) -> io::Result<bool> {
        if self.file.is_none() || self.wants_write() {
            return Ok(false);
        }
        let mut queued: libc::c_int = 0;
        check(unsafe { libc::ioctl(self.fd(), libc::TIOCOUTQ, &mut queued) })?;
        if queued > 256 {
            return Ok(false);
        }
        self.output.extend_from_slice(line.as_bytes());
        self.offset = 0;
        self.flush()?;
        Ok(true)
    }
    pub fn flush(&mut self) -> io::Result<()> {
        if self.output.is_empty() {
            return Ok(());
        }
        match self
            .file
            .as_mut()
            .ok_or_else(|| io::Error::other("serial port not connected"))?
            .write(&self.output[self.offset..])
        {
            Ok(0) => return Err(io::Error::new(io::ErrorKind::WriteZero, "serial write failed")),
            Ok(n) => self.offset += n,
            Err(e)
                if matches!(
                    e.kind(),
                    io::ErrorKind::WouldBlock | io::ErrorKind::Interrupted
                ) =>
            {
                return Ok(())
            }
            Err(e) => return Err(e),
        }
        if self.offset == self.output.len() {
            self.output.clear();
            self.offset = 0;
        }
        Ok(())
    }
}
impl Drop for Serial {
    fn drop(&mut self) {
        self.close();
    }
}
pub fn discover_serial() -> io::Result<PathBuf> {
    let paths = fs::read_dir("/dev/serial/by-id")?
        .map(|p| p.map(|p| p.path()))
        .collect::<io::Result<Vec<_>>>()?;
    if paths.len() != 1 {
        return Err(io::Error::other(
            "specify a unique /dev/serial/by-id device with --serial",
        ));
    }
    Ok(paths.into_iter().next().unwrap())
}
