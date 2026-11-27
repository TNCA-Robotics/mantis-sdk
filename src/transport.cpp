/**
 * @file transport.cpp
 * @brief 实现安全运行目录、实例锁、非阻塞 UDS 连接和有界 Protobuf 分帧。
 * @details 文件系统对象会校验所有者、权限与类型；通道限制单次 I/O 预算和总积压，避免慢消费者无限占用内存。
 *
 * @brief Implements secure runtime directories, instance locking, nonblocking UDS connections, and bounded Protobuf framing.
 * @details Filesystem objects are validated for owner, permissions, and type. Channels bound per-call I/O work and total backlog so slow consumers cannot consume unbounded memory.
 */

#include "transport.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <sys/file.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <filesystem>

namespace mantis {
/**
 * @brief 读取单调时钟。
 * @details 返回 CLOCK_MONOTONIC 时间，适用于截止时间、会话 TTL 和持续时间计算，不受系统时间调整影响。
 * @return 单调时钟时间，单位为 ns。
 *
 * @brief Read the monotonic clock.
 * @details Returns CLOCK_MONOTONIC time for deadlines, session TTLs, and duration calculations; it is unaffected by wall-clock adjustments.
 * @return Monotonic-clock time in ns.
 */
uint64_t monotonic_ns() {
  timespec t{};
  clock_gettime(CLOCK_MONOTONIC, &t);
  return uint64_t(t.tv_sec) * 1000000000ULL + t.tv_nsec;
}

/**
 * @brief 读取系统实时时钟。
 * @details 返回 CLOCK_REALTIME 时间，仅用于需要与系统日历时间关联的观测时间戳。
 * @return 系统实时时钟时间，单位为 ns。
 *
 * @brief Read the system real-time clock.
 * @details Returns CLOCK_REALTIME time for observations that must be correlated with the system wall clock.
 * @return System real-time clock time in ns.
 */
uint64_t system_ns() {
  timespec t{};
  clock_gettime(CLOCK_REALTIME, &t);
  return uint64_t(t.tv_sec) * 1000000000ULL + t.tv_nsec;
}

/**
 * @brief 从失败的 IPC 结果构造异常。
 * @param result 要保留的结构化失败结果。
 *
 * @brief Construct an exception from a failed IPC result.
 * @param result Structured failure result to preserve.
 */
Error::Error(ipc::Result result)
    : std::runtime_error(result.message()), result_(std::move(result)) {}

namespace detail {
/// 构造 SDK 内部结构化失败结果。<br> Construct an SDK-internal structured failure result.
ipc::Result failure(ipc::Code code, const std::string& text, const std::string& source) {
  ipc::Result r;
  r.set_code(code);
  r.set_message(text);
  r.set_source(source);
  return r;
}
static void io_error(const char* operation) {
  throw Error(
      failure(ipc::IO_ERROR, std::string(operation) + ": " + std::strerror(errno), "transport"));
}
Fd::~Fd() {
  reset();
}
Fd::Fd(Fd&& other) noexcept : value_(other.release()) {}
Fd& Fd::operator=(Fd&& other) noexcept {
  if (this != &other)
    reset(other.release());
  return *this;
}
int Fd::release() {
  int n = value_;
  value_ = -1;
  return n;
}
void Fd::reset(int value) {
  if (value_ >= 0)
    ::close(value_);
  value_ = value;
}
void runtime_directory(const std::string& path) {
  // 套接字父目录必须由当前用户独占，防止其他用户替换锁文件或套接字路径。
  // The socket parent directory must be private to the current user so another user cannot replace the lock or socket path.
  auto dir = std::filesystem::path(path).parent_path();
  if (dir.empty() || !dir.is_absolute())
    throw Error(failure(ipc::INVALID_ARGUMENT, "UDS path must be absolute"));
  if (::mkdir(dir.c_str(), 0700) < 0 && errno != EEXIST)
    io_error("mkdir");
  struct stat s {};
  if (lstat(dir.c_str(), &s) < 0)
    io_error("lstat");
  if (!S_ISDIR(s.st_mode) || s.st_uid != geteuid() || (s.st_mode & 077) != 0)
    throw Error(failure(ipc::INVALID_ARGUMENT, "runtime directory must be owned by the current user with mode 0700"));
}
Fd instance_lock(const std::string& path) {
  runtime_directory(path);
  Fd lock(::open((path + ".lock").c_str(), O_RDWR | O_CREAT | O_CLOEXEC | O_NOFOLLOW, 0600));
  if (lock.get() < 0)
    io_error("open lock");
  if (flock(lock.get(), LOCK_EX | LOCK_NB) < 0) {
    if (errno == EWOULDBLOCK)
      throw Error(failure(ipc::BUSY, "hardwared instance already holds the lock"));
    io_error("flock");
  }
  return lock;
}
static sockaddr_un address(const std::string& path) {
  sockaddr_un addr{};
  addr.sun_family = AF_UNIX;
  if (path.size() >= sizeof(addr.sun_path))
    throw Error(failure(ipc::INVALID_ARGUMENT, "UDS path too long"));
  std::memcpy(addr.sun_path, path.c_str(), path.size() + 1);
  return addr;
}
Fd connect_socket(const std::string& path) {
  auto addr = address(path);
  Fd fd(socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0));
  if (fd.get() < 0)
    io_error("socket");
  if (connect(fd.get(), reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
    if (errno == ENOENT || errno == ECONNREFUSED)
      throw Error(failure(ipc::NOT_READY, "hardwared is not listening", "transport"));
    io_error("connect");
  }
  return fd;
}
std::string packet(const ipc::Envelope& message) {
  std::string body;
  message.SerializeToString(&body);
  if (body.empty() || body.size() > max_packet)
    throw Error(failure(ipc::INVALID_ARGUMENT, "invalid IPC message length"));
  uint32_t length = htonl(body.size());
  std::string out(reinterpret_cast<char*>(&length), 4);
  out += body;
  return out;
}
void Channel::queue(const ipc::Envelope& message, bool stream) {
  auto bytes = packet(message);
  // 仅替换尚未部分发送的最后一条状态流消息，绝不改写线上的帧前缀或普通响应。
  // Replace only the newest state stream message that has not been partially sent; never rewrite an on-wire prefix or ordinary response.
  if (stream && !output_.empty() && output_.back().stream && (output_.size() > 1 || offset_ == 0)) {
    queued_ -= output_.back().bytes.size();
    output_.pop_back();
  }
  if (queued_ + bytes.size() > max_packet * 2)
    throw Error(failure(ipc::BUSY, "IPC consumer backlog exceeded"));
  queued_ += bytes.size();
  output_.push_back({std::move(bytes), stream});
}
void Channel::flush() {
  size_t budget = max_packet;
  while (!output_.empty() && budget) {
    auto& front = output_.front().bytes;
    size_t length = std::min(front.size() - offset_, budget);
    ssize_t n = send(fd(), front.data() + offset_, length, MSG_NOSIGNAL);
    if (n < 0) {
      if (errno == EAGAIN || errno == EWOULDBLOCK)
        return;
      if (errno == EINTR)
        continue;
      io_error("send");
    }
    if (n == 0)
      throw Error(failure(ipc::IO_ERROR, "IPC connection closed"));
    offset_ += n;
    budget -= n;
    if (offset_ == front.size()) {
      queued_ -= front.size();
      output_.pop_front();
      offset_ = 0;
    }
  }
}
void Channel::receive(const std::function<void(const ipc::Envelope&)>& handle) {
  char data[8192];
  size_t budget = max_packet;
  while (budget) {
    ssize_t n = recv(fd(), data, std::min(sizeof(data), budget), 0);
    if (n < 0) {
      if (errno == EAGAIN || errno == EWOULDBLOCK)
        break;
      if (errno == EINTR)
        continue;
      io_error("recv");
    }
    if (n == 0)
      throw Error(failure(ipc::IO_ERROR, "IPC connection closed"));
    budget -= n;
    input_.append(data, n);
    // 长度前缀在分配或解析前验证，输入预算限制单次回调占用事件循环的时间。
    // Validate the length prefix before allocation or parsing; the input budget bounds one callback's event-loop occupancy.
    while (input_.size() >= 4) {
      uint32_t size;
      std::memcpy(&size, input_.data(), 4);
      size = ntohl(size);
      if (!size || size > max_packet)
        throw Error(failure(ipc::INVALID_ARGUMENT, "IPC length prefix out of range"));
      if (input_.size() < size + 4)
        break;
      ipc::Envelope message;
      if (!message.ParseFromArray(input_.data() + 4, size))
        throw Error(failure(ipc::INVALID_ARGUMENT, "failed to parse Protobuf message"));
      input_.erase(0, size + 4);
      handle(message);
    }
  }
}
}
}
