/**
 * @file transport.hpp
 * @brief 声明 SDK 内部 Unix 域套接字、文件描述符所有权与有界 IPC 通道。
 * @details Channel 使用 4 字节网络序长度前缀传输 Envelope，并对输入、输出积压和可替换状态流实施固定上限。
 *
 * @brief Declares internal Unix-domain-socket, file-descriptor ownership, and bounded IPC channel primitives.
 * @details Channel transports Envelope messages with four-byte network-order length prefixes and applies fixed limits to input, output backlog, and replaceable state streams.
 */

#pragma once
#include <deque>
#include <functional>
#include <mantis/device.hpp>
#include <string>

namespace mantis::detail {
/// 单个 Protobuf IPC 载荷上限。<br> Maximum size of one Protobuf IPC payload.
constexpr size_t max_packet = 65536;

/// 构造 SDK 内部结构化失败结果。<br> Construct an SDK-internal structured failure result.
ipc::Result failure(ipc::Code code, const std::string& message,
                    const std::string& source = "hardwared");

/// 独占 Linux 文件描述符的可移动 RAII 包装器。<br> Movable RAII wrapper that exclusively owns a Linux file descriptor.
class Fd {
 public:
  explicit Fd(int value = -1) : value_(value) {}
  ~Fd();
  Fd(Fd&& other) noexcept;
  Fd& operator=(Fd&& other) noexcept;
  Fd(const Fd&) = delete;
  Fd& operator=(const Fd&) = delete;
  int get() const {
    return value_;
  }
  int release();
  void reset(int value = -1);

 private:
  int value_;
};
void runtime_directory(const std::string& socket_path);
Fd instance_lock(const std::string& socket_path);
Fd connect_socket(const std::string& path);
std::string packet(const ipc::Envelope& message);

/// 非阻塞、有界且支持状态流尾部合并的 IPC 通道。<br> Nonblocking bounded IPC channel with tail coalescing for state streams.
class Channel {
 public:
  explicit Channel(Fd fd) : fd_(std::move(fd)) {}
  int fd() const {
    return fd_.get();
  }
  bool wants_write() const {
    return !output_.empty();
  }
  void queue(const ipc::Envelope& message, bool stream = false);
  void flush();
  void receive(const std::function<void(const ipc::Envelope&)>& handle);

 private:
  Fd fd_;
  std::string input_;
  struct Output {
    std::string bytes;  ///< 含 4 字节长度前缀的完整帧。<br> Complete frame including its four-byte length prefix.
    bool stream;        ///< true 表示可被更新状态替换的流消息。<br> true for a stream message replaceable by a newer state.
  };
  std::deque<Output> output_;
  size_t offset_ = 0, queued_ = 0;
};
}
