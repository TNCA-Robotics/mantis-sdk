/**
 * @file device.cpp
 * @brief 实现 Device 的并发 RPC、状态缓存、会话控制与按需守护进程生命周期。
 * @details 单个后台线程拥有 IPC 收发顺序；调用线程通过有界队列和 promise 等待响应，关节目标在普通 RPC 顺序之外采用单槽覆盖策略。
 *
 * @brief Implements Device concurrency, RPCs, state caching, session control, and on-demand daemon lifecycle.
 * @details One background thread owns IPC send/receive ordering. Calling threads use a bounded queue and promises for responses, while joint targets use single-slot overwrite semantics alongside ordered ordinary RPCs.
 */

#include <poll.h>
#include <spawn.h>
#include <sys/eventfd.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <condition_variable>
#include <deque>
#include <future>
#include <mantis/device.hpp>
#include <map>
#include <mutex>
#include <thread>

#include "transport.hpp"
extern char** environ;

namespace mantis {
using namespace detail;
struct Device::Impl {
  // Pending 同时表示尚未排入 Channel 的请求和已发送待响应请求；sent_at 只在进入 waiting 时设置。
  // Pending represents both requests not yet queued to Channel and sent requests awaiting responses; sent_at is set only when entering waiting.
  struct Pending {
    ipc::Request request;
    uint64_t id;
    std::shared_ptr<std::promise<ipc::Response>> promise;
    bool write;
    uint64_t sent_at = 0;
  };
  OpenOptions options;
  Channel channel;
  Fd wake{eventfd(0, EFD_CLOEXEC | EFD_NONBLOCK)};
  mutable std::mutex mutex;
  std::deque<Pending> queue;
  std::map<uint64_t, Pending> waiting;
  std::thread worker;
  bool stop = false, failed = false;
  ipc::State latest;
  ipc::Result write_result;
  uint64_t request_id = 0, session = 0, sequence = 0;
  ipc::ControlMode mode = ipc::MODE_UNSPECIFIED;
  pid_t child = 0;
  Impl(OpenOptions o, Fd fd) : options(std::move(o)), channel(std::move(fd)) {
    if (wake.get() < 0)
      throw Error(failure(ipc::IO_ERROR, "failed to create eventfd"));
    worker = std::thread([this] { run(); });
  }
  ~Impl() {
    {
      std::lock_guard<std::mutex> guard(mutex);
      stop = true;
    }
    notify();
    if (worker.joinable())
      worker.join();
    if (child > 0) {
      // 仅回收本对象启动的子进程，始终使用 waitpid 防止 PID 复用误杀。
      // Reap only the child started by this object and always use waitpid to avoid signaling a reused PID.
      if (waitpid(child, nullptr, WNOHANG) == 0) {
        kill(child, SIGTERM);
        auto until = monotonic_ns() + 2000000000ULL;
        while (waitpid(child, nullptr, WNOHANG) == 0 && monotonic_ns() < until)
          std::this_thread::sleep_for(std::chrono::milliseconds(10));
        if (waitpid(child, nullptr, WNOHANG) == 0) {
          kill(child, SIGKILL);
          waitpid(child, nullptr, 0);
        }
      }
    }
  }
  void notify() {
    uint64_t n = 1;
    const auto ignored = ::write(wake.get(), &n, sizeof(n));
    (void)ignored;
  }
  void control(ipc::SessionCommand* command) {
    if (!session)
      throw Error(failure(ipc::INVALID_SESSION, "no active write session", "client"));
    command->set_session(session);
    command->set_sequence(++sequence);
  }
  std::future<ipc::Response> enqueue(ipc::Request request, bool is_write) {
    if (failed || stop)
      throw Error(failure(ipc::IO_ERROR, "IPC connection closed", "client"));
    // 最新目标覆盖所有尚未发送的目标；普通 RPC 和在途目标保持原有顺序。
    // The newest target overwrites every unsent target, while ordinary RPCs and an in-flight target retain their ordering.
    if (is_write)
      for (auto it = queue.begin(); it != queue.end();) {
        if (it->write)
          it = queue.erase(it);
        else
          ++it;
      }
    if (queue.size() + waiting.size() >= 64)
      throw Error(failure(ipc::BUSY, "IPC request queue full", "client"));
    auto promise = std::make_shared<std::promise<ipc::Response>>();
    auto future = promise->get_future();
    queue.push_back({std::move(request), ++request_id, promise, is_write});
    notify();
    return future;
  }
  ipc::Response await(std::future<ipc::Response> future) {
    if (future.wait_for(options.timeout) != std::future_status::ready)
      throw Error(failure(ipc::TIMEOUT, "IPC response timed out; verify outcome via device state", "client"));
    auto response = future.get();
    if (response.result().code() != ipc::OK)
      throw Error(response.result());
    return response;
  }
  ipc::Response rpc(const ipc::Request& request) {
    std::future<ipc::Response> future;
    {
      std::lock_guard<std::mutex> lock(mutex);
      future = enqueue(request, false);
    }
    return await(std::move(future));
  }
  template <class Fill>
  ipc::Response controlled(Fill fill) {
    std::future<ipc::Response> future;
    {
      std::lock_guard<std::mutex> lock(mutex);
      ipc::Request request;
      fill(request);
      future = enqueue(std::move(request), false);
    }
    return await(std::move(future));
  }
  void run() {
    // 只有工作线程访问 Channel；共享队列、状态和会话元数据始终由 mutex 保护。
    // Only the worker thread accesses Channel; the shared queues, state, and session metadata are always protected by mutex.
    bool reconnecting = false;
    for (;;) {
      try {
        if (reconnecting) {
          auto fd = connect_socket(options.socket_path);
          std::lock_guard<std::mutex> lock(mutex);
          if (stop) return;
          channel = Channel(std::move(fd));
          failed = false;
          ipc::Request state, subscribe;
          state.mutable_get_state();
          subscribe.mutable_stream_state()->set_requested_rate(options.state_rate);
          enqueue(std::move(state), false);
          enqueue(std::move(subscribe), false);
        }
        for (;;) {
          {
            std::lock_guard<std::mutex> lock(mutex);
            if (stop)
              return;
            const auto now = monotonic_ns();
            if (std::any_of(waiting.begin(), waiting.end(), [&](const auto& entry) {
                  return now - entry.second.sent_at > uint64_t(options.timeout.count()) * 1000000;
                }))
              throw Error(failure(ipc::TIMEOUT, "IPC response lost; reconnecting", "client"));
            // 一个目标请求在途，其后提交保存在单槽中；普通 RPC 保持统一序号顺序。
            // Keep at most one target request in flight and one newest target in the slot; ordinary RPCs retain one sequence order.
            const bool write_inflight = std::any_of(waiting.begin(), waiting.end(),
                                                    [](const auto& p) { return p.second.write; });
            bool sent_write = write_inflight;
            while (!queue.empty()) {
              if (queue.front().write && sent_write)
                break;
              auto p = std::move(queue.front());
              queue.pop_front();
              ipc::Envelope message;
              message.set_schema_version(1);
              message.set_request_id(p.id);
              *message.mutable_request() = p.request;
              channel.queue(message);
              if (p.write)
                sent_write = true;
              p.sent_at = now;
              waiting.emplace(p.id, std::move(p));
            }
          }
          channel.flush();
          pollfd fds[] = {{channel.fd(), short(POLLIN | (channel.wants_write() ? POLLOUT : 0)), 0},
                          {wake.get(), POLLIN, 0}};
          int n = poll(fds, 2, 50);
          if (n < 0) {
            if (errno == EINTR)
              continue;
            throw Error(failure(ipc::IO_ERROR, "IPC poll failed"));
          }
          if (fds[1].revents & POLLIN) {
            uint64_t v;
            const auto ignored = ::read(wake.get(), &v, sizeof(v));
            (void)ignored;
          }
          if (fds[0].revents & (POLLERR | POLLHUP | POLLNVAL))
            throw Error(failure(ipc::IO_ERROR, "hardwared disconnected"));
          if (fds[0].revents & POLLIN)
            channel.receive([&](const ipc::Envelope& message) {
              if (message.schema_version() != 1)
                throw Error(failure(ipc::INCOMPATIBLE, "incompatible hardwared IPC version"));
              std::lock_guard<std::mutex> lock(mutex);
              if (message.has_state() && message.request_id() == 0) {
                latest = message.state();
                return;
              }
              auto it = waiting.find(message.request_id());
              if (!message.has_response() || it == waiting.end())
                throw Error(failure(ipc::INCOMPATIBLE, "mismatched hardwared response ID"));
              if (it->second.write)
                write_result = message.response().result();
              if (message.response().has_state())
                latest = message.response().state();
              it->second.promise->set_value(message.response());
              waiting.erase(it);
            });
        }
      } catch (...) {
        auto error = std::current_exception();
        std::lock_guard<std::mutex> lock(mutex);
        failed = true;
        session = 0;
        sequence = 0;
        latest.set_phase(ipc::DISCONNECTED);
        latest.set_valid(false);
        latest.set_fresh(false);
        latest.set_hold_confirmed(false);
        write_result = failure(ipc::IO_ERROR, "hardwared IPC connection lost", "client");
        for (auto& [id, p] : waiting)
          p.promise->set_exception(error);
        for (auto& p : queue)
          p.promise->set_exception(error);
        waiting.clear();
        queue.clear();
      }
      reconnecting = true;
      channel = Channel(Fd{});
      // 断开后丢弃旧请求，只重建观测连接；运动会话由调用方重新取得。
      // Discard old requests after disconnect and rebuild only the observation connection; callers must reacquire motion sessions.
      pollfd signal{wake.get(), POLLIN, 0};
      poll(&signal, 1, 250);
      if (signal.revents & POLLIN) {
        uint64_t value;
        const auto ignored = ::read(wake.get(), &value, sizeof(value));
        (void)ignored;
      }
      { std::lock_guard<std::mutex> lock(mutex); if (stop) return; }
    }
  }
};
Device::Device(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}

/**
 * @brief 打开 hardwared 连接并订阅状态。
 * @details 按 options.policy 连接现有实例或协调启动一个子进程，随后读取初始状态并设置推送频率。
 * @param options 套接字、启动策略、超时和状态频率选项。
 * @return 拥有活动 IPC 连接的 Device。
 * @throws mantis::Error 连接、启动、IPC 握手或状态订阅失败时抛出。
 *
 * @brief Open a hardwared connection and subscribe to state updates.
 * @details Connects to an existing instance or coordinates starting a child according to options.policy, then reads the initial state and configures the push rate.
 * @param options Socket, startup policy, timeout, and state-rate options.
 * @return Device owning an active IPC connection.
 * @throws mantis::Error Thrown when connection, startup, IPC handshake, or state subscription fails.
 */
Device Device::open(const OpenOptions& options) {
  Fd fd;
  pid_t child = 0;
  try {
    fd = connect_socket(options.socket_path);
  } catch (const Error& first) {
    if (options.policy != OpenPolicy::StartIfMissing || first.result().code() != ipc::NOT_READY)
      throw;
    // 实例锁把并发启动者串行化；锁持有者在派生子进程前再次尝试连接，避免重复守护进程。
    // The instance lock serializes concurrent starters; its owner retries connecting before spawning to avoid duplicate daemons.
    Fd lock;
    try {
      lock = instance_lock(options.socket_path);
    } catch (const Error& e) {
      if (e.result().code() != ipc::BUSY)
        throw;
    }
    if (lock.get() >= 0) {
      try {
        fd = connect_socket(options.socket_path);
      } catch (const Error& e) {
        if (e.result().code() != ipc::NOT_READY)
          throw;
      }
      if (fd.get() < 0) {
        std::vector<std::string> args{options.hardwared};
        args.insert(args.end(), options.hardwared_arguments.begin(),
                    options.hardwared_arguments.end());
        args.insert(args.end(), {"--socket", options.socket_path, "--lock-fd", "198",
                                 "--parent-pid", std::to_string(getpid())});
        std::vector<char*> raw;
        for (auto& a : args)
          raw.push_back(a.data());
        raw.push_back(nullptr);
        posix_spawn_file_actions_t actions;
        posix_spawn_file_actions_init(&actions);
        posix_spawn_file_actions_adddup2(&actions, lock.get(), 198);
        int rc =
            posix_spawnp(&child, options.hardwared.c_str(), &actions, nullptr, raw.data(), environ);
        posix_spawn_file_actions_destroy(&actions);
        if (rc)
          throw Error(
              failure(ipc::IO_ERROR, "failed to start hardwared: " + std::to_string(rc), "client"));
      }
    }
    lock.reset();
    auto until = monotonic_ns() + uint64_t(options.timeout.count()) * 1000000;
    while (fd.get() < 0 && monotonic_ns() < until) {
      if (child && waitpid(child, nullptr, WNOHANG) == child) {
        child = 0;
        throw Error(failure(ipc::IO_ERROR, "hardwared child process failed to start", "client"));
      }
      try {
        fd = connect_socket(options.socket_path);
      } catch (const Error& e) {
        if (e.result().code() != ipc::NOT_READY) {
          if (child) {
            kill(child, SIGTERM);
            waitpid(child, nullptr, 0);
          }
          throw;
        }
      }
      if (fd.get() < 0)
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    if (fd.get() < 0) {
      if (child) {
        kill(child, SIGTERM);
        waitpid(child, nullptr, 0);
      }
      throw Error(failure(ipc::TIMEOUT, "timed out waiting for hardwared IPC readiness", "client"));
    }
  }
  Device device(std::make_unique<Impl>(options, std::move(fd)));
  device.impl_->child = child;
  ipc::Request hello;
  hello.mutable_get_state();
  auto response = device.call(hello);
  {
    std::lock_guard<std::mutex> lock(device.impl_->mutex);
    device.impl_->latest = response.state();
  }
  ipc::Request subscribe;
  subscribe.mutable_stream_state()->set_requested_rate(options.state_rate);
  device.call(subscribe);
  return device;
}
/**
 * @brief 释放控制会话并关闭连接。
 * @details 析构过程会尽力 release()；若本对象启动了 hardwared 子进程，还会终止并回收该子进程。析构函数不传播异常。
 *
 * @brief Release the control session and close the connection.
 * @details Destruction makes a best-effort release() call and terminates and reaps a hardwared child started by this object. The destructor does not propagate exceptions.
 */
Device::~Device() {
  if (impl_) {
    try {
      release();
    } catch (...) {
    }
  }
}

/// 移动构造并转移连接、后台线程和会话所有权。<br> Move-construct and transfer ownership of the connection, background thread, and session.
Device::Device(Device&&) noexcept = default;

/// 移动赋值；当前对象先尽力释放已有会话，再接管另一对象的资源。<br> Move-assign; the current object first makes a best-effort release of its existing session, then takes ownership of the other object's resources.
Device& Device::operator=(Device&& other) noexcept {
  if (this != &other) {
    if (impl_) {
      try {
        release();
      } catch (...) {
      }
    }
    impl_ = std::move(other.impl_);
  }
  return *this;
}

/**
 * @brief 执行一个原始 IPC RPC。
 * @param request 包含且仅包含一个 operation 的请求。
 * @return 服务端成功响应。
 * @throws mantis::Error 队列已满、连接关闭、响应超时或服务端返回非 OK 结果时抛出。
 *
 * @brief Execute a raw IPC RPC.
 * @param request Request containing exactly one operation.
 * @return Successful server response.
 * @throws mantis::Error Thrown when the queue is full, the connection closes, the response times out, or the server returns a non-OK result.
 */
ipc::Response Device::call(const ipc::Request& request) {
  return impl_->rpc(request);
}

/**
 * @brief 查询当前固件、协议、能力与关节限位。
 * @return hardwared 最近确认的 DeviceInfo。
 * @throws mantis::Error IPC 或设备信息查询失败时抛出。
 *
 * @brief Query current firmware, protocol, capabilities, and joint limits.
 * @return DeviceInfo most recently confirmed by hardwared.
 * @throws mantis::Error Thrown when IPC or the device-information query fails.
 */
ipc::DeviceInfo Device::info() {
  ipc::Request q;
  q.mutable_get_device_info();
  return call(q).device_info();
}

/**
 * @brief 查询期望硬件配置及其与活动设备的匹配状态。
 * @return 当前 ConfigurationState。
 * @throws mantis::Error IPC 或配置查询失败时抛出。
 *
 * @brief Query the expected hardware configuration and whether it matches the active device.
 * @return Current ConfigurationState.
 * @throws mantis::Error Thrown when IPC or the configuration query fails.
 */
ipc::ConfigurationState Device::configuration() {
  ipc::Request q;
  q.mutable_get_configuration_state();
  return call(q).configuration();
}

/**
 * @brief 读取最近一次状态推送的本地缓存。
 * @details 本函数不发送 IPC 请求，并根据本机单调时钟再次收紧 fresh、diagnostics_fresh 和 hold_confirmed，防止推送停止后继续使用旧状态。
 * @return 状态缓存的线程安全副本。
 * @note 时间字段单位均为 ns；position 和 velocity 按 J1~J4 排列，单位分别为 rad 和 rad/s。
 *
 * @brief Read the local cache of the latest pushed state.
 * @details This function sends no IPC request and revalidates fresh, diagnostics_fresh, and hold_confirmed against the local monotonic clock so stopped pushes cannot leave stale state marked usable.
 * @return Thread-safe copy of the state cache.
 * @note Time fields are in ns; position and velocity are ordered J1 through J4 in rad and rad/s respectively.
 */
ipc::State Device::state() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  auto s = impl_->latest;
  auto now = monotonic_ns();
  // 消费端还要检查推送是否停止，避免 hardwared 或连接卡住时沿用 fresh 标志。
  // The consumer also checks for stopped pushes so a stalled hardwared or connection cannot leave fresh asserted.
  const auto push_timeout = std::max<uint64_t>(1000000000ULL,
      s.freshness_deadline_mono_ns() >= s.sample_mono_ns() ? s.freshness_deadline_mono_ns() - s.sample_mono_ns() : 0);
  if (now < s.published_mono_ns() || now - s.published_mono_ns() > push_timeout) {
    s.set_fresh(false);
    s.set_diagnostics_fresh(false);
    s.set_hold_confirmed(false);
  }
  if (now > s.freshness_deadline_mono_ns())
    s.set_fresh(false);
  if (now > s.diagnostic_deadline_mono_ns())
    s.set_diagnostics_fresh(false);
  return s;
}

/**
 * @brief 获取独占写控制会话。
 * @param client 非空客户端标识，最长 128 字节。
 * @param mode TRAJECTORY、SERVO 或 MAINTENANCE。
 * @param ttl 会话 TTL，范围为 100~5000 ms，且不会自动续约。
 * @return 非零会话标识。
 * @throws mantis::Error 设备未就绪、已有会话、参数非法或 IPC 失败时抛出。
 *
 * @brief Acquire the exclusive write-control session.
 * @param client Non-empty client identifier of at most 128 bytes.
 * @param mode TRAJECTORY, SERVO, or MAINTENANCE.
 * @param ttl Session TTL from 100 through 5000 ms; it is not renewed automatically.
 * @return Nonzero session identifier.
 * @throws mantis::Error Thrown when the device is not ready, a session already exists, arguments are invalid, or IPC fails.
 */
uint64_t Device::acquire(const std::string& client, ipc::ControlMode mode, uint32_t ttl) {
  ipc::Request q;
  auto* a = q.mutable_acquire_session();
  a->set_client(client);
  a->set_mode(mode);
  a->set_ttl_ms(ttl);
  auto r = call(q);
  std::lock_guard<std::mutex> lock(impl_->mutex);
  impl_->session = r.session();
  impl_->sequence = 0;
  impl_->mode = mode;
  impl_->write_result.Clear();
  return impl_->session;
}

/**
 * @brief 将当前会话到期时间延后一个原始 TTL。
 * @details 续约从 hardwared 接收本命令的时刻计算，不修改 TTL 数值。
 * @throws mantis::Error 当前无有效会话、会话已过期或 IPC 失败时抛出。
 *
 * @brief Extend the current session expiry by its original TTL.
 * @details Renewal is measured from when hardwared receives this command and does not change the TTL value.
 * @throws mantis::Error Thrown when no valid session exists, the session has expired, or IPC fails.
 */
void Device::keep_alive() {
  impl_->controlled([&](ipc::Request& q) { impl_->control(q.mutable_keep_alive()); });
}

/**
 * @brief 请求安全停止并等待 HOLD 确认。
 * @details 清除待发目标；hardwared 仅在反馈新鲜且机械臂稳定停止后完成响应，会话仍保持有效。
 * @throws mantis::Error 会话无效、停止确认超时或 IPC 失败时抛出。
 *
 * @brief Request a safe stop and wait for HOLD confirmation.
 * @details Clears pending targets. hardwared completes the response only after feedback is fresh and the arm is stably stationary; the session remains active.
 * @throws mantis::Error Thrown when the session is invalid, stop confirmation times out, or IPC fails.
 */
void Device::hold() {
  impl_->controlled([&](ipc::Request& q) { impl_->control(q.mutable_hold()); });
}

/**
 * @brief 安全停止并释放当前控制会话。
 * @details 没有活动会话时直接返回；运动会话通常在 HOLD 确认后释放。
 * @throws mantis::Error 停止或会话释放失败时抛出；本地会话标识仍会失效。
 *
 * @brief Safely stop and release the current control session.
 * @details Returns immediately when no session is active; motion sessions are normally released after HOLD confirmation.
 * @throws mantis::Error Thrown when stopping or releasing the session fails; the local session identifier is still invalidated.
 */
void Device::release() {
  {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (!impl_->session)
      return;
  }
  try {
    impl_->controlled([&](ipc::Request& q) { impl_->control(q.mutable_release_session()); });
  } catch (...) {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->session = 0;
    throw;
  }
  std::lock_guard<std::mutex> lock(impl_->mutex);
  impl_->session = 0;
}

/**
 * @brief 在 TRAJECTORY 与 SERVO 之间切换会话控制模式。
 * @param expected 调用方预期的当前模式，用于并发状态校验。
 * @param target 目标运动模式。
 * @throws mantis::Error 模式不匹配、设备状态不允许切换、会话无效或 IPC 失败时抛出。
 *
 * @brief Switch the session control mode between TRAJECTORY and SERVO.
 * @param expected Caller-expected current mode used for concurrent-state validation.
 * @param target Target motion mode.
 * @throws mantis::Error Thrown on a mode mismatch, an inadmissible device state, an invalid session, or IPC failure.
 */
void Device::set_mode(ipc::ControlMode expected, ipc::ControlMode target) {
  impl_->controlled([&](ipc::Request& q) {
    auto* c = q.mutable_set_control_mode();
    impl_->control(c->mutable_control());
    c->set_expected_mode(expected);
    c->set_target_mode(target);
  });
  std::lock_guard<std::mutex> lock(impl_->mutex);
  impl_->mode = target;
}

/**
 * @brief 启用或释放四个执行器的力矩。
 * @param enable true 表示以 HOLD_ACTUAL 策略使能，false 表示以 RELEASE 策略释放。
 * @throws mantis::Error 设备不安全、未先进入 HOLD、会话无效或固件命令失败时抛出。
 *
 * @brief Enable or release torque on all four actuators.
 * @param enable true enables with HOLD_ACTUAL policy; false disables with RELEASE policy.
 * @throws mantis::Error Thrown when the device is unsafe, HOLD was not requested first, the session is invalid, or the firmware command fails.
 */
void Device::set_torque(bool enable) {
  impl_->controlled([&](ipc::Request& q) {
    auto* c = q.mutable_set_torque();
    impl_->control(c->mutable_control());
    c->set_enable(enable);
    c->set_policy(enable ? ipc::HOLD_ACTUAL : ipc::RELEASE);
  });
}

/**
 * @brief 在故障条件消失后请求恢复。
 * @param nonce 从最新 State::fault_nonce 原样取得的故障代次标识。
 * @throws mantis::Error nonce 已变化、设备未稳定、保护条件仍存在、会话无效或固件恢复失败时抛出。
 *
 * @brief Request recovery after the fault condition has cleared.
 * @param nonce Fault-generation identifier copied unchanged from the latest State::fault_nonce.
 * @throws mantis::Error Thrown when the nonce changed, the device is not stationary, a protection condition remains, the session is invalid, or firmware recovery fails.
 */
void Device::reset_fault(uint64_t nonce) {
  impl_->controlled([&](ipc::Request& q) {
    auto* c = q.mutable_reset_fault();
    impl_->control(c->mutable_control());
    c->set_fault_nonce(nonce);
  });
  std::lock_guard<std::mutex> lock(impl_->mutex);
  impl_->write_result.Clear();
}

/**
 * @brief 设置固件夹爪配置档。
 * @param profile GRIPPER_A_V1 或 LEGACY_GRIPPER_V1。
 * @throws mantis::Error 当前不是维护会话、配置档非法、设备忙或固件命令失败时抛出。
 *
 * @brief Set the firmware gripper profile.
 * @param profile GRIPPER_A_V1 or LEGACY_GRIPPER_V1.
 * @throws mantis::Error Thrown when the current session is not a maintenance session, the profile is invalid, the device is busy, or the firmware command fails.
 */
void Device::set_gripper_profile(const std::string& profile) {
  impl_->controlled([&](ipc::Request& q) {
    auto* c = q.mutable_set_gripper_profile();
    impl_->control(c->mutable_control());
    c->set_profile(profile);
  });
}

/**
 * @brief 执行允许列表中的低频固件维护命令。
 * @param json 单个 json-v1 命令对象；运动、T608 和会话管理命令不允许通过此入口执行。
 * @return 固件响应的原始 JSON 文本。
 * @throws mantis::Error 当前不是维护会话、命令不允许、JSON 非法或固件事务失败时抛出。
 *
 * @brief Execute an allow-listed low-rate firmware maintenance command.
 * @param json One json-v1 command object; motion, T608, and session-management commands are not accepted by this endpoint.
 * @return Raw JSON text of the firmware response.
 * @throws mantis::Error Thrown when the current session is not a maintenance session, the command is disallowed, JSON is invalid, or the firmware transaction fails.
 */
std::string Device::maintenance(const std::string& json) {
  return impl_
      ->controlled([&](ipc::Request& q) {
        auto* c = q.mutable_maintenance();
        impl_->control(c->mutable_control());
        c->set_firmware_json(json);
      })
      .firmware_json();
}

/**
 * @brief 向单槽提交最新的 J1~J4 关节目标。
 * @param position 按 J1、J2、J3、J4 排列的逻辑关节位置，单位为 rad。
 * @param deadline 基于 monotonic_ns() 的绝对截止时间，单位为 ns，必须位于当前会话 TTL 内。
 * @param speed 舵机原生速度参数，0 使用固件原生语义，上限来自 DeviceInfo::speed_max。
 * @param acceleration 舵机原生加速度参数，上限来自 DeviceInfo::acc_max。
 * @return 主机接受的严格递增控制序号；该返回不表示目标已发送到串口或被固件接受。
 * @throws mantis::Error 当前无会话、连接关闭或 IPC 请求队列已满时抛出。
 * @note 此函数不等待响应；同一连接仅允许一个目标请求在途，未发送目标采用覆盖写入。
 *
 * @brief Submit the newest J1-through-J4 joint target to the single slot.
 * @param position Logical joint positions ordered J1, J2, J3, J4 in rad.
 * @param deadline Absolute deadline based on monotonic_ns(), in ns, which must fall within the current session TTL.
 * @param speed Native servo speed parameter; zero uses firmware-native semantics and the maximum comes from DeviceInfo::speed_max.
 * @param acceleration Native servo acceleration parameter whose maximum comes from DeviceInfo::acc_max.
 * @return Strictly increasing control sequence accepted by the host; this does not mean the target reached the serial port or was accepted by firmware.
 * @throws mantis::Error Thrown when no session is active, the connection is closed, or the IPC request queue is full.
 * @note This function does not wait for a response. Only one target request may be in flight per connection, and unsent targets use overwrite semantics.
 */
uint64_t Device::write(const std::array<double, 4>& position, uint64_t deadline, uint32_t speed,
                       uint32_t acceleration) {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  ipc::Request q;
  auto* c = q.mutable_write_joint_targets();
  impl_->control(c->mutable_control());
  c->set_mode(impl_->mode);
  c->set_deadline_mono_ns(deadline);
  for (double p : position)
    c->add_position(p);
  c->set_speed_native(speed);
  c->set_acceleration_native(acceleration);
  const auto seq = c->control().sequence();
  impl_->enqueue(std::move(q), true);
  return seq;
}

/**
 * @brief 读取最近一个已响应 write() 请求的结果缓存。
 * @return Result 的线程安全副本；新会话和成功复位故障时会清空缓存。
 * @note 该结果只覆盖已收到 hardwared 响应的最近一次目标请求，目标执行进度以 state() 为准。
 *
 * @brief Read the cached result of the most recently answered write() request.
 * @return Thread-safe Result copy; a new session and successful fault reset clear the cache.
 * @note This result covers only the latest target request answered by hardwared; use state() for target-execution progress.
 */
ipc::Result Device::last_write_result() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->write_result;
}
}
