/**
 * @file device.hpp
 * @brief 声明 Mantis 硬件守护进程的线程安全 C++ 客户端接口。
 * @details Device 管理单个 Unix 域套接字连接、状态推送缓存、独占控制会话与单槽关节目标提交；所有时间戳均以纳秒表示，关节位置按 J1~J4 排列并使用 rad。
 *
 * @brief Declares the thread-safe C++ client interface for the Mantis hardware daemon.
 * @details Device manages one Unix-domain-socket connection, the pushed-state cache, an exclusive control session, and single-slot joint-target submission. All timestamps are expressed in nanoseconds, and joint positions are ordered J1 through J4 in rad.
 */

#pragma once
#include <mantis/hardware.pb.h>

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace mantis {

/// IPC Protobuf 类型所在的命名空间别名。<br> Namespace alias containing the IPC Protobuf types.
namespace ipc = ::mantis::wire::v1;

/**
 * @brief 读取单调时钟。
 * @details 返回 CLOCK_MONOTONIC 时间，适用于截止时间、会话 TTL 和持续时间计算，不受系统时间调整影响。
 * @return 单调时钟时间，单位为 ns。
 *
 * @brief Read the monotonic clock.
 * @details Returns CLOCK_MONOTONIC time for deadlines, session TTLs, and duration calculations; it is unaffected by wall-clock adjustments.
 * @return Monotonic-clock time in ns.
 */
uint64_t monotonic_ns();

/**
 * @brief 读取系统实时时钟。
 * @details 返回 CLOCK_REALTIME 时间，仅用于需要与系统日历时间关联的观测时间戳。
 * @return 系统实时时钟时间，单位为 ns。
 *
 * @brief Read the system real-time clock.
 * @details Returns CLOCK_REALTIME time for observations that must be correlated with the system wall clock.
 * @return System real-time clock time in ns.
 */
uint64_t system_ns();

/**
 * @class Error
 * @brief 携带结构化 IPC 结果的 SDK 异常。
 * @details what() 返回 Result::message()，result() 保留错误码、来源、固件错误和运行保护上下文，供调用方进行稳定的程序化判断。
 *
 * @brief SDK exception carrying a structured IPC result.
 * @details what() returns Result::message(), while result() preserves the code, source, firmware error, and runtime-protection context for stable programmatic handling.
 */
class Error : public std::runtime_error {
 public:
  /**
   * @brief 从失败的 IPC 结果构造异常。
   * @param result 要保留的结构化失败结果。
   *
   * @brief Construct an exception from a failed IPC result.
   * @param result Structured failure result to preserve.
   */
  explicit Error(ipc::Result result);

  /**
   * @brief 读取结构化失败结果。
   * @return 与异常生命周期相同的只读 Result 引用。
   *
   * @brief Read the structured failure result.
   * @return Read-only Result reference with the same lifetime as the exception.
   */
  const ipc::Result& result() const {
    return result_;
  }

 private:
  ipc::Result result_;  ///< 完整的 IPC 失败详情。<br> Complete IPC failure details.
};

/// Device::open() 在守护进程不可用时采用的连接策略。<br> Connection policy used by Device::open() when the daemon is unavailable.
enum class OpenPolicy {
  ConnectOnly,     ///< 只连接现有 hardwared，未监听时返回错误。<br> Connect only to an existing hardwared and fail when it is not listening.
  StartIfMissing,  ///< 通过实例锁协调并按需启动 hardwared 子进程。<br> Coordinate through the instance lock and start a hardwared child process when needed.
};

/**
 * @struct OpenOptions
 * @brief Device 连接、按需启动和状态订阅选项。
 * @details 默认连接本机 hardwared，RPC 超时为 3000 ms，状态推送请求频率为 100 Hz；超时只结束客户端等待，调用方应通过 state() 核实结果不确定的操作。
 *
 * @brief Device connection, on-demand startup, and state-subscription options.
 * @details By default the client connects to the local hardwared, waits 3000 ms for RPCs, and requests state pushes at 100 Hz. A timeout only ends the client wait; callers should verify operations with uncertain outcomes through state().
 */
struct OpenOptions {
  std::string socket_path = "/run/tnca-mantis/hardware.sock";  ///< hardwared Unix 域套接字的绝对路径。<br> Absolute path of the hardwared Unix-domain socket.
  OpenPolicy policy = OpenPolicy::ConnectOnly;                 ///< 守护进程缺失时的处理策略。<br> Policy applied when the daemon is unavailable.
  std::string hardwared = "mantis-hardwared";                 ///< StartIfMissing 使用的可执行文件名或路径。<br> Executable name or path used by StartIfMissing.
  std::vector<std::string> hardwared_arguments;                ///< 启动 hardwared 时附加在自动生成参数之前的参数。<br> Arguments passed to hardwared before the automatically generated arguments.
  std::chrono::milliseconds timeout{3000};                     ///< 连接、启动和 RPC 响应超时，单位为 ms。<br> Connection, startup, and RPC response timeout in ms.
  uint32_t state_rate = 100;                                   ///< 请求的状态推送频率，单位为 Hz，服务端允许 0~100。<br> Requested state-push rate in Hz; the server accepts 0 through 100.
};

/**
 * @class Device
 * @brief Mantis hardwared 的独占连接与控制会话客户端。
 * @details 每个对象拥有一个 IPC 连接和后台收发线程。普通 RPC、缓存读取与目标提交可由不同线程并发调用；对象可移动但不可复制。运动会话独占且绑定当前连接，连接恢复后调用方必须重新 acquire()。
 * @note write() 使用单槽覆盖语义：已有一个目标在途时，尚未发送的旧目标会被最新目标替换；返回值表示主机接受序号，串口发送进度与拒绝结果应通过 state() 和 last_write_result() 读取。
 * @note acquire() 的 TTL 不会自动续约；调用方必须在到期前显式调用 keep_alive()。所有控制命令使用严格递增序号。
 *
 * @brief Exclusive-connection and control-session client for Mantis hardwared.
 * @details Each object owns one IPC connection and a background I/O thread. Ordinary RPCs, cached reads, and target submissions may be called concurrently from different threads. The object is movable but not copyable. Motion sessions are exclusive and bound to the current connection; callers must acquire a new session after reconnection.
 * @note write() uses single-slot overwrite semantics: while one target is in flight, the newest submission replaces any older unsent target. The return value is the host-accepted sequence; inspect state() and last_write_result() for serial-send progress and rejection results.
 * @note acquire() TTLs are not renewed automatically; callers must explicitly invoke keep_alive() before expiry. Every control command uses a strictly increasing sequence number.
 */
class Device {
 public:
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
  static Device open(const OpenOptions& options = {});

  /**
   * @brief 释放控制会话并关闭连接。
   * @details 析构过程会尽力 release()；若本对象启动了 hardwared 子进程，还会终止并回收该子进程。析构函数不传播异常。
   *
   * @brief Release the control session and close the connection.
   * @details Destruction makes a best-effort release() call and terminates and reaps a hardwared child started by this object. The destructor does not propagate exceptions.
   */
  ~Device();

  /// 移动构造并转移连接、后台线程和会话所有权。<br> Move-construct and transfer ownership of the connection, background thread, and session.
  Device(Device&&) noexcept;

  /// 移动赋值；当前对象先尽力释放已有会话，再接管另一对象的资源。<br> Move-assign; the current object first makes a best-effort release of its existing session, then takes ownership of the other object's resources.
  Device& operator=(Device&&) noexcept;

  Device(const Device&) = delete;             ///< Device 独占连接，禁止复制构造。<br> Device exclusively owns its connection and cannot be copy-constructed.
  Device& operator=(const Device&) = delete;  ///< Device 独占连接，禁止复制赋值。<br> Device exclusively owns its connection and cannot be copy-assigned.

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
  ipc::Response call(const ipc::Request& request);

  /**
   * @brief 查询当前固件、协议、能力与关节限位。
   * @return hardwared 最近确认的 DeviceInfo。
   * @throws mantis::Error IPC 或设备信息查询失败时抛出。
   *
   * @brief Query current firmware, protocol, capabilities, and joint limits.
   * @return DeviceInfo most recently confirmed by hardwared.
   * @throws mantis::Error Thrown when IPC or the device-information query fails.
   */
  ipc::DeviceInfo info();

  /**
   * @brief 查询期望硬件配置及其与活动设备的匹配状态。
   * @return 当前 ConfigurationState。
   * @throws mantis::Error IPC 或配置查询失败时抛出。
   *
   * @brief Query the expected hardware configuration and whether it matches the active device.
   * @return Current ConfigurationState.
   * @throws mantis::Error Thrown when IPC or the configuration query fails.
   */
  ipc::ConfigurationState configuration();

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
  ipc::State state() const;

  /**
   * @brief 获取独占写控制会话。
   * @param client 非空客户端标识，最长 128 字节。
   * @param mode TRAJECTORY、SERVO 或 MAINTENANCE。
   * @param ttl_ms 会话 TTL，范围为 100~5000 ms，且不会自动续约。
   * @return 非零会话标识。
   * @throws mantis::Error 设备未就绪、已有会话、参数非法或 IPC 失败时抛出。
   *
   * @brief Acquire the exclusive write-control session.
   * @param client Non-empty client identifier of at most 128 bytes.
   * @param mode TRAJECTORY, SERVO, or MAINTENANCE.
   * @param ttl_ms Session TTL from 100 through 5000 ms; it is not renewed automatically.
   * @return Nonzero session identifier.
   * @throws mantis::Error Thrown when the device is not ready, a session already exists, arguments are invalid, or IPC fails.
   */
  uint64_t acquire(const std::string& client, ipc::ControlMode mode, uint32_t ttl_ms = 500);

  /**
   * @brief 将当前会话到期时间延后一个原始 TTL。
   * @details 续约从 hardwared 接收本命令的时刻计算，不修改 TTL 数值。
   * @throws mantis::Error 当前无有效会话、会话已过期或 IPC 失败时抛出。
   *
   * @brief Extend the current session expiry by its original TTL.
   * @details Renewal is measured from when hardwared receives this command and does not change the TTL value.
   * @throws mantis::Error Thrown when no valid session exists, the session has expired, or IPC fails.
   */
  void keep_alive();

  /**
   * @brief 请求安全停止并等待 HOLD 确认。
   * @details 清除待发目标；hardwared 仅在反馈新鲜且机械臂稳定停止后完成响应，会话仍保持有效。
   * @throws mantis::Error 会话无效、停止确认超时或 IPC 失败时抛出。
   *
   * @brief Request a safe stop and wait for HOLD confirmation.
   * @details Clears pending targets. hardwared completes the response only after feedback is fresh and the arm is stably stationary; the session remains active.
   * @throws mantis::Error Thrown when the session is invalid, stop confirmation times out, or IPC fails.
   */
  void hold();

  /**
   * @brief 安全停止并释放当前控制会话。
   * @details 没有活动会话时直接返回；运动会话通常在 HOLD 确认后释放。
   * @throws mantis::Error 停止或会话释放失败时抛出；本地会话标识仍会失效。
   *
   * @brief Safely stop and release the current control session.
   * @details Returns immediately when no session is active; motion sessions are normally released after HOLD confirmation.
   * @throws mantis::Error Thrown when stopping or releasing the session fails; the local session identifier is still invalidated.
   */
  void release();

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
  void set_mode(ipc::ControlMode expected, ipc::ControlMode target);

  /**
   * @brief 启用或释放四个执行器的力矩。
   * @param enable true 表示以 HOLD_ACTUAL 策略使能，false 表示以 RELEASE 策略释放。
   * @throws mantis::Error 设备不安全、未先进入 HOLD、会话无效或固件命令失败时抛出。
   *
   * @brief Enable or release torque on all four actuators.
   * @param enable true enables with HOLD_ACTUAL policy; false disables with RELEASE policy.
   * @throws mantis::Error Thrown when the device is unsafe, HOLD was not requested first, the session is invalid, or the firmware command fails.
   */
  void set_torque(bool enable);

  /**
   * @brief 在故障条件消失后请求恢复。
   * @param nonce 从最新 State::fault_nonce 原样取得的故障代次标识。
   * @throws mantis::Error nonce 已变化、设备未稳定、保护条件仍存在、会话无效或固件恢复失败时抛出。
   *
   * @brief Request recovery after the fault condition has cleared.
   * @param nonce Fault-generation identifier copied unchanged from the latest State::fault_nonce.
   * @throws mantis::Error Thrown when the nonce changed, the device is not stationary, a protection condition remains, the session is invalid, or firmware recovery fails.
   */
  void reset_fault(uint64_t nonce);

  /**
   * @brief 设置固件夹爪配置档。
   * @param profile GRIPPER_A_V1 或 LEGACY_GRIPPER_V1。
   * @throws mantis::Error 当前不是维护会话、配置档非法、设备忙或固件命令失败时抛出。
   *
   * @brief Set the firmware gripper profile.
   * @param profile GRIPPER_A_V1 or LEGACY_GRIPPER_V1.
   * @throws mantis::Error Thrown when the current session is not a maintenance session, the profile is invalid, the device is busy, or the firmware command fails.
   */
  void set_gripper_profile(const std::string& profile);

  /**
   * @brief 执行允许列表中的低频固件维护命令。
   * @param firmware_json 单个 json-v1 命令对象；运动、T608 和会话管理命令不允许通过此入口执行。
   * @return 固件响应的原始 JSON 文本。
   * @throws mantis::Error 当前不是维护会话、命令不允许、JSON 非法或固件事务失败时抛出。
   *
   * @brief Execute an allow-listed low-rate firmware maintenance command.
   * @param firmware_json One json-v1 command object; motion, T608, and session-management commands are not accepted by this endpoint.
   * @return Raw JSON text of the firmware response.
   * @throws mantis::Error Thrown when the current session is not a maintenance session, the command is disallowed, JSON is invalid, or the firmware transaction fails.
   */
  std::string maintenance(const std::string& firmware_json);

  /**
   * @brief 向单槽提交最新的 J1~J4 关节目标。
   * @param q 按 J1、J2、J3、J4 排列的逻辑关节位置，单位为 rad。
   * @param deadline_mono_ns 基于 monotonic_ns() 的绝对截止时间，单位为 ns，必须位于当前会话 TTL 内。
   * @param speed_native 舵机原生速度参数，0 使用固件原生语义，上限来自 DeviceInfo::speed_max。
   * @param acceleration_native 舵机原生加速度参数，上限来自 DeviceInfo::acc_max。
   * @return 主机接受的严格递增控制序号；该返回不表示目标已发送到串口或被固件接受。
   * @throws mantis::Error 当前无会话、连接关闭或 IPC 请求队列已满时抛出。
   * @note 此函数不等待响应；同一连接仅允许一个目标请求在途，未发送目标采用覆盖写入。
   *
   * @brief Submit the newest J1-through-J4 joint target to the single slot.
   * @param q Logical joint positions ordered J1, J2, J3, J4 in rad.
   * @param deadline_mono_ns Absolute deadline based on monotonic_ns(), in ns, which must fall within the current session TTL.
   * @param speed_native Native servo speed parameter; zero uses firmware-native semantics and the maximum comes from DeviceInfo::speed_max.
   * @param acceleration_native Native servo acceleration parameter whose maximum comes from DeviceInfo::acc_max.
   * @return Strictly increasing control sequence accepted by the host; this does not mean the target reached the serial port or was accepted by firmware.
   * @throws mantis::Error Thrown when no session is active, the connection is closed, or the IPC request queue is full.
   * @note This function does not wait for a response. Only one target request may be in flight per connection, and unsent targets use overwrite semantics.
   */
  uint64_t write(const std::array<double, 4>& q, uint64_t deadline_mono_ns,
                 uint32_t speed_native = 600, uint32_t acceleration_native = 20);

  /**
   * @brief 读取最近一个已响应 write() 请求的结果缓存。
   * @return Result 的线程安全副本；新会话和成功复位故障时会清空缓存。
   * @note 该结果只覆盖已收到 hardwared 响应的最近一次目标请求，目标执行进度以 state() 为准。
   *
   * @brief Read the cached result of the most recently answered write() request.
   * @return Thread-safe Result copy; a new session and successful fault reset clear the cache.
   * @note This result covers only the latest target request answered by hardwared; use state() for target-execution progress.
   */
  ipc::Result last_write_result() const;

 private:
  struct Impl;
  explicit Device(std::unique_ptr<Impl> impl);
  std::unique_ptr<Impl> impl_;
};
}
