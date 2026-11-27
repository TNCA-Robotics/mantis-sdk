/**
 * @file protocol.hpp
 * @brief 声明 Mantis json-v1 固件协议的有界解析与编码接口。
 * @details 本模块校验固件身份、响应结构、数值范围、关节顺序和消息大小，并在 json-v1 与 IPC Protobuf 类型之间转换；关节位置按 J1~J4 排列并使用 rad。
 *
 * @brief Declares bounded parsing and encoding interfaces for the Mantis json-v1 firmware protocol.
 * @details This module validates firmware identity, response structure, numeric ranges, joint order, and message size while converting between json-v1 and IPC Protobuf types. Joint positions are ordered J1 through J4 in rad.
 */

#pragma once
#include <mantis/hardware.pb.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <string_view>

namespace mantis {

/// IPC Protobuf 类型所在的命名空间别名。<br> Namespace alias containing the IPC Protobuf types.
namespace ipc = ::mantis::wire::v1;

namespace protocol {

/// 固件 JSON 值类型。<br> Firmware JSON value type.
using Json = nlohmann::json;

/// 单条 json-v1 命令的最大编码字节数，不含结尾 LF。<br> Maximum encoded byte count of one json-v1 command, excluding the trailing LF.
constexpr std::size_t command_limit = 768;

/// 单条固件响应行的最大接收字节数，不含结尾 LF。<br> Maximum received byte count of one firmware response line, excluding the trailing LF.
constexpr std::size_t response_limit = 4096;

/**
 * @struct FastState
 * @brief T1051 快速状态快照的严格解析结果。
 * @details 有效快照包含按 J1~J4 排列的逻辑关节位置；number 为固件样本序号，age_ms 为样本年龄，online_mask 的低五位对应舵机 11~15。
 *
 * @brief Strictly parsed result of a T1051 fast-state snapshot.
 * @details A valid snapshot contains logical joint positions ordered J1 through J4. number is the firmware sample sequence, age_ms is sample age, and the low five bits of online_mask correspond to servos 11 through 15.
 */
struct FastState {
  uint32_t number{};       ///< 固件样本序号；有效快照中非零。<br> Firmware sample sequence; nonzero in a valid snapshot.
  uint32_t age_ms{};       ///< 固件报告的样本年龄，单位为 ms。<br> Firmware-reported sample age in ms.
  uint32_t online_mask{};  ///< 舵机在线位掩码，低五位依次对应 ID 11~15。<br> Servo-online bit mask whose low five bits correspond to IDs 11 through 15.
  uint32_t grip{};         ///< 固件报告的夹爪状态值，范围为 0~2。<br> Firmware-reported gripper state in the range 0 through 2.
  bool valid{};            ///< position、在线掩码、年龄和肩关节误差是否构成一致的有效快照。<br> Whether position, the online mask, age, and shoulder error form a consistent valid snapshot.
  std::array<double, 4> position{};       ///< J1~J4 逻辑关节位置，单位为 rad；valid 为 false 时保持零初始化。<br> Logical J1-through-J4 positions in rad; remains zero-initialized when valid is false.
  std::optional<int32_t> shoulder_error;  ///< 肩关节冗余位置误差，单位为舵机 tick；null 表示固件未知。<br> Redundant shoulder-position error in servo ticks; null means unknown to firmware.
};

/**
 * @class LineReader
 * @brief 有界的 LF 分隔固件响应接收器。
 * @details 控制字符非法或超过 response_limit 的行会进入丢弃状态直到下一个 LF；CRLF 与 LF 均可结束一行，空行不返回。
 * @note 对象维护增量缓冲区且不提供内部同步，同一实例只能由一个接收线程访问。
 *
 * @brief Bounded LF-delimited firmware-response receiver.
 * @details A line containing a disallowed control byte or exceeding response_limit enters discard mode until the next LF. Both CRLF and LF terminate a line, and empty lines are not returned.
 * @note The object owns incremental buffer state and provides no internal synchronization; one instance must be accessed by only one receive thread.
 */
class LineReader {
 public:
  /**
   * @brief 向接收器追加一个字节。
   * @param byte 串口接收的下一个原始字节。
   * @return 到达 LF 且当前行有效、非空时返回不含 CR/LF 的完整行，否则返回 std::nullopt。
   *
   * @brief Append one byte to the receiver.
   * @param byte Next raw byte received from the serial port.
   * @return Complete line without CR/LF when an LF terminates a valid nonempty line; otherwise std::nullopt.
   */
  std::optional<std::string> push(char byte);

  /**
   * @brief 读取已完成丢弃的非法或超长行数量。
   * @return 自构造以来在 LF 处确认丢弃的累计行数。
   *
   * @brief Read the number of completed invalid or oversized lines discarded.
   * @return Cumulative number of discarded lines confirmed at LF since construction.
   */
  uint64_t dropped() const {
    return dropped_;
  }

  /**
   * @brief 清空当前未完成行和丢弃状态。
   * @details 累计 dropped() 计数保持不变。
   *
   * @brief Clear the current partial line and discard state.
   * @details The cumulative dropped() count is preserved.
   */
  void reset();

 private:
  std::string data_;       ///< 当前未完成行的有效字节。<br> Valid bytes in the current partial line.
  bool dropping_ = false;  ///< 是否丢弃当前行直到 LF。<br> Whether the current line is being discarded through LF.
  uint64_t dropped_ = 0;   ///< 已完成丢弃的累计行数。<br> Cumulative count of completed discarded lines.
};

/**
 * @brief 将单个有界 JSON 对象解析为 Json。
 * @param text 不超过 response_limit 字节的 UTF-8 JSON 文本。
 * @return 顶层 JSON 对象。
 * @throws std::invalid_argument 文本过长、顶层不是对象或嵌套深度超过 6 时抛出。
 * @throws nlohmann::json::exception JSON 语法或值转换无效时抛出。
 *
 * @brief Parse one bounded JSON object into Json.
 * @param text UTF-8 JSON text no longer than response_limit bytes.
 * @return Top-level JSON object.
 * @throws std::invalid_argument Thrown when text is too long, the top level is not an object, or nesting depth exceeds 6.
 * @throws nlohmann::json::exception Thrown for invalid JSON syntax or value conversion.
 */
Json parse(std::string_view text);

/**
 * @brief 严格解析成功的 T606 设备信息响应。
 * @param json 顶层 T606、ok=true、code=OK 的 JSON 对象。
 * @return 包含固件身份、能力、限位和原始 JSON 的 DeviceInfo。
 * @throws std::invalid_argument 缺少字段、类型/范围/数组长度错误或响应头不匹配时抛出。
 *
 * @brief Strictly parse a successful T606 device-information response.
 * @param json Top-level T606 JSON object with ok=true and code=OK.
 * @return DeviceInfo containing firmware identity, capabilities, limits, and raw JSON.
 * @throws std::invalid_argument Thrown for missing fields, invalid types/ranges/array lengths, or a mismatched response header.
 */
ipc::DeviceInfo device_info(const Json& json);

/**
 * @brief 严格解析成功的 T1041 完整诊断响应。
 * @param json 顶层 T1041、ok=true、code=OK 的 JSON 对象。
 * @param receive_mono_ns 接收该响应时的单调时钟时间，单位为 ns。
 * @return 转换为 SI 单位并保留原始 JSON 的 Diagnostic。
 * @throws std::invalid_argument 身份、字段、舵机顺序、类型或范围不符合协议时抛出。
 *
 * @brief Strictly parse a successful T1041 full-diagnostic response.
 * @param json Top-level T1041 JSON object with ok=true and code=OK.
 * @param receive_mono_ns Monotonic-clock time when the response was received, in ns.
 * @return Diagnostic converted to SI units and retaining the raw JSON.
 * @throws std::invalid_argument Thrown when identity, fields, servo order, types, or ranges violate the protocol.
 */
ipc::Diagnostic diagnostic(const Json& json, uint64_t receive_mono_ns);

/**
 * @brief 严格解析固定格式的 T1051 快速状态响应。
 * @param json 具有 8 个字段且编码后不超过 128 字节的 T1051 对象。
 * @return 经过内部一致性校验的 FastState。
 * @throws std::invalid_argument 格式、字段范围、关节数组或有效性组合不符合协议时抛出。
 *
 * @brief Strictly parse the fixed-format T1051 fast-state response.
 * @param json T1051 object with eight fields and an encoded size no greater than 128 bytes.
 * @return FastState after internal consistency validation.
 * @throws std::invalid_argument Thrown when format, field ranges, the joint array, or validity combinations violate the protocol.
 */
FastState fast_state(const Json& json);

/**
 * @brief 将通用固件响应映射为稳定 IPC 结果码。
 * @param json 包含一致的 ok 与 code 字段以及可选 T 字段的响应对象。
 * @return 成功时 code=OK；失败时包含映射后的 Code、固件 code、命令号和原始 JSON。
 * @throws std::invalid_argument 必填字段缺失、类型无效或 ok/code 相互矛盾时抛出。
 *
 * @brief Map a generic firmware response to stable IPC result codes.
 * @param json Response object containing consistent ok and code fields and an optional T field.
 * @return code=OK on success; on failure contains the mapped Code, firmware code, command number, and raw JSON.
 * @throws std::invalid_argument Thrown when required fields are missing, types are invalid, or ok and code contradict each other.
 */
ipc::Result result(const Json& json);

/**
 * @brief 检查设备信息是否满足本 SDK 的 json-v1 契约。
 * @param info 已严格解析的 DeviceInfo。
 * @return 兼容时返回默认 OK Result，否则返回来源为 protocol 的 INCOMPATIBLE 结果。
 * @note 校验产品、固件协议、映射、波特率、帧上限、原生参数上限及必需能力，不执行 I/O。
 *
 * @brief Check whether device information satisfies this SDK's json-v1 contract.
 * @param info Strictly parsed DeviceInfo.
 * @return Default OK Result when compatible; otherwise an INCOMPATIBLE result whose source is protocol.
 * @note Validates product, firmware protocol, mapping, baud rate, frame limit, native-parameter limits, and required capabilities without performing I/O.
 */
ipc::Result compatible(const ipc::DeviceInfo& info);

/**
 * @brief 编码一条有界 json-v1 命令。
 * @param json 顶层对象，必须含范围为 0~2000 的整数 T 字段。
 * @return 紧凑 JSON 后附一个 LF 的串口命令。
 * @throws std::invalid_argument 编码超过 command_limit、结构无效或 T 字段不合法时抛出。
 *
 * @brief Encode one bounded json-v1 command.
 * @param json Top-level object containing an integer T field in the range 0 through 2000.
 * @return Compact JSON followed by one LF for serial transmission.
 * @throws std::invalid_argument Thrown when encoding exceeds command_limit, structure is invalid, or T is invalid.
 */
std::string encode(const Json& json);

/**
 * @brief 编码 T102 J1~J4 关节目标命令。
 * @param info 提供四个逻辑关节限位及原生速度/加速度上限的设备信息。
 * @param q 按 J1~J4 排列的有限关节目标，单位为 rad。
 * @param speed 舵机原生速度参数，0 保留固件原生语义。
 * @param acceleration 舵机原生加速度参数。
 * @return 可直接发送的 LF 结尾 T102 JSON 行。
 * @throws std::invalid_argument 目标、原生参数或编码大小超出设备/协议限制时抛出。
 *
 * @brief Encode a T102 J1-through-J4 joint-target command.
 * @param info Device information supplying four logical joint limits and native speed/acceleration maxima.
 * @param q Finite joint targets ordered J1 through J4 in rad.
 * @param speed Native servo speed parameter; zero preserves firmware-native semantics.
 * @param acceleration Native servo acceleration parameter.
 * @return LF-terminated T102 JSON line ready for transmission.
 * @throws std::invalid_argument Thrown when targets, native parameters, or encoded size exceed device or protocol limits.
 */
std::string targets(const ipc::DeviceInfo& info, const std::array<double, 4>& q, uint32_t speed, uint32_t acceleration);

/**
 * @brief 检查 J1~J4 目标是否为有限值且位于当前固件限位内。
 * @param info 必须恰好包含四个 joint_limits 的设备信息。
 * @param q 按 J1~J4 排列的关节目标，单位为 rad。
 * @return 四个限位存在且所有目标均为有限限位内数值时返回 true。
 *
 * @brief Check whether J1-through-J4 targets are finite and within current firmware limits.
 * @param info Device information that must contain exactly four joint_limits entries.
 * @param q Joint targets ordered J1 through J4 in rad.
 * @return true when four limits exist and every target is finite and within its corresponding limits.
 */
bool valid_targets(const ipc::DeviceInfo& info, const std::array<double, 4>& q);

}
}
