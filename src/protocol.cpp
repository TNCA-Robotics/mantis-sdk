/**
 * @file protocol.cpp
 * @brief 实现有界 json-v1 编解码、设备兼容性检查和 SI 单位转换。
 * @details 所有固件输入先经过字段存在性、类型、有限性、范围、数组长度和身份校验，再提交给运行时状态机。
 *
 * @brief Implements bounded json-v1 encoding/decoding, device compatibility checks, and SI-unit conversion.
 * @details Every firmware input is validated for field presence, type, finiteness, range, array length, and identity before reaching the runtime state machine.
 */

#include <algorithm>
#include <cmath>
#include <limits>
#include <mantis/protocol.hpp>
#include <stdexcept>

namespace mantis::protocol {
namespace {
// 这些辅助函数集中执行严格读取，避免 nlohmann::json 的隐式数值转换进入安全判断。
// These helpers centralize strict reads so nlohmann::json implicit numeric conversions cannot enter safety decisions.
bool is_digits(std::string_view s) {
  return !s.empty() &&
         std::all_of(s.begin(), s.end(), [](char c) { return c >= '0' && c <= '9'; });
}
bool compatible_firmware(std::string_view version) {
  const auto core = version.substr(0, version.find_first_of("-+"));
  const auto first = core.find('.');
  if (first == std::string_view::npos || core.substr(0, first) != "1")
    return false;
  const auto rest = core.substr(first + 1);
  const auto second = rest.find('.');
  if (second == std::string_view::npos)
    return false;
  const auto minor = rest.substr(0, second);
  const auto patch = rest.substr(second + 1);
  return is_digits(minor) && is_digits(patch);
}
const Json& field(const Json& j, const char* key) {
  if (!j.contains(key))
    throw std::invalid_argument(std::string("missing field: ") + key);
  return j.at(key);
}
double number(const Json& j) {
  if (!j.is_number() || !std::isfinite(j.get<double>()))
    throw std::invalid_argument("expected finite number");
  return j.get<double>();
}
int64_t integer(const Json& j, int64_t low, int64_t high) {
  double n = number(j);
  if (std::floor(n) != n || n < low || n > high)
    throw std::invalid_argument("integer field out of range");
  return static_cast<int64_t>(n);
}
uint32_t u32(const Json& j, const char* key) {
  return integer(field(j, key), 0, UINT32_MAX);
}
int32_t i32(const Json& j, const char* key) {
  return integer(field(j, key), INT32_MIN, INT32_MAX);
}
bool boolean(const Json& j, const char* key) {
  const auto& v = field(j, key);
  if (!v.is_boolean())
    throw std::invalid_argument(std::string("expected boolean: ") + key);
  return v.get<bool>();
}
std::string str(const Json& j, const char* key, bool nullable = false) {
  const auto& v = field(j, key);
  if (nullable && v.is_null())
    return {};
  if (!v.is_string())
    throw std::invalid_argument(std::string("expected string: ") + key);
  return v.get<std::string>();
}
void array_size(const Json& v, size_t count) {
  if (!v.is_array() || v.size() != count)
    throw std::invalid_argument("invalid array length");
}
void header(const Json& j, int t) {
  if (integer(field(j, "T"), -1, 2000) != t || !boolean(j, "ok") || str(j, "code") != "OK")
    throw std::invalid_argument("invalid response type or result");
}
void limits(const Json& v, size_t size, google::protobuf::RepeatedPtrField<ipc::Limit>* out,
            bool raw) {
  array_size(v, size);
  for (const auto& pair : v) {
    array_size(pair, 2);
    double low = number(pair[0]), high = number(pair[1]);
    if (low >= high ||
        (raw && (low < 0 || high > 4095 || std::floor(low) != low || std::floor(high) != high)))
      throw std::invalid_argument("invalid limit format");
    auto* l = out->Add();
    l->set_min(low);
    l->set_max(high);
  }
}
}
/**
 * @brief 向接收器追加一个字节。
 * @param byte 串口接收的下一个原始字节。
 * @return 到达 LF 且当前行有效、非空时返回不含 CR/LF 的完整行，否则返回 std::nullopt。
 *
 * @brief Append one byte to the receiver.
 * @param byte Next raw byte received from the serial port.
 * @return Complete line without CR/LF when an LF terminates a valid nonempty line; otherwise std::nullopt.
 */
std::optional<std::string> LineReader::push(char byte) {
  // 非法行必须持续丢弃到 LF，防止其合法后缀被误识别为一条新响应。
  // An invalid line remains discarded through LF so a valid-looking suffix cannot be mistaken for a new response.
  if (byte == '\n') {
    std::optional<std::string> line;
    if (dropping_)
      ++dropped_;
    else if (!data_.empty()) {
      if (data_.back() == '\r')
        data_.pop_back();
      if (!data_.empty())
        line = std::move(data_);
    }
    data_.clear();
    dropping_ = false;
    return line;
  }
  if (dropping_)
    return {};
  auto c = static_cast<unsigned char>(byte);
  if ((c < 32 && byte != '\t' && byte != '\r') || data_.size() >= response_limit) {
    dropping_ = true;
    data_.clear();
  } else
    data_.push_back(byte);
  return {};
}
/**
 * @brief 清空当前未完成行和丢弃状态。
 * @details 累计 dropped() 计数保持不变。
 *
 * @brief Clear the current partial line and discard state.
 * @details The cumulative dropped() count is preserved.
 */
void LineReader::reset() {
  data_.clear();
  dropping_ = false;
}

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
Json parse(std::string_view text) {
  if (text.size() > response_limit)
    throw std::invalid_argument("response too long");
  auto j = Json::parse(text, [](int depth, Json::parse_event_t event, Json&) {
    if ((event == Json::parse_event_t::object_start || event == Json::parse_event_t::array_start) &&
        depth >= 6)
      throw std::invalid_argument("JSON nesting too deep");
    return true;
  });
  if (!j.is_object())
    throw std::invalid_argument("expected a single JSON object");
  return j;
}

/**
 * @brief 严格解析成功的 T606 设备信息响应。
 * @param j 顶层 T606、ok=true、code=OK 的 JSON 对象。
 * @return 包含固件身份、能力、限位和原始 JSON 的 DeviceInfo。
 * @throws std::invalid_argument 缺少字段、类型/范围/数组长度错误或响应头不匹配时抛出。
 *
 * @brief Strictly parse a successful T606 device-information response.
 * @param j Top-level T606 JSON object with ok=true and code=OK.
 * @return DeviceInfo containing firmware identity, capabilities, limits, and raw JSON.
 * @throws std::invalid_argument Thrown for missing fields, invalid types/ranges/array lengths, or a mismatched response header.
 */
ipc::DeviceInfo device_info(const Json& j) {
  header(j, 606);
  ipc::DeviceInfo info;
  info.set_product(str(j, "product"));
  info.set_firmware(str(j, "firmware"));
  info.set_protocol(str(j, "protocol"));
  info.set_mapping(str(j, "mapping"));
  info.set_build(str(j, "build"));
  info.set_startup(integer(field(j, "startup"), 0, 3));
  info.set_host_init_pending(boolean(j, "host_init_pending"));
  info.set_active_gripper_profile(str(j, "active_gripper_profile", true));
  info.set_stored_gripper_profile(str(j, "stored_gripper_profile", true));
  info.set_restart_required(boolean(j, "restart_required"));
  info.set_source(str(j, "source"));
  if (!field(j, "capabilities").is_array())
    throw std::invalid_argument("invalid capabilities field");
  for (const auto& c : j.at("capabilities")) {
    if (!c.is_string())
      throw std::invalid_argument("invalid capability name");
    info.add_capabilities(c.get<std::string>());
  }
  const bool active = !info.active_gripper_profile().empty();
  limits(field(j, "joint_limits"), active ? 4 : 0, info.mutable_joint_limits(), false);
  limits(field(j, "raw_limits"), active ? 5 : 0, info.mutable_raw_limits(), true);
  info.set_max_frame(u32(j, "max_frame"));
  info.set_baud(u32(j, "baud"));
  info.set_speed_max(u32(j, "speed_max"));
  info.set_acc_max(u32(j, "acc_max"));
  info.set_jog_timeout_ms(u32(j, "jog_timeout_ms"));
  info.set_firmware_json(j.dump());
  return info;
}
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
ipc::Result compatible(const ipc::DeviceInfo& info) {
  // 兼容性按 1.x 固件主版本、协议版本、单位映射、帧容量下限和必要能力判定，允许固件小版本与补丁升级。
  // Compatibility checks major firmware line 1.x, protocol, unit mapping, minimum frame capacity, and required capabilities so minor and patch firmware updates remain compatible.
  ipc::Result r;
  auto has = [&](const char* s) {
    return std::find(info.capabilities().begin(), info.capabilities().end(), s) !=
           info.capabilities().end();
  };
  if (info.product() != "Mantis" || !compatible_firmware(info.firmware()) ||
      info.protocol() != "json-v1" || info.mapping() != "mantis-urdf-v1" || info.baud() != 115200 ||
      info.max_frame() < 768 || info.speed_max() > 4096 || info.acc_max() > 254 ||
      !has("host_init_handshake") || !has("joint_rad") || !has("raw5")) {
    r.set_code(ipc::INCOMPATIBLE);
    r.set_source("protocol");
    r.set_message("requires a device compatible with 1.x/json-v1/mantis-urdf-v1");
  }
  return r;
}
/**
 * @brief 严格解析固定格式的 T1051 快速状态响应。
 * @param j 具有 8 个字段且编码后不超过 128 字节的 T1051 对象。
 * @return 经过内部一致性校验的 FastState。
 * @throws std::invalid_argument 格式、字段范围、关节数组或有效性组合不符合协议时抛出。
 *
 * @brief Strictly parse the fixed-format T1051 fast-state response.
 * @param j T1051 object with eight fields and an encoded size no greater than 128 bytes.
 * @return FastState after internal consistency validation.
 * @throws std::invalid_argument Thrown when format, field ranges, the joint array, or validity combinations violate the protocol.
 */
FastState fast_state(const Json& j) {
  // T1051 是高频安全输入，固定字段数与 128 字节上限共同约束解析成本。
  // T1051 is a high-rate safety input; fixed field count and the 128-byte limit bound parsing cost.
  if (integer(field(j, "T"), 0, 2000) != 1051 || j.size() != 8 || j.dump().size() + 2 > 128)
    throw std::invalid_argument("invalid T1051 format");
  FastState s;
  s.number = u32(j, "n");
  s.age_ms = u32(j, "age");
  s.valid = integer(field(j, "v"), 0, 1) == 1;
  s.online_mask = integer(field(j, "on"), 0, 31);
  s.grip = integer(field(j, "g"), 0, 2);
  const auto& q = field(j, "q");
  array_size(q, 4);
  for (size_t k = 0; k < 4; ++k) {
    if (s.valid)
      s.position[k] = number(q[k]);
    else if (!q[k].is_null())
      throw std::invalid_argument("invalid snapshot must have null joints");
  }
  const auto& se = field(j, "se");
  if (!se.is_null())
    s.shoulder_error = integer(se, -65536, 65536);
  if (s.valid && (!s.number || s.online_mask != 31 || s.age_ms > 150 || !s.shoulder_error))
    throw std::invalid_argument("inconsistent T1051 validity fields");
  return s;
}
/**
 * @brief 严格解析成功的 T1041 完整诊断响应。
 * @param j 顶层 T1041、ok=true、code=OK 的 JSON 对象。
 * @param received 接收该响应时的单调时钟时间，单位为 ns。
 * @return 转换为 SI 单位并保留原始 JSON 的 Diagnostic。
 * @throws std::invalid_argument 身份、字段、舵机顺序、类型或范围不符合协议时抛出。
 *
 * @brief Strictly parse a successful T1041 full-diagnostic response.
 * @param j Top-level T1041 JSON object with ok=true and code=OK.
 * @param received Monotonic-clock time when the response was received, in ns.
 * @return Diagnostic converted to SI units and retaining the raw JSON.
 * @throws std::invalid_argument Thrown when identity, fields, servo order, types, or ranges violate the protocol.
 */
ipc::Diagnostic diagnostic(const Json& j, uint64_t received) {
  header(j, 1041);
  if (str(j, "product") != "Mantis" || str(j, "mapping") != "mantis-urdf-v1")
    throw std::invalid_argument("invalid diagnostic device identity");
  ipc::Diagnostic d;
  d.set_receive_mono_ns(received);
  d.set_sample_start_ms(u32(j, "sample_start_ms"));
  d.set_sample_end_ms(u32(j, "sample_end_ms"));
  d.set_age_ms(u32(j, "age_ms"));
  d.set_startup(integer(field(j, "startup"), 0, 3));
  d.set_phase(str(j, "phase"));
  d.set_fault(str(j, "fault"));
  d.set_fault_servo(u32(j, "fault_servo"));
  d.set_source(str(j, "source"));
  d.set_stopped(boolean(j, "stopped"));
  d.set_restarting(boolean(j, "restarting"));
  d.set_storage_busy(boolean(j, "storage_busy"));
  d.set_storage_code(str(j, "storage_code"));
  d.set_storage_command(u32(j, "storage_command"));
  d.set_active_gripper_profile(str(j, "active_gripper_profile", true));
  const auto& task = field(j, "task");
  d.set_task_name(str(task, "name"));
  d.set_task_phase(integer(field(task, "phase"), 0, 7));
  d.set_task_step(u32(task, "step"));
  d.set_task_code(str(task, "code"));
  d.set_task_boot(boolean(task, "boot"));
  const auto& servos = field(j, "servos");
  array_size(servos, 5);
  for (size_t i = 0; i < 5; ++i) {
    const auto& s = servos[i];
    auto* v = d.add_servos();
    if (u32(s, "id") != i + 11)
      throw std::invalid_argument("invalid servo ordering");
    v->set_id(i + 11);
    v->set_online(boolean(s, "online"));
    v->set_position_raw(i32(s, "position"));
    v->set_speed_raw(i32(s, "speed"));
    v->set_load_raw(i32(s, "load"));
    v->set_current_raw(i32(s, "current_raw"));
    v->set_motor_current_a(number(field(s, "current_ma")) / 1000.0);
    v->set_voltage_raw(i32(s, "voltage_raw"));
    v->set_temperature_c(i32(s, "temperature_c"));
    v->set_mode(i32(s, "mode"));
    v->set_torque(i32(s, "torque"));
    v->set_sample_ms(u32(s, "sample_ms"));
    v->set_diagnostic_ms(u32(s, "diagnostic_ms"));
    v->set_diagnostics_ok(boolean(s, "diagnostics_ok"));
  }
  const auto& torque = field(j, "torque_enabled");
  array_size(torque, 4);
  for (const auto& v : torque) {
    if (!v.is_null() && !v.is_boolean())
      throw std::invalid_argument("invalid torque state type");
    d.add_torque_enabled(v.is_null() ? -1 : (v.get<bool>() ? 1 : 0));
  }
  if (j.contains("replay_joints")) {
    array_size(j.at("replay_joints"), 4);
    for (const auto& v : j.at("replay_joints"))
      d.add_replay_joints(number(v));
  }
  d.set_power_ok(boolean(j, "power_ok"));
  d.set_voltage_v(number(field(j, "voltage_v")));
  d.set_supply_current_a(number(field(j, "current_ma")) / 1000.0);
  d.set_power_age_ms(u32(j, "power_age_ms"));
  d.set_firmware_json(j.dump());
  return d;
}
/**
 * @brief 将通用固件响应映射为稳定 IPC 结果码。
 * @param j 包含一致的 ok 与 code 字段以及可选 T 字段的响应对象。
 * @return 成功时 code=OK；失败时包含映射后的 Code、固件 code、命令号和原始 JSON。
 * @throws std::invalid_argument 必填字段缺失、类型无效或 ok/code 相互矛盾时抛出。
 *
 * @brief Map a generic firmware response to stable IPC result codes.
 * @param j Response object containing consistent ok and code fields and an optional T field.
 * @return code=OK on success; on failure contains the mapped Code, firmware code, command number, and raw JSON.
 * @throws std::invalid_argument Thrown when required fields are missing, types are invalid, or ok and code contradict each other.
 */
ipc::Result result(const Json& j) {
  ipc::Result r;
  const bool ok = boolean(j, "ok");
  const auto code = str(j, "code");
  if (ok != (code == "OK"))
    throw std::invalid_argument("inconsistent response result");
  r.set_source("firmware");
  r.set_firmware_code(code);
  r.set_firmware_command(j.contains("T") ? integer(j.at("T"), -1, 2000) : -1);
  if (ok)
    return r;
  r.set_code(ipc::FIRMWARE_ERROR);
  if (code == "E_RANGE")
    r.set_code(ipc::OUT_OF_RANGE);
  else if (code == "E_BUSY")
    r.set_code(ipc::BUSY);
  else if (code == "E_STALE_STATE")
    r.set_code(ipc::STALE_STATE);
  else if (code == "E_STARTUP_LOCKED" || code == "E_SERVO_COMM")
    r.set_code(ipc::HARDWARE_FAULT);
  else if (code == "E_NOT_READY" || code == "E_STOPPED")
    r.set_code(ipc::NOT_READY);
  else if (code == "E_CONTROL_SOURCE")
    r.set_code(ipc::MODE_MISMATCH);
  else if (code == "E_UNSUPPORTED")
    r.set_code(ipc::UNSUPPORTED);
  r.set_message(j.dump());
  return r;
}
/**
 * @brief 编码一条有界 json-v1 命令。
 * @param j 顶层对象，必须含范围为 0~2000 的整数 T 字段。
 * @return 紧凑 JSON 后附一个 LF 的串口命令。
 * @throws std::invalid_argument 编码超过 command_limit、结构无效或 T 字段不合法时抛出。
 *
 * @brief Encode one bounded json-v1 command.
 * @param j Top-level object containing an integer T field in the range 0 through 2000.
 * @return Compact JSON followed by one LF for serial transmission.
 * @throws std::invalid_argument Thrown when encoding exceeds command_limit, structure is invalid, or T is invalid.
 */
std::string encode(const Json& j) {
  const auto s = j.dump();
  if (s.size() > command_limit)
    throw std::invalid_argument("command exceeds 768 bytes");
  parse(s);
  integer(field(j, "T"), 0, 2000);
  return s + '\n';
}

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
bool valid_targets(const ipc::DeviceInfo& info, const std::array<double, 4>& q) {
  if (info.joint_limits_size() != 4)
    return false;
  for (int i = 0; i < 4; ++i)
    if (!std::isfinite(q[i]) || q[i] < info.joint_limits(i).min() ||
        q[i] > info.joint_limits(i).max())
      return false;
  return true;
}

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
std::string targets(const ipc::DeviceInfo& info, const std::array<double, 4>& q, uint32_t speed,
                    uint32_t acceleration) {
  if (!valid_targets(info, q) || speed > info.speed_max() || acceleration > info.acc_max())
    throw std::invalid_argument("targets or native velocity parameters exceed firmware limits");
  return encode({{"T", 102},
                 {"base", q[0]},
                 {"shoulder", q[1]},
                 {"elbow", q[2]},
                 {"hand", q[3]},
                 {"spd", speed},
                 {"acc", acceleration}});
}
}
