/**
 * @file mantisctl.cpp
 * @brief 实现 Mantis 设备信息、状态、故障与低频维护命令行工具。
 * @details 工具通过 Device 使用与应用程序相同的 IPC 和会话安全规则；修改类命令获取维护会话，瞬时 BUSY 在固定 2 s 窗口内重试。
 *
 * @brief Implements the Mantis device-information, state, fault, and low-rate maintenance command-line tool.
 * @details The tool uses Device and therefore follows the same IPC and session safety rules as applications. Mutating commands acquire a maintenance session, and transient BUSY results are retried within a fixed two-second window.
 */

#include <google/protobuf/util/json_util.h>

#include <csignal>
#include <fstream>
#include <iostream>
#include <mantis/device.hpp>
#include <thread>

using namespace mantis;
namespace {
volatile sig_atomic_t stopping = 0;
// 信号处理器只写 sig_atomic_t；输出、IPC 和资源清理由主线程执行。
// The signal handler writes only sig_atomic_t; the main thread performs output, IPC, and resource cleanup.
void stop(int) {
  stopping = 1;
}
void print(const google::protobuf::Message& message) {
  google::protobuf::util::JsonPrintOptions options;
  options.add_whitespace = true;
  options.preserve_proto_field_names = true;
  options.always_print_primitive_fields = true;
  std::string json;
  auto status = google::protobuf::util::MessageToJsonString(message, &json, options);
  if (!status.ok())
    throw std::runtime_error(status.ToString());
  std::cout << json << '\n';
}
template <class F>
void maintenance_call(F action) {
  // 固件低频事务为单槽；短暂 BUSY 采用有界重试，不延长控制会话 TTL。
  // Firmware low-rate transactions use one slot; transient BUSY uses bounded retry without extending the control-session TTL.
  const auto until = monotonic_ns() + 2000000000ULL;
  for (;;) {
    try {
      action();
      return;
    } catch (const Error& e) {
      if (e.result().code() != ipc::BUSY || monotonic_ns() >= until)
        throw;
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
}
}
int main(int argc, char** argv) {
  try {
    OpenOptions options;
    int i = 1;
    if (i < argc && std::string(argv[i]) == "--socket") {
      if (i + 1 >= argc)
        throw std::invalid_argument("--socket requires a path");
      options.socket_path = argv[i + 1];
      i += 2;
    }
    if (i >= argc || std::string(argv[i]) == "--help") {
      std::cout << "mantisctl [--socket PATH] info|config|status|raw|faults|watch [HZ]\n"
                << "mantisctl [--socket PATH] stop|reset|torque on|off|profile "
                   "GRIPPER_A_V1|LEGACY_GRIPPER_V1\n"
                << "mantisctl [--socket PATH] maintenance 'JSON'|activation status|activation "
                   "install FILE\n";
      return 0;
    }
    auto device = Device::open(options);
    const std::string command = argv[i++];
    auto argument = [&]() {
      if (i >= argc)
        throw std::invalid_argument("missing command argument");
      return std::string(argv[i++]);
    };
    if (command == "info")
      print(device.info());
    else if (command == "config")
      print(device.configuration());
    else if (command == "status" || command == "raw" || command == "faults") {
      ipc::Request q;
      q.mutable_get_state();
      auto s = device.call(q).state();
      if (command == "raw")
        print(s.diagnostic());
      else if (command == "faults")
        print(s.fault());
      else
        print(s);
    } else if (command == "watch") {
      int rate = i < argc ? std::stoi(argument()) : 10;
      if (rate < 1 || rate > 100)
        throw std::invalid_argument("rate must be between 1 and 100 Hz");
      std::signal(SIGINT, stop);
      std::signal(SIGTERM, stop);
      while (!stopping) {
        print(device.state());
        std::this_thread::sleep_for(std::chrono::milliseconds(1000 / rate));
      }
    } else if (command == "activation") {
      const auto action = argument();
      ipc::Request q;
      if (action == "status")
        q.mutable_get_activation_status();
      else if (action == "install") {
        std::ifstream input(argument(), std::ios::binary);
        if (!input)
          throw std::invalid_argument("unable to read authorization file");
        std::string content((std::istreambuf_iterator<char>(input)), {});
        q.mutable_install_activation_authorization()->set_authorization(content);
      } else
        throw std::invalid_argument("unknown activation action");
      print(device.call(q));
    } else {
      device.acquire("mantisctl", ipc::MAINTENANCE, 5000);
      if (command == "stop")
        device.hold();
      else if (command == "reset") {
        ipc::Request q;
        q.mutable_get_state();
        auto s = device.call(q).state();
        maintenance_call([&] { device.reset_fault(s.fault_nonce()); });
      } else if (command == "torque") {
        auto value = argument();
        if (value != "on" && value != "off")
          throw std::invalid_argument("torque value must be on or off");
        maintenance_call([&] { device.set_torque(value == "on"); });
      } else if (command == "profile") {
        auto profile = argument();
        maintenance_call([&] { device.set_gripper_profile(profile); });
      } else if (command == "maintenance") {
        auto json = argument();
        maintenance_call([&] { std::cout << device.maintenance(json) << '\n'; });
      } else
        throw std::invalid_argument("unknown command: " + command);
    }
    if (i != argc)
      throw std::invalid_argument("unexpected extra arguments");
    return 0;
  } catch (const Error& e) {
    std::cerr << ipc::Code_Name(e.result().code()) << ": " << e.what() << '\n';
    return 1;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
