#include <unistd.h>

#include <chrono>
#include <iostream>
#include <mantis/device.hpp>
#include <thread>
using namespace mantis;
int main(int argc, char** argv) {
  try {
    if (argc < 2)
      return 2;
    OpenOptions options;
    options.socket_path = argv[1];
    if (argc > 2) {
      options.policy = OpenPolicy::StartIfMissing;
      options.hardwared = argv[2];
      options.hardwared_arguments = {"--hardware", argv[3], "--serial", argv[4]};
    }
    auto device = Device::open(options);
    const auto until = monotonic_ns() + 8000000000ULL;
    while (device.state().phase() != ipc::READY && monotonic_ns() < until)
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    if (device.info().firmware() != "1.0.0" || !device.state().fresh())
      throw std::runtime_error("客户端设备状态错误");
    if (argc > 2)
      return 0;
    device.acquire("cpp-test", ipc::TRAJECTORY, 2000);
    for (int i = 0; i < 25; ++i) {
      device.write({0, 0, 2.618, 0}, monotonic_ns() + 200000000ULL);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    if (device.last_write_result().code() != ipc::OK)
      throw std::runtime_error(device.last_write_result().message());
    device.hold();
    const auto stopped = monotonic_ns() + 500000000ULL;
    while (!device.state().hold_confirmed() && monotonic_ns() < stopped)
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    if (!device.state().hold_confirmed())
      throw std::runtime_error("客户端未收到保持确认");
    device.set_mode(ipc::TRAJECTORY, ipc::SERVO);
    device.release();
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
