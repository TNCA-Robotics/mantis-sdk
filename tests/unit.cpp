#include <iostream>
#include <limits>
#include <map>
#include <stdexcept>

#include "fixtures.hpp"
using namespace mantis;
#define CHECK(x)                                                                                 \
  do {                                                                                           \
    if (!(x))                                                                                    \
      throw std::runtime_error(std::string(__FILE__) + ":" + std::to_string(__LINE__) + " " #x); \
  } while (0)
template <class F>
void rejects(F f) {
  bool caught = false;
  try {
    f();
  } catch (const std::exception&) {
    caught = true;
  }
  CHECK(caught);
}
int main() {
  try {
    for (bool legacy : {false, true}) {
      auto info = protocol::device_info(fixture::info(legacy));
      CHECK(protocol::compatible(info).code() == ipc::OK);
      for (const char* fw : {"1.0.0", "1.1.0", "1.2.3", "1.1.0-rc.1"}) {
        auto v = info;
        v.set_firmware(fw);
        CHECK(protocol::compatible(v).code() == ipc::OK);
      }
      {
        auto wider = info;
        wider.set_max_frame(1024);
        CHECK(protocol::compatible(wider).code() == ipc::OK);
        wider.set_max_frame(512);
        CHECK(protocol::compatible(wider).code() == ipc::INCOMPATIBLE);
      }
      for (const char* fw : {"2.0.0", "0.9.0", "", "1.1"}) {
        auto v = info;
        v.set_firmware(fw);
        CHECK(protocol::compatible(v).code() == ipc::INCOMPATIBLE);
      }
      for (bool upper : {false, true}) {
        std::array<double, 4> q{};
        for (int i = 0; i < 4; ++i)
          q[i] = upper ? info.joint_limits(i).max() : info.joint_limits(i).min();
        auto json = protocol::parse(protocol::targets(info, q, 4096, 254));
        CHECK(json.at("hand").get<double>() == q[3]);
        q[0] = std::nextafter(q[0], upper ? INFINITY : -INFINITY);
        rejects([&] { protocol::targets(info, q, 600, 20); });
      }
      rejects([&] { protocol::targets(info, {0, 0, 0, NAN}, 600, 20); });
      rejects([&] { protocol::targets(info, {0, 0, 0, 0}, 4097, 20); });
      auto measured = fixture::fast();
      measured["q"][3] = legacy ? 1.5002 : 2.1501;
      CHECK(protocol::fast_state(measured).valid);
    }
    for (const std::string text : {"[]", "{", "{}{}", "{\"T\":true}", "{\"x\":[[[[[[0]]]]]]}"})
      rejects([&] {
        auto j = protocol::parse(text);
        protocol::encode(j);
      });
    auto invalid = fixture::fast();
    invalid["v"] = 0;
    invalid["q"] = {nullptr, nullptr, nullptr, nullptr};
    invalid["se"] = nullptr;
    invalid["on"] = 27;
    CHECK(!protocol::fast_state(invalid).valid);
    invalid["q"][0] = 0;
    rejects([&] { protocol::fast_state(invalid); });
    auto bad = fixture::fast();
    bad["n"] = true;
    rejects([&] { protocol::fast_state(bad); });
    bad = fixture::fast();
    bad["age"] = 151;
    rejects([&] { protocol::fast_state(bad); });
    auto r = protocol::result({{"ok", false}, {"code", "E_FRAME_TOO_LONG"}});
    CHECK(r.firmware_command() == -1 && r.code() == ipc::FIRMWARE_ERROR);
    CHECK(protocol::result({{"T", 102}, {"ok", false}, {"code", "E_RANGE"}}).code() ==
          ipc::OUT_OF_RANGE);
    auto d = protocol::diagnostic(fixture::diagnostic(), 123);
    CHECK(d.servos(0).motor_current_a() == 0.065 && d.supply_current_a() == 0.1);
    protocol::LineReader reader;
    for (int i = 0; i < 5000; ++i)
      reader.push('x');
    CHECK(!reader.push('\n'));
    CHECK(reader.dropped() == 1);
    reader.push('\0');
    reader.push('x');
    CHECK(!reader.push('\n'));
    std::optional<std::string> line;
    for (char c : std::string("{\"T\":606}\r\n"))
      if (auto l = reader.push(c))
        line = l;
    CHECK(line && *line == "{\"T\":606}");
    std::cout << "C++ 协议检查完成\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
