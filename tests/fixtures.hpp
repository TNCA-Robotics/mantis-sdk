#pragma once
#include <cmath>
#include <mantis/protocol.hpp>
namespace fixture {
using mantis::protocol::Json;
inline Json info(bool legacy = false) {
  const double pi = std::acos(-1.0);
  return {{"T", 606},
          {"ok", true},
          {"code", "OK"},
          {"product", "Mantis"},
          {"firmware", "1.0.0"},
          {"protocol", "json-v1"},
          {"mapping", "mantis-urdf-v1"},
          {"build", "fixture"},
          {"startup", 2},
          {"host_init_pending", true},
          {"active_gripper_profile", legacy ? "LEGACY_GRIPPER_V1" : "GRIPPER_A_V1"},
          {"stored_gripper_profile", nullptr},
          {"restart_required", false},
          {"source", "serial"},
          {"capabilities", {"joint_rad", "raw5", "host_init_handshake"}},
          {"joint_limits", {{-pi, pi}, {-pi / 2, pi / 2}, {-pi / 4, pi}, {0, legacy ? 1.5 : 2.15}}},
          {"raw_limits",
           {{0, 4095},
            {1023, 3071},
            {1023, 3071},
            {512, 3071},
            {legacy ? 1070 : 1699, legacy ? 2048 : 3200}}},
          {"max_frame", 768},
          {"baud", 115200},
          {"speed_max", 4096},
          {"acc_max", 254},
          {"jog_timeout_ms", 250}};
}
inline Json diagnostic() {
  Json j = {{"T", 1041},
            {"ok", true},
            {"code", "OK"},
            {"product", "Mantis"},
            {"mapping", "mantis-urdf-v1"},
            {"active_gripper_profile", "GRIPPER_A_V1"},
            {"sample_start_ms", 1000},
            {"sample_end_ms", 1005},
            {"age_ms", 5},
            {"startup", 2},
            {"phase", "ready"},
            {"fault", "none"},
            {"fault_servo", 0},
            {"source", "serial"},
            {"stopped", false},
            {"restarting", false},
            {"storage_busy", false},
            {"storage_code", "OK"},
            {"storage_command", 0},
            {"task", {{"name", "boot"}, {"phase", 5}, {"step", 0}, {"code", "OK"}, {"boot", true}}},
            {"torque_enabled", {true, true, true, true}},
            {"replay_joints", {0, 0, 2.618, 0}},
            {"power_ok", true},
            {"voltage_v", 12.0},
            {"current_ma", 100},
            {"power_age_ms", 50}};
  j["servos"] = Json::array();
  for (int id = 11; id <= 15; ++id)
    j["servos"].push_back({{"id", id},
                           {"online", true},
                           {"position", 2047},
                           {"speed", 0},
                           {"load", 0},
                           {"current_raw", 10},
                           {"current_ma", 65},
                           {"voltage_raw", 120},
                           {"temperature_c", 32},
                           {"mode", 0},
                           {"torque", 1},
                           {"sample_ms", 1000},
                           {"diagnostic_ms", 900},
                           {"diagnostics_ok", true}});
  return j;
}
inline Json fast(uint32_t n = 1) {
  return {{"T", 1051}, {"n", n},  {"age", 0}, {"v", 1}, {"q", {0, 0, 2.618, 0}},
          {"on", 31},  {"se", 0}, {"g", 0}};
}
}
