#pragma once
#include <cstddef>
#include <cstdint>
#include <string>
#include <yaml-cpp/yaml.h>

namespace nav6_cpp {
struct Config {
  struct Detection {
    double max_scan_age_s, future_tolerance_s, stream_timeout_s;
    std::size_t max_scan_points;
  } detection;
  struct Motion {
    std::string mode,record_directory,original_project;
    std::uint32_t default_cycles;
    double default_pause_s, default_speed_scale;
  } motion;
  struct Ros {
    std::string scan_topic, action_name, state_topic, trigger_topic;
    double state_period_s;
    bool use_sim_time;
    std::string roundtrip_done_topic="/agv/navigation_status";
  } ros;
  struct Web {
    bool enabled;
    std::string bind_address, static_root;
    std::uint16_t port;
    double request_timeout_s;
  } web;
  YAML::Node lidar, mission, return_route;
  static Config load(const std::string &path);
};
}
