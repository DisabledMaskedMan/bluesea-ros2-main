#pragma once
#include "nav6_cpp/config.hpp"
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

namespace nav6_cpp {
struct Scan {
  std::int64_t stamp_ns = 0;
  std::string frame_id;
  double angle_min = 0, angle_increment = 0, time_increment = 0, scan_time = 0, range_min = 0, range_max = 0;
  std::vector<float> ranges;
};
// Fresh raw scan cache for monitoring and admission checks.
class Detection {
 public:
  explicit Detection(Config::Detection config, YAML::Node lidar = {});
  bool ingest(Scan scan, std::int64_t ros_now_ns, double steady_now);
  std::string state_json(std::int64_t ros_now_ns, double steady_now, bool snapshot = false) const;
  bool healthy(std::int64_t ros_now_ns, double steady_now) const;
 private:
  bool healthy_locked(std::int64_t ros_now_ns, double steady_now) const;
  Config::Detection config_;
  YAML::Node lidar_;
  mutable std::mutex mutex_;
  Scan latest_;
  double received_at_ = 0;
  bool received_ = false;
  std::uint64_t accepted_ = 0, rejected_ = 0;
  std::int64_t previous_stamp_ = 0;
  std::string last_rejection_;
};
double steady_seconds();
std::string json_string(const std::string &input);
}
