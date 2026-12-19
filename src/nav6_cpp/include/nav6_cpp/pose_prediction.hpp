#pragma once
#include "nav6_cpp/config.hpp"
#include "nav6_cpp/vehicle_protocol.hpp"
#include <deque>
#include <mutex>
namespace nav6_cpp {
// Prediction continuity failures require a verified stop/reset, not RPC retries.
struct PredictionError : std::runtime_error { using std::runtime_error::runtime_error; };
double pose_time(const VehicleSample &sample);
struct PoseEstimate {
  Pose pose{};
  double base_time=0, time=0, correction_m=0, correction_rad=0;
  std::string source="command_prediction";
};
struct SentMotion { double time=0, wheel_speed=0, steering=0, rate=0, actual_steering=0; };
class PosePredictor {
 public:
  explicit PosePredictor(const Config &config);
  void reset(const VehicleSample &sample,double measured_steering);
  bool observe(const VehicleSample &sample);
  void sent(double time,double signed_wheel_speed,double target_steering,double rate);
  void invalidate(const std::string &reason);
  PoseEstimate at(double time) const;
  bool ready() const;
  double steering(double time) const;
 private:
  Pose integrate(Pose pose,double begin,double end) const;
  double steering_at(const SentMotion &command,double time) const;
  Config config_;
  mutable std::mutex mutex_;
  std::deque<VehicleSample> poses_;
  std::deque<SentMotion> commands_;
  std::string error_;
  double correction_m_=0,correction_rad_=0;
};
std::string estimate_json(const PoseEstimate &estimate);
}
