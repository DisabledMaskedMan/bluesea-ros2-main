#pragma once
#include "nav6_cpp/config.hpp"
#include "nav6_cpp/perception.hpp"
#include "nav6_cpp/person_detect.hpp"
#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <deque>
namespace nav6_cpp {
struct TaskRequest { std::uint32_t cycles; double pause_seconds,outbound_speed_scale; };
struct Admission { bool accepted; std::string reason; };
struct TaskFeedback { std::uint32_t cycle=0; std::string stage="IDLE"; double progress=0; };
struct TaskResult { std::uint32_t completed_cycles=0; bool success=false,canceled=false; std::string failed_stage,message; };
class MotionControl {
 public:
  using Feedback=std::function<void(const TaskFeedback &)>;
  using Completion=std::function<void(const TaskResult &)>;
  using CycleCompletion=std::function<void(std::uint32_t)>;
  MotionControl(const Config &config,Perception &perception,std::function<bool()> scan_health,
                PersonDetectNotifier person_detect={});
  ~MotionControl();
  static Admission validate(const TaskRequest &request);
  Admission admit(const TaskRequest &request);
  void start(const TaskRequest &request,Feedback feedback={},Completion completion={},CycleCompletion cycle_completion={});
  void release_reservation();
  void cancel();
  bool busy() const { return busy_.load(); }
  std::string json() const;
 private:
  TaskResult run(const TaskRequest &request,const Feedback &feedback,const CycleCompletion &cycle_completion);
  void reset_person_detect(const std::string &phase);
  void publish(const TaskFeedback &feedback,const Feedback &callback);
  Config config_;
  Perception &perception_;
  std::function<bool()> scan_health_;
  PersonDetectNotifier person_detect_;
  std::atomic<bool> busy_{false},cancel_{false};
  std::thread worker_;
  mutable std::mutex state_mutex_;
  TaskFeedback state_;
  std::string message_,record_path_,result_="idle";
  std::uint32_t completed_=0;
  std::optional<VehicleSample> vehicle_,origin_;
  std::optional<PoseEstimate> estimate_;
  bool return_controller_completed_=false,return_stop_verified_=false;
  unsigned replan_sequence_=0;
  unsigned visible_path_version_=0;
  std::string planned_path_json_="null",pickup_arrival_json_="null",return_reference_json_="null";
  bool path_frozen_=false,turning_rate_limited_=false;
  double reference_steering_=0,turning_speed_cap_=0;
  std::deque<Pose> actual_trajectory_;
  std::optional<TargetEvent> accepted_target_;
};
}
