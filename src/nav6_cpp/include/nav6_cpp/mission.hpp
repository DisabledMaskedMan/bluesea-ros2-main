#pragma once
#include "nav6_cpp/control.hpp"
#include "nav6_cpp/perception.hpp"
#include <deque>
#include <functional>
namespace nav6_cpp {
class HeightStability {
 public:
  HeightStability(double low,double high,double duration,double span,std::size_t count);
  bool update(double now,double height);
  bool stable() const;
  void reset();
 private:
  double low_,high_,duration_,span_;
  std::size_t count_;
  std::deque<std::pair<double,double>> samples_;
};
struct MissionCommand { double speed=0,steering=0,rate=0; bool freeze=false,done=false; };
class Mission {
 public:
  using PathDiagnosticCallback=std::function<void(const PathDiagnostic &,const std::string &,unsigned)>;
  explicit Mission(const Config &config,PathDiagnosticCallback path_diagnostic={});
  MissionCommand step(double now,const VehicleSample &sample,const std::optional<TargetEvent> &event,bool source_healthy,bool pair_wait=false,const PoseEstimate *estimate=nullptr,const std::string &rejection = {});
  TargetSelectionContext target_context() const { return tracker_.context(); }
  std::string target_diagnostic(double now) const { return tracker_.json(now); }
  void freeze(double now,const VehicleSample &sample);
  void feedback_recovery();
  void validate_recovery(double now,const VehicleSample &sample);
  void resume_feedback();
  void resume_soft_pause(double began,double ended);
  std::string phase="WAIT_TARGET";
  std::optional<TargetEvent> target;
  bool frozen=false;
  GoalErrors errors{};
  unsigned replan_sequence=0;
  const SteeringController &controller() const { return steering_; }
  double stop_started() const { return stop_at_; }
  bool contact_confirmed() const { return contact_confirmed_; }
  double contact_extra_distance() const { return contact_distance_; }
 private:
  void validate_sample(double now,const VehicleSample &sample);
  void configure_path(const std::string &source);
  MissionCommand zero();
  bool inside_goal() const;
  bool fork_lowered(const VehicleSample &sample) const;
  Config config_;
  PathDiagnosticCallback path_diagnostic_;
  TargetTracker tracker_;
  SteeringController steering_;
  bool lowered_=false;
  std::optional<VehicleSample> previous_;
  std::optional<Pose> departure_,anchor_;
  std::string map_name_;
  double started_=0,previous_time_=0,path_m_=0,anchor_at_=0,last_xy_change_=0;
  double replan_initial_curvature_=0;
  double replan_pose_time_=0,last_settle_sample_=0;
  unsigned settle_samples_=0;
  unsigned path_attempt_sequence_=0;
  double lower_recheck_=0,sensor_wait_=0;
  double target_resume_after_=0;
  double lower_started_=0,lower_initial_=0,settle_at_=0,stop_at_=0;
  bool boost_=false,contact_confirmed_=false;
  double contact_started_=0,contact_distance_=0,contact_first_=0,contact_last_=0;
  double contact_pose_last_=0;
  unsigned contact_count_=0;
  std::optional<Pose> contact_previous_;
};
}
