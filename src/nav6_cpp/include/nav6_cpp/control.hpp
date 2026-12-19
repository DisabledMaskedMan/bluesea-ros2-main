#pragma once
#include "nav6_cpp/geometry.hpp"
#include <yaml-cpp/yaml.h>
#include <array>
#include <optional>
#include <string>
#include <vector>
namespace nav6_cpp {
struct GoalErrors { double longitudinal, lateral, distance, heading; };
GoalErrors goal_errors(const Pose &pose, const Pose &goal);
struct PathCandidateDiagnostic {
  double point=0,maximum_curvature=0,entry_lateral=0,entry_heading_deg=0;
  double curvature_ratio=0,lateral_ratio=0,heading_ratio=0,score=0;
  bool feasible=false;
};
struct PathDiagnostic {
  Pose departure{},goal{};
  Pose completion_pose{};
  GoalErrors errors{};
  double terminal_straight_remaining=0,selected_completion_remaining=0,curve_length=0;
  bool fixed_terminal_straight=false;
  std::string failure_reason,algorithm;
  double initial_curvature=0,maximum_curvature=0,maximum_steering_gradient=0;
  int inflections=0;
  double planning_steering_limit=0;
  double curvature_limit=0,search_lower=0,search_upper=0,search_step=0;
  double preferred_point=0,planned_entry_lateral=0,planned_entry_heading_deg=0;
  int curvature_samples=0;
  bool adaptive=false,feasible=true;
  PathCandidateDiagnostic best_candidate{};
  bool has_candidate=false;
};
struct SpeedPlan { YAML::Node stage; std::size_t index; double scheduled, cap, stopping, turn, fraction=0; };
SpeedPlan plan_speed(const YAML::Node &config,double remaining,bool boost);
SpeedPlan plan_adaptive_speed(const YAML::Node &config,double remaining,double quality,bool boost);
struct PathReference { double lateral=0,heading=0,feedforward=0,progress=1,curvature=0,curvature_derivative=0,steering_gradient=0; };
struct PathPoint { Pose pose{}; double remaining=0,curvature=0,steering_gradient=0; };
class PrealignmentPath {
 public:
  explicit PrealignmentPath(YAML::Node config);
  void configure(const Pose &departure,const Pose &goal,double minimum_remaining,double entry_remaining,
                 std::optional<double> terminal_straight_remaining=std::nullopt,
                 std::optional<double> initial_curvature=std::nullopt);
  PathReference reference(double remaining,double lookahead) const;
  std::vector<PathPoint> sample(double spacing=.05) const;
  double steering_speed_cap(double remaining,double preview,double rate,double deceleration) const;
  bool quintic() const { return quintic_; }
  bool enabled=false,active=false,feasible=true;
  double prepoint=0,maximum_curvature=0,curvature_limit=0,cross_track_gain=0,correction_limit_deg=0;
  PathDiagnostic diagnostic;
 private:
  std::array<double,7> curve(double remaining,double point,bool curve_side=false) const;
  std::array<double,3> candidate(double point) const;
  PathCandidateDiagnostic evaluate_candidate(double point) const;
  YAML::Node config_;
  double start_=0,lateral_=0,slope_=0,entry_=0;
  bool fixed_terminal_straight_=false,quintic_=false;
  double initial_curvature_=0;
};
class PID {
 public:
  double kp,ki,kd,limit,filter_s;
  PID(double p,double i,double d,double cap,double filter);
  double update(double error,double dt);
  void reset();
 private:
  double integral_=0,derivative_=0;
  std::optional<double> previous_;
};
struct SteeringCommand { double speed,steering,steering_rate,speed_cap; GoalErrors errors; };
class SteeringController {
 public:
  explicit SteeringController(YAML::Node config);
  void reset();
  void reset_heading() { heading_pid_.reset(); }
  void reset_errors() { speed_pid_.reset(); heading_pid_.reset(); }
  SteeringCommand update(const Pose &pose,const Pose &goal,double dt,bool boost);
  PrealignmentPath path;
  double speed=0,steering=0,reference_steering=0,turning_speed_cap=0;
  bool turning_rate_limited=false;
  std::string speed_limit_source;
 private:
  YAML::Node config_;
  PID speed_pid_,heading_pid_;
  double quality_=0;
};
}
