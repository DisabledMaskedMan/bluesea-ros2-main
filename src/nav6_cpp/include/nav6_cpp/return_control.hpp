#pragma once
#include "nav6_cpp/config.hpp"
#include "nav6_cpp/vehicle_protocol.hpp"
namespace nav6_cpp {
struct ReturnCommand {
  double speed=0,steering=0,progress=0,remaining=0,cross_track=0,heading_error=0;
  bool done=false,origin_transition=false,final_approach=false;
};
// Immutable reverse of this round's measured outbound poses. No timed command replay.
class ReturnController {
 public:
  ReturnController(const Config &config,const std::vector<Pose> &outbound,double extra_distance);
  ReturnCommand step(const VehicleSample &sample,double dt);
  void resume_after_pause(double steering) {speed_=0;steering_=steering;initialized_=true;}
  const std::vector<Pose> &path() const { return path_; }
 private:
  Pose at(double s) const;
  Config config_;
  std::vector<Pose> path_;
  std::vector<double> arc_;
  double progress_=0,speed_=0,steering_=0,withdrawal_=0;
  bool initialized_=false,final_started_=false;
  Pose final_start_{};
  double final_length_=0,final_progress_=0;
};
}
