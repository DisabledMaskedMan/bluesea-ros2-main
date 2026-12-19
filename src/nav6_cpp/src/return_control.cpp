#include "nav6_cpp/return_control.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace nav6_cpp {
namespace { constexpr double pi=3.14159265358979323846; double v(const YAML::Node &n,const char *k){return n[k].as<double>();} }
ReturnController::ReturnController(const Config &c,const std::vector<Pose> &outbound,double extra):config_(c) {
  if(!std::isfinite(extra) || extra<0 || outbound.size()<2)throw std::runtime_error("return_trajectory_missing");
  for(auto it=outbound.rbegin();it!=outbound.rend();++it) {
    for(double x:*it)if(!std::isfinite(x))throw std::runtime_error("return_trajectory_nonfinite");
    if(path_.empty() || std::hypot((*it)[0]-path_.back()[0],(*it)[1]-path_.back()[1])>=.005)path_.push_back(*it);
  }
  if(path_.size()<2)throw std::runtime_error("return_trajectory_too_short");
  arc_.push_back(0);
  for(std::size_t i=1;i<path_.size();++i) {
    const double d=std::hypot(path_[i][0]-path_[i-1][0],path_[i][1]-path_[i-1][1]);
    if(d>.3)throw std::runtime_error("return_trajectory_gap");
    arc_.push_back(arc_.back()+d);
  }
  if(arc_.back()>v(c.return_route,"max_route_distance_m"))throw std::runtime_error("return_trajectory_distance_exceeded");
  withdrawal_=v(c.lidar["pickup"],"insertion_depth_m")+extra+v(c.return_route["remote_tracking"],"withdrawal_margin_m");
}
Pose ReturnController::at(double s) const {
  s=std::clamp(s,0.,arc_.back());
  auto it=std::upper_bound(arc_.begin(),arc_.end(),s);
  if(it==arc_.end())return path_.back();
  const auto i=static_cast<std::size_t>(it-arc_.begin());const double f=(s-arc_[i-1])/(arc_[i]-arc_[i-1]);
  return {path_[i-1][0]+f*(path_[i][0]-path_[i-1][0]),path_[i-1][1]+f*(path_[i][1]-path_[i-1][1]),wrap(path_[i-1][2]+f*wrap(path_[i][2]-path_[i-1][2]))};
}
ReturnCommand ReturnController::step(const VehicleSample &s,double dt) {
  dt=std::clamp(dt,.001,.3);const auto r=config_.return_route,t=r["remote_tracking"],h=config_.mission["hardware"];
  if(!initialized_){steering_=s.motion_feedback[1];initialized_=true;}
  const auto final_cfg=r["final_approach"];
  const bool final_enabled=final_cfg && final_cfg["enabled"] && final_cfg["enabled"].as<int>()!=0;
  if(final_started_) {
    const Pose target{final_cfg["target_pose"][0].as<double>(),final_cfg["target_pose"][1].as<double>(),final_cfg["target_pose"][2].as<double>()};
    const double dx=target[0]-final_start_[0],dy=target[1]-final_start_[1];
    const double len=std::max(final_length_,1e-6),ux=dx/len,uy=dy/len;
    const double along=(s.pose[0]-final_start_[0])*ux+(s.pose[1]-final_start_[1])*uy;
    final_progress_=std::max(final_progress_,std::clamp(along,0.,len));
    const double lateral=(s.pose[0]-final_start_[0])*uy-(s.pose[1]-final_start_[1])*ux;
    const double position=std::hypot(target[0]-s.pose[0],target[1]-s.pose[1]);
    const double heading=wrap(s.pose[2]-target[2]);
    ReturnCommand out;out.final_approach=true;out.progress=1.;out.remaining=position;out.cross_track=std::abs(lateral);out.heading_error=heading;
    if(out.cross_track>final_cfg["cross_track_limit_m"].as<double>()) throw std::runtime_error("final_approach_cross_track_exceeded");
    if(position<=final_cfg["position_tolerance_m"].as<double>() && std::abs(heading)<=final_cfg["heading_tolerance_deg"].as<double>()*pi/180.) {speed_=0;out.done=true;out.steering=steering_;return out;}
    const double tx=final_start_[0]+ux*std::min(len,final_progress_+final_cfg["lookahead_m"].as<double>()),ty=final_start_[1]+uy*std::min(len,final_progress_+final_cfg["lookahead_m"].as<double>());
    const double body_dx=tx-s.pose[0],body_dy=ty-s.pose[1],y=-std::sin(s.pose[2])*body_dx+std::cos(s.pose[2])*body_dy;
    const double L=v(config_.mission["prealignment"],"planning_wheelbase_m");
    const double requested=std::clamp(std::atan2(2*L*y,std::max(.01,body_dx*body_dx+body_dy*body_dy)),-v(h,"max_steering_rad"),v(h,"max_steering_rad"));
    const double rate=v(h,"steering_rate_rps");steering_=std::clamp(requested,steering_-rate*dt,steering_+rate*dt);
    const double demand=std::max({std::abs(requested),std::abs(steering_),std::abs(s.motion_feedback[1])});
    const double curvature=std::tan(demand)/L;
    double cap=std::min(v(r,"node_speed_mps"),v(final_cfg,"speed_mps"));
    cap=std::min(cap,std::sqrt(v(config_.mission["speed_planning"]["adaptive_speed"],"max_lateral_accel_mps2")/std::max(curvature,1e-9)));
    cap=std::min(cap,v(r["motion_profile"],"220")*std::cos(demand));
    cap=std::min(cap,std::sqrt(2*v(r["motion_profile"],"604")*std::max(0.,position-final_cfg["position_tolerance_m"].as<double>())));
    speed_=std::min(cap,speed_+v(r["motion_profile"],"600")*dt);
    out.speed=-speed_;out.steering=steering_;return out;
  }
  // Projection is local and forward-only in reverse-path arc length. A loop or
  // crossing cannot jump to a later leg of the path.
  double best=INFINITY,projected=progress_;
  for(std::size_t i=1;i<path_.size();++i) {
    if(arc_[i]<progress_-.05 || arc_[i-1]>progress_+.30)continue;
    const auto &a=path_[i-1],&b=path_[i];const double dx=b[0]-a[0],dy=b[1]-a[1],d2=dx*dx+dy*dy;
    const double f=std::clamp(((s.pose[0]-a[0])*dx+(s.pose[1]-a[1])*dy)/d2,0.,1.);
    const double where=arc_[i-1]+f*(arc_[i]-arc_[i-1]);
    if(where<progress_-.05 || where>progress_+.30)continue;
    const double d=std::hypot(s.pose[0]-a[0]-f*dx,s.pose[1]-a[1]-f*dy);
    if(d<best){best=d;projected=where;}
  }
  if(!std::isfinite(best) || best>v(t,"cross_track_limit_m"))throw std::runtime_error("return_cross_track_exceeded");
  progress_=std::max(progress_,projected);const auto ref=at(progress_);
  const double heading=wrap(s.pose[2]-ref[2]);
  if(std::abs(heading)>v(t,"heading_limit_deg")*pi/180)throw std::runtime_error("return_heading_exceeded");
  const double remaining=arc_.back()-progress_,stop=v(t,"stop_remaining_m");
  ReturnCommand out;out.remaining=remaining;out.progress=std::clamp(progress_/arc_.back(),0.,1.);out.cross_track=best;out.heading_error=heading;
  bool transition_to_final=false;
  if(remaining<=stop+.02) {
    if(final_enabled) {
      final_started_=true;final_start_=s.pose;final_length_=std::hypot(final_cfg["target_pose"][0].as<double>()-s.pose[0],final_cfg["target_pose"][1].as<double>()-s.pose[1]);final_progress_=0;
      out.origin_transition=true;out.final_approach=true;out.remaining=final_length_;out.progress=1.;
      if(final_length_<=final_cfg["position_tolerance_m"].as<double>()) {out.done=true;speed_=0;return out;}
      transition_to_final=true;
      // The transition sample is already part of the final straight segment;
      // do not leak the ordinary return speed into this phase.
      speed_=std::min(speed_,v(final_cfg,"speed_mps"));
      // Keep the current reverse command alive through the phase transition;
      // the caller releases 162 without issuing a stop command.
    }
    else {speed_=0;out.done=true;out.steering=steering_;return out;}
  }
  const auto target=at(progress_+v(t,"lookahead_m"));const double dx=target[0]-s.pose[0],dy=target[1]-s.pose[1];
  const double y=-std::sin(s.pose[2])*dx+std::cos(s.pose[2])*dy;
  const double L=v(config_.mission["prealignment"],"planning_wheelbase_m");
  const double requested=std::clamp(std::atan2(2*L*y,std::max(.01,dx*dx+dy*dy)),-v(h,"max_steering_rad"),v(h,"max_steering_rad"));
  const double rate=v(h,"steering_rate_rps");steering_=std::clamp(requested,steering_-rate*dt,steering_+rate*dt);
  const double demand=std::max({std::abs(requested),std::abs(steering_),std::abs(s.motion_feedback[1])});
  const double curvature=std::tan(demand)/L;
  double cap=v(r,"node_speed_mps");
  if(transition_to_final)cap=std::min(cap,v(final_cfg,"speed_mps"));
  if(progress_<withdrawal_)cap=std::min(cap,v(t,"withdrawal_speed_mps"));
  if(demand>.05)cap=std::min(cap,v(r["motion_profile"],"224"));
  cap=std::min(cap,std::sqrt(v(config_.mission["speed_planning"]["adaptive_speed"],"max_lateral_accel_mps2")/std::max(curvature,1e-9)));
  cap=std::min(cap,v(r["motion_profile"],"220")*std::cos(demand));
  if(std::abs(requested-s.motion_feedback[1])>.10)cap=std::min(cap,v(t,"withdrawal_speed_mps"));
  cap=std::min(cap,std::sqrt(2*v(r["motion_profile"],"604")*std::max(0.,remaining-stop)));
  speed_=std::min(cap,speed_+v(r["motion_profile"],"600")*dt);
  out.speed=-speed_;out.steering=steering_;return out;
}
}
