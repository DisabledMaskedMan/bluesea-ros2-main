#include "nav6_cpp/pose_prediction.hpp"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
namespace nav6_cpp {
namespace {
constexpr double pi=3.14159265358979323846;
double get(const YAML::Node &n,const char *k) { return n[k].as<double>(); }
void validate_pose(const VehicleSample &s) {
  for(double v:{s.pose[0],s.pose[1],s.pose[2],s.pose_requested,s.pose_received,s.requested,s.received})
    if(!std::isfinite(v)) throw std::runtime_error("nonfinite real pose/time");
  const double request=s.pose_requested>0?s.pose_requested:s.requested;
  const double receipt=s.pose_received>0?s.pose_received:s.received;
  if(s.map_name.empty() || receipt<request) throw std::runtime_error("invalid real pose/map/time");
}
}
double pose_time(const VehicleSample &s) {
  return ((s.pose_requested>0?s.pose_requested:s.requested)+(s.pose_received>0?s.pose_received:s.received))/2;
}
PosePredictor::PosePredictor(const Config &c):config_(c) {}
void PosePredictor::reset(const VehicleSample &s,double steering) {
  validate_pose(s);
  if(!std::isfinite(steering) || std::abs(steering)>get(config_.mission["hardware"],"max_steering_rad")) throw std::runtime_error("invalid initial steering");
  if((!s.has_motion_feedback && s.movement) || (s.has_motion_feedback && std::abs(s.motion_feedback[0])>get(config_.mission["hardware"],"stop_speed_mps")) || std::abs(s.linear)>get(config_.mission["hardware"],"stop_speed_mps") || std::abs(s.angular)>get(config_.mission["hardware"],"stop_angular_speed_rps"))
    throw std::runtime_error("predictor initialization requires real stationary feedback");
  std::lock_guard<std::mutex> lock(mutex_);
  poses_.clear(); commands_.clear(); poses_.push_back(s);
  commands_.push_back({pose_time(s),0,steering,0,steering});
  error_.clear(); correction_m_=correction_rad_=0;
}
bool PosePredictor::ready() const { std::lock_guard<std::mutex> lock(mutex_); return !poses_.empty() && error_.empty(); }
void PosePredictor::invalidate(const std::string &reason) { std::lock_guard<std::mutex> lock(mutex_); error_=reason; }
double PosePredictor::steering_at(const SentMotion &c,double t) const {
  return c.actual_steering+std::clamp(c.steering-c.actual_steering,-c.rate*std::max(0.,t-c.time),c.rate*std::max(0.,t-c.time));
}
double PosePredictor::steering(double t) const {
  std::lock_guard<std::mutex> lock(mutex_);
  if(!error_.empty()) throw std::runtime_error(error_);
  auto i=std::upper_bound(commands_.begin(),commands_.end(),t,[](double t,const auto &c){return t<c.time;});
  if(i==commands_.begin()) throw std::runtime_error("missing steering command history");
  return steering_at(*--i,t);
}
void PosePredictor::sent(double t,double speed,double target,double rate) {
  if(!std::isfinite(t)||!std::isfinite(speed)||!std::isfinite(target)||!std::isfinite(rate)||rate<=0) throw std::runtime_error("invalid sent command");
  std::lock_guard<std::mutex> lock(mutex_);
  if(!error_.empty()) return; // Only an explicit reset after physical stop permits recovery.
  if(commands_.empty() || t<commands_.back().time) {error_="missing/backwards sent command history"; throw std::runtime_error(error_);}
  const auto last=commands_.back();
  commands_.push_back({t,speed,target,rate,steering_at(last,t)});
}
Pose PosePredictor::integrate(Pose p,double begin,double end) const {
  if(end<begin || commands_.empty()) throw std::runtime_error("missing prediction command history");
  auto it=std::upper_bound(commands_.begin(),commands_.end(),begin,[](double t,const auto &c){return t<c.time;});
  if(it==commands_.begin()) throw std::runtime_error("prediction history does not cover pose time");
  --it;
  const double L=get(config_.mission["prealignment"],"planning_wheelbase_m"),ttl=get(config_.mission["hardware"],"command_ttl_s");
  double t=begin;
  while(t<end-1e-12) {
    auto next=std::next(it);
    const double until=next==commands_.end()?end:std::min(end,next->time);
    if(std::abs(it->wheel_speed)>0 && until-it->time>ttl+1e-9) throw std::runtime_error("prediction command history exceeds TTL");
    while(t<until-1e-12) {
      const double dt=std::min(.005,until-t),delta=steering_at(*it,t+dt/2);
      const double v=it->wheel_speed*std::cos(delta),omega=it->wheel_speed*std::sin(delta)/L;
      if(std::abs(omega)<1e-10) {p[0]+=v*std::cos(p[2])*dt;p[1]+=v*std::sin(p[2])*dt;}
      else {p[0]+=v/omega*(std::sin(p[2]+omega*dt)-std::sin(p[2]));p[1]+=v/omega*(std::cos(p[2])-std::cos(p[2]+omega*dt));}
      p[2]=wrap(p[2]+omega*dt);t+=dt;
    }
    if(next!=commands_.end() && next->time<=t+1e-12) it=next;
  }
  return p;
}
bool PosePredictor::observe(const VehicleSample &s) {
  validate_pose(s);
  std::lock_guard<std::mutex> lock(mutex_);
  if(!error_.empty()) throw std::runtime_error(error_);
  if(poses_.empty()) return false;
  const auto &last=poses_.back(); const double a=pose_time(last),b=pose_time(s);
  if(b==a) {if(s.pose!=last.pose || s.map_name!=last.map_name) throw std::runtime_error("real pose changed without new timestamp");return false;}
  if(b<a) throw std::runtime_error("real pose timestamp moved backwards");
  if(last.map_name!=s.map_name) throw std::runtime_error("prediction map changed");
  const auto m=config_.mission,h=m["hardware"],g=m["pose_jump_guard"],cfg=m["pose_prediction"];
  const double dx=s.pose[0]-last.pose[0],dy=s.pose[1]-last.pose[1],distance=std::hypot(dx,dy);
  const double speed=std::min(std::max(std::abs(last.linear),std::abs(s.linear)),get(h,"max_speed_mps"));
  const double allowed=get(m,"max_pose_jump_m")+(speed>get(h,"stop_speed_mps")?speed+get(g,"speed_margin_mps"):0)*std::clamp(b-a,get(g,"min_update_interval_s"),get(g,"max_update_interval_s"));
  if(distance>(g["enabled"].as<int>()?std::min(allowed,get(g,"hard_limit_m")):get(m,"max_pose_jump_m")) ||
     std::abs(-std::sin(last.pose[2])*dx+std::cos(last.pose[2])*dy)>get(m,"max_pose_jump_m") || std::abs(wrap(s.pose[2]-last.pose[2]))>get(m,"max_pose_jump_deg")*pi/180)
    throw std::runtime_error("SLAM pose jump before prediction correction");
  if(b-a>get(cfg,"max_extrapolation_s")) throw PredictionError("real pose gap exceeds prediction horizon");
  const auto expected=integrate(last.pose,a,b);
  correction_m_=std::hypot(expected[0]-s.pose[0],expected[1]-s.pose[1]);
  correction_rad_=std::abs(wrap(expected[2]-s.pose[2]));
  if(correction_m_>get(cfg,"max_correction_m") || correction_rad_>get(cfg,"max_correction_deg")*pi/180) {
    error_="prediction correction exceeds limits: position="+std::to_string(correction_m_)+" heading_rad="+std::to_string(correction_rad_);
    throw std::runtime_error(error_);
  }
  poses_.push_back(s);
  while(poses_.size()>config_.mission["perception"]["history_size"].as<std::size_t>()) poses_.pop_front();
  while(commands_.size()>1 && commands_[1].time<=pose_time(poses_.front())) commands_.pop_front();
  return true;
}
PoseEstimate PosePredictor::at(double t) const {
  std::lock_guard<std::mutex> lock(mutex_);
  if(!error_.empty()) throw std::runtime_error(error_);
  if(!std::isfinite(t) || poses_.empty()) throw std::runtime_error("prediction unavailable");
  auto after=std::upper_bound(poses_.begin(),poses_.end(),t,[](double t,const auto &s){return t<pose_time(s);});
  if(after==poses_.begin()) throw std::runtime_error("scan precedes real pose history");
  const auto &a=*std::prev(after); const double ta=pose_time(a);
  PoseEstimate result{a.pose,ta,t,correction_m_,correction_rad_,"TABLE_0x100"};
  if(t-ta<1e-9) return result;
  if(after!=poses_.end()) {
    const double tb=pose_time(*after),gap=tb-ta;
    if(gap<=0 || gap>get(config_.mission["perception"],"max_pose_gap_s") || a.map_name!=after->map_name) throw std::runtime_error("invalid real pose bracket");
    const double f=(t-ta)/gap;
    result.pose={a.pose[0]+f*(after->pose[0]-a.pose[0]),a.pose[1]+f*(after->pose[1]-a.pose[1]),wrap(a.pose[2]+f*wrap(after->pose[2]-a.pose[2]))};
    result.source="real_pose_interpolation";return result;
  }
  if(t-ta>get(config_.mission["pose_prediction"],"max_extrapolation_s")) throw PredictionError("prediction horizon expired");
  result.pose=integrate(a.pose,ta,t);result.source="command_prediction";return result;
}
std::string estimate_json(const PoseEstimate &e) {
  std::ostringstream o;o.imbue(std::locale::classic());o<<std::setprecision(14)<<"{\"pose_head_map\":["<<e.pose[0]<<','<<e.pose[1]<<','<<e.pose[2]
   <<"],\"source\":"<<json_string(e.source)<<",\"base_time\":"<<e.base_time<<",\"time\":"<<e.time<<",\"real_pose_age_s\":"<<e.time-e.base_time
   <<",\"correction_m\":"<<e.correction_m<<",\"correction_rad\":"<<e.correction_rad<<'}';return o.str();
}
}
