#include <cmath>
#include "nav6_cpp/control.hpp"
#include "nav6_cpp/mission.hpp"
#include <algorithm>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <stdexcept>
namespace nav6_cpp {
namespace {
constexpr double pi=3.14159265358979323846;
double get(const YAML::Node &n,const char *key) { return n[key].as<double>(); }
double clip(double value,double lower,double upper) { return std::max(lower,std::min(upper,value)); }
double smooth(double value) { value=clip(value,0,1); return value*value*(3-2*value); }
bool enabled(const YAML::Node &n) { return n.as<int>()!=0; }
std::string pose_json(const Pose &p) {
  std::ostringstream out; out.imbue(std::locale::classic()); out<<std::setprecision(12)<<'['<<p[0]<<','<<p[1]<<','<<p[2]<<']'; return out.str();
}
std::string path_diagnostic_json(const PathDiagnostic &d,const std::string &source,unsigned attempt) {
  std::ostringstream out; out.imbue(std::locale::classic()); out<<std::setprecision(12);
  out<<"{\"source\":"<<json_string(source)<<",\"trigger\":"<<json_string(source)<<",\"departure_pose_source\":\"real_localization\",\"attempt_sequence\":"<<attempt<<",\"feasible\":"<<(d.feasible?"true":"false")
     <<",\"departure_pose\":"<<pose_json(d.departure)<<",\"goal_pose\":"<<pose_json(d.goal)
     <<",\"fixed_terminal_straight\":"<<(d.fixed_terminal_straight?"true":"false")
     <<",\"terminal_straight_remaining_m\":"<<d.terminal_straight_remaining
     <<",\"selected_completion_remaining_m\":"<<d.selected_completion_remaining
     <<",\"completion_pose\":"<<pose_json(d.completion_pose)<<",\"curve_length_m\":"<<d.curve_length
     <<",\"failure_reason\":"<<json_string(d.failure_reason)
     <<",\"relative_error\":{\"longitudinal_m\":"<<d.errors.longitudinal<<",\"lateral_m\":"<<d.errors.lateral
     <<",\"distance_m\":"<<d.errors.distance<<",\"heading_rad\":"<<d.errors.heading<<",\"heading_deg\":"<<d.errors.heading*180/3.14159265358979323846<<'}'
     <<",\"algorithm\":"<<json_string(d.algorithm)
     <<",\"initial_curvature_per_m\":"<<d.initial_curvature<<",\"maximum_curvature_per_m\":"<<d.maximum_curvature
     <<",\"maximum_steering_gradient_rad_per_m\":"<<d.maximum_steering_gradient<<",\"inflections\":"<<d.inflections
     <<",\"planning_max_steering_rad\":"<<d.planning_steering_limit
     <<",\"curvature_limit_per_m\":"<<d.curvature_limit<<",\"search\":{\"adaptive\":"<<(d.adaptive?"true":"false")
     <<",\"lower_m\":"<<d.search_lower<<",\"upper_m\":"<<d.search_upper<<",\"step_m\":"<<d.search_step
     <<",\"preferred_point_m\":"<<d.preferred_point<<",\"curvature_samples\":"<<d.curvature_samples<<'}';
  if(!d.feasible && d.has_candidate) {
    const auto &c=d.best_candidate;
    out<<",\"closest_candidate\":{\"point_m\":"<<c.point<<",\"maximum_curvature_per_m\":"<<c.maximum_curvature
       <<",\"entry_lateral_m\":"<<c.entry_lateral<<",\"entry_heading_deg\":"<<c.entry_heading_deg
       <<",\"constraint_ratios\":{\"curvature\":"<<c.curvature_ratio<<",\"lateral\":"<<c.lateral_ratio
       <<",\"heading\":"<<c.heading_ratio<<",\"score\":"<<c.score<<"},\"feasible\":"<<(c.feasible?"true":"false")<<'}';
  }
  out<<'}'; return out.str();
}
std::string path_snapshot_json(const PrealignmentPath &path,double depth,double wheelbase,const std::string &map,unsigned version) {
  const auto &d=path.diagnostic;const auto &goal=d.goal;
  const Pose face{goal[0]+depth*std::cos(goal[2]),goal[1]+depth*std::sin(goal[2]),goal[2]};
  std::ostringstream out;out.imbue(std::locale::classic());out<<std::setprecision(12);
  out<<"{\"version\":"<<version<<",\"map\":"<<json_string(map)<<",\"algorithm\":"<<json_string(d.algorithm)
     <<",\"valid\":"<<(path.feasible?"true":"false")<<",\"terminal_straight_m\":"<<path.prepoint
     <<",\"maximum_curvature_per_m\":"<<path.maximum_curvature
     <<",\"maximum_steering_rad\":"<<std::atan(path.maximum_curvature*wheelbase)
     <<",\"maximum_steering_gradient_rad_per_m\":"<<d.maximum_steering_gradient<<",\"inflections\":"<<d.inflections
     <<",\"completion_pose\":"<<pose_json(d.completion_pose)<<",\"rack_face_pose\":"<<pose_json(face)
     <<",\"goal_pose\":"<<pose_json(goal)<<",\"points\":[";
  bool first=true;for(const auto &p:path.sample()) {if(!first)out<<',';first=false;
    out<<"{\"pose\":"<<pose_json(p.pose)<<",\"remaining_m\":"<<p.remaining<<",\"curvature_per_m\":"<<p.curvature<<'}';}
  out<<"]}";return out.str();
}
}
GoalErrors goal_errors(const Pose &pose,const Pose &goal) {
  const double nx=-std::cos(goal[2]),ny=-std::sin(goal[2]),dx=goal[0]-pose[0],dy=goal[1]-pose[1];
  return {dx*nx+dy*ny,-dx*ny+dy*nx,std::hypot(dx,dy),wrap(goal[2]-pose[2])};
}
SpeedPlan plan_speed(const YAML::Node &c,double remaining,bool boost) {
  if(!std::isfinite(remaining)) throw std::invalid_argument("nonfinite remaining distance");
  const auto p=c["speed_planning"],stages=p["stages"];
  const double maximum=std::min({get(c["motion_profile"],"220"),get(c["hardware"],"max_speed_mps"),get(c["pose_prediction"],"max_center_speed_mps")});
  if(!stages.IsSequence() || stages.size()==0) throw std::invalid_argument("empty speed stages");
  std::vector<double> speeds;
  std::size_t index=stages.size()-1;
  bool found=false;
  for(std::size_t i=0;i<stages.size();++i) {
    auto stage=stages[i];
    double speed=std::min(get(stage,"speed_mps"),maximum);
    if(!boost && stage["fallback_speed_mps"]) speed=std::min(speed,get(stage,"fallback_speed_mps"));
    speeds.push_back(speed);
    if(!found && remaining>get(stage,"min_distance_m")) { index=i; found=true; }
  }
  const double a=get(c["motion_profile"],"604"),reaction=get(c["hardware"],"telemetry_timeout_s");
  const double margin=get(p,"braking_margin_m")+speeds[index]*reaction;
  double cap=speeds[index];
  for(std::size_t i=index+1;i<stages.size();++i) {
    const double boundary=get(stages[i-1],"min_distance_m"),gap=std::max(0.,remaining-boundary-margin);
    cap=std::min(cap,std::sqrt(speeds[i]*speeds[i]+2*a*gap));
  }
  const double stop=std::sqrt((a*reaction)*(a*reaction)+2*a*std::max(0.,remaining))-a*reaction;
  return {stages[index],index,speeds[index],std::min(cap,stop),stop,
    std::min({get(c["motion_profile"],"224"),get(stages[index],"turn_speed_mps"),speeds[index]}),0};
}
SpeedPlan plan_adaptive_speed(const YAML::Node &c,double remaining,double quality,bool boost) {
  if(!std::isfinite(quality) || quality<0 || quality>1) throw std::invalid_argument("invalid speed quality");
  auto base=plan_speed(c,remaining,boost);
  const auto t=c["speed_planning"]["adaptive_speed"];
  const double maximum=std::min({get(c["motion_profile"],"220"),get(c["hardware"],"max_speed_mps"),get(c["pose_prediction"],"max_center_speed_mps")});
  std::vector<std::pair<double,double>> knots{{0,0}};
  for(const auto *name:{"precision","entry","approach","cruise"})
    knots.push_back({t[std::string(name)+"_distance_m"].as<double>(),t[std::string(name)+"_speed_mps"].as<double>()});
  auto curve=[&](double distance) {
    for(std::size_t i=1;i<knots.size();++i) if(distance<=knots[i].first) {
      const auto a=knots[i-1],b=knots[i];
      return a.second+(b.second-a.second)*smooth((distance-a.first)/(b.first-a.first));
    }
    return knots.back().second;
  };
  auto requested=[&](double distance) {
    const double baseline=plan_speed(c,distance,boost).cap;
    const double height=boost?1:smooth((distance-get(t,"height_gate_remaining_m"))/get(t,"height_gate_blend_m"));
    const double fraction=quality*height,fast=std::min(maximum,curve(distance));
    return std::make_pair(baseline+fraction*std::max(0.,fast-baseline),fraction);
  };
  const auto request=requested(std::max(0.,remaining));
  const double margin=get(c["speed_planning"],"braking_margin_m")+request.first*get(c["hardware"],"telemetry_timeout_s");
  const double a=get(c["motion_profile"],"604");
  double cap=request.first;
  std::vector<double> future;
  for(const auto &k:knots) future.push_back(k.first);
  if(!boost) future.push_back(get(t,"height_gate_remaining_m"));
  for(double boundary:future) if(boundary>0 && boundary<remaining) {
    const double speed=requested(boundary).first,gap=std::max(0.,remaining-boundary-margin);
    cap=std::min(cap,std::sqrt(speed*speed+2*a*gap));
  }
  base.scheduled=request.first; base.cap=std::min({cap,base.stopping,maximum}); base.fraction=request.second;
  return base;
}
PrealignmentPath::PrealignmentPath(YAML::Node c):config_(c) { enabled=nav6_cpp::enabled(c["enabled"]); }
std::array<double,7> PrealignmentPath::curve(double remaining,double point,bool curve_side) const {
  const double length=point-start_;
  if(remaining<point || (remaining==point && !curve_side)) return {0,0,0,1};
  const double t=remaining>=start_?0:clip((remaining-start_)/length,0,1);
  if(quintic_) {
    const double a=lateral_,b=length*slope_,c=.5*length*length*initial_curvature_*std::pow(1+slope_*slope_,1.5);
    const std::array<double,6> v{a,b,c,-10*a-6*b-3*c,15*a+8*b+3*c,-6*a-3*b-c};
    double y=v[5],p=5*v[5],q=20*v[5],third=60*v[5];
    for(int i=4;i>=0;--i)y=y*t+v[i];
    for(int i=4;i>=1;--i)p=p*t+i*v[i];
    for(int i=4;i>=2;--i)q=q*t+i*(i-1)*v[i];
    for(int i=4;i>=3;--i)third=third*t+i*(i-1)*(i-2)*v[i];
    p/=length;q/=length*length;third/=length*length*length;
    const double z=1+p*p,k=q/std::pow(z,1.5);
    // Signed derivative along travelled arc length: remaining decreases while driving.
    const double dkds=-(third/std::pow(z,1.5)-3*p*q*q/std::pow(z,2.5))/std::sqrt(z);
    const double wheelbase=get(config_,"planning_wheelbase_m");
    return {y,p,k,t,dkds,wheelbase*dkds/(1+wheelbase*wheelbase*k*k),std::sqrt(z)};
  }
  const double h00=2*t*t*t-3*t*t+1,h10=t*t*t-2*t*t+t;
  const double dh00=6*t*t-6*t,dh10=3*t*t-4*t+1,d2h00=12*t-6,d2h10=6*t-4;
  const double lateral=h00*lateral_+h10*length*slope_;
  const double slope=(dh00*lateral_+dh10*length*slope_)/length;
  const double second=(d2h00*lateral_+d2h10*length*slope_)/(length*length);
  return {lateral,slope,second/std::pow(1+slope*slope,1.5),t};
}
std::array<double,3> PrealignmentPath::candidate(double point) const {
  const int samples=std::max(quintic_?1001:31,config_["curvature_samples"].as<int>());
  double maximum=0;
  for(int i=0;i<samples;++i) {
    const double remaining=fixed_terminal_straight_ && i==samples-1?point:start_+(point-start_)*i/(samples-1);
    maximum=std::max(maximum,std::abs(curve(remaining,point,fixed_terminal_straight_ && i==samples-1)[2]));
  }
  const auto entry=curve(entry_,point);
  return {maximum,entry[0],std::atan(entry[1])*180/pi};
}
PathCandidateDiagnostic PrealignmentPath::evaluate_candidate(double point) const {
  const auto values=candidate(point);
  const double lateral_limit=get(config_,"planned_entry_lateral_m");
  const double heading_limit=get(config_,"planned_entry_heading_deg");
  PathCandidateDiagnostic result;
  result.point=point; result.maximum_curvature=values[0]; result.entry_lateral=values[1]; result.entry_heading_deg=values[2];
  result.curvature_ratio=values[0]/(curvature_limit+1e-12);
  result.lateral_ratio=std::abs(values[1])/(lateral_limit+1e-12);
  result.heading_ratio=std::abs(values[2])/(heading_limit+1e-12);
  result.score=std::max({result.curvature_ratio,result.lateral_ratio,result.heading_ratio});
  result.feasible=result.score<=1;
  return result;
}
void PrealignmentPath::configure(const Pose &departure,const Pose &goal,double minimum,double entry,
                                 std::optional<double> terminal_straight_remaining,std::optional<double> initial_curvature) {
  if(terminal_straight_remaining && (!std::isfinite(*terminal_straight_remaining) || *terminal_straight_remaining<=0))
    throw std::invalid_argument("invalid terminal straight remaining distance");
  if(initial_curvature && !std::isfinite(*initial_curvature))throw std::invalid_argument("nonfinite initial curvature");
  fixed_terminal_straight_=terminal_straight_remaining.has_value();
  quintic_=fixed_terminal_straight_ && config_["algorithm"] && config_["algorithm"].as<std::string>()=="quintic_hermite";
  initial_curvature_=quintic_?initial_curvature.value_or(0.):0.;
  const auto e=goal_errors(departure,goal);
  start_=e.longitudinal; lateral_=e.lateral; entry_=entry;
  const double preferred=std::max(e.longitudinal*(1-get(config_,"progress_ratio")),minimum);
  const double tangent=get(config_,"max_initial_tangent_deg")*pi/180;
  slope_=std::tan(clip(-e.heading,-tangent,tangent));
  const double physical=std::tan(get(config_,"planning_max_steering_rad"))/get(config_,"planning_wheelbase_m");
  curvature_limit=physical*get(config_,"curvature_utilization");
  const double available=std::max(.001,start_-entry_);
  const double difficulty=std::max(std::abs(e.heading)/physical,2*std::sqrt(std::abs(e.lateral)/physical))/available;
  cross_track_gain=std::max(get(config_,"minimum_cross_track_gain"),get(config_,"base_cross_track_gain")/(1+get(config_,"cross_track_gain_reduction")*difficulty));
  correction_limit_deg=std::min(get(config_,"max_correction_limit_deg"),get(config_,"base_correction_limit_deg")+.5*std::abs(e.heading*180/pi)+5*std::min(2.,difficulty));
  prepoint=preferred; feasible=true;
  diagnostic={}; diagnostic.departure=departure; diagnostic.goal=goal; diagnostic.errors=e;
  diagnostic.algorithm=quintic_?"fixed_terminal_quintic_v3":fixed_terminal_straight_?"fixed_terminal_cubic_v2":"legacy_adaptive_cubic";
  diagnostic.initial_curvature=initial_curvature_;
  diagnostic.planning_steering_limit=get(config_,"planning_max_steering_rad");
  diagnostic.curvature_limit=curvature_limit; diagnostic.preferred_point=preferred;
  diagnostic.planned_entry_lateral=get(config_,"planned_entry_lateral_m");
  diagnostic.planned_entry_heading_deg=get(config_,"planned_entry_heading_deg");
  diagnostic.adaptive=nav6_cpp::enabled(config_["adaptive_enabled"]);
  diagnostic.curvature_samples=std::max(quintic_?1001:31,config_["curvature_samples"].as<int>());
  if(fixed_terminal_straight_) {
    prepoint=*terminal_straight_remaining;
    diagnostic.fixed_terminal_straight=true; diagnostic.terminal_straight_remaining=prepoint;
    diagnostic.adaptive=false; diagnostic.preferred_point=prepoint;
    diagnostic.search_lower=diagnostic.search_upper=prepoint;
    diagnostic.selected_completion_remaining=prepoint;
    diagnostic.completion_pose={goal[0]+prepoint*std::cos(goal[2]),goal[1]+prepoint*std::sin(goal[2]),goal[2]};
    diagnostic.curve_length=std::max(0.,start_-prepoint);
    diagnostic.has_candidate=true;
    if(start_<=prepoint+1e-12) {
      // Already in the terminal region: no replacement curve or division by a zero length.
      diagnostic.best_candidate.point=prepoint; diagnostic.best_candidate.feasible=true;
      maximum_curvature=0; feasible=true; active=false;
    } else {
      diagnostic.best_candidate=evaluate_candidate(prepoint);
      maximum_curvature=diagnostic.best_candidate.maximum_curvature;
      const bool enough_length=start_-prepoint+1e-12>=get(config_,"minimum_curve_length_m");
      feasible=diagnostic.best_candidate.feasible && enough_length;
      diagnostic.best_candidate.feasible=feasible;
      if(!enough_length) diagnostic.failure_reason="insufficient_curve_length";
      else if(!feasible) diagnostic.failure_reason="curvature_or_entry_constraints";
      active=enabled && feasible;
    }
    diagnostic.maximum_curvature=maximum_curvature;
    if(active && quintic_) {
      int previous_sign=0;
      for(int i=0;i<=1000;++i) {
        const auto v=curve(start_+(prepoint-start_)*i/1000,prepoint,true);
        diagnostic.maximum_steering_gradient=std::max(diagnostic.maximum_steering_gradient,std::abs(v[5]));
        const int sign=v[2]>1e-7?1:v[2]<-1e-7?-1:0;
        if(sign && previous_sign && sign!=previous_sign)++diagnostic.inflections;
        if(sign)previous_sign=sign;
      }
    }
    diagnostic.feasible=feasible;
    return;
  }
  if(nav6_cpp::enabled(config_["adaptive_enabled"])) {
    const double lower=std::max(0.,get(config_,"minimum_completion_remaining_m"));
    const double upper=std::min(preferred,start_-get(config_,"minimum_curve_length_m"));
    const double step=get(config_,"candidate_step_m");
    diagnostic.search_lower=lower; diagnostic.search_upper=upper; diagnostic.search_step=step;
    prepoint=lower;
    auto consider=[&](double point) {
      const auto value=evaluate_candidate(point);
      const double preferred_distance=std::abs(point-preferred);
      const double best_preferred_distance=diagnostic.has_candidate?std::abs(diagnostic.best_candidate.point-preferred):INFINITY;
      if(!diagnostic.has_candidate || value.score<diagnostic.best_candidate.score-1e-12 ||
         (std::abs(value.score-diagnostic.best_candidate.score)<=1e-12 &&
          (preferred_distance<best_preferred_distance-1e-12 || (std::abs(preferred_distance-best_preferred_distance)<=1e-12 && point<diagnostic.best_candidate.point)))) {
        diagnostic.best_candidate=value; diagnostic.has_candidate=true;
      }
      return value.feasible;
    };
    feasible=consider(lower);
    for(double point=upper;point>=lower-1e-12;point-=step) {
      const double candidate_point=std::max(lower,point);
      const bool candidate_feasible=consider(candidate_point);
      if(candidate_feasible) { prepoint=candidate_point; feasible=true; break; }
    }
  }
  maximum_curvature=candidate(prepoint)[0];
  diagnostic.selected_completion_remaining=prepoint;
  diagnostic.completion_pose={goal[0]+prepoint*std::cos(goal[2]),goal[1]+prepoint*std::sin(goal[2]),goal[2]};
  diagnostic.curve_length=std::max(0.,start_-prepoint);
  diagnostic.feasible=feasible;
  active=enabled && start_>0 && start_-prepoint>=get(config_,"minimum_curve_length_m") && feasible;
}
PathReference PrealignmentPath::reference(double remaining,double lookahead) const {
  if(!active || remaining<=prepoint) return {};
  const auto now=curve(remaining,prepoint),preview=curve(std::max(prepoint,remaining-lookahead),prepoint);
  return {now[0],std::atan(now[1]),std::atan(get(config_,"planning_wheelbase_m")*(quintic_?now[2]:preview[2])),now[3],now[2],now[4],now[5]};
}
std::vector<PathPoint> PrealignmentPath::sample(double spacing) const {
  if(!std::isfinite(spacing) || spacing<=0)throw std::invalid_argument("invalid path sample spacing");
  std::vector<PathPoint> out;
  if(!feasible)return out;
  const auto &g=diagnostic.goal;
  double largest_slope=0;
  if(active)for(int i=0;i<=1000;++i)largest_slope=std::max(largest_slope,std::abs(curve(start_+(prepoint-start_)*i/1000,prepoint,true)[1]));
  const double begin=std::max(0.,start_);
  const auto append=[&](double remaining) {
    const auto v=active?curve(remaining,prepoint):std::array<double,7>{};
    out.push_back({{g[0]+remaining*std::cos(g[2])-v[0]*std::sin(g[2]),g[1]+remaining*std::sin(g[2])+v[0]*std::cos(g[2]),wrap(g[2]+std::atan(v[1]))},remaining,v[2],v[5]});
  };
  if(active && begin>prepoint) {
    const int count=std::max(1,static_cast<int>(std::ceil((begin-prepoint)*std::sqrt(1+largest_slope*largest_slope)/spacing)));
    for(int i=0;i<count;++i)append(begin+(prepoint-begin)*i/count);
  }
  const double straight_begin=std::min(begin,prepoint);
  const int count=std::max(1,static_cast<int>(std::ceil(straight_begin/spacing)));
  for(int i=0;i<=count;++i)append(straight_begin*(1.-double(i)/count));
  return out;
}
double PrealignmentPath::steering_speed_cap(double remaining,double preview,double rate,double deceleration) const {
  if(!active || !quintic_ || remaining<=prepoint)return INFINITY;
  double cap=INFINITY,distance=0;
  const double begin=std::min(remaining,start_),end=std::max(prepoint,begin-std::max(.1,preview));
  auto previous=curve(begin,prepoint,true);
  const int samples=std::max(20,static_cast<int>(std::ceil((begin-end)/.02)));
  for(int i=0;i<=samples;++i) {
    const double r=begin+(end-begin)*i/samples;const auto v=curve(r,prepoint,true);
    if(i)distance+=(begin-end)/samples*(previous[6]+v[6])*.5;
    if(std::abs(v[5])>1e-9) {
      const double local=rate*get(config_,"steering_rate_budget_ratio")/std::abs(v[5]);
      cap=std::min(cap,std::sqrt(local*local+2*deceleration*distance));
    }
    previous=v;
  }
  return cap;
}
PID::PID(double p,double i,double d,double cap,double filter):kp(p),ki(i),kd(d),limit(cap),filter_s(filter) {}
void PID::reset() { integral_=0; derivative_=0; previous_.reset(); }
double PID::update(double error,double dt) {
  dt=clip(dt,.001,.3);
  const double raw=previous_?(error-*previous_)/dt:0;
  derivative_+=dt/(filter_s+dt)*(raw-derivative_);
  const double candidate=integral_+error*dt,output=kp*error+ki*candidate+kd*derivative_;
  if(std::abs(output)<=limit || output*error<0) integral_=candidate;
  previous_=error;
  return clip(kp*error+ki*integral_+kd*derivative_,-limit,limit);
}
SteeringController::SteeringController(YAML::Node c):path(c["prealignment"]),config_(c),
  speed_pid_(get(c["servo"],"longitudinal_kp"),get(c["servo"],"longitudinal_ki"),get(c["servo"],"longitudinal_kd"),get(c["motion_profile"],"220"),get(c["servo"],"derivative_filter_s")),
  heading_pid_(get(c["servo"],"heading_kp"),get(c["servo"],"heading_ki"),get(c["servo"],"heading_kd"),get(c["servo"],"max_steering_rad"),get(c["servo"],"derivative_filter_s")) {}
void SteeringController::reset() { speed_pid_.reset(); heading_pid_.reset(); speed=0; steering=0; quality_=0; }
SteeringCommand SteeringController::update(const Pose &pose,const Pose &goal,double dt,bool boost) {
  const auto e=goal_errors(pose,goal);
  const auto s=config_["servo"],p=config_["motion_profile"],planning=config_["speed_planning"],t=planning["adaptive_speed"];
  const bool adaptive=enabled(planning["enabled"]),smooth_speed=adaptive && enabled(t["enabled"]);
  auto profile=plan_speed(config_,e.longitudinal,boost);
  const auto stage=adaptive?profile.stage:s;
  if(adaptive) { speed_pid_.kp=get(stage,"longitudinal_kp"); heading_pid_.kp=get(stage,"heading_kp"); heading_pid_.kd=get(stage,"heading_kd"); }
  const double lookahead=get(stage,"lookahead_m"),rate=get(stage,"steering_rate_rps");
  const auto ref=path.reference(e.longitudinal,lookahead);
  reference_steering=ref.feedforward;
  const double gain=path.active?path.cross_track_gain:get(s,"cross_track_gain");
  const double correction_limit=(path.active?path.correction_limit_deg:get(s,"cross_track_correction_limit_deg"))*pi/180;
  const double correction=clip(std::atan2(gain*(e.lateral-ref.lateral),lookahead),-correction_limit,correction_limit);
  const double steering_error=wrap(e.heading+ref.heading+correction),maximum=get(s,"max_steering_rad");
  const double feedback=get(s,"steering_sign")*heading_pid_.update(steering_error,dt);
  const double wanted=clip(feedback+ref.feedforward,-maximum,maximum);
  steering=clip(wanted,steering-rate*dt,steering+rate*dt);
  const double demand=std::max(std::abs(wanted),std::abs(steering));
  if(smooth_speed) {
    double desired=1;
    for(const auto &v:std::vector<std::pair<std::string,double>>{{"lateral",std::abs(e.lateral)},{"heading",std::abs(e.heading*180/pi)},{"steering",demand*180/pi}}) {
      const std::string suffix=v.first=="lateral"?"_m":"_deg";
      const double full=t["full_"+v.first+suffix].as<double>(),slow=t["slow_"+v.first+suffix].as<double>();
      desired=std::min(desired,1-smooth((v.second-full)/(slow-full)));
    }
    quality_=std::min(desired,quality_+dt/get(t,"quality_rise_time_s"));
    profile=plan_adaptive_speed(config_,e.longitudinal,quality_,boost);
    const double precision=1-smooth((e.longitudinal-get(t,"precision_distance_m"))/(get(t,"entry_distance_m")-get(t,"precision_distance_m")));
    speed_pid_.kp=get(stage,"longitudinal_kp")+precision*profile.fraction*std::max(0.,get(t,"precision_longitudinal_kp")-get(stage,"longitudinal_kp"));
  }
  double limit=get(p,"220");
  speed_limit_source="wheel_profile";
  if(adaptive) {
    limit=profile.cap;
    speed_limit_source=profile.stopping<=profile.cap+1e-9?"stopping_envelope":"distance_alignment_schedule";
    if(smooth_speed) {
      const double fraction=smooth((demand*180/pi-get(t,"full_steering_deg"))/(get(t,"slow_steering_deg")-get(t,"full_steering_deg")));
      const double turn=limit+fraction*(std::min(limit,profile.turn)-limit);
      const double curvature=std::abs(std::tan(demand))/get(config_["prealignment"],"planning_wheelbase_m");
      const double lateral_limit=std::sqrt(get(t,"max_lateral_accel_mps2")/std::max(curvature,1e-9));
      if(turn<limit-1e-9) speed_limit_source="turn_speed";
      if(lateral_limit<std::min(limit,turn)-1e-9) speed_limit_source="lateral_acceleration";
      limit=std::min({limit,turn,lateral_limit});
    } else if(std::abs(steering)>maximum*.65) limit=std::min(limit,profile.turn);
    speed_pid_.limit=limit;
  } else {
    if(e.longitudinal<=get(p,"610")) limit=std::min(limit,get(p,"614"));
    if(e.longitudinal<=get(p,"618")) limit=std::min(limit,get(p,"61c"));
    if(std::abs(steering)>maximum*.65) limit=std::min(limit,get(p,"224"));
  }
  {
    const double center_cap=get(config_["pose_prediction"],"max_center_speed_mps"),wheel_cap=get(config_["hardware"],"max_speed_mps")*std::cos(demand);
    if(center_cap<=limit+1e-9) speed_limit_source="center_speed";
    if(wheel_cap<std::min(limit,center_cap)-1e-9) speed_limit_source="steering_wheel_speed";
    limit=std::min({limit,center_cap,wheel_cap});
    speed_pid_.limit=limit;
  }
  turning_speed_cap=path.steering_speed_cap(e.longitudinal,lookahead,rate,get(p,"604"));
  turning_rate_limited=turning_speed_cap<limit;
  if(turning_rate_limited)speed_limit_source="path_steering_rate";
  limit=std::min(limit,turning_speed_cap);speed_pid_.limit=limit;
  const double wanted_speed=clip(speed_pid_.update(std::max(0.,e.longitudinal),dt),0,limit);
  speed=clip(wanted_speed,std::max(0.,speed-get(p,"604")*dt),speed+get(p,"600")*dt);
  if(adaptive || enabled(config_["pose_prediction"]["enabled"])) speed=std::min(speed,limit);
  return {speed,steering,rate,limit,e};
}

HeightStability::HeightStability(double low,double high,double duration,double span,std::size_t count):
  low_(low),high_(high),duration_(duration),span_(span),count_(count) {
  if(low<0 || high<low || duration<=0 || span<0 || count<3) throw std::invalid_argument("invalid height stability configuration");
}
void HeightStability::reset() { samples_.clear(); }
bool HeightStability::stable() const {
  if(samples_.size()<count_ || samples_.back().first-samples_.front().first+1e-12<duration_) return false;
  auto range=std::minmax_element(samples_.begin(),samples_.end(),[](auto a,auto b){return a.second<b.second;});
  return range.second->second-range.first->second<=span_+1e-12;
}
bool HeightStability::update(double now,double height) {
  if(!std::isfinite(now) || !std::isfinite(height)) { reset(); throw std::invalid_argument("nonfinite height observation"); }
  if(height<low_-1e-12 || height>high_+1e-12) { reset(); return false; }
  if(!samples_.empty() && now<samples_.back().first) reset();
  if(!samples_.empty() && now==samples_.back().first) {
    if(height==samples_.back().second) return stable();
    reset();
  }
  samples_.push_back({now,height});
  while(samples_.size()>1) {
    const auto range=std::minmax_element(samples_.begin(),samples_.end(),[](auto a,auto b){return a.second<b.second;});
    if(range.second->second-range.first->second<=span_+1e-12) break;
    samples_.pop_front();
  }
  while(samples_.size()>count_ && now-samples_[1].first+1e-12>=duration_) samples_.pop_front();
  return stable();
}
Mission::Mission(const Config &c,PathDiagnosticCallback path_diagnostic):config_(c),path_diagnostic_(std::move(path_diagnostic)),tracker_(c.mission),steering_(c.mission) {}
bool Mission::fork_lowered(const VehicleSample &sample) const {
  const auto h=config_.mission["hardware"];
  return std::isfinite(sample.height) && sample.height>=get(h,"lowered_height_min_m")-1e-12 &&
    sample.height<=get(h,"lowered_height_max_m")+1e-12;
}
void Mission::validate_sample(double now,const VehicleSample &s) {
  const auto c=config_.mission,h=c["hardware"],g=c["runtime_guards"];
  const double cache_age=h["status_cache_max_age_s"]?h["status_cache_max_age_s"].as<double>():get(h,"telemetry_timeout_s");
  const double status_received=s.status_received>0?s.status_received:s.received;
  const double pose_received=s.pose_received>0?s.pose_received:s.received;
  const double motion_age=enabled(c["pose_prediction"]["enabled"])?cache_age:get(h,"feedback_max_age_s");
  const double height_requested=s.height_requested>0?s.height_requested:s.requested;
  if(!std::isfinite(now) || now-status_received < -get(g,"future_telemetry_tolerance_s") ||
     now-status_received>cache_age || now-pose_received < -get(g,"future_telemetry_tolerance_s") ||
     now-pose_received>motion_age || now-s.height_received < -get(g,"future_telemetry_tolerance_s") ||
     now-s.height_received>motion_age || s.height_received-height_requested>get(h,"telemetry_timeout_s"))
    throw std::runtime_error("vehicle telemetry stale");
  if(s.has_motion_feedback && (!std::isfinite(s.motion_received) || now-s.motion_received>motion_age)) throw std::runtime_error("motion feedback stale");
  for(double v:{s.pose[0],s.pose[1],s.pose[2],s.height,s.linear,s.angular,s.requested,s.received,
                s.status_requested,status_received,s.pose_requested,pose_received,height_requested,s.height_received})
    if(!std::isfinite(v)) throw std::runtime_error("nonfinite telemetry");
  if(s.height<0 || s.height>get(g,"max_fork_height_m")) throw std::runtime_error("fork height outside observation bounds");
  if(s.map_name.empty()) throw std::runtime_error("empty SLAM map");
  if(!previous_) { started_=now; map_name_=s.map_name; last_xy_change_=pose_time(s); }
  if(s.map_name!=map_name_) throw std::runtime_error("SLAM map changed");
  if(now-started_>get(c,"max_duration_s")) throw std::runtime_error("mission duration exceeded");
  if(previous_ && pose_time(s)==pose_time(*previous_)) {
    if(s.pose!=previous_->pose) throw std::runtime_error("real pose changed without new timestamp");
    return; // Cached repetitions never count as travel or stall observations.
  }
  if(previous_) {
    const auto &p=*previous_;
    if(pose_time(s)<pose_time(p)) throw std::runtime_error("pose time moved backwards");
    const double dx=s.pose[0]-p.pose[0],dy=s.pose[1]-p.pose[1],translation=std::hypot(dx,dy);
    const auto guard=c["pose_jump_guard"];
    const double speed=std::min(std::max(std::abs(s.linear),std::abs(p.linear)),get(h,"max_speed_mps"));
    const double interval=clip(pose_time(s)-last_xy_change_,get(guard,"min_update_interval_s"),get(guard,"max_update_interval_s"));
    const double allowance=speed>get(h,"stop_speed_mps")?speed+get(guard,"speed_margin_mps"):0;
    const double limit=enabled(guard["enabled"])?std::min(get(guard,"hard_limit_m"),get(c,"max_pose_jump_m")+allowance*interval):get(c,"max_pose_jump_m");
    const double lateral=std::abs(-std::sin(p.pose[2])*dx+std::cos(p.pose[2])*dy);
    if(translation>limit || lateral>get(c,"max_pose_jump_m") || std::abs(wrap(s.pose[2]-p.pose[2]))>get(c,"max_pose_jump_deg")*pi/180)
      throw std::runtime_error("SLAM pose jump");
    if(dx!=0 || dy!=0) last_xy_change_=pose_time(s);
    path_m_+=translation;
  }
  if(path_m_>get(c,"max_travel_m")) throw std::runtime_error("cumulative travel exceeded");
  if(std::abs(s.linear)<=get(g,"pose_stall_motion_speed_mps") || !anchor_ ||
    std::hypot(s.pose[0]-(*anchor_)[0],s.pose[1]-(*anchor_)[1])>get(g,"pose_stall_min_translation_m") ||
    std::abs(wrap(s.pose[2]-(*anchor_)[2]))>get(g,"pose_stall_min_yaw_rad")) { anchor_=s.pose; anchor_at_=pose_time(s); }
  if(std::abs(s.linear)>get(g,"pose_stall_motion_speed_mps") && pose_time(s)-anchor_at_>get(c,"pose_stall_s")) throw std::runtime_error("SLAM pose stalled while moving");
  previous_=s;
}
void Mission::configure_path(const std::string &source) {
  if(!departure_ || !target) return;
  const double entry=get(config_.lidar["pickup"],"insertion_depth_m")+get(config_.mission,"entry_front_clearance_m");
  const double terminal=get(config_.lidar["pickup"],"insertion_depth_m")+
    get(config_.mission["prealignment"],"terminal_straight_front_clearance_m");
  steering_.path.configure(*departure_,target->target.goal,entry+get(config_.mission["prealignment"],"gate_margin_m"),entry,terminal,replan_initial_curvature_);
  ++path_attempt_sequence_;
  if(path_diagnostic_) path_diagnostic_(steering_.path.diagnostic,source,path_attempt_sequence_);
  if(steering_.path.enabled && !steering_.path.feasible) throw std::runtime_error("no curvature-feasible pickup path");
}
MissionCommand Mission::zero() {
  steering_.speed=0;steering_.reset_errors();return {0,steering_.steering,get(config_.mission["hardware"],"steering_rate_rps"),false,false};
}
bool Mission::inside_goal() const {
  const auto c=config_.mission,g=c["goal_tolerance"];
  if(enabled(g["enabled"])) return std::abs(errors.longitudinal)<=get(g,"longitudinal_m")+1e-12 && std::abs(errors.lateral)<=get(g,"lateral_m")+1e-12;
  return errors.distance<=get(c,"position_tolerance_m")+1e-12;
}
void Mission::freeze(double now,const VehicleSample &sample) {
  if(frozen || !target || target->map_name!=map_name_) throw std::runtime_error("invalid freeze state");
  const auto c=config_.mission,h=c["hardware"];
  const double height=get(c,"detect_height_m");
  if(sample.height<height-get(h,"startup_height_lower_tolerance_m")-1e-12 || sample.height>height+get(h,"startup_height_upper_tolerance_m")+1e-12)
    throw std::runtime_error("fork left detection window before freeze");
  frozen=true; lower_started_=now; lower_initial_=sample.height; lowered_=fork_lowered(sample); boost_=false; phase="FROZEN_LOWER"; steering_.reset_errors();
}
void Mission::feedback_recovery() {
  contact_count_=0;contact_first_=0;contact_last_=0;contact_confirmed_=false;
  boost_=false;
  if(frozen && lowered_ && lower_recheck_==0) lower_recheck_=previous_time_;
  lowered_=false;
}
void Mission::resume_feedback() { steering_.speed=0;steering_.reset_errors(); settle_samples_=0;last_settle_sample_=0;settle_at_=0; stop_at_=0; previous_time_=0; }
void Mission::resume_soft_pause(double began,double ended) {
  const bool complete=phase=="COMPLETE";
  const bool completed_contact=complete && contact_confirmed_;
  // Extend budgets by their actual overlap, never move a telemetry timestamp.
  for(double *start:{&started_,&lower_started_,&lower_recheck_,&sensor_wait_,&contact_started_})
    if(*start>0)*start+=std::max(0.,ended-std::max(began,*start));
  contact_count_=0;contact_first_=0;contact_last_=0;contact_confirmed_=false;
  // A finished contact milestone is retained; finish_pickup still reacquires
  // independent stop evidence and verifies the current contact before lifting.
  contact_confirmed_=completed_contact;
  contact_previous_.reset();contact_pose_last_=0;
  boost_=false;lowered_=false;anchor_.reset();
  resume_feedback();
  if(!frozen) {target_resume_after_=ended;tracker_.clear_candidates();sensor_wait_=ended;phase="WAIT_REACQUIRE";}
  else phase="FROZEN_LOWER";
  if(complete)phase="COMPLETE";
}
void Mission::validate_recovery(double now,const VehicleSample &s) {
  validate_sample(now,s);
  const auto c=config_.mission,h=c["hardware"];
  if(!frozen) {
    if(s.height<get(c,"detect_height_m")-get(h,"startup_height_lower_tolerance_m")-1e-12 || s.height>get(c,"detect_height_m")+get(h,"startup_height_upper_tolerance_m")+1e-12) throw std::runtime_error("fork outside detection window during recovery");
  } else {
    if(s.height<get(h,"lowered_height_min_m")-1e-12 || s.height>lower_initial_+get(h["runtime_guards"],"lower_fork_rise_limit_m")) throw std::runtime_error("fork descent invalid during recovery");
    lowered_=fork_lowered(s);
    if(now-(lower_recheck_?lower_recheck_:lower_started_)>get(c,"lower_timeout_s") && !lowered_) throw std::runtime_error("fork lowering recovery deadline");
    if(lowered_) lower_recheck_=0;
  }
}
MissionCommand Mission::step(double now,const VehicleSample &sample,const std::optional<TargetEvent> &event,bool healthy,bool pair_wait,const PoseEstimate *estimate,const std::string &rejection) {
  validate_sample(now,sample);
  const auto c=config_.mission,h=c["hardware"],g=c["runtime_guards"];
  const double dt=previous_time_==0?.1:clip(now-previous_time_,.001,.3);
  previous_time_=now;
  const bool prediction=enabled(c["pose_prediction"]["enabled"]);
  const Pose &control_pose=prediction && estimate?estimate->pose:sample.pose;
  if(prediction && !estimate) throw std::runtime_error("prediction required for motion control");
  if(!frozen && !target && now-started_>get(c,"initial_wait_s")) throw std::runtime_error("initial sensor/target wait timeout");
  if(phase=="COMPLETE") { auto action=zero(); action.done=true; return action; }
  if(enabled(c["pickup_contact"]["enabled"]) && sample.has_contact_feedback && sample.contact_input && !frozen)
    throw std::runtime_error("pickup_contact_unexpected");
  bool continuity=false;
  if(!frozen) {
    const double height=get(c,"detect_height_m");
    if(sample.height<height-get(h,"startup_height_lower_tolerance_m")-1e-12 || sample.height>height+get(h,"startup_height_upper_tolerance_m")+1e-12)
      throw std::runtime_error("fork outside live detection window");
    if(!healthy) {
      if(sensor_wait_==0) sensor_wait_=now;
      if(target && now-sensor_wait_>get(h,"feedback_recovery_timeout_s")) throw std::runtime_error("sensor feedback recovery timeout");
      const auto continuity_config=c["sensor_continuity"];
      if(pair_wait && target && enabled(continuity_config["enabled"]) && now-tracker_.supported_at<=get(continuity_config,"max_cached_target_age_s")) {
        if(sensor_wait_==0) sensor_wait_=now;
        continuity=now-sensor_wait_<=get(continuity_config,"pair_wait_s");
      }
      if(!continuity) { phase="WAIT_SENSOR"; return zero(); }
    }
    if(event && event->map_name!=map_name_) throw std::runtime_error("perception map differs from current map");
    const bool target_rejected=!rejection.empty() || (event && !target_rejection(event->target,event->map_name,tracker_.context(),c).empty());
    auto accepted=continuity?std::optional<TargetEvent>{}:tracker_.update(event,now,rejection);
    const bool target_changed=accepted && target && accepted->target.goal!=target->target.goal;
    if(accepted) target=accepted;
    if(healthy && (!target || now-tracker_.supported_at<=get(c["sensor_continuity"],"max_cached_target_age_s"))) sensor_wait_=0;
    if(target && now-tracker_.supported_at>get(c["sensor_continuity"],"max_cached_target_age_s")) {
      if(sensor_wait_==0) sensor_wait_=now;
      if(now-sensor_wait_>get(h,"feedback_recovery_timeout_s")) throw std::runtime_error("target reacquisition timeout");
      phase="WAIT_REACQUIRE"; return zero();
    }
    if(target_resume_after_>0) {
      if(tracker_.supported_at<target_resume_after_) {
        if(now-target_resume_after_>get(h,"feedback_recovery_timeout_s"))throw std::runtime_error("target reacquisition timeout after soft pause");
        phase="WAIT_REACQUIRE";return zero();
      }
      target_resume_after_=0;
    }
    if(!target) {
      if(!departure_ && now-started_>get(c,"initial_wait_s")) throw std::runtime_error("no stable initial target");
      phase="WAIT_TARGET"; return zero();
    }
    if(!departure_) {
      const auto e=goal_errors(sample.pose,target->target.goal);
      if(e.longitudinal<=0 || e.distance>get(c,"max_travel_m") || std::abs(e.heading)>get(c,"max_initial_heading_deg")*pi/180+1e-12 || std::abs(e.lateral)>get(c,"max_initial_lateral_m")+1e-12)
        throw std::runtime_error("initial target outside approach envelope");
      departure_=sample.pose;
    }
    if(replan_sequence==0 || target_changed || (!target_rejected && c["prealignment"]["algorithm"].as<std::string>()=="cubic" && pose_time(sample)>replan_pose_time_)) {
      departure_=sample.pose;
      replan_initial_curvature_=sample.has_motion_feedback?std::tan(sample.motion_feedback[1])/get(c["prealignment"],"planning_wheelbase_m"):0.;
      if(replan_sequence==0)steering_.steering=sample.has_motion_feedback?sample.motion_feedback[1]:0.;
      configure_path(replan_sequence==0?"initial_localization":target_changed?"target_update_replan":"localization_update_replan");
      if(replan_sequence==0 || (target_changed && c["prealignment"]["algorithm"].as<std::string>()=="cubic")) steering_.reset_errors();
      replan_pose_time_=pose_time(sample);++replan_sequence;
    }
    phase=accepted?"TRACK":"TRACK_CACHED";
  } else {
    if(sample.height<get(h,"lowered_height_min_m")-1e-12 || sample.height>lower_initial_+get(h["runtime_guards"],"lower_fork_rise_limit_m"))
      throw std::runtime_error("fork descent outside operating bounds");
    lowered_=fork_lowered(sample);
    if(now-(lower_recheck_?lower_recheck_:lower_started_)>get(c,"lower_timeout_s") && !lowered_) throw std::runtime_error("fork lowering timeout");
    if(lowered_) lower_recheck_=0;
  }
  errors=goal_errors(control_pose,target->target.goal);
  const auto tolerance=c["goal_tolerance"];
  const double longitudinal_limit=enabled(tolerance["enabled"])?get(tolerance,"longitudinal_m"):get(c,"position_tolerance_m");
  if(std::abs(errors.heading)>get(c,"max_tracking_heading_deg")*pi/180+1e-12 || errors.longitudinal < -longitudinal_limit-(contact_started_?get(c["pickup_contact"],"max_extra_distance_m"):0)-1e-12)
    throw std::runtime_error("tracking heading/overshoot envelope exceeded");
  const double clearance=errors.longitudinal-get(config_.lidar["pickup"],"insertion_depth_m");
  const bool low=frozen && lowered_;
  if(low && phase=="WAIT_FORK") phase="FROZEN_LOWER";
  const bool aligned=std::abs(errors.lateral)<=get(c,"entry_lateral_tolerance_m")+1e-12 && std::abs(errors.heading)<=get(c,"entry_heading_tolerance_deg")*pi/180+1e-12;
  const auto boost=c["speed_planning"]["alignment_boost"];
  const std::string prefix=boost_?"release_":"engage_";
  boost_=enabled(c["speed_planning"]["enabled"]) && enabled(boost["enabled"]) && low && phase!="SETTLE" && phase!="WAIT_FORK" &&
    std::abs(errors.lateral)<=boost[prefix+"lateral_m"].as<double>() && std::abs(errors.heading)<=boost[prefix+"heading_deg"].as<double>()*pi/180;
  if(frozen && clearance<=get(c,"entry_front_clearance_m")) {
    if(!low) { phase="WAIT_FORK"; return zero(); }
    if(!aligned) throw std::runtime_error("entry alignment blocked");
  }
  const auto contact=c["pickup_contact"];
  if(enabled(contact["enabled"])) {
    if(!sample.has_contact_feedback || sample.contact_input>1 || !std::isfinite(sample.contact_requested) || !std::isfinite(sample.contact_received) ||
       sample.contact_requested<=0 || sample.contact_received<sample.contact_requested ||
       now-sample.contact_received>get(h,"feedback_max_age_s") || sample.contact_received>now+get(g,"future_telemetry_tolerance_s"))
      throw std::runtime_error("pickup_contact_feedback_invalid");
    const bool contact_zone=low && aligned && errors.longitudinal<=get(config_.lidar["pickup"],"insertion_depth_m")+1e-12;
    if(sample.contact_input && !contact_zone) throw std::runtime_error("pickup_contact_unexpected");
    const bool near=inside_goal() && (errors.distance<=get(c,"position_tolerance_m") || errors.longitudinal<get(g,"forward_creep_min_remaining_m"));
    if(contact_zone && (sample.contact_input || contact_started_ || near)) {
      if(!contact_started_)contact_started_=now;
      if(!contact_previous_) {contact_previous_=sample.pose;contact_pose_last_=sample.pose_received;}
      if(sample.pose_received>contact_pose_last_) {
        contact_distance_+=std::hypot(sample.pose[0]-(*contact_previous_)[0],sample.pose[1]-(*contact_previous_)[1]);
        contact_previous_=sample.pose;contact_pose_last_=sample.pose_received;
      }
      if(contact_distance_>get(contact,"max_extra_distance_m")+1e-9) throw std::runtime_error("pickup_contact_distance_exceeded");
      if(now-contact_started_>get(contact,"timeout_s")) throw std::runtime_error("pickup_contact_timeout");
      const double heading_limit=get(tolerance,"heading_deg")*pi/180;
      if(std::abs(errors.lateral)>get(tolerance,"lateral_m") || std::abs(errors.heading)>heading_limit)
        throw std::runtime_error("pickup_contact_alignment_invalid");
      if(sample.contact_input) {
        phase="CONTACT_SETTLE";if(stop_at_==0)stop_at_=now;
        if(sample.contact_received>contact_last_) {
          const bool stopped=sample.has_motion_feedback && sample.motion_requested>=stop_at_ && sample.pose_requested>=stop_at_ &&
            sample.contact_requested>=stop_at_ && std::abs(sample.motion_feedback[0])<=get(contact,"stop_speed_mps") &&
            std::abs(sample.linear)<=get(contact,"stop_speed_mps") && std::abs(sample.angular)<=get(h,"stop_angular_speed_rps");
          if(stopped) {if(!contact_count_)contact_first_=sample.contact_requested;++contact_count_;}
          else {contact_count_=0;contact_first_=0;}
          contact_last_=sample.contact_received;
        }
        auto action=zero();
        if(contact_count_>=contact["stable_samples"].as<unsigned>() && sample.contact_requested-contact_first_+1e-9>=get(contact,"stable_duration_s")) {
          contact_confirmed_=true;phase="COMPLETE";action.done=true;
        }
        return action;
      }
      contact_count_=0;contact_first_=0;contact_last_=sample.contact_received;stop_at_=0;
      if(contact_distance_>=get(contact,"max_extra_distance_m")-1e-9)throw std::runtime_error("pickup_contact_distance_exceeded");
      phase="PICKUP_CONTACT";
      const double remaining=get(contact,"max_extra_distance_m")-contact_distance_;
      const double speed=std::min({get(contact,"speed_mps"),remaining/dt,std::sqrt(2*get(c["motion_profile"],"604")*remaining)});
      steering_.speed=speed;steering_.steering=0;
      return {speed,0,get(h,"steering_rate_rps"),false,false};
    }
  }
  if(frozen && !enabled(contact["enabled"])) {
    const bool inside=inside_goal();
    const double heading_limit=(enabled(tolerance["enabled"])?get(tolerance,"heading_deg"):get(c,"heading_tolerance_deg"))*pi/180;
    if((inside && errors.distance<=get(c,"position_tolerance_m")) ||
      (enabled(tolerance["enabled"]) && inside && errors.longitudinal<get(g,"forward_creep_min_remaining_m")) || phase=="SETTLE") {
      if(inside && std::abs(errors.heading)>heading_limit+1e-12) throw std::runtime_error("goal heading outside tolerance");
      phase="SETTLE"; if(stop_at_==0) stop_at_=now;
      const bool stopped=(sample.has_motion_feedback || !sample.movement) && (!sample.has_motion_feedback || std::abs(sample.motion_feedback[0])<=get(h,"stop_speed_mps")) && std::abs(sample.linear)<=get(h,"stop_speed_mps") && std::abs(sample.angular)<=get(h,"stop_angular_speed_rps");
      {
        const auto real=goal_errors(sample.pose,target->target.goal);
        const bool real_inside=enabled(tolerance["enabled"])?std::abs(real.longitudinal)<=get(tolerance,"longitudinal_m") && std::abs(real.lateral)<=get(tolerance,"lateral_m"):real.distance<=get(c,"position_tolerance_m");
        const double receipt=sample.has_motion_feedback?sample.motion_received:sample.status_received;
        const double requested=sample.has_motion_feedback?sample.motion_requested:sample.status_requested;
        const bool distinct=receipt>last_settle_sample_ && requested>=stop_at_ && sample.pose_requested>=stop_at_ && sample.height_requested>=stop_at_;
        if(distinct) {
          last_settle_sample_=receipt;
          if(stopped && real_inside && std::abs(real.heading)<=heading_limit && low) {if(settle_samples_++==0) settle_at_=requested;}
          else {settle_samples_=0;settle_at_=0;}
        }
        auto action=zero();
        if(settle_samples_>=h["stable_samples"].as<unsigned>() && requested-settle_at_>=get(c,"settle_s")) {phase="COMPLETE";action.done=true;}
        else if(now-stop_at_>get(h,"stop_timeout_s")) throw std::runtime_error("real feedback goal/stop acceptance timeout");
        return action;
      }

    }
    settle_at_=0;
    if(errors.longitudinal<get(g,"forward_creep_min_remaining_m") && !inside) throw std::runtime_error("lateral error cannot be corrected by forward creep");
    phase=low?"FINAL_APPROACH":"FROZEN_LOWER"; stop_at_=0;
  }
  const double previous_speed=steering_.speed;
  auto command=steering_.update(control_pose,target->target.goal,dt,boost_);
  if(continuity) { command.speed=std::min(command.speed,std::max(0.,previous_speed-get(c["motion_profile"],"604")*dt)); steering_.speed=command.speed; }
  if(frozen && (!low || !aligned)) {
    const double reaction=enabled(c["speed_planning"]["enabled"])?std::max(std::abs(sample.linear),steering_.speed)*std::max(0.,now-pose_time(sample)):0;
    const double gap=std::max(0.,clearance-get(c,"entry_front_clearance_m")-get(c,"entry_brake_margin_m")-reaction);
    const double limit=std::min(gap/dt,std::sqrt(2*get(c["motion_profile"],"604")*gap));
    command.speed=std::min(command.speed,limit); steering_.speed=command.speed;
    if(limit<=.0001) {
      if(low && !aligned) throw std::runtime_error("entry alignment blocked at stop line");
      command.speed=0; steering_.speed=0; phase="WAIT_FORK";
    }
  }
  bool freeze_now=false;
  if(!frozen) {
    const auto goal=target->target.goal;
    const double nx=-std::cos(goal[2]),ny=-std::sin(goal[2]);
    const auto t=config_.lidar["extrinsics"]["translation_B_from_Lu_m"];
    const double a=control_pose[2]+pi,tx=t[0].as<double>(),ty=t[1].as<double>();
    const double ox=control_pose[0]+std::cos(a)*tx-std::sin(a)*ty,oy=control_pose[1]+std::sin(a)*tx+std::cos(a)*ty;
    const double depth=get(config_.lidar["pickup"],"insertion_depth_m");
    const double radar=(goal[0]-depth*nx-ox)*nx+(goal[1]-depth*ny-oy)*ny;
    double threshold=get(c,"switch_distance_m");
    const auto early=c["speed_planning"]["early_lowering"];
    if(enabled(c["speed_planning"]["enabled"]) && enabled(early["enabled"]) && steering_.path.feasible &&
      std::abs(errors.lateral)<=get(early,"max_lateral_m") && std::abs(errors.heading)*180/pi<=get(early,"max_heading_deg") &&
      std::atan(get(c["prealignment"],"planning_wheelbase_m")*steering_.path.maximum_curvature)*180/pi<=get(early,"max_planned_steering_deg")) threshold=get(early,"radar_distance_m");
    freeze_now=!continuity && radar<=threshold;
  }
  return {command.speed,command.steering,command.steering_rate,freeze_now,false};
}
}

#include "nav6_cpp/motion_control.hpp"
#include "nav6_cpp/vehicle_runtime.hpp"
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <chrono>
#include <ctime>
namespace nav6_cpp {
MotionControl::MotionControl(const Config &config,Perception &perception,std::function<bool()> health,PersonDetectNotifier person_detect):config_(config),perception_(perception),scan_health_(std::move(health)),person_detect_(std::move(person_detect)) {}
MotionControl::~MotionControl() { cancel(); if(worker_.joinable()) worker_.join(); }
Admission MotionControl::validate(const TaskRequest &r) {
  if(r.cycles<1 || r.cycles>1000 || !std::isfinite(r.pause_seconds) || r.pause_seconds<0 || r.pause_seconds>300 ||
     !std::isfinite(r.outbound_speed_scale) || r.outbound_speed_scale<.1 || r.outbound_speed_scale>1)
    return {false,"invalid_goal: cycles=1..1000, pause=0..300, speed_scale=0.1..1"};
  return {true,"accepted"};
}
Admission MotionControl::admit(const TaskRequest &r) {
  const auto valid=validate(r); if(!valid.accepted) return valid;
  bool idle=false;
  if(!busy_.compare_exchange_strong(idle,true)) return {false,"busy: another task is reserved/running"};
  cancel_=false;
  return {true,"accepted ("+config_.motion.mode+")"};
}
void MotionControl::release_reservation() { busy_=false; }
void MotionControl::cancel() { cancel_=true; }
void MotionControl::reset_person_detect(const std::string &phase) {
  if(!person_detect_)return;
  try {person_detect_(false,phase,std::numeric_limits<double>::quiet_NaN());}
  catch(const std::exception &e) {throw std::runtime_error("person_detect reset publish failed: "+std::string(e.what()));}
  catch(...) {throw std::runtime_error("person_detect reset publish failed: unknown publication failure");}
}
void MotionControl::publish(const TaskFeedback &value,const Feedback &callback) {
  { std::lock_guard<std::mutex> lock(state_mutex_); state_=value; }
  if(callback) callback(value);
}
void MotionControl::start(const TaskRequest &r,Feedback feedback,Completion completion,CycleCompletion cycle_completion) {
  if(!busy_) throw std::logic_error("task must be reserved before start");
  if(worker_.joinable()) worker_.join();
  try {worker_=std::thread([this,r,feedback=std::move(feedback),completion=std::move(completion),cycle_completion=std::move(cycle_completion)] {
    TaskResult result;
    try { result=run(r,feedback,cycle_completion); }
    catch(const std::exception &e) {
      result.message=e.what(); result.canceled=cancel_;
      try {reset_person_detect("task_start_failed");}
      catch(const std::exception &reset) {result.message+="; "+std::string(reset.what());}
    }
    perception_.disable();
    { std::lock_guard<std::mutex> lock(state_mutex_);
      completed_=result.completed_cycles; message_=result.message; result_=result.canceled?"canceled":result.success?"complete":"failed";
      if(result.failed_stage.empty() && !result.success) result.failed_stage=state_.stage;
      state_.stage=result.canceled?"CANCELED":result.success?"COMPLETE":"FAILED";
    }
    if(completion) { try { completion(result); } catch(...) {} }
    busy_=false;
  });} catch(const std::exception &e) {
    const std::string reason=e.what();
    try {reset_person_detect("task_start_failed");}
    catch(const std::exception &reset) {throw std::runtime_error(reason+"; "+reset.what());}
    throw;
  }
}
std::string MotionControl::json() const {
  std::lock_guard<std::mutex> lock(state_mutex_); std::ostringstream out; out.imbue(std::locale::classic()); out<<std::setprecision(12);
  out<<"{\"mode\":"<<json_string(config_.motion.mode)<<",\"return_mode\":"<<json_string(config_.return_route["mode"].as<std::string>())<<",\"busy\":"<<(busy_?"true":"false")<<",\"stage\":"<<json_string(state_.stage)
     <<",\"cycle\":"<<state_.cycle<<",\"progress\":"<<state_.progress<<",\"completed_cycles\":"<<completed_<<",\"result\":"<<json_string(result_)
     <<",\"return_controller_completed\":"<<(return_controller_completed_?"true":"false")<<",\"return_stop_verified\":"<<(return_stop_verified_?"true":"false")<<",\"message\":"<<json_string(message_)<<",\"record_path\":"<<json_string(record_path_)<<",\"vehicle\":"<<(vehicle_?sample_json(*vehicle_):"null")<<",\"origin\":"<<(origin_?sample_json(*origin_):"null")<<",\"target\":";
  if(accepted_target_) { const auto &e=*accepted_target_;out<<"{\"pose_head_map\":["<<e.target.goal[0]<<','<<e.target.goal[1]<<','<<e.target.goal[2]<<"],\"sequence\":"<<e.sequence<<",\"map\":"<<json_string(e.map_name)<<'}'; } else out<<"null";
  out<<",\"pickup_arrival\":"<<pickup_arrival_json_<<",\"return_reference\":"<<return_reference_json_<<",\"estimate\":"<<(estimate_?estimate_json(*estimate_):"null")<<",\"replan_sequence\":"<<replan_sequence_
     <<",\"planned_path\":"<<planned_path_json_<<",\"path_frozen\":"<<(path_frozen_?"true":"false")
     <<",\"reference_steering_rad\":"<<reference_steering_<<",\"turning_rate_limited\":"<<(turning_rate_limited_?"true":"false")
     <<",\"turning_speed_cap_mps\":"<<(std::isfinite(turning_speed_cap_)?std::to_string(turning_speed_cap_):"null")<<",\"actual_trajectory\":[";
  bool first=true;for(const auto &p:actual_trajectory_) {if(!first)out<<',';first=false;out<<pose_json(p);}
  out<<"]}";return out.str();
}
TaskResult MotionControl::run(const TaskRequest &request,const Feedback &feedback,const CycleCompletion &cycle_completion) {
  TaskResult result; TaskFeedback status;
  const auto now=std::chrono::system_clock::now();
  const auto timestamp=std::chrono::system_clock::to_time_t(now);
  std::tm local{};
  if(!localtime_r(&timestamp,&local)) throw std::runtime_error("cannot format task record timestamp");
  std::ostringstream name; name<<"run_"<<std::put_time(&local,"%Y%m%d%H%M%S");
  const auto root=std::filesystem::path(config_.motion.record_directory);
  std::filesystem::create_directories(root);
  auto directory=root/name.str();
  for(unsigned suffix=0;!std::filesystem::create_directory(directory);) {
    if(++suffix>1000)throw std::runtime_error("too many task record directory collisions");
    directory=root/(name.str()+"_"+std::to_string(suffix));
  }
  std::ofstream events(directory/"events.jsonl");
  if(!events) throw std::runtime_error("cannot open task record file");
  { std::lock_guard<std::mutex> lock(state_mutex_); record_path_=directory.string(); message_.clear(); completed_=0; vehicle_.reset(); origin_.reset(); accepted_target_.reset(); pickup_arrival_json_="null"; estimate_.reset();replan_sequence_=0; result_="running";
    return_controller_completed_=false;return_stop_verified_=false;planned_path_json_="null";return_reference_json_="null";visible_path_version_=0;path_frozen_=false;actual_trajectory_.clear();reference_steering_=0;turning_rate_limited_=false;turning_speed_cap_=0; }
  std::mutex events_mutex;
  const auto log=[&](const std::string &event,const std::string &fields) {
    std::lock_guard<std::mutex> lock(events_mutex);
    events<<"{\"monotonic\":"<<std::setprecision(16)<<steady_seconds()<<",\"event\":"<<json_string(event)<<",\"data\":"<<fields<<"}\n"; events.flush();
    if(!events) throw std::runtime_error("task record write failed");
    if(event=="table_return_route_submitted" || event=="return_reference_trajectory") {
      std::lock_guard<std::mutex> state_lock(state_mutex_);return_reference_json_=fields;
    }
  };
  bool reset_attempted=false;
  const auto reset_person=[&](const std::string &phase) {
    reset_attempted=true;
    const auto fields="{\"value\":false,\"phase\":"+json_string(phase)+
      ",\"distance_m\":null,\"register_480\":null,\"register_480_verified\":null";
    try {reset_person_detect(phase);}
    catch(const std::exception &e) {log("person_detect_publish_failed",fields+",\"error\":"+json_string(e.what())+"}");throw;}
    if(person_detect_)log("person_detect",fields+"}");
  };
  // Sessions join their sender before the logger and its mutex are destroyed.
  std::unique_ptr<VehicleSession> active;
  const auto observe=[&](const VehicleSample &sample) {
    if(!sample.pose_only)perception_.pose(sample);
    { std::lock_guard<std::mutex> lock(state_mutex_); vehicle_.reset();vehicle_.emplace(sample);vehicle_->status.reset(YAML::Clone(sample.status));
      if(actual_trajectory_.empty() || std::hypot(sample.pose[0]-actual_trajectory_.back()[0],sample.pose[1]-actual_trajectory_.back()[1])>=.01) {
        actual_trajectory_.push_back(sample.pose);if(actual_trajectory_.size()>12000)actual_trajectory_.pop_front();
      }
    }
  };
  const auto check=[&] { if(cancel_) throw std::runtime_error("task canceled"); };
  const auto pause=[&](double seconds) {
    const double end=steady_seconds()+seconds;
    while(steady_seconds()<end) { check(); std::this_thread::sleep_for(std::chrono::duration<double>(std::min(.02,std::max(0.,end-steady_seconds())))); }
  };
  const double task_started=steady_seconds(); double stage_started=task_started; std::string previous_stage;
  const auto stage=[&](const std::string &name,double progress=0.) {
    const double at=steady_seconds();
    if(name!=previous_stage) {
      if(!previous_stage.empty()) log("stage_timing","{\"name\":"+json_string(previous_stage)+",\"elapsed_s\":"+std::to_string(at-stage_started)+",\"task_elapsed_s\":"+std::to_string(at-task_started)+"}");
      previous_stage=name;stage_started=at;
    }
    status.stage=name; status.progress=progress; publish(status,feedback);
    log("stage","{\"name\":"+json_string(name)+",\"cycle\":"+std::to_string(status.cycle)+",\"task_elapsed_s\":"+std::to_string(at-task_started)+"}");
  };
  Mission *pause_mission=nullptr;
  std::string stage_before_pause;double progress_before_pause=0;
  const auto attach_pause=[&] {
    active->pause_observer([&](bool waiting,double began,double ended) {
      if(waiting) {stage_before_pause=status.stage;progress_before_pause=status.progress;stage("WAIT_SOFT_PAUSE",status.progress);}
      else {if(pause_mission)pause_mission->resume_soft_pause(began,ended);stage(stage_before_pause,progress_before_pause);}
    });
  };
  // Clone before scaling; YAML::Node copies otherwise share storage with the node.
  Config config=config_; config.mission=YAML::Clone(config_.mission); config.lidar=YAML::Clone(config_.lidar); config.return_route=YAML::Clone(config_.return_route);
  for(const char *key:{"220","224","614","61c"}) config.mission["motion_profile"][key]=config.mission["motion_profile"][key].as<double>()*request.outbound_speed_scale;
  config.mission["hardware"]["max_speed_mps"]=config.mission["motion_profile"]["220"].as<double>();
  for(auto s:config.mission["speed_planning"]["stages"]) for(const char *key:{"speed_mps","turn_speed_mps","fallback_speed_mps"}) if(s[key]) s[key]=s[key].as<double>()*request.outbound_speed_scale;
  for(const char *key:{"precision_speed_mps","entry_speed_mps","approach_speed_mps","cruise_speed_mps"}) config.mission["speed_planning"]["adaptive_speed"][key]=config.mission["speed_planning"]["adaptive_speed"][key].as<double>()*request.outbound_speed_scale;
  std::ofstream(directory/"effective_mission.yaml")<<YAML::Dump(config.mission)<<'\n';
  std::ofstream(directory/"effective_return.yaml")<<YAML::Dump(config.return_route)<<'\n';
  std::ofstream(directory/"effective_lidar.yaml")<<YAML::Dump(config.lidar)<<'\n';
  BatchSafety safety(config_); std::unique_ptr<LiveSessionLock> ownership;
  try {
    check(); stage("OWNERSHIP"); ownership=std::make_unique<LiveSessionLock>(config_.motion.original_project);
    stage("SCAN_PREWARM");
    const double warm=steady_seconds()+config.mission["scan_prewarm"]["ready_timeout_s"].as<double>();
    while(!scan_health_()) { if(steady_seconds()>=warm) throw std::runtime_error("no fresh scan before task preparation"); pause(.02); }
    stage("ORIGIN_BASELINE");
    active=std::make_unique<VehicleSession>(config,safety,cancel_,observe,log,config.motion.mode!="shadow",person_detect_);
    const auto origin=active->stationary(true);
    { std::lock_guard<std::mutex> lock(state_mutex_); origin_=origin; }
    log("fixed_origin",sample_json(origin));
    std::ofstream(directory/"origin_snapshot.json")<<sample_json(origin)<<'\n';
    if(config.motion.mode=="shadow") {
      status.cycle=1; stage("SHADOW_DETECTION");
      // Observe only: no drive socket, fork command, profile write or soft stop.
      const double detection_height=enabled(config.mission["startup_lift"]["enabled"])?config.mission["detect_height_m"].as<double>():origin.height;
      HeightStability height(detection_height-config.mission["hardware"]["startup_height_lower_tolerance_m"].as<double>(),
        detection_height+config.mission["hardware"]["startup_height_upper_tolerance_m"].as<double>(),
        config.mission["hardware"]["startup_height_settle_s"].as<double>(),config.mission["hardware"]["startup_height_stability_span_m"].as<double>(),config.mission["hardware"]["stable_samples"].as<std::size_t>());
      perception_.predictor(active->predictor());
      TargetTracker tracker(config.mission); bool gate=false;
      const double deadline=steady_seconds()+config.mission["initial_wait_s"].as<double>();
      while(steady_seconds()<deadline) {
        check(); const auto sample=active->read(); if(!active->stopped(sample)) throw std::runtime_error("shadow requires stationary vehicle");
        if(active->predictor() && !active->predictor()->ready()) active->initialize_prediction(sample);
        {std::lock_guard<std::mutex> lock(state_mutex_);estimate_=active->estimate(steady_seconds());}
        if(height.update(sample.height_received,sample.height)) { if(!gate) { perception_.begin_round(steady_seconds()); perception_.pose(sample); gate=true; } }
        else if(gate) { perception_.disable(); gate=false; tracker=TargetTracker(config.mission); }
        if(gate && scan_health_()) { const auto event=perception_.evaluate(steady_seconds(),tracker.context()); if(auto locked=tracker.update(event,steady_seconds())) {
          { std::lock_guard<std::mutex> lock(state_mutex_); accepted_target_=locked; }
          log("shadow_target",perception_.json()); result.success=true; result.message="shadow check complete; zero vehicle writes; completed_cycles=0"; break;
        } }
        pause(1/config.mission["control_hz"].as<double>());
      }
      if(!result.success) throw std::runtime_error("shadow target unavailable: verify fork detection window and scan/pose pairing");
    } else {
      for(std::uint32_t cycle=1;cycle<=request.cycles;++cycle) {
        reset_attempted=false;
        check(); status.cycle=cycle; stage("PICKUP_PREPARE");
        { std::lock_guard<std::mutex> lock(state_mutex_); accepted_target_.reset();pickup_arrival_json_="null";return_controller_completed_=false;return_stop_verified_=false;planned_path_json_="null";return_reference_json_="null";visible_path_version_=0;path_frozen_=false;actual_trajectory_.clear(); }
        if(!active) active=std::make_unique<VehicleSession>(config,safety,cancel_,observe,log,true,person_detect_);
        attach_pause();
        // Outbound always uses 1202; only TABLE return writes its own profile.
        active->prepare(YAML::Node(YAML::NodeType::Map),true);
        perception_.predictor(active->predictor());
        stage("STARTUP_HEIGHT"); const auto height_sample=active->startup_height();
        check(); perception_.begin_round(steady_seconds()); perception_.pose(height_sample);
        // A skipped startup adjustment uses this round's independently measured
        // stable height throughout detection, recovery and the freeze handoff.
        Config pickup_config=config;pickup_config.mission.reset(YAML::Clone(config.mission));
        if(!enabled(config.mission["startup_lift"]["enabled"])) pickup_config.mission["detect_height_m"]=height_sample.height;
        VehicleSample diagnostic_sample{}; PoseEstimate diagnostic_estimate{}; bool have_diagnostic_feedback=false;
        Mission mission(pickup_config,[&](const PathDiagnostic &diagnostic,const std::string &source,unsigned attempt) {
          std::string fields="{\"cycle\":"+std::to_string(status.cycle)+",\"diagnostic\":"+path_diagnostic_json(diagnostic,source,attempt);
          if(have_diagnostic_feedback) fields+=",\"real_sample\":"+sample_json(diagnostic_sample)+",\"estimate\":"+estimate_json(diagnostic_estimate);
          log("pickup_path_diagnostic",fields+"}");
        });pause_mission=&mission;active->enable_soft_pause();stage("WAIT_TARGET");
        const double period=1/config.mission["control_hz"].as<double>();
        while(true) {
          check(); const double tick=steady_seconds(); VehicleSample sample;
          PoseEstimate estimate;
          try { sample=active->moving_read();estimate=active->estimate(steady_seconds()); }
          catch(const TransportError &e) { log("feedback_recovery_reason",json_string(e.what()));stage("FEEDBACK_RECOVERY"); sample=active->recover_feedback(mission);estimate=active->estimate(steady_seconds()); }
          catch(const PredictionError &e) { log("prediction_recovery_reason",json_string(e.what()));stage("FEEDBACK_RECOVERY"); sample=active->recover_feedback(mission);estimate=active->estimate(steady_seconds()); }
          check(); const double now=steady_seconds(); const auto event=perception_.evaluate(now,mission.target_context());
          const bool scan_ok=scan_health_(),rejected=perception_.rejected_target(now);
          diagnostic_sample=sample; diagnostic_estimate=estimate; have_diagnostic_feedback=true;
          auto command=mission.step(now,sample,event,scan_ok && (perception_.healthy(now) || rejected),scan_ok && perception_.waiting_pair(now),&estimate,
            rejected?perception_.rejection_reason():std::string{});
          log("pickup_target_association",mission.target_diagnostic(now));
          if(command.freeze) {
            const auto generation=active->pause_generation();
            (void)active->moving_read();
            if(generation!=active->pause_generation())continue;
            check();perception_.disable();
            mission.freeze(steady_seconds(),sample);
            // Fresh independently timestamped feedback permits lowering without a zero transition.
            sample=active->lower(sample); diagnostic_sample=sample;
            estimate=active->estimate(steady_seconds()); diagnostic_estimate=estimate;
            command=mission.step(steady_seconds(),sample,mission.target,true,false,&estimate);
            if(mission.target) log("frozen_target","{\"sequence\":"+std::to_string(mission.target->sequence)+",\"goal\":["+std::to_string(mission.target->target.goal[0])+","+std::to_string(mission.target->target.goal[1])+","+std::to_string(mission.target->target.goal[2])+"]}");
          }
          { std::lock_guard<std::mutex> lock(state_mutex_); accepted_target_=mission.target;estimate_=estimate;replan_sequence_=mission.replan_sequence;
            if(mission.replan_sequence && visible_path_version_!=mission.replan_sequence) {
              planned_path_json_=path_snapshot_json(mission.controller().path,get(config.lidar["pickup"],"insertion_depth_m"),get(config.mission["prealignment"],"planning_wheelbase_m"),sample.map_name,mission.replan_sequence);
              visible_path_version_=mission.replan_sequence;
              log("pickup_path_snapshot",planned_path_json_);
            }
            path_frozen_=mission.frozen;reference_steering_=mission.controller().reference_steering;
            turning_rate_limited_=mission.controller().turning_rate_limited;turning_speed_cap_=mission.controller().turning_speed_cap;
          }
          if(status.stage!=mission.phase) {
            if(mission.phase=="WAIT_FORK") {
              log("wait_fork_safety_wait", "{\"reason\":\"末端零速等待叉高进入允许范围和对正后再进叉贴货\",\"entered_monotonic\":"+std::to_string(now)+",\"command_speed_mps\":"+std::to_string(command.speed)+",\"speed_mps\":"+std::to_string(sample.linear)+",\"fork_height_m\":"+std::to_string(sample.height)+",\"contact_input\":"+(sample.has_contact_feedback?std::to_string(sample.contact_input):"null")+"}");
            }
            stage(mission.phase);
          }
          status.progress=mission.target?std::clamp(1-mission.errors.distance/config.mission["max_travel_m"].as<double>(),0.,1.):0;
          publish(status,feedback);
          const double feedback_time=steady_seconds();
          log("pickup_feedback","{\"sample\":"+sample_json(sample)+",\"sample_age_s\":{\"status\":"+std::to_string(std::max(0.,feedback_time-sample.status_received))+",\"pose\":"+std::to_string(std::max(0.,feedback_time-pose_time(sample)))+"},\"estimate\":"+estimate_json(estimate)+",\"replan_sequence\":"+std::to_string(mission.replan_sequence)+",\"perception\":"+perception_.json()+",\"phase\":"+json_string(mission.phase)+",\"speed\":"+std::to_string(command.speed)+",\"steering\":"+std::to_string(command.steering)+"}");
          log("pickup_steering_reference","{\"path_version\":"+std::to_string(mission.replan_sequence)+",\"reference_steering_rad\":"+std::to_string(mission.controller().reference_steering)+",\"command_steering_rad\":"+std::to_string(command.steering)+",\"command_rate_rps\":"+std::to_string(command.rate)+",\"measured_steering_rad\":"+std::to_string(sample.motion_feedback[1])+",\"turning_rate_limited\":"+(mission.controller().turning_rate_limited?"true":"false")+"}");
          log("pickup_speed_limit","{"+json_string("source")+":"+json_string(mission.controller().speed_limit_source)+","+json_string("center_cap_mps")+":"+std::to_string(config.mission["pose_prediction"]["max_center_speed_mps"].as<double>())+","+json_string("command_center_mps")+":"+std::to_string(command.speed)+","+json_string("measured_center_mps")+":"+std::to_string(sample.linear)+","+json_string("measured_wheel_mps")+":"+std::to_string(sample.motion_feedback[0])+"}");
          if(command.done) break;
          active->command(command.speed,command.steering,command.rate>0?command.rate:config.mission["hardware"]["steering_rate_rps"].as<double>());
          pause(std::max(0.,tick+period-steady_seconds()));
        }
        stage("PICKUP_FINISH"); const auto pickup=active->finish_pickup(mission,[&](const std::string &name){stage(name);});
        if(!active->stop_confirmed()) throw std::runtime_error("pickup stop unconfirmed; return forbidden");
        log("actual_pickup_stop",sample_json(pickup));
        // Freeze real pickup completion error before returning; never use the
        // command estimate or the changing return pose to recompute this value.
        const auto goal=mission.target->target.goal;
        const double dx=pickup.pose[0]-goal[0],dy=pickup.pose[1]-goal[1],yaw=pickup.pose[2]+pi;
        std::ostringstream arrival;arrival.imbue(std::locale::classic());arrival<<std::setprecision(12)
          <<"{\"cycle\":"<<cycle<<",\"map\":"<<json_string(pickup.map_name)
          <<",\"pose_received\":"<<pickup.pose_received<<",\"vehicle_pose\":"<<pose_json(pickup.pose)<<",\"target_pose\":"<<pose_json(goal)
          <<",\"body_error_m\":["<<std::cos(yaw)*dx+std::sin(yaw)*dy<<','<<-std::sin(yaw)*dx+std::cos(yaw)*dy
          <<"],\"map_error_m\":["<<dx<<','<<dy<<"],\"sign\":\"vehicle_minus_target\"}";
        {std::lock_guard<std::mutex> lock(state_mutex_);pickup_arrival_json_=arrival.str();}
        log("pickup_arrival_error",arrival.str());
        perception_.disable();perception_.predictor(nullptr);
        {std::lock_guard<std::mutex> lock(state_mutex_);estimate_.reset();}
        stage("PAUSE_BEFORE_RETURN"); pause(request.pause_seconds);
        const auto return_mode=config.return_route["mode"].as<std::string>();
        {std::lock_guard<std::mutex> lock(state_mutex_);actual_trajectory_.clear();return_controller_completed_=false;return_stop_verified_=false;vehicle_.reset();}
        check(); stage(return_mode=="table_direct"?"TABLE_RETURN":"REMOTE_RETURN");
        const auto outbound=return_mode=="remote_direct"?active->finish_outbound_trajectory(origin,pickup):std::vector<Pose>{};
        const auto returned=active->return_to(origin,pickup,outbound,mission.contact_extra_distance(),[&](double p){status.progress=p;publish(status,feedback);});
        {std::lock_guard<std::mutex> lock(state_mutex_);return_controller_completed_=returned.controller_completed;return_stop_verified_=returned.stop_verified;}
        if(returned.stop_verified && returned.sample)log("actual_return_stop",sample_json(*returned.sample));
        else log("table_return_result","{\"controller_completed\":true,\"stop_verified\":false,\"pose_sample\":"+(returned.sample?sample_json(*returned.sample):"null")+"}");
        pause_mission=nullptr;active.reset();
        ++result.completed_cycles;
        { std::lock_guard<std::mutex> lock(state_mutex_); completed_=result.completed_cycles; }
        {
          std::ofstream progress(directory/"progress.json");progress<<"{\"completed_cycles\":"<<result.completed_cycles<<"}\n";progress.close();
          if(!progress) throw std::runtime_error("task progress write failed");
        }
        check();
        // Reset the external module before this cycle can publish success.
        reset_person("cycle_end");
        if(cycle_completion) {
          try {cycle_completion(result.completed_cycles);log("roundtrip_done","{\"cycle\":"+std::to_string(result.completed_cycles)+"}");}
          catch(const std::exception &e) {log("roundtrip_done_publish_failed",json_string(e.what()));}
          catch(...) {log("roundtrip_done_publish_failed",json_string("unknown publication failure"));}
        }
        if(cycle<request.cycles) { stage("PAUSE_BETWEEN_CYCLES"); pause(request.pause_seconds); }
      }
      result.success=true; result.message="roundtrip complete";
    }
  } catch(const std::exception &e) {
    pause_mission=nullptr;
    result.canceled=cancel_; result.failed_stage=status.stage; result.message=e.what();
    if(active) { try { active->abort(); } catch(const std::exception &cleanup) { result.message+="; cleanup: "+std::string(cleanup.what()); } }
    result.success=false;
  }
  if(!reset_attempted) {
    try {reset_person(result.canceled?"task_canceled":result.success?"task_end":"task_failed");}
    catch(const std::exception &e) {
      result.success=false;
      if(result.failed_stage.empty())result.failed_stage=status.stage;
      if(!result.message.empty())result.message+="; ";
      result.message+=e.what();
    }
  }
  active.reset();perception_.disable();perception_.predictor(nullptr);
  std::ofstream(directory/"result.json")<<"{\"success\":"<<(result.success?"true":"false")<<",\"canceled\":"<<(result.canceled?"true":"false")<<",\"completed_cycles\":"<<result.completed_cycles<<",\"return_mode\":"<<json_string(config.return_route["mode"].as<std::string>())<<",\"failed_stage\":"<<json_string(result.failed_stage)<<",\"message\":"<<json_string(result.message)<<"}\n";
  log("task_result","{\"success\":"+std::string(result.success?"true":"false")+",\"message\":"+json_string(result.message)+"}");
  return result;
}
}
