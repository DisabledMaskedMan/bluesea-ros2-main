#include "nav6_cpp/perception.hpp"
#include <map>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <locale>
#include <sstream>
namespace nav6_cpp {
namespace {
constexpr double pi=3.14159265358979323846;
double get(const YAML::Node &n,const char *k) { return n[k].as<double>(); }
TargetEvent average(const TargetEvent &event,const std::deque<TargetEvent> &events) {
  TargetEvent result=event;
  double x=0,y=0,s=0,c=0;
  for(const auto &e:events) { const auto p=e.target.goal; x+=p[0]; y+=p[1]; s+=std::sin(p[2]); c+=std::cos(p[2]); }
  result.target.goal={x/events.size(),y/events.size(),std::atan2(s,c)};
  return result;
}
bool consistent(const TargetEvent &center,const std::deque<TargetEvent> &events,double position,double angle) {
  for(const auto &e:events) if(std::hypot(e.target.goal[0]-center.target.goal[0],e.target.goal[1]-center.target.goal[1])>position ||
    std::abs(wrap(e.target.goal[2]-center.target.goal[2]))>angle*pi/180) return false;
  return true;
}
double position_delta(const Pose &a,const Pose &b) { return std::hypot(a[0]-b[0],a[1]-b[1]); }
double heading_delta(const Pose &a,const Pose &b) { return std::abs(wrap(a[2]-b[2]))*180/pi; }
void pose_json(std::ostream &out,const Pose &p) { out<<'['<<p[0]<<','<<p[1]<<','<<p[2]<<']'; }
void event_json(std::ostream &out,const std::optional<TargetEvent> &event) {
  if(!event) {out<<"null";return;}
  out<<"{\"map\":"<<json_string(event->map_name)<<",\"sequence\":"<<event->sequence<<",\"goal\":";
  pose_json(out,event->target.goal);out<<'}';
}
void deltas_json(std::ostream &out,const PickupTarget &candidate,const TargetSelectionContext &context) {
  for(const auto &reference: {std::make_pair("anchor",context.anchor),std::make_pair("adopted",context.adopted)}) {
    out<<','<<json_string(std::string(reference.first)+"_delta")<<':';
    if(reference.second) out<<"{\"position_m\":"<<position_delta(candidate.goal,reference.second->target.goal)
      <<",\"heading_deg\":"<<heading_delta(candidate.goal,reference.second->target.goal)<<'}';
    else out<<"null";
  }
}
bool same_reference(const std::optional<TargetEvent> &a,const std::optional<TargetEvent> &b) {
  return bool(a)==bool(b) && (!a || (a->map_name==b->map_name && a->target.goal==b->target.goal));
}
}
std::string target_rejection(const PickupTarget &target,const std::string &map,
    const TargetSelectionContext &context,const YAML::Node &mission) {
  for(double value:target.goal) if(!std::isfinite(value)) return "nonfinite_target";
  if(!context.anchor) {
    const double angle=std::atan2(target.normal_body[1],target.normal_body[0])*180/pi;
    if(!std::isfinite(angle)) return "nonfinite_target";
    if(std::abs(angle)>get(mission["target_lock"],"initial_max_fork_angle_deg")+1e-10) return "initial_fork_angle";
  }
  for(const auto &reference: {std::make_pair("anchor",context.anchor),std::make_pair("adopted",context.adopted)}) {
    if(!reference.second) continue;
    if(map!=reference.second->map_name) return "target_map_mismatch";
    if(position_delta(target.goal,reference.second->target.goal)>get(mission,"target_jump_m")+1e-10 ||
       heading_delta(target.goal,reference.second->target.goal)>get(mission,"target_jump_deg")+1e-10)
      return reference.first==std::string("anchor")?"rejected_anchor_target_jump":"rejected_large_target_jump";
  }
  return {};
}
TargetTracker::TargetTracker(YAML::Node c):config_(YAML::Clone(c)) {}
void TargetTracker::clear_candidates() { samples_.clear();pending_.clear(); }
std::optional<TargetEvent> TargetTracker::update(const std::optional<TargetEvent> &event,double now,const std::string &rejection) {
  auto reject=[&](const char *message) -> std::optional<TargetEvent> { reason=message; samples_.clear(); pending_.clear(); return {}; };
  candidate_=event;
  if(!rejection.empty()) return reject(rejection.c_str());
  if(!event) return reject("no_current_detection");
  const auto &e=*event;
  if(e.pose_revision!=revision_) { clear_candidates();revision_=e.pose_revision; }
  const double future=get(config_["runtime_guards"],"future_telemetry_tolerance_s"),age=get(config_,"target_age_s");
  for(double stamp:{e.measured,e.received}) if(!std::isfinite(stamp) || now-stamp < -future || now-stamp>age) return reject("stale_target");
  const auto lock=config_["target_lock"];
  const bool use_lock=lock["enabled"].as<int>()!=0;
  if(e.sequence<=previous_) { reason="duplicate_or_out_of_order_target_sequence"; return {}; }
  previous_=e.sequence;
  const auto invalid=target_rejection(e.target,e.map_name,context(),config_);
  if(!invalid.empty()) return reject(invalid.c_str());
  {
    if(locked) {
      const auto p=e.target.goal,q=locked->target.goal;
      if(use_lock) {
        if(std::hypot(p[0]-q[0],p[1]-q[1])<=get(lock,"position_deadband_m") && std::abs(wrap(p[2]-q[2]))<=get(lock,"heading_deadband_deg")*pi/180) {
          pending_.clear(); supported_at=e.measured; reason="held_target_within_deadband"; return {};
        }
        const auto required=lock["update_samples"].as<std::size_t>();
        pending_.push_back(e); while(pending_.size()>required) pending_.pop_front();
        while(!pending_.empty() && now-pending_.front().measured>std::max(1.,required*.2)) pending_.pop_front();
        if(pending_.size()<required) { reason="confirming_changed_target"; return {}; }
        auto result=average(e,pending_);
        if(!consistent(result,pending_,get(lock,"update_spread_m"),get(lock,"update_spread_deg"))) { reason="changed_target_not_consistent"; return {}; }
        const auto invalid_mean=target_rejection(result.target,result.map_name,context(),config_);
        if(!invalid_mean.empty()) return reject(invalid_mean.c_str());
        locked=result; pending_.clear(); supported_at=e.measured; reason="accepted_confirmed_target_change"; return result;
      }
    }
    samples_.push_back(e);
    while(samples_.size()>config_["stable_samples"].as<std::size_t>()) samples_.pop_front();
  }
  const auto required=config_["stable_samples"].as<std::size_t>();
  while(!samples_.empty() && now-samples_.front().measured>std::max(1.,required*.2)) samples_.pop_front();
  if(samples_.size()<required) { reason="collecting_stable_frames"; return {}; }
  auto result=average(e,samples_);
  if(!consistent(result,samples_,get(config_,"target_spread_m"),get(config_,"target_spread_deg"))) { reason="unstable_target_window"; return {}; }
  const auto invalid_mean=target_rejection(result.target,result.map_name,context(),config_);
  if(!invalid_mean.empty()) return reject(invalid_mean.c_str());
  if(!anchor_) anchor_=result;
  locked=result; supported_at=e.measured; reason="accepted_stable_update"; return result;
}
std::string TargetTracker::json(double now) const {
  std::ostringstream out;out.imbue(std::locale::classic());out<<std::setprecision(12);
  out<<"{\"reason\":"<<json_string(reason)<<",\"anchor\":";event_json(out,anchor_);
  out<<",\"adopted\":";event_json(out,locked);out<<",\"candidate\":";event_json(out,candidate_);
  if(candidate_) deltas_json(out,candidate_->target,context());
  out<<",\"supported_at\":"<<supported_at<<",\"support_age_s\":";
  if(locked) out<<std::max(0.,now-supported_at);else out<<"null";
  out<<",\"position_limit_m\":"<<get(config_,"target_jump_m")<<",\"heading_limit_deg\":"<<get(config_,"target_jump_deg")<<'}';
  return out.str();
}
Perception::Perception(const Config &c):config_(c) {}
void Perception::scan(Scan scan,std::int64_t ros_now,double received) {
  const double age=(static_cast<double>(ros_now)-static_cast<double>(scan.stamp_ns))/1e9;
  TimedScan item{std::move(scan),0,received,received-age};
  item.measured=item.first+item.scan.scan_time/2;
  std::lock_guard<std::mutex> lock(mutex_);
  if(!enabled_ || item.first<gate_ || item.measured<gate_) return;
  scans_.push_back(std::move(item));
  const auto limit=config_.mission["sensor_continuity"]["pairing_buffer_size"].as<std::size_t>();
  while(scans_.size()>limit) scans_.pop_front();
}
void Perception::predictor(std::shared_ptr<PosePredictor> source) {
  std::lock_guard<std::mutex> lock(mutex_); predictor_=std::move(source);event_.reset();poses_.clear();pose_revision_=0;
  dual_history_.clear();dual_processed_=0;dual_diagnostics_="[]";
}
void Perception::pose(VehicleSample sample) {
  const double request=sample.pose_requested>0?sample.pose_requested:sample.requested;
  const double received=sample.pose_received>0?sample.pose_received:sample.received;
  if(!std::isfinite(request)||!std::isfinite(received)||received<request || received-request>get(config_.mission["perception"],"max_rpc_s")) return;
  std::lock_guard<std::mutex> lock(mutex_);
  const double moment=pose_time(sample);
  auto it=std::lower_bound(poses_.begin(),poses_.end(),moment,[](const auto &p,double t){return pose_time(p)<t;});
  if(it!=poses_.end() && pose_time(*it)==moment) return;
  if(predictor_ && moment>pose_revision_) {event_.reset();pose_revision_=moment;}
  poses_.insert(it,std::move(sample));
  while(poses_.size()>config_.mission["perception"]["history_size"].as<std::size_t>()) poses_.pop_front();
}
void Perception::begin_round(double gate) {
  std::lock_guard<std::mutex> lock(mutex_);
  gate_=gate; enabled_=true; last_processed_=0; event_.reset(); poses_.clear(); scans_.clear(); state_="waiting_scan";
  context_={};association_rejected_=false;candidate_diagnostics_="[]";evaluated_measured_=evaluated_received_=0;
  dual_history_.clear();dual_processed_=0;dual_diagnostics_="[]";
}
void Perception::disable() {
  std::lock_guard<std::mutex> lock(mutex_);
  enabled_=false; event_.reset(); scans_.clear(); poses_.clear(); state_="waiting_detection_height";
  association_rejected_=false;
  dual_history_.clear();dual_processed_=0;dual_diagnostics_="[]";
}
std::optional<TargetEvent> Perception::evaluate(double now,const TargetSelectionContext &context) {
  std::lock_guard<std::mutex> lock(mutex_);
  if(!enabled_) return {};
  if(!same_reference(context_.anchor,context.anchor) || !same_reference(context_.adopted,context.adopted)) {
    event_.reset();last_processed_=0;association_rejected_=false;
  }
  context_=context;
  const double maximum=get(config_.mission["perception"],"max_scan_age_s");
  while(!scans_.empty() && (now-scans_.front().received>maximum || now-scans_.front().measured>maximum)) scans_.pop_front();
  if(event_ && (now-event_->measured>maximum || now-event_->received>maximum)) event_.reset();
  if(scans_.empty()) { dual_history_.clear();state_="waiting_scan"; return {}; }
  if(scans_.back().scan.stamp_ns==last_processed_) return event_;
  association_rejected_=false;
  state_="waiting_pose";
  if(poses_.empty()) return {};
  for(auto it=scans_.rbegin();it!=scans_.rend();++it) {
    const auto &scan=*it;
    if(scan.scan.stamp_ns==last_processed_) continue;
    Pose pose{};std::string map,source;
    try {
      if(predictor_) {
        const auto estimate=predictor_->at(scan.measured);pose=estimate.pose;source=estimate.source;map=poses_.back().map_name;
      } else {
        // Real-feedback mode: interpolate only between independent measured poses.
        auto after=std::upper_bound(poses_.begin(),poses_.end(),scan.measured,[](double t,const auto &p){return t<pose_time(p);});
        if(after==poses_.begin() || after==poses_.end()) continue;
        const auto &a=*std::prev(after),&b=*after;
        const double ta=pose_time(a),gap=pose_time(b)-ta;
        if(gap<=0||gap>get(config_.mission["perception"],"max_pose_gap_s")||a.map_name!=b.map_name) {dual_history_.clear();state_="invalid_pose_bracket";continue;}
        const double f=(scan.measured-ta)/gap;
        pose={a.pose[0]+f*(b.pose[0]-a.pose[0]),a.pose[1]+f*(b.pose[1]-a.pose[1]),wrap(a.pose[2]+f*wrap(b.pose[2]-a.pose[2]))};
        map=a.map_name;source="real_pose_interpolation";
      }
    } catch(const std::exception &e) {dual_history_.clear();state_=std::string("pose_pairing: ")+e.what();continue;}
    pairing_source_=source;
    last_processed_=scan.scan.stamp_ns;
    evaluated_measured_=scan.measured;evaluated_received_=scan.received;
    const auto lock_config=config_.mission["target_lock"];
    const auto strategy=lock_config["initial_selection"].as<std::string>();
    const bool longitudinal=!context_.anchor && strategy=="nearest_x_then_centerline";
    const bool centerline=!context_.anchor && (strategy=="centerline" || longitudinal);
    const double x_margin=longitudinal?get(lock_config,"initial_longitudinal_margin_m"):0.;
    const double margin=lock_config["initial_centerline_margin_m"].as<double>();
    auto lateral=[&](const PickupTarget &target) {
      return target.front_body[1]+get(config_.lidar["pickup"],"insertion_depth_m")*target.normal_body[1];
    };
    auto forward=[&](const PickupTarget &target) {
      return target.front_body[0]+get(config_.lidar["pickup"],"insertion_depth_m")*target.normal_body[0];
    };
    struct Candidate {Beam beam;std::optional<PickupTarget> target;std::string reason;unsigned rank=0;};
    std::vector<Candidate> diagnostics;
    std::vector<DualHistory> next_dual;
    std::map<const DualBoxEvidence *,std::string> dual_gate;
    const auto confirm_dual=[&](const Beam &beam) -> std::string {
      if(!beam.dual_box)return {};
      const auto &e=*beam.dual_box;
      const auto cached=dual_gate.find(&e);if(cached!=dual_gate.end())return cached->second;
      DualFrame frame;frame.sequence=scan.scan.stamp_ns;frame.measured=scan.measured;
      const std::array<std::array<double,2>,5> points{e.endpoints[0],e.endpoints[1],e.split,e.centers[0],e.centers[1]};
      for(std::size_t i=0;i<points.size();++i) {
        const auto b=transform_lu_to_body({points[i][0],points[i][1],0},config_.lidar["extrinsics"]);
        frame.landmarks[i]={pose[0]+std::cos(pose[2]+pi)*b.x-std::sin(pose[2]+pi)*b.y,pose[1]+std::sin(pose[2]+pi)*b.x+std::cos(pose[2]+pi)*b.y};
      }
      for(int i=0;i<2;++i) {
        Beam front=beam;front.normal={std::cos(e.headings[i]),std::sin(e.headings[i])};
        const auto target=solve_pickup(front,pose,config_.lidar);
        frame.headings[i]=std::atan2(target.normal_map[1],target.normal_map[0]);
      }
      const auto consistent=[&](const DualFrame &a,const DualFrame &b) {
        for(std::size_t i=0;i<a.landmarks.size();++i)if(std::hypot(a.landmarks[i][0]-b.landmarks[i][0],a.landmarks[i][1]-b.landmarks[i][1])>.05+1e-9)return false;
        for(int i=0;i<2;++i)if(std::abs(wrap(a.headings[i]-b.headings[i]))>2*pi/180+1e-9)return false;
        return true;
      };
      DualHistory history{map,e.source,{}};
      for(const auto &prior:dual_history_)if(prior.map==map && prior.source==e.source && !prior.frames.empty()) {
        if(scan.measured-prior.frames.back().measured>maximum || scan.measured<prior.frames.back().measured)continue;
        auto candidate=frame;
        if(!consistent(candidate,prior.frames.back())) {
          std::swap(candidate.landmarks[0],candidate.landmarks[1]);std::swap(candidate.landmarks[3],candidate.landmarks[4]);std::swap(candidate.headings[0],candidate.headings[1]);
        }
        bool ok=true;for(const auto &previous:prior.frames)if(!consistent(candidate,previous))ok=false;
        if(ok){history=prior;frame=candidate;break;}
      }
      if(history.frames.empty() || frame.sequence>history.frames.back().sequence)history.frames.push_back(frame);
      while(history.frames.size()>3)history.frames.pop_front();
      const std::string reason=history.frames.size()>=3?"":"dual_box_confirming_frames";
      next_dual.push_back(std::move(history));dual_gate[&e]=reason;return reason;
    };
    bool rejected=false;
    BeamPriority priority;
    auto key=[&](const PickupTarget &target) {return std::array<double,2>{longitudinal?forward(target):0.,std::abs(lateral(target))};};
    if(centerline) priority=[&](const Beam &beam) {return key(solve_pickup(beam,pose,config_.lidar));};
    const auto result=detect_beam(scan.scan,config_.lidar,[&](const Beam &beam) {
      std::string reason;std::optional<PickupTarget> target;
      try {reason=confirm_dual(beam);target=solve_pickup(beam,pose,config_.lidar);if(reason.empty())reason=target_rejection(*target,map,context_,config_.mission);}
      catch(const std::exception &e) {reason=e.what();}
      diagnostics.push_back({beam,target,reason,0});rejected|=!reason.empty();return reason;
    },priority,{x_margin,margin});
    if(scan.scan.stamp_ns>dual_processed_) {dual_history_=std::move(next_dual);dual_processed_=scan.scan.stamp_ns;}
    std::ostringstream dual_log;dual_log<<'[';
    for(std::size_t i=0;i<result.dual_boxes.size();++i){if(i)dual_log<<',';dual_log<<dual_box_json(result.dual_boxes[i]);}
    dual_log<<']';dual_diagnostics_=dual_log.str();
    std::vector<std::size_t> ranks;
    for(std::size_t i=0;i<diagnostics.size();++i) if(diagnostics[i].reason.empty()) ranks.push_back(i);
    if(centerline) {
      std::stable_sort(ranks.begin(),ranks.end(),[&](auto a,auto b) {return key(*diagnostics[a].target)<key(*diagnostics[b].target);});
      if(!ranks.empty()) {
        const double nearest=key(*diagnostics[ranks.front()].target)[0];
        auto end=std::find_if(ranks.begin(),ranks.end(),[&](auto i){return key(*diagnostics[i].target)[0]-nearest>x_margin+1e-10;});
        std::stable_sort(ranks.begin(),end,[&](auto a,auto b){return std::abs(lateral(*diagnostics[a].target))<std::abs(lateral(*diagnostics[b].target));});
      }
      for(std::size_t i=0;i<ranks.size();++i) diagnostics[ranks[i]].rank=i+1;
    }
    std::ostringstream candidates;candidates.imbue(std::locale::classic());candidates<<std::setprecision(12)<<'[';
    for(std::size_t i=0;i<diagnostics.size();++i) {
      const auto &d=diagnostics[i];if(i)candidates<<',';
      const bool selected=result.beam && result.beam->center==d.beam.center;
      const std::string selection=!d.reason.empty()?d.reason:selected?(longitudinal?"nearest_x_then_centerline":centerline?"nearest_centerline":"associated_score"):result.reason=="ambiguous_beams"?"ambiguous_beams":longitudinal?"farther_x_or_centerline":centerline?"farther_from_centerline":"lower_score";
      candidates<<"{\"reason\":"<<json_string(d.reason.empty()?"associated":d.reason)
                <<",\"strategy\":"<<json_string(centerline?strategy:context_.anchor?"locked_association":"score")
                <<",\"selected\":"<<(selected?"true":"false")<<",\"selection_reason\":"<<json_string(selection);
      if(d.target) {
        candidates<<",\"goal\":";pose_json(candidates,d.target->goal);deltas_json(candidates,*d.target,context_);
        candidates<<",\"x_goal_body_m\":"<<forward(*d.target)<<",\"y_goal_body_m\":"<<lateral(*d.target)<<",\"abs_y_goal_body_m\":"<<std::abs(lateral(*d.target));
      }
      candidates<<",\"selection_rank\":"<<(d.rank?std::to_string(d.rank):"null")<<",\"centerline_rank\":"<<(d.rank?std::to_string(d.rank):"null");
      if(d.beam.dual_box)candidates<<",\"dual_box\":"<<dual_box_json(*d.beam.dual_box)<<",\"dual_index\":"<<d.beam.dual_index;
      candidates<<'}';
    }
    candidates<<']';candidate_diagnostics_=candidates.str();
    state_=result.reason;
    if(!result.beam) { association_rejected_=rejected || (bool(context_.anchor) && !result.candidates.empty());event_.reset(); return {}; }
    try {
      event_=TargetEvent{solve_pickup(*result.beam,pose,config_.lidar),*result.beam,map,scan.scan.stamp_ns,scan.measured,scan.received,pose_revision_,source};
      state_="valid";
    } catch(const std::exception &e) { event_.reset(); state_=e.what(); }
    return event_;
  }
  return event_;
}
bool Perception::healthy(double now) const {
  std::lock_guard<std::mutex> lock(mutex_);
  const double age=get(config_.mission["perception"],"max_scan_age_s");
  return enabled_ && state_=="valid" && event_ && now-event_->measured<=age && now-event_->received<=age;
}
bool Perception::rejected_target(double now) const {
  std::lock_guard<std::mutex> lock(mutex_);
  const double age=get(config_.mission["perception"],"max_scan_age_s"),future=get(config_.mission["runtime_guards"],"future_telemetry_tolerance_s");
  return enabled_ && association_rejected_ && now-evaluated_measured_>=-future && now-evaluated_received_>=-future &&
    now-evaluated_measured_<=age && now-evaluated_received_<=age;
}
std::string Perception::rejection_reason() const { std::lock_guard<std::mutex> lock(mutex_);return state_; }
bool Perception::waiting_pair(double now) const {
  std::lock_guard<std::mutex> lock(mutex_);
  if(!enabled_ || state_!="waiting_pose" || scans_.empty()) return false;
  const auto &scan=scans_.back(); const double age=get(config_.mission["perception"],"max_scan_age_s"),future=get(config_.mission["runtime_guards"],"future_telemetry_tolerance_s");
  return now-scan.measured>=-future && now-scan.received>=-future && now-scan.measured<=age && now-scan.received<=age;
}
std::optional<TargetEvent> Perception::latest() const { std::lock_guard<std::mutex> lock(mutex_); return event_; }
std::string Perception::json() const {
  std::lock_guard<std::mutex> lock(mutex_);
  std::ostringstream out; out.imbue(std::locale::classic()); out<<std::setprecision(12);
  out<<"{\"pairing_source\":"<<json_string(pairing_source_)<<",\"pose_revision\":"<<pose_revision_<<",\"enabled\":"<<(enabled_?"true":"false")<<",\"state\":"<<json_string(state_)<<",\"target\":";
  if(!event_) out<<"null";
  else { const auto &e=*event_; out<<"{\"map\":"<<json_string(e.map_name)<<",\"sequence\":"<<e.sequence<<",\"pose_head_map\":["
    <<e.target.goal[0]<<','<<e.target.goal[1]<<','<<e.target.goal[2]<<"],\"beam_length_m\":"<<e.beam.length<<",\"rmse_m\":"<<e.beam.rmse<<'}'; }
  out<<",\"dual_box_candidates\":"<<dual_diagnostics_<<",\"selection_candidates\":"<<candidate_diagnostics_<<'}'; return out.str();
}
}
