#include "nav6_cpp/vehicle_runtime.hpp"
#include "nav6_cpp/return_control.hpp"
#include <openssl/sha.h>
#include <sys/file.h>
#include <fcntl.h>
#include <unistd.h>
#include <algorithm>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <future>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
namespace nav6_cpp {
namespace {
constexpr double pi=3.14159265358979323846;
double val(const YAML::Node &n,const char *key) { return n[key].as<double>(); }
bool enabled(const YAML::Node &n) { return n.as<int>()!=0; }
double numeric(const YAML::Node &n) {
  if(!n.IsScalar() || n.Tag()=="!" || n.Scalar()=="true" || n.Scalar()=="false") throw std::runtime_error("invalid numeric feedback");
  const double v=n.as<double>(); if(!std::isfinite(v)) throw std::runtime_error("nonfinite feedback"); return v;
}
YAML::Node decoded(const YAML::Node &n) {
  if(n.IsScalar() && n.Tag()=="!") return YAML::Load(n.Scalar());
  return n;
}
std::vector<int> codes(const YAML::Node &n) {
  const auto d=decoded(n); std::vector<int> result;
  auto add=[&](const YAML::Node &value) { const double v=numeric(decoded(value)); if(v!=std::floor(v)) throw std::runtime_error("noninteger fault code"); if(v) result.push_back(static_cast<int>(v)); };
  if(d.IsSequence()) { for(const auto &v:d) add(v); } else add(d);
  return result;
}
// Preserve every controller field, including vendor extensions, in JSON diagnostics.
std::string status_json(const YAML::Node &node) {
  if(!node || node.IsNull())return "null";
  if(node.IsMap() || node.IsSequence()) {
    std::ostringstream out;out<<(node.IsMap()?'{':'[');bool comma=false;
    if(node.IsMap())for(const auto &entry:node) {if(comma)out<<',';comma=true;out<<json_string(entry.first.as<std::string>())<<':'<<status_json(entry.second);}
    else for(const auto &entry:node) {if(comma)out<<',';comma=true;out<<status_json(entry);}
    out<<(node.IsMap()?'}':']');return out.str();
  }
  const auto value=node.Scalar();
  if(node.Tag()=="!")return json_string(value);
  if(value=="true" || value=="false")return value;
  char *end=nullptr;const double number=std::strtod(value.c_str(),&end);
  if(end!=value.c_str() && *end=='\0' && std::isfinite(number)) {
    std::ostringstream out;out.imbue(std::locale::classic());out<<std::setprecision(17)<<number;return out.str();
  }
  return json_string(value);
}
std::string status_flag_json(const YAML::Node &status,const char *key,const char *alias) {
  const auto n=decoded(status[key]?status[key]:status[alias]);
  if(!n) return "null";
  if(!n.IsScalar()) return "null";
  std::string value=n.Scalar();
  std::transform(value.begin(),value.end(),value.begin(),[](unsigned char c){return static_cast<char>(std::tolower(c));});
  if(value=="true" || value=="1" || value=="yes") return "true";
  if(value=="false" || value=="0" || value=="no") return "false";
  return json_string(value);
}
std::string status_number_json(const YAML::Node &status,const char *key) {
  if(!status || !status.IsMap()) return "null";
  auto n=decoded(status[key]);
  if(!n || !n.IsScalar()) return "null";
  const auto text=n.Scalar(); char *end=nullptr; const double value=std::strtod(text.c_str(),&end);
  if(end!=text.c_str() && *end=='\0' && std::isfinite(value)) return text;
  return "null";
}
bool motors_clean(const YAML::Node &s,bool required=false) {
  if(!s["motorcode"]) return !required;
  try { const auto n=decoded(s["motorcode"]); if(!n.IsSequence() || n.size()==0 || (required && n.size()!=8)) return false;
    for(const auto &v:n) if(numeric(decoded(v))!=0) return false;
    return true;
  } catch(...) { return false; }
}
double distance(const Pose &a,const Pose &b) { return std::hypot(a[0]-b[0],a[1]-b[1]); }
std::string pose_json_local(const Pose &p) {
  std::ostringstream out; out<<'['<<std::setprecision(14)<<p[0]<<','<<p[1]<<','<<p[2]<<']'; return out.str();
}
void drift(const VehicleSample &a,const VehicleSample &b,double meters,double degrees) {
  if(a.map_name!=b.map_name || distance(a.pose,b.pose)>meters+1e-12 || std::abs(wrap(a.pose[2]-b.pose[2]))>degrees*pi/180+1e-12)
    throw std::runtime_error("stationary pose/map changed");
}
std::string sha256(const std::string &s) {
  unsigned char digest[SHA256_DIGEST_LENGTH]; SHA256(reinterpret_cast<const unsigned char *>(s.data()),s.size(),digest);
  std::ostringstream out; for(auto c:digest) out<<std::hex<<std::setw(2)<<std::setfill('0')<<static_cast<int>(c); return out.str();
}
std::string drive_command_event(std::uint64_t sequence,const char *source,double started,double completed,
                                double desired,double wheel,double steering,double rate,const std::string &payload,
                                const char *send_status,const std::string &error={}) {
  std::ostringstream out; out.imbue(std::locale::classic()); out<<std::setprecision(17);
  out<<"{\"sequence\":"<<sequence<<",\"source\":"<<json_string(source)
     <<",\"send_started_monotonic\":"<<started<<",\"send_completed_monotonic\":"<<completed
     <<",\"desired_speed_mps\":"<<desired<<",\"wheel_speed_mps\":"<<wheel
     <<",\"payload_xvel_mps\":"<<-wheel<<",\"steering_rad\":"<<steering
     <<",\"steering_rate_rps\":"<<rate<<",\"send_status\":"<<json_string(send_status);
  if(!error.empty()) out<<",\"error\":"<<json_string(error);
  out<<",\"payload\":"<<payload<<'}';
  return out.str();
}
}
bool lowering_feedback_fresh(const VehicleSample &s,double now,double max_age) {
  const double pose_age=now-pose_time(s),height_age=now-s.height_received;
  return std::isfinite(pose_age) && std::isfinite(height_age) &&
    pose_age<=max_age && height_age<=max_age;
}
std::string sample_json(const VehicleSample &s) {
  std::ostringstream out; out.imbue(std::locale::classic()); out<<std::setprecision(14);
  if(s.pose_only) {
    out<<"{\"telemetry_scope\":\"pose_only\",\"pose_head_map\":["<<s.pose[0]<<','<<s.pose[1]<<','<<s.pose[2]
       <<"],\"map\":"<<json_string(s.map_name)<<",\"pose_source\":\"TABLE_0x100\",\"pose_requested\":"<<s.pose_requested
       <<",\"pose_received\":"<<s.pose_received<<",\"pose_age_s\":"<<steady_seconds()-pose_time(s)
       <<",\"height_m\":null,\"linear_mps\":null,\"angular_rps\":null,\"motion_feedback_raw\":null,\"has_motion_feedback\":false"
       <<",\"contact_input\":null,\"contact_valid\":false,\"status_raw\":null,\"safety\":null}";
    return out.str();
  }
  out<<"{\"pose_head_map\":["<<s.pose[0]<<','<<s.pose[1]<<','<<s.pose[2]<<"],\"map\":"<<json_string(s.map_name)
     <<",\"pose_source\":\"TABLE_0x100\",\"height_m\":"<<s.height<<",\"linear_mps\":"<<s.linear<<",\"angular_rps\":"<<s.angular
     <<",\"motion_feedback_raw\":["<<s.motion_feedback[0]<<','<<s.motion_feedback[1]<<','<<s.motion_feedback[2]<<']'
     <<",\"has_motion_feedback\":"<<(s.has_motion_feedback?"true":"false")<<",\"motion_requested\":"<<s.motion_requested<<",\"motion_received\":"<<s.motion_received
     <<",\"contact_input\":"<<(s.has_contact_feedback?std::to_string(s.contact_input):"null")
     <<",\"contact_valid\":"<<(s.has_contact_feedback && s.contact_input<=1 && std::isfinite(s.contact_requested) && std::isfinite(s.contact_received) && s.contact_requested>0 && s.contact_received>=s.contact_requested && s.contact_received<=steady_seconds() && steady_seconds()-s.contact_received<=.30?"true":"false")
     <<",\"contact_requested\":"<<s.contact_requested<<",\"contact_received\":"<<s.contact_received
     <<",\"movement\":"<<(s.movement?"true":"false")
     <<",\"status_linear_mps\":"<<status_number_json(s.status["agvSpeed"],"x")<<",\"status_angular_rps\":"<<status_number_json(s.status["agvSpeed"],"t")
     <<",\"received\":"<<s.received<<",\"status_requested\":"<<s.status_requested<<",\"status_received\":"<<s.status_received
     <<",\"pose_requested\":"<<s.pose_requested<<",\"pose_received\":"<<s.pose_received
     <<",\"height_requested\":"<<s.height_requested
     <<",\"status_age_s\":"<<steady_seconds()-s.status_received<<",\"pose_age_s\":"<<steady_seconds()-pose_time(s)
     <<",\"motion_age_s\":"<<steady_seconds()-s.motion_received<<",\"height_age_s\":"<<steady_seconds()-s.height_received
     <<",\"status_raw\":"<<status_json(s.status)
     <<",\"height_received\":"<<s.height_received<<",\"safety\":{";
  out<<"\"emgstop\":"<<status_flag_json(s.status,"emgstop","emgStop")
     <<",\"issoftpause\":"<<status_flag_json(s.status,"issoftpause","isSoftPause")
     <<",\"collisionwarning\":"<<status_flag_json(s.status,"collisionwarning","collisionWarning")
     <<",\"wheellock\":"<<status_flag_json(s.status,"wheellock","wheelLock")
     <<",\"currentFv\":"<<status_number_json(s.status,"currentFv")
     <<",\"currentBv\":"<<status_number_json(s.status,"currentBv")<<"}}";
  return out.str();
}
BatchSafety::BatchSafety(const Config &c):guards_(c.return_route["guards"]) {}
bool BatchSafety::candidate(const YAML::Node &s) const {
  try {
    if(!s.IsMap() || !s["errorcode"] || !s["errcode"] || !motors_clean(s,true)) return false;
    const auto c=codes(s["errorcode"]); if(c.empty() || std::any_of(c.begin(),c.end(),[](int v){return v!=60001;}) || !codes(s["errcode"]).empty()) return false;
    for(const auto &aliases:std::vector<std::pair<std::string,std::string>>{{"emgstop","emgStop"},{"issoftpause","isSoftPause"},{"collisionwarning","collisionWarning"},{"wheellock","wheelLock"}})
      if(!s[aliases.first] && !s[aliases.second]) return false;
    auto clean=YAML::Clone(s); clean["errorcode"]=YAML::Node(YAML::NodeType::Sequence);
    TableClient::check_status(clean); TableClient::decode_status(s); return true;
  } catch(...) { return false; }
}
void BatchSafety::observe(const YAML::Node &s) {
  if(!established_) return;
  try { if(TableClient::decode_status(s).map_name!=map_ || !candidate(s)) { allowed_=false; revoked_=true; } }
  catch(...) { allowed_=false; revoked_=true; }
}
void BatchSafety::check(const YAML::Node &s) {
  if(established_ && TableClient::decode_status(s).map_name!=map_) { allowed_=false; revoked_=true; throw std::runtime_error("batch map changed"); }
  if(candidate(s)) {
    if(!established_ || !allowed_ || revoked_) throw std::runtime_error("unverified/new controller 60001 notice");
    return;
  }
  observe(s); TableClient::check_status(s);
  if(!motors_clean(s)) throw std::runtime_error("motor fault/incomplete motor feedback");
}
void BatchSafety::baseline(const std::vector<VehicleSample> &samples) {
  if(established_ || samples.empty()) throw std::runtime_error("invalid/repeated startup baseline");
  const bool retained=candidate(samples.front().status);
  double previous=-1;
  for(const auto &s:samples) {
    if(candidate(s.status)!=retained) throw std::runtime_error("60001 changed during baseline");
    if(!retained) check(s.status);
    if((!s.has_motion_feedback && s.movement) || (s.has_motion_feedback && std::abs(s.motion_feedback[0])>val(guards_,"baseline_stop_speed_mps")) || std::abs(s.linear)>val(guards_,"baseline_stop_speed_mps") || std::abs(s.angular)>val(guards_,"baseline_stop_angular_rps") ||
       s.height_received-s.requested>val(guards_,"baseline_max_rpc_s") || s.received<=previous)
      throw std::runtime_error("baseline requires distinct fresh stationary samples");
    for(const auto &p:samples) drift(s,p,val(guards_,"baseline_pose_drift_m"),val(guards_,"baseline_pose_drift_deg"));
    previous=s.received;
  }
  map_=samples.front().map_name; established_=true; allowed_=retained; revoked_=!retained;
}
LiveSessionLock::LiveSessionLock(const std::string &original) {
  try {
    const auto project=std::filesystem::weakly_canonical(original);
    std::vector<std::filesystem::path> projects{project};
    for(const char *name:{"nav5","nav4","nav3","fangbian","huifu","vision_guided_nav","visual_servoing","lidar_guided_nav"}) projects.push_back(project.parent_path()/name);
    for(const auto &p:projects) {
      const auto name="/tmp/visual_servoing_"+sha256(p.string()).substr(0,20)+".lock";
      const int fd=open(name.c_str(),O_CREAT|O_RDWR|O_CLOEXEC,0600);
      if(fd<0) throw std::runtime_error("cannot open vehicle ownership lock");
      if(flock(fd,LOCK_EX|LOCK_NB)!=0) { close(fd); throw std::runtime_error("another navigation project owns vehicle lock"); }
      files_.push_back(fd);
    }
    for(const auto &entry:std::filesystem::directory_iterator("/proc")) {
      const auto pid=entry.path().filename().string();
      if(pid.find_first_not_of("0123456789")!=std::string::npos || pid==std::to_string(getpid())) continue;
      std::ifstream file(entry.path()/"cmdline",std::ios::binary); std::string raw((std::istreambuf_iterator<char>(file)),{});
      if(raw.empty()) continue;
      std::vector<std::string> args; std::stringstream stream(raw); std::string arg; while(std::getline(stream,arg,'\0')) args.push_back(arg);
      if(std::find(args.begin(),args.end(),"--simulate")!=args.end() || std::find(args.begin(),args.end(),"--show-config")!=args.end()) continue;
      std::error_code ec; const auto cwd=std::filesystem::read_symlink(entry.path()/"cwd",ec); if(ec) continue;
      for(const auto &p:projects) for(std::size_t i=0;i<args.size();++i) {
        const auto filename=std::filesystem::path(args[i]).filename().string();
        if(filename=="main.py" || filename=="roundtrip.py") {
          const auto script=std::filesystem::weakly_canonical(cwd/args[i],ec);
          if(!ec && (script.parent_path()==p || cwd==p || cwd.string().rfind(p.string()+"/",0)==0))
            throw std::runtime_error("legacy navigation process active: PID "+pid);
        }
        if(args[i]=="-m" && i+1<args.size() && (args[i+1]==p.filename().string()+".main" || args[i+1]==p.filename().string()+".roundtrip"))
          throw std::runtime_error("legacy navigation module active: PID "+pid);
      }
    }
  } catch(...) { for(int fd:files_) { flock(fd,LOCK_UN); close(fd); } files_.clear(); throw; }
}
LiveSessionLock::~LiveSessionLock() { for(int fd:files_) { flock(fd,LOCK_UN); close(fd); } }
VehicleSession::VehicleSession(const Config &c,BatchSafety &s,std::atomic<bool> &cancel,SampleObserver observer,EventLogger logger,bool writes,PersonDetectNotifier person_detect):
config_(c),hardware_(c.mission["hardware"]),route_(c.return_route),guards_(route_["guards"]),safety_(s),cancel_(cancel),observer_(std::move(observer)),log_(std::move(logger)),person_detect_(std::move(person_detect)),writes_(writes),predictor_(std::make_shared<PosePredictor>(c)) { connect(); start_feedback(); }
VehicleSession::~VehicleSession() { stop_feedback(); stop_drive(); }
void VehicleSession::check_cancel() {
  if(cancel_.load()) throw std::runtime_error("task canceled");
  check_background();
  if(pause_enabled_ && !handling_pause_ && !aborting_)pause_checkpoint();
}
void VehicleSession::check_background() const { std::lock_guard<std::mutex> lock(drive_mutex_); if(!background_error_.empty()) throw std::runtime_error(background_error_); }
void VehicleSession::wait(double seconds,bool cancellable) {
  const double deadline=runtime_now()+std::max(0.,seconds);
  do { if(cancellable || pause_enabled_) check_cancel(); std::this_thread::sleep_for(std::chrono::duration<double>(std::min(.02,std::max(0.,deadline-runtime_now())))); } while(runtime_now()<deadline);
}
double VehicleSession::remaining(double deadline) const { const double r=deadline-runtime_now(); if(r<=0) throw TransportError("operation deadline elapsed"); return r; }
void VehicleSession::observe_soft_pause(const YAML::Node &status,double received) {
  if(!pause_enabled_ || aborting_)return;
  if(TableClient::soft_pause_active(status)) {
    std::lock_guard<std::mutex> lock(drive_mutex_);
    pause_signal_received_=std::max(pause_signal_received_,received);
    if(!soft_pause_hold_.exchange(true))runtime_clock_.pause(received);
    desired_speed_=0;expires_=0;
  }
}
YAML::Node VehicleSession::pause_status(double &requested,double &received) {
  std::lock_guard<std::mutex> lock(feedback_mutex_);
  if(table_execution_) {
    if(!table_status_error_.empty())throw TransportError("TABLE soft-pause status unavailable: "+table_status_error_);
    if(!table_status_)return {};
    requested=table_status_requested_;received=table_status_received_;
    if(steady_seconds()-received>val(hardware_,"status_cache_max_age_s"))throw TransportError("TABLE soft-pause status stale");
    return YAML::Clone(*table_status_);
  }
  const auto &sample=status_sample_?status_sample_:feedback_sample_;
  if(!sample)throw TransportError("soft-pause status unavailable");
  requested=sample->status_requested;received=sample->status_received;
  if(steady_seconds()-received>val(hardware_,"status_cache_max_age_s"))throw TransportError("soft-pause status stale");
  return YAML::Clone(sample->status);
}
void VehicleSession::pause_checkpoint() {
  double requested=0,received=0;auto raw=pause_status(requested,received);
  if(!raw || raw.IsNull())return; // TABLE collector has not produced its first snapshot yet.
  observe_soft_pause(raw,received);
  if(!soft_pause_hold_)return;
  handling_pause_=true;
  const double began=runtime_clock_.began();
  try {
    if(drive_)zero();
    invalidate_stop("external_soft_pause");
    if(log_)log_("soft_pause_begin","{\"mode\":"+json_string(table_execution_?"table_direct":remote_return_?"remote_direct":"pickup")+",\"received_monotonic\":"+std::to_string(began)+",\"status_raw\":"+status_json(raw)+"}");
    if(pause_observer_)pause_observer_(true,began,0);
    std::clog<<"检测到外部软急停，等待解除后继续运行"<<std::endl;
    for(;;) {
      if(cancel_)throw std::runtime_error("task canceled");
      check_background();
      raw=pause_status(requested,received);
      if(!raw || raw.IsNull())throw TransportError("soft-pause status unavailable");
      const bool held=TableClient::soft_pause_active(raw);
      if(table_execution_) {
        const auto state=table_controller_read(runtime_now()+val(route_,"rpc_timeout_s"));
        if(state.state==0 && !table_route_completed_)table_paused_idle_=true;
      } else {
        safety_.check(TableClient::without_soft_pause(raw));
        // Full-mode feedback must remain valid; pause is not a feedback bypass.
        (void)read(0,true);
      }
      if(!held && requested>=began) {
        const double ended=steady_seconds();
        {
          std::lock_guard<std::mutex> lock(drive_mutex_);
          // A newer sampler may have observed another pause meanwhile.
          double latest_requested=0,latest_received=0;const auto latest=pause_status(latest_requested,latest_received);
          if(TableClient::soft_pause_active(latest) || latest_received<pause_signal_received_)continue;
          desired_speed_=0;expires_=0;last_wheel_speed_=0;feedback_hold_=false;
          runtime_clock_.resume(ended);soft_pause_hold_=false;
        }
        pause_resumed_=ended;++pause_epoch_;
        invalidate_stop("external_soft_pause_resumed");
        if(table_execution_ && table_paused_idle_)table_resume_deadline_=runtime_now()+val(route_,"start_timeout_s");
        if(pause_observer_)pause_observer_(false,began,ended);
        std::clog<<"外部软急停已解除，等待 "<<std::fixed<<std::setprecision(3)<<ended-began<<" 秒，继续运行"<<std::endl;
        if(log_)log_("soft_pause_end","{\"elapsed_s\":"+std::to_string(ended-began)+",\"total_pause_s\":"+std::to_string(runtime_clock_.total())+",\"status_raw\":"+status_json(raw)+"}");
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    handling_pause_=false;
  } catch(...) {handling_pause_=false;throw;}
}
void VehicleSession::set_timeout(double deadline,double maximum) { table_->set_timeout(std::min(remaining(deadline),maximum)); }
void VehicleSession::connect(double timeout) {
  table_.reset(); table_=std::make_unique<TableClient>(hardware_["table_url"].as<std::string>(),timeout>0?timeout:val(hardware_,"request_timeout_s"),writes_,log_,"control");
  if(log_) log_("channel_connected","{\"channel\":\"control\",\"feedback_restarted\":false}");
}
void VehicleSession::retry_read(const std::function<void()> &operation,double deadline,bool cancellable,bool reconnect) {
  std::string last;
  while(runtime_now()<deadline) {
    if(cancellable) check_cancel();
    try { if(reconnect && !table_) connect(std::min(remaining(deadline),val(hardware_,"request_timeout_s"))); operation(); if(runtime_now()>deadline) throw TransportError("late read"); return; }
    catch(const TransportError &e) {
      last=e.what();if(log_) log_("read_retry",json_string(last));
      // Task-owned control client is independent from both feedback workers.
      if(reconnect) table_.reset();
      if(reconnect && log_) log_("channel_reconnect","{\"channel\":\"control\",\"feedback_restarted\":false}");
      wait(std::min(remaining(deadline),val(guards_,"feedback_retry_delay_s")),cancellable);
    }
  }
  throw TransportError("read recovery exhausted: "+last);
}
VehicleSample VehicleSession::read_direct(double deadline,bool) {
  if(!feedback_table_) feedback_table_=std::make_unique<TableClient>(hardware_["table_url"].as<std::string>(),val(hardware_,"feedback_request_timeout_s"),false,log_,"status");
  feedback_table_->set_timeout(val(hardware_,"feedback_request_timeout_s"));
  auto sample=feedback_table_->sample(false,val(hardware_,"status_request_timeout_s"),val(hardware_,"height_feedback_timeout_s"),deadline);
  sample.contact_requested=steady_seconds();sample.contact_input=feedback_table_->read_u8("55");sample.contact_received=steady_seconds();
  if(sample.contact_input>1)throw std::runtime_error("contact 0x55 must be 0 or 1");
  sample.has_contact_feedback=true;return sample;
}
void VehicleSession::start_feedback() {
  { std::lock_guard<std::mutex> lock(feedback_mutex_); feedback_sample_.reset();status_sample_.reset();motion_sample_.reset();feedback_error_.clear(); }
  invalidate_stop("feedback_sampling_restart");
  feedback_stop_=false;
  feedback_thread_=std::thread([this]{ feedback_loop(); });
  if(!enabled(config_.mission["pose_prediction"]["enabled"])) motion_thread_=std::thread([this]{motion_feedback_loop();});
}
void VehicleSession::stop_feedback() {
  feedback_stop_=true;
  feedback_cv_.notify_all();
  if(feedback_thread_.joinable()) feedback_thread_.join();
  if(motion_thread_.joinable()) motion_thread_.join();
  feedback_table_.reset();motion_table_.reset();
}
void VehicleSession::feedback_loop() {
  const double hz=hardware_["status_poll_hz"] ? hardware_["status_poll_hz"].as<double>() : 1.0;
  const double period=1.0/std::max(0.1,hz);
  while(!feedback_stop_) {
    const double due=last_status_poll_+period;
    if(steady_seconds()<due) {
      std::unique_lock<std::mutex> lock(feedback_mutex_);
      feedback_cv_.wait_for(lock,std::chrono::duration<double>(due-steady_seconds()),[this]{return feedback_stop_.load();});
      if(feedback_stop_) break;
    }
    const auto started=steady_seconds();last_status_poll_=started;
    try {
      VehicleSample sample;
      const bool predicts=enabled(config_.mission["pose_prediction"]["enabled"]);
      if(predicts) sample=read_direct(steady_seconds()+val(hardware_,"status_request_timeout_s")+2*val(hardware_,"feedback_request_timeout_s"),false);
      else {
        if(!feedback_table_) feedback_table_=std::make_unique<TableClient>(hardware_["table_url"].as<std::string>(),val(hardware_,"feedback_request_timeout_s"),false,log_,"status");
        ++status_request_count_;
        if(log_) log_("status_poll_requested","{\"count\":"+std::to_string(status_request_count_)+",\"requested\":"+std::to_string(started)+"}");
        const auto raw=feedback_table_->status(false,val(hardware_,"status_request_timeout_s"));sample=TableClient::decode_status(raw);
        sample.requested=sample.status_requested=started;sample.received=sample.status_received=steady_seconds();
      }
      observe_soft_pause(sample.status,sample.status_received);
      {
        std::lock_guard<std::mutex> lock(feedback_mutex_);
        if(predicts) {feedback_sample_.reset();feedback_sample_.emplace(std::move(sample));}
        else {if(!status_sample_ || sample.status_requested>=status_sample_->status_requested) {status_sample_.reset();status_sample_.emplace(std::move(sample));}merge_feedback_locked();}
        feedback_error_.clear();
      }
      feedback_cv_.notify_all();
    } catch(const std::exception &e) {
      std::lock_guard<std::mutex> lock(feedback_mutex_); feedback_error_=e.what();
      feedback_table_.reset();
    }
    const double remaining_period=period-(steady_seconds()-started);
    if(remaining_period>0) {
      std::unique_lock<std::mutex> lock(feedback_mutex_);
      feedback_cv_.wait_for(lock,std::chrono::duration<double>(remaining_period),[this]{return feedback_stop_.load();});
    }
  }
}
void VehicleSession::merge_feedback_locked() {
  if(!status_sample_ || !motion_sample_) return;
  auto sample=*motion_sample_;const auto &status=*status_sample_;
  sample.status.reset(YAML::Clone(status.status));sample.map_name=status.map_name;sample.movement=status.movement;
  sample.requested=status.requested;sample.received=status.received;
  sample.status_requested=status.status_requested;sample.status_received=status.status_received;
  if(stop_proof_) {
    bool invalid=sample.map_name!=stop_proof_->map || !stopped(sample) ||
      distance(sample.pose,stop_proof_->pose)>val(guards_,"stationary_pose_drift_m") ||
      std::abs(wrap(sample.pose[2]-stop_proof_->pose[2]))>val(guards_,"stationary_pose_drift_deg")*pi/180;
    try {if(!safety_.candidate(sample.status))TableClient::check_status(sample.status);if(!motors_clean(sample.status))invalid=true;}
    catch(...) {invalid=true;}
    if(invalid) {stop_proof_.reset();stopped_motion_samples_.clear();++stop_epoch_;stop_confirmed_=false;}
  }
  feedback_sample_.reset();feedback_sample_.emplace(std::move(sample));
}
void VehicleSession::motion_feedback_loop() {
  const double period=1/val(hardware_,"feedback_poll_hz");
  while(!feedback_stop_) {
    const double started=steady_seconds();
    try {
      if(!motion_table_) motion_table_=std::make_unique<TableClient>(hardware_["table_url"].as<std::string>(),val(hardware_,"feedback_request_timeout_s"),false,log_,"feedback");
      auto sample=motion_table_->read_feedback();const double wheel=sample.motion_feedback[0],angle=sample.motion_feedback[1];
      if(std::abs(angle)>val(hardware_,"max_steering_rad")+1e-6 || sample.height<0 || sample.height>val(guards_,"max_fork_height_m"))
        throw std::runtime_error("motion feedback outside configured bounds");
      sample.linear=wheel*std::cos(angle);sample.angular=wheel*std::sin(angle)/val(config_.mission["prealignment"],"planning_wheelbase_m");
      std::optional<VehicleSample> observed;
      {
        std::lock_guard<std::mutex> lock(feedback_mutex_);
        const bool gap=motion_sample_ && sample.motion_requested-motion_sample_->motion_received>val(hardware_,"feedback_max_age_s");
        const double stop_speed=enabled(config_.mission["pickup_contact"]["enabled"])?val(config_.mission["pickup_contact"],"stop_speed_mps"):val(hardware_,"stop_speed_mps");
        const bool moving=std::abs(wheel)>stop_speed || std::abs(sample.linear)>stop_speed || std::abs(sample.angular)>val(hardware_,"stop_angular_speed_rps");
        if(gap || moving) {stopped_motion_samples_.clear();++stop_epoch_;stop_proof_.reset();stop_confirmed_=false;}
        else {
          stopped_motion_samples_.emplace_back(sample.motion_requested,sample.motion_received);
          while(stopped_motion_samples_.size()>2000) stopped_motion_samples_.pop_front();
        }
        if(record_outbound_ && status_sample_ && status_sample_->map_name==map_ &&
           started-status_sample_->status_received<=val(hardware_,"status_cache_max_age_s")) {
          // Only accepted samples with clean safety/map state are recorded.
          auto raw=pause_enabled_?TableClient::without_soft_pause(status_sample_->status):YAML::Clone(status_sample_->status);
          if(safety_.candidate(raw))raw["errorcode"]=YAML::Node(YAML::NodeType::Sequence);
          TableClient::check_status(raw);
          if(!motors_clean(raw))throw std::runtime_error("outbound trajectory motor fault");
          if(outbound_trajectory_.empty() || distance(sample.pose,outbound_trajectory_.back())>=.01) {
            if(outbound_trajectory_.size()>=12000)throw std::runtime_error("outbound trajectory capacity exceeded");
            outbound_trajectory_.push_back(sample.pose);
          }
        }
        motion_sample_=sample;merge_feedback_locked();observed=feedback_sample_;if(observed)observed->status.reset(YAML::Clone(feedback_sample_->status));
      }
      feedback_cv_.notify_all();
      if(observer_ && observed) observer_(*observed);
    } catch(const std::exception &e) {
      {std::lock_guard<std::mutex> lock(feedback_mutex_);feedback_error_=e.what();}
      invalidate_stop("high_rate_read_failed");
      motion_table_.reset();
    }
    const double left=started+period-steady_seconds();
    if(left>0) {std::unique_lock<std::mutex> lock(feedback_mutex_);feedback_cv_.wait_for(lock,std::chrono::duration<double>(left),[this]{return feedback_stop_.load();});}
  }
}
PoseEstimate VehicleSession::estimate(double now) const {
  if(enabled(config_.mission["pose_prediction"]["enabled"])) return predictor_->at(now);
  std::lock_guard<std::mutex> lock(feedback_mutex_);
  if(!feedback_sample_ || now-pose_time(*feedback_sample_)>val(hardware_,"feedback_max_age_s")) throw TransportError("real pose feedback stale");
  return {feedback_sample_->pose,pose_time(*feedback_sample_),now,0,0,"TABLE_0x100"};
}
VehicleSample VehicleSession::read(double deadline,bool safety) {
  if(pause_enabled_ && !handling_pause_ && !aborting_)pause_checkpoint();
  const double end=deadline>0?steady_seconds()+remaining(deadline):steady_seconds()+val(hardware_,"status_request_timeout_s")+2*val(hardware_,"feedback_request_timeout_s");
  std::unique_lock<std::mutex> lock(feedback_mutex_);
  const double max_age=hardware_["status_cache_max_age_s"] ? hardware_["status_cache_max_age_s"].as<double>() : 1.5;
  while(!feedback_sample_ && !feedback_stop_ && steady_seconds()<end)
    feedback_cv_.wait_for(lock,std::chrono::milliseconds(20));
  if(!feedback_sample_) throw TransportError("vehicle feedback cache unavailable: "+feedback_error_);
  auto sample=*feedback_sample_;sample.status.reset(YAML::Clone(feedback_sample_->status));
  lock.unlock();
  const double now=steady_seconds();
  for(double stamp:{sample.status_requested,sample.status_received,sample.pose_requested,sample.pose_received,sample.height_requested,sample.height_received,sample.motion_requested,sample.motion_received,sample.contact_requested,sample.contact_received})
    if(!std::isfinite(stamp)||stamp>now+config_.mission["runtime_guards"]["future_telemetry_tolerance_s"].as<double>()) throw TransportError("invalid feedback cache timestamp");
  const bool predicts=enabled(config_.mission["pose_prediction"]["enabled"]);
  const double motion_age=predicts?max_age:val(hardware_,"feedback_max_age_s");
  if(now-sample.status_received>max_age || now-pose_time(sample)>motion_age || now-sample.height_received>motion_age ||
     (!predicts && (!sample.has_motion_feedback || now-sample.motion_received>motion_age || !sample.has_contact_feedback || now-sample.contact_received>motion_age))) {
    invalidate_stop("feedback_age_exceeded");
    if(drive_) zero();
    if(log_)log_("feedback_stale",sample_json(sample));
    throw TransportError("vehicle feedback cache stale");
  }
  const auto checked=pause_enabled_ && !aborting_?TableClient::without_soft_pause(sample.status):YAML::Clone(sample.status);
  try {if(safety) safety_.check(checked); else safety_.observe(checked);}
  catch(const std::exception &e) {invalidate_stop("safety_status_invalid");if(log_)log_("safety_status_rejected","{\"reason\":"+json_string(e.what())+",\"sample\":"+sample_json(sample)+"}");throw;}
  if(map_.empty()) map_=sample.map_name;
  if(safety && sample.map_name!=map_) {invalidate_stop("map_changed");throw std::runtime_error("vehicle map changed");}
  if(sample.height>val(guards_,"max_fork_height_m")) throw std::runtime_error("invalid fork feedback height");
  if(safety && fork_phase_==ForkPhase::PickupLow && lower_initial_ && (sample.height<val(hardware_,"lowered_height_min_m")-1e-12 || sample.height>*lower_initial_+val(hardware_["runtime_guards"],"lower_fork_rise_limit_m"))) throw std::runtime_error("unexpected fork motion after descent");
  if(safety && fork_phase_==ForkPhase::PickupLift && (sample.height<val(hardware_,"lowered_height_min_m")-1e-12 || sample.height>std::min(val(config_.mission["runtime_guards"],"max_fork_height_m"),val(config_.mission["pickup_lift"],"target_height_m")+val(config_.mission["pickup_lift"],"tolerance_m")+val(hardware_,"startup_height_max_overshoot_m"))+1e-12)) throw std::runtime_error("pickup lift height outside protection limits");
  if(safety && fork_phase_==ForkPhase::ReturnHold) verify_lifted(sample);
  if(safety && height_reference_ && std::abs(sample.height-*height_reference_)>val(guards_,"fork_height_drift_m")) throw std::runtime_error("fork height changed during return");
  if(!stopped(sample)) {stop_confirmed_=false;
    bool had;{std::lock_guard<std::mutex> lock(feedback_mutex_);had=stop_proof_.has_value();}
    if(had)invalidate_stop("motion_or_status_changed");
  }
  // Stop verification still consumes independent real poses. Its relaxed safety
  // checks must not leave a healthy legacy predictor frozen.
  if(predicts && predictor_->ready()) {
    try {
      if(predictor_->observe(sample) && log_) log_("real_pose_correction",estimate_json(predictor_->at(pose_time(sample))));
    } catch(const std::exception &e) {
      if(safety) throw;
      // A prediction failure cannot prevent proof that the vehicle stopped.
      // It stays invalid until an explicit reset with real steering feedback.
      predictor_->invalidate(e.what());
      if(log_) log_("stop_prediction_invalid",json_string(e.what()));
    }
  }
  if(predicts && observer_) observer_(sample);
  return sample;
}
VehicleSample VehicleSession::moving_read() {
  check_cancel();
  // read() copies independently timestamped caches; no RPC blocks control.
  // The independent sender owns command TTL and telemetry-age zero holds.
  auto sample=read();
  {std::lock_guard<std::mutex> lock(drive_mutex_);if(feedback_hold_) throw TransportError("feedback expired; stopped recovery required");}
  return sample;
}
bool VehicleSession::stopped(const VehicleSample &s) const {
  const double cap=enabled(config_.mission["pickup_contact"]["enabled"])?val(config_.mission["pickup_contact"],"stop_speed_mps"):val(hardware_,"stop_speed_mps");
  return (s.has_motion_feedback || !s.movement) && std::abs(s.linear)<=cap && (!s.has_motion_feedback || std::abs(s.motion_feedback[0])<=cap) && std::abs(s.angular)<=val(hardware_,"stop_angular_speed_rps");
}
void VehicleSession::idle(double deadline) {
  if(!deadline) deadline=runtime_now()+val(hardware_,"feedback_recovery_stop_timeout_s");
  retry_read([&]{ set_timeout(deadline,val(hardware_,"request_timeout_s")); if(table_->read_u8("211")!=0) throw std::runtime_error("route already active"); TableClient::check_idle(table_->status(true)); },deadline);
}
RouteSample VehicleSession::route_read(double deadline,bool safety) {
  const double span=runtime_now()+val(guards_,"snapshot_max_duration_s");
  if(!deadline || span<deadline) deadline=span;
  RouteSample out; out.vehicle=read(deadline,safety);
  for(auto item:std::vector<std::pair<const char *,unsigned *>>{{"211",&out.state},{"212",&out.fault1},{"213",&out.fault2}}) {
    set_timeout(deadline,val(route_,"rpc_timeout_s")); *item.second=table_->read_u8(item.first);
  }
  if(route_owned_ && log_)log_("return_controller_snapshot","{\"state_211\":"+std::to_string(out.state)+",\"fault_212\":"+std::to_string(out.fault1)+",\"fault_213\":"+std::to_string(out.fault2)+",\"sample\":"+sample_json(out.vehicle)+"}");
  if(out.state>1 || (safety && (out.fault1 || out.fault2))) throw std::runtime_error("TABLE route state/fault invalid");
  if(runtime_now()>deadline) throw TransportError("route snapshot acquisition too long");
  return out;
}
VehicleSample VehicleSession::stationary(bool baseline) {
  VehicleSample cached;
  if(!baseline && reuse_stop(cached)) return cached;
  if(!baseline) return confirm_stop(runtime_now()+val(route_,"stop_timeout_s"),true);
  // Before ownership, only observe: never brake, clear a task, or move the fork.
  const double began=steady_seconds(),timeout=val(hardware_,"stop_timeout_s"),deadline=runtime_now()+timeout;
  const auto required=hardware_["stable_samples"].as<unsigned>();
  std::optional<VehicleSample> reference,last;
  double previous=0,next_log=began;unsigned count=0;std::uint64_t epoch=0;
  if(log_)log_("origin_wait_started","{\"timeout_s\":"+std::to_string(timeout)+",\"required_samples\":"+std::to_string(required)+"}");
  try {
    while(runtime_now()<deadline) {
      check_cancel();RouteSample current;
      retry_read([&]{current=route_read(deadline,false);},deadline);
      check_cancel();last=current.vehicle;
      auto validate=[&](const RouteSample &s) {
        if(s.fault1 || s.fault2)throw std::runtime_error("startup TABLE route fault");
        if(!safety_.candidate(s.vehicle.status))safety_.check(s.vehicle.status);
        if(s.vehicle.map_name!=map_)throw std::runtime_error("vehicle map changed while waiting for origin");
      };
      validate(current);
      if(steady_seconds()>=next_log) {
        if(log_)log_("origin_wait_stationary","{\"elapsed_s\":"+std::to_string(steady_seconds()-began)+",\"state_211\":"+std::to_string(current.state)+",\"sample\":"+sample_json(current.vehicle)+"}");
        next_log=steady_seconds()+1.;
      }
      std::uint64_t current_epoch;
      {std::lock_guard<std::mutex> lock(feedback_mutex_);current_epoch=stop_epoch_;}
      if(current.state || !stopped(current.vehicle) || current_epoch!=epoch) {reference.reset();count=0;epoch=current_epoch;}
      if(!current.state && stopped(current.vehicle)) {
        const auto &sample=current.vehicle;
        if(!reference)reference=sample;
        try {drift(sample,*reference,val(guards_,"baseline_pose_drift_m"),val(guards_,"baseline_pose_drift_deg"));}
        catch(const std::runtime_error &) {reference=sample;count=0;}
        const double received=sample.has_motion_feedback?sample.motion_received:sample.status_received;
        if(received>previous) {previous=received;++count;}
        // Status arrives at a lower rate than 0x20. Wait for a post-stop
        // snapshot rather than combining an old moving status with new motion.
        const double stationary_since=reference->has_motion_feedback?reference->motion_requested:reference->status_requested;
        if(count>=required && sample.status_requested>=stationary_since &&
           sample.height_received-sample.requested<=val(guards_,"baseline_max_rpc_s")) {
          idle(deadline);check_cancel();
          RouteSample fresh;retry_read([&]{fresh=route_read(deadline,false);},deadline);
          check_cancel();last=fresh.vehicle;validate(fresh);
          bool unchanged;{std::lock_guard<std::mutex> lock(feedback_mutex_);unchanged=epoch==stop_epoch_;}
          if(fresh.state || !stopped(fresh.vehicle) || !unchanged) {reference.reset();count=0;continue;}
          try {drift(fresh.vehicle,*reference,val(guards_,"baseline_pose_drift_m"),val(guards_,"baseline_pose_drift_deg"));}
          catch(const std::runtime_error &) {reference.reset();count=0;continue;}
          safety_.baseline({fresh.vehicle});stop_confirmed_=true;
          if(log_)log_("origin_baseline_verified","{\"samples\":"+std::to_string(count)+",\"elapsed_s\":"+std::to_string(steady_seconds()-began)+",\"status_age_s\":"+std::to_string(steady_seconds()-fresh.vehicle.status_received)+",\"pose_age_s\":"+std::to_string(steady_seconds()-pose_time(fresh.vehicle))+",\"sample\":"+sample_json(fresh.vehicle)+"}");
          return fresh.vehicle;
        }
      }
      wait(std::min(val(hardware_,"poll_interval_s"),remaining(deadline)));
    }
    throw std::runtime_error("origin stationary wait timed out");
  } catch(const std::exception &e) {
    stop_confirmed_=false;
    const std::string reason=runtime_now()>=deadline && !cancel_?"origin stationary wait timed out: "+std::string(e.what()):e.what();
    if(log_)log_("origin_wait_failed","{\"elapsed_s\":"+std::to_string(steady_seconds()-began)+",\"reason\":"+json_string(reason)+",\"sample\":"+(last?sample_json(*last):"null")+"}");
    throw std::runtime_error(reason);
  }
}
VehicleSample VehicleSession::require_stationary(double deadline,bool safety) {
  VehicleSample s; retry_read([&]{s=read(deadline,safety);},deadline,safety,false);
  if(!stopped(s)) throw std::runtime_error("vehicle moved during stationary operation");
  return s;
}
void VehicleSession::start_drive() {
  if(!writes_ || !owned_) throw std::runtime_error("drive requires verified vehicle ownership");
  if(sender_.joinable()) return;
  drive_=std::make_unique<WebSocketChannel>(hardware_["drive_url"].as<std::string>(),val(hardware_,"drive_send_timeout_s"));
  const auto actual=require_stationary(runtime_now()+val(hardware_,"stop_timeout_s"));
  initialize_prediction(actual);
  desired_rate_=val(hardware_,"steering_rate_rps"); sender_stop_=false;
  sender_=std::thread([this] {
    const double period=1/val(hardware_,"command_rate_hz");
    while(!sender_stop_) {
      const double tick=steady_seconds();
      std::string sent_event;
      std::string event_name="drive_command_sent";
      bool send_failed=false;
      {
        std::lock_guard<std::mutex> lock(drive_mutex_);
        if(soft_pause_hold_) {desired_speed_=0;expires_=0;}
        if(std::abs(desired_speed_)>0 && (cancel_ || steady_seconds()>=expires_)) {
          desired_speed_=0; expires_=0;
          background_error_=cancel_?"task canceled":"speed command expired; further motion inhibited";
        }
        try {
          if(std::abs(desired_speed_)>0) {
            std::lock_guard<std::mutex> feedback_lock(feedback_mutex_);
            const double now=steady_seconds(),age=val(hardware_,"status_cache_max_age_s");
            if(!feedback_sample_ || now-feedback_sample_->status_received>age || now-feedback_sample_->height_received>age ||
               now-pose_time(*feedback_sample_)>(enabled(config_.mission["pose_prediction"]["enabled"])?val(config_.mission["pose_prediction"],"max_extrapolation_s"):val(hardware_,"feedback_max_age_s")) ||
               (!enabled(config_.mission["pose_prediction"]["enabled"]) && (!feedback_sample_->has_motion_feedback || now-feedback_sample_->motion_received>val(hardware_,"feedback_max_age_s") || now-feedback_sample_->height_received>val(hardware_,"feedback_max_age_s") || !feedback_sample_->has_contact_feedback || now-feedback_sample_->contact_received>val(hardware_,"feedback_max_age_s")))) {
              desired_speed_=0;expires_=0;feedback_hold_=true;
              stop_proof_.reset();stopped_motion_samples_.clear();++stop_epoch_;stop_confirmed_=false;
            }
          }
          if(!remote_return_ && desired_speed_>0) {
            std::lock_guard<std::mutex> feedback_lock(feedback_mutex_);
            if(feedback_sample_ && feedback_sample_->has_contact_feedback && feedback_sample_->contact_input==1) {desired_speed_=0;expires_=0;}
          }
          double actual=desired_steering_;
          if(enabled(config_.mission["pose_prediction"]["enabled"])) actual=predictor_->ready()?predictor_->steering(steady_seconds()):desired_steering_;
          else {std::lock_guard<std::mutex> lock(feedback_mutex_);if(feedback_sample_)actual=feedback_sample_->motion_feedback[1];}
          const double cosine=actual*desired_steering_<=0?1.:std::max(std::cos(actual),std::cos(desired_steering_));
          const double curvature=std::abs(std::tan(actual))/val(config_.mission["prealignment"],"planning_wheelbase_m");
          const double lateral_cap=std::sqrt(val(config_.mission["speed_planning"]["adaptive_speed"],"max_lateral_accel_mps2")/std::max(curvature,1e-9));
          const double desired=std::copysign(std::min(std::abs(desired_speed_),lateral_cap),desired_speed_);
          const double wheel_cap=remote_return_?val(route_["motion_profile"],"220"):val(hardware_,"max_speed_mps");
          const auto profile=remote_return_?route_["motion_profile"]:config_.mission["motion_profile"];
          const double wanted=std::min(wheel_cap,std::abs(desired)/std::max(.01,cosine));
          const double dt=last_send_time_>0?std::clamp(steady_seconds()-last_send_time_,0.,.3):period;
          // Rate-limit rolling speed too. Emergency/intentional zero always wins.
          const double previous=std::abs(last_wheel_speed_);
          const double magnitude=std::abs(desired)<=1e-12?0.:std::clamp(wanted,std::max(0.,previous-val(profile,"604")*dt),previous+val(profile,"600")*dt);
          // Requested and measured steering both constrain center speed. A
          // safety cap may override normal deceleration, just like explicit zero.
          const double wheel=std::copysign(std::min(magnitude,wanted),desired);
          const std::string payload=drive_payload(wheel,desired_steering_,desired_rate_);
          const double send_started=steady_seconds();
          const auto sequence=++drive_command_sequence_;
          std::string send_error;
          try {
            drive_->send(payload,val(hardware_,"drive_send_timeout_s"));
          } catch(const std::exception &e) {
            send_error=e.what();
          } catch(...) {
            send_error="unknown send failure";
          }
          if(!send_error.empty()) {
            desired_speed_=0; expires_=0; background_error_=send_error;predictor_->invalidate(background_error_);
            sent_event=drive_command_event(sequence,"periodic",send_started,steady_seconds(),
                                           desired,wheel,desired_steering_,desired_rate_,payload,"failed_or_uncertain",send_error);
            event_name="drive_command_send_failed";send_failed=true;
          } else {
            last_send_time_=steady_seconds();last_wheel_speed_=wheel;
            if(wheel==0 && last_zero_request_==0) last_zero_request_=last_send_time_;
            sent_event=drive_command_event(sequence,"periodic",send_started,last_send_time_,
                                           desired,wheel,desired_steering_,desired_rate_,payload,"write_completed");
            if(enabled(config_.mission["pose_prediction"]["enabled"])) predictor_->sent(last_send_time_,-wheel,desired_steering_,desired_rate_);
            if(!background_error_.empty()) predictor_->invalidate(background_error_);
          }
        }
        catch(const std::exception &e) {
          desired_speed_=0; expires_=0; background_error_=e.what();predictor_->invalidate(background_error_);
          send_failed=true;
        }
      }
      if(log_ && !sent_event.empty()) {
        try { log_(event_name,sent_event); }
        catch(const std::exception &e) {
          std::lock_guard<std::mutex> lock(drive_mutex_);
          desired_speed_=0; expires_=0; background_error_=std::string("drive command log failed: ")+e.what();
          predictor_->invalidate(background_error_);
          break;
        }
      }
      if(send_failed) break;
      while(!sender_stop_ && steady_seconds()-tick<period) std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
  });
}
void VehicleSession::initialize_prediction(const VehicleSample &sample) {
  if(!stopped(sample) || steady_seconds()-pose_time(sample)>val(hardware_,"status_cache_max_age_s"))
    throw std::runtime_error("prediction reset requires fresh stationary feedback");
  table_->set_timeout(val(hardware_,"request_timeout_s"));
  const double steering=sample.has_motion_feedback?sample.motion_feedback[1]:table_->read_float("24");
  std::lock_guard<std::mutex> lock(drive_mutex_);
  if(enabled(config_.mission["pose_prediction"]["enabled"])) predictor_->reset(sample,steering);
  desired_steering_=steering;
  if(log_) log_(enabled(config_.mission["pose_prediction"]["enabled"])?"prediction_initialized":"real_feedback_initialized","{\"steering_rad\":"+std::to_string(steering)+",\"sample\":"+sample_json(sample)+"}");
}
void VehicleSession::stop_drive() { sender_stop_=true; if(sender_.joinable()) sender_.join(); drive_.reset(); }
void VehicleSession::command(double speed,double steering,double rate) {
  const auto epoch=pause_epoch_;
  check_cancel();
  if(epoch!=pause_epoch_)return; // Recompute from the resumed controller, never replay a stale demand.
  if(!drive_ || !writes_ || !owned_) throw std::runtime_error("drive unavailable");
  if(!std::isfinite(speed) || (remote_return_?speed>0:speed<0) || std::abs(speed)>(remote_return_?val(route_["motion_profile"],"220"):val(hardware_,"max_speed_mps")) || !std::isfinite(steering) || std::abs(steering)>val(hardware_,"max_steering_rad") || !std::isfinite(rate) || rate<=0 || rate>val(hardware_,"max_steering_rate_rps")) throw std::runtime_error("drive command outside configured limits");
  std::lock_guard<std::mutex> lock(drive_mutex_);
  if(soft_pause_hold_) {desired_speed_=0;expires_=0;return;}
  if(!background_error_.empty() || (feedback_hold_ && std::abs(speed)>0) || cancel_) throw std::runtime_error("motion inhibited");
  if(std::abs(speed)>0) {last_zero_request_=0;invalidate_stop("nonzero_drive_command");}
  const double cap=remote_return_?val(route_,"node_speed_mps"):val(config_.mission["pose_prediction"],"max_center_speed_mps");
  desired_speed_=std::copysign(std::min(std::abs(speed),cap),speed); desired_steering_=steering; desired_rate_=rate; expires_=std::abs(speed)>0?steady_seconds()+val(hardware_,"command_ttl_s"):0;
}
void VehicleSession::zero(bool center) {
  std::unique_lock<std::mutex> lock(drive_mutex_); desired_speed_=0; expires_=0;
  if(center) desired_steering_=0;
  if(drive_) {
    std::string event;
    std::string event_name="drive_command_sent",send_error;
    std::exception_ptr failure;
    const std::string payload=drive_payload(0,desired_steering_,desired_rate_);
    const double send_started=steady_seconds();
    const auto sequence=++drive_command_sequence_;
    try {
      drive_->send(payload,val(hardware_,"drive_send_timeout_s"));
    } catch(const std::exception &e) {
      failure=std::current_exception();send_error=e.what();event_name="drive_command_send_failed";
      predictor_->invalidate("zero command transmission failed");
      event=drive_command_event(sequence,"explicit_zero",send_started,steady_seconds(),0,0,desired_steering_,desired_rate_,payload,"failed_or_uncertain",send_error);
    } catch(...) {
      failure=std::current_exception();send_error="unknown send failure";event_name="drive_command_send_failed";
      predictor_->invalidate("zero command transmission failed");
      event=drive_command_event(sequence,"explicit_zero",send_started,steady_seconds(),0,0,desired_steering_,desired_rate_,payload,"failed_or_uncertain",send_error);
    }
    if(!failure) {
      const double sent=steady_seconds();last_send_time_=sent;last_wheel_speed_=0;
      if(last_zero_request_==0) last_zero_request_=sent;
      event=drive_command_event(sequence,"explicit_zero",send_started,sent,0,0,desired_steering_,desired_rate_,payload,"write_completed");
      try { if(enabled(config_.mission["pose_prediction"]["enabled"])) predictor_->sent(sent,0,desired_steering_,desired_rate_); }
      catch(...) { failure=std::current_exception(); }
    }
    lock.unlock();
    if(log_) log_(event_name,event);
    if(failure) std::rethrow_exception(failure);
  }
}
void VehicleSession::write_parameter(const std::string &address,double target,double deadline,bool integer,bool cancellable) {
  if(pause_enabled_)check_cancel();
  if(cancellable) check_cancel();
  auto pending=uncertain_parameter_writes_.find(address);
  if(pending!=uncertain_parameter_writes_.end() && pending->second!=target)
    throw std::runtime_error("unresolved earlier parameter write "+address);
  if(pending==uncertain_parameter_writes_.end()) {
    if(!table_) connect(std::min(remaining(deadline),val(hardware_,"request_timeout_s")));
    set_timeout(deadline,val(hardware_,"request_timeout_s"));
    uncertain_parameter_writes_[address]=target;
    try {if(integer)table_->write_u16(address,static_cast<unsigned>(target));else table_->write_float(address,target);}
    catch(const TransportError &e) {
      if(log_) log_("parameter_write_uncertain","{\"address\":"+json_string(address)+",\"error\":"+json_string(e.what())+",\"replayed\":false}");
      table_.reset();
    }
  }
  double actual=0;
  retry_read([&]{set_timeout(deadline,val(hardware_,"request_timeout_s"));actual=integer?table_->read_u16(address):table_->read_float(address);},deadline,cancellable);
  if(std::abs(actual-target)>val(hardware_["runtime_guards"],"profile_readback_tolerance"))
    throw std::runtime_error("parameter readback mismatch "+address);
  uncertain_parameter_writes_.erase(address);
}
void VehicleSession::collision(unsigned v) {
  // The same switch owns all automatic writes, including failure cleanup.
  if(!enabled(route_["table_change_480_enabled"])) return;
  collision_dirty_=true;
  // Previously 0x162 toggled the laser mask; 0x480 selects a collision area.
  write_parameter("480",v,runtime_now()+val(hardware_,"feedback_recovery_stop_timeout_s"),true,false);
  if(v==0) collision_dirty_=false;
  log_("collision_register","{\"value\":"+std::to_string(v)+"}");
}
void VehicleSession::notify_person_detect(bool value,const std::string &phase,double distance_m) {
  if(!person_detect_)return;
  const auto fields="{\"value\":"+std::string(value?"true":"false")+",\"phase\":"+json_string(phase)+
    ",\"distance_m\":"+(std::isfinite(distance_m)?std::to_string(distance_m):"null")+
    ",\"register_480\":"+(value?"2":"0")+",\"register_480_verified\":true";
  try {person_detect_(value,phase,distance_m);}
  catch(const std::exception &e) {
    if(log_)log_("person_detect_publish_failed",fields+",\"error\":"+json_string(e.what())+"}");
    throw std::runtime_error("person_detect publish failed: "+std::string(e.what()));
  }
  catch(...) {throw std::runtime_error("person_detect publish failed: unknown publication failure");}
  if(log_)log_("person_detect",fields+"}");
}
void VehicleSession::prepare(const YAML::Node &profile,bool pickup,bool release_collision) {
  check_cancel(); if(!writes_ || dirty_ || !backup_.empty() || (owned_ && (pickup || fork_phase_!=ForkPhase::ReturnHold))) throw std::runtime_error("invalid profile preparation");
  auto s=stationary(); (void)s; idle();
  const auto g=hardware_["runtime_guards"];
  const double deadline=runtime_now()+std::max(val(g,"profile_prepare_min_timeout_s"),val(hardware_,"feedback_recovery_stop_timeout_s")+(val(g,"profile_prepare_read_multiplier")*profile.size()+val(g,"profile_prepare_extra_reads"))*val(hardware_,"request_timeout_s"));
  for(const auto &p:profile) {
    double original=0; const auto a=p.first.as<std::string>();
    retry_read([&]{require_stationary(deadline); set_timeout(deadline,val(hardware_,"request_timeout_s")); original=table_->read_float(a);},deadline); backup_[a]=original;
  }
  idle(deadline); require_stationary(deadline); check_cancel(); owned_=true;
  if(pickup) {
    remote_return_=false;pickup_contact_pose_.reset();pickup_extra_distance_=0;
    {std::lock_guard<std::mutex> lock(feedback_mutex_);outbound_trajectory_.clear();outbound_trajectory_.push_back(s.pose);}
    record_outbound_=route_["mode"].as<std::string>()=="remote_direct";start_drive();
    if(enabled(route_["table_change_480_enabled"])) {
      collision(2);
      notify_person_detect(true,"pickup_prepare");
    }
  } else if(release_collision) collision(0);
  for(const auto &p:profile) {
    check_cancel(); require_stationary(deadline); const auto a=p.first.as<std::string>(); const double target=p.second.as<double>();
    dirty_=true; write_parameter(a,target,deadline);
    require_stationary(deadline);
  }
  for(const auto &p:profile) {
    check_cancel(); require_stationary(deadline);
    double actual=0;retry_read([&]{set_timeout(deadline,val(hardware_,"request_timeout_s"));actual=table_->read_float(p.first.as<std::string>());},deadline);
    if(std::abs(actual-p.second.as<double>())>val(g,"profile_readback_tolerance")) throw std::runtime_error("full profile verification failed");
  }
  log_("profile_prepared","{}");
}
VehicleSample VehicleSession::startup_height() {
  check_cancel(); const auto c=config_.mission;
  const bool adjust=enabled(c["startup_lift"]["enabled"]);
  const double deadline=runtime_now()+val(c,"detect_height_timeout_s");
  log_("startup_stop_begin","{}");confirm_stop(deadline);log_("startup_stop_confirmed","{}"); idle(deadline);log_("startup_idle_confirmed","{}"); auto initial=require_stationary(deadline);log_("startup_stationary",sample_json(initial)); zero(true);
  const double target=adjust?val(c,"detect_height_m"):initial.height;
  if(!adjust && (target<val(hardware_,"lowered_height_min_m") || target>val(c["runtime_guards"],"max_fork_height_m")))
    throw std::runtime_error("startup current fork height outside operating bounds");
  const double low=std::max(val(hardware_,"lowered_height_min_m"),target-val(hardware_,"startup_height_lower_tolerance_m"));
  const double high=std::min(val(c["runtime_guards"],"max_fork_height_m"),target+val(hardware_,"startup_height_upper_tolerance_m"));
  const int direction=initial.height<low?1:initial.height>high?-1:0;
  if(adjust && direction) { check_cancel(); set_timeout(deadline,val(hardware_,"request_timeout_s")); table_->write_float("48",target); log_("startup_height_sent","{}"); }
  if(!adjust)log_("startup_height_skipped","{\"reason\":\"disabled\",\"configured_height_m\":"+std::to_string(val(c,"detect_height_m"))+",\"reference_height_m\":"+std::to_string(target)+"}");
  HeightStability stable(low,high,val(hardware_,"startup_height_settle_s"),val(hardware_,"startup_height_stability_span_m"),hardware_["stable_samples"].as<std::size_t>());
  while(runtime_now()<deadline) {
    check_cancel(); auto s=require_stationary(deadline);
    const double excess=direction>0?std::max(0.,s.height-high):direction<0?std::max(0.,low-s.height):std::max({0.,low-s.height,s.height-high});
    if(excess>val(hardware_,"startup_height_max_overshoot_m") || (direction<=0 && s.height<val(hardware_,"lowered_height_min_m"))) throw std::runtime_error("startup fork overtravel");
    if(stable.update(s.height_received,s.height)) {
      log_("startup_height_ready","{\"automatic_adjustment\":"+std::string(adjust?"true":"false")+",\"reference_height_m\":"+std::to_string(s.height)+",\"sample\":"+sample_json(s)+"}");
      return s;
    }
    wait(val(hardware_,"poll_interval_s"));
  }
  throw std::runtime_error("startup fork failed to settle");
}
VehicleSample VehicleSession::lower(const VehicleSample &input) {
  check_cancel();
  const double limit=val(hardware_["runtime_guards"],"lower_feedback_sample_max_age_s");
  VehicleSample s=input;
  if(lower_sent_) throw std::runtime_error("lower fork command repeated");
  const double deadline=runtime_now()+val(hardware_,"feedback_recovery_stop_timeout_s");
  const double checked_at=steady_seconds();
  const bool waiting=!lowering_feedback_fresh(s,checked_at,limit);
  if(log_) {
    std::ostringstream fields; fields.imbue(std::locale::classic()); fields<<std::setprecision(17)
      <<"{\"pose_age_s\":"<<checked_at-pose_time(s)<<",\"height_age_s\":"<<checked_at-s.height_received
      <<",\"max_age_s\":"<<limit<<",\"waiting_for_fresh_feedback\":"<<(waiting?"true":"false")<<'}';
    log_("lower_feedback_check",fields.str());
  }
  if(waiting) {
    zero();
    while(runtime_now()<deadline) {
      check_cancel();s=read(deadline);
      if(lowering_feedback_fresh(s,steady_seconds(),limit)) break;
      wait(val(hardware_,"poll_interval_s"));
    }
  }
  // Revalidate the latest cache and safety flags without an extra vehicle RPC.
  s=read();
  if(!lowering_feedback_fresh(s,steady_seconds(),limit)) {
    zero(); throw TransportError("lower fork feedback wait timeout");
  }
  const double target=val(config_.mission,"target_height_m");
  if(s.height<val(hardware_,"lowered_height_min_m")) throw std::runtime_error("cannot raise fork during final descent");
  lower_sent_=true; lower_initial_=s.height;
  if(s.height<=target+1e-12 && s.height<=val(hardware_,"lowered_height_max_m")) return s;
  table_->set_timeout(val(hardware_,"request_timeout_s")); check_cancel(); table_->write_float("48",target); log_("fork_lower_sent",sample_json(s));
  return s;
}
void VehicleSession::invalidate_stop(const std::string &reason,bool clear_samples) {
  bool had=false;
  {std::lock_guard<std::mutex> lock(feedback_mutex_);had=stop_proof_.has_value();stop_proof_.reset();++stop_epoch_;if(clear_samples)stopped_motion_samples_.clear();stop_confirmed_=false;}
  if(had && log_) log_("stop_evidence_invalidated","{\"reason\":"+json_string(reason)+"}");
}
bool VehicleSession::reuse_stop(VehicleSample &sample) {
  const auto before=pause_epoch_;
  if(pause_epoch_ && pause_enabled_ && !handling_pause_ && !reacquiring_stop_) {
    bool missing;{std::lock_guard<std::mutex> lock(feedback_mutex_);missing=!stop_proof_;}
    if(missing) {
      reacquiring_stop_=true;
      try {sample=confirm_stop(runtime_now()+val(hardware_,"stop_timeout_s"),false,pause_resumed_);reacquiring_stop_=false;return true;}
      catch(...) {reacquiring_stop_=false;throw;}
    }
  }
  StopProof proof;
  {std::lock_guard<std::mutex> lock(feedback_mutex_);if(!stop_proof_)return false;proof=*stop_proof_;}
  sample=read();
  if(before!=pause_epoch_)return reuse_stop(sample);
  bool valid=false;
  {std::lock_guard<std::mutex> lock(feedback_mutex_);valid=stop_proof_ && proof.epoch==stop_epoch_ && sample.map_name==proof.map && stopped(sample) && distance(sample.pose,proof.pose)<=val(guards_,"stationary_pose_drift_m") && std::abs(wrap(sample.pose[2]-proof.pose[2]))<=val(guards_,"stationary_pose_drift_deg")*pi/180;}
  if(!valid) {invalidate_stop("stop_evidence_changed");return false;}
  stop_confirmed_=true;
  if(log_)log_("stop_evidence_reused","{\"since\":"+std::to_string(proof.since)+",\"samples\":"+std::to_string(proof.count)+"}");
  return true;
}
VehicleSample VehicleSession::confirm_stop(double deadline,bool route,double since,double duration,bool safety,bool release) {
  VehicleSample reused;
  if(!route && safety && !cancel_ && !reacquiring_stop_) {
    try {if(reuse_stop(reused))return reused;}catch(const TransportError &) { /* fresh proof below */ }
  }
  stop_confirmed_=false;
  if(drive_) zero();
  if(!since) since=steady_seconds();
  double previous=0;unsigned legacy_count=0;VehicleSample sample;std::optional<VehicleSample> reference;auto epoch=pause_epoch_;
  while(runtime_now()<deadline) {
    if(safety)check_cancel();
    if(epoch!=pause_epoch_) {since=std::max(since,pause_resumed_);reference.reset();previous=0;legacy_count=0;epoch=pause_epoch_;}
    retry_read([&]{sample=read(deadline,false);},deadline,false,false);
    const double motion_requested=sample.has_motion_feedback?sample.motion_requested:sample.status_requested;
    if(motion_requested>=since) {
      if(stopped(sample)) {
        if(!reference) reference=sample;
        try {drift(sample,*reference,val(guards_,"stationary_pose_drift_m"),val(guards_,"stationary_pose_drift_deg"));}
        catch(const std::runtime_error &) {
          invalidate_stop("stationary_pose_drift");reference=sample;
          wait(val(hardware_,"poll_interval_s"),false);continue;
        }
      } else reference.reset();
    }
    StopProof proof;proof.since=since;
    if(sample.has_motion_feedback) {
      std::lock_guard<std::mutex> lock(feedback_mutex_);proof.epoch=stop_epoch_;
      for(const auto &v:stopped_motion_samples_) if(v.first>=since) {if(!proof.count)proof.first=v.second;proof.last=v.second;++proof.count;}
    } else if(sample.status_requested>=since && sample.status_received>previous) {
      previous=sample.status_received;legacy_count=stopped(sample)?legacy_count+1:0;proof.count=legacy_count;proof.first=since;proof.last=sample.status_received;
      std::lock_guard<std::mutex> lock(feedback_mutex_);proof.epoch=stop_epoch_;
    }
    if(proof.count>=hardware_["stable_samples"].as<unsigned>() && proof.last-proof.first+1e-9>=duration) {
      // One collector supplies safety/map state. Only 0x20 supplies real-mode motion.
      auto status=read(deadline,safety);
      if(epoch!=pause_epoch_)continue;
      if(route) {
        set_timeout(deadline,val(route_,"rpc_timeout_s"));if(table_->read_u8("211")!=0){wait(val(hardware_,"poll_interval_s"),false);continue;}
        if(safety)for(const char *address:{"212","213"}) {set_timeout(deadline,val(route_,"rpc_timeout_s"));if(table_->read_u8(address)!=0)throw std::runtime_error("TABLE route fault during stop acceptance");}
        if(release) {
          set_timeout(deadline,val(route_,"rpc_timeout_s"));
          try {TableClient::check_idle(table_->status(true));}catch(const TransportError &){throw;}catch(const std::runtime_error &){wait(val(hardware_,"poll_interval_s"),false);continue;}
        }
      }
      sample=read(deadline,false);
      if(epoch!=pause_epoch_)continue;
      if(!stopped(sample)) {wait(val(hardware_,"poll_interval_s"),false);continue;}
      proof.status_requested=status.status_requested;proof.status_received=status.status_received;proof.map=sample.map_name;proof.pose=sample.pose;
      {std::lock_guard<std::mutex> lock(feedback_mutex_);if(proof.epoch!=stop_epoch_)continue;stop_proof_=proof;stop_confirmed_=true;}
      if(log_)log_("stop_evidence_confirmed","{\"since\":"+std::to_string(since)+",\"samples\":"+std::to_string(proof.count)+",\"stable_s\":"+std::to_string(proof.last-proof.first)+",\"elapsed_s\":"+std::to_string(steady_seconds()-since)+",\"status_requested\":"+std::to_string(status.status_requested)+"}");
      return sample;
    }
    wait(val(hardware_,"poll_interval_s"),false);
  }
  stop_confirmed_=false;throw std::runtime_error("STOP UNCONFIRMED");
}
void VehicleSession::verify_lowered(const VehicleSample &s) const {
  if(s.height<val(hardware_,"lowered_height_min_m")-1e-12 || s.height>val(hardware_,"lowered_height_max_m")+1e-12) throw std::runtime_error("fork outside lowered acceptance window");
}
void VehicleSession::verify_lifted(const VehicleSample &s) const {
  const auto lift=config_.mission["pickup_lift"];
  if(s.height<val(lift,"target_height_m")-val(lift,"tolerance_m")-1e-12 || s.height>val(lift,"target_height_m")+val(lift,"tolerance_m")+1e-12) throw std::runtime_error("fork outside pickup lift acceptance window");
}
VehicleSample VehicleSession::pickup_lift(const Pose &goal) {
  check_cancel();const auto lift=config_.mission["pickup_lift"];
  const double began=steady_seconds(),deadline=runtime_now()+val(lift,"timeout_s");
  const double target=val(lift,"target_height_m"),low=target-val(lift,"tolerance_m"),high=target+val(lift,"tolerance_m");
  fork_phase_=ForkPhase::PickupLift;
  VehicleSample initial;
  if(!reuse_stop(initial))throw std::runtime_error("stop evidence lost before pickup lift");
  verify_pickup(initial,goal);idle(deadline);
  const auto route=route_read(deadline);
  if(route.state || route.fault1 || route.fault2)throw std::runtime_error("pickup lift requires idle fault-free route");
  if(!initial.has_motion_feedback)throw std::runtime_error("pickup lift requires real 0x20 feedback");
  if(!reuse_stop(initial))throw std::runtime_error("stop evidence lost before pickup lift command");
  verify_pickup(initial,goal);zero(true);
  if(initial.height<low-1e-12 || initial.height>high+1e-12) {
    check_cancel();set_timeout(deadline,val(hardware_,"request_timeout_s"));
    if(log_)log_("pickup_lift_command","{\"target_height_m\":"+std::to_string(target)+",\"initial_height_m\":"+std::to_string(initial.height)+",\"replayed\":false}");
    // Actuator writes are never retried, including an uncertain acknowledgement.
    table_->write_float("48",target);
  } else if(log_)log_("pickup_lift_command_skipped","{\"reason\":\"already_in_window\"}");
  HeightStability stable(low,high,val(hardware_,"startup_height_settle_s"),val(hardware_,"startup_height_stability_span_m"),hardware_["stable_samples"].as<std::size_t>());
  double previous=0;auto lift_epoch=pause_epoch_;
  while(runtime_now()<deadline) {
    check_cancel();VehicleSample sample=read(deadline);
    if(lift_epoch!=pause_epoch_) {stable.reset();previous=pause_resumed_;lift_epoch=pause_epoch_;}
    if(!reuse_stop(sample))throw std::runtime_error("stop evidence lost during pickup lift");
    verify_pickup(sample,goal);
    drift(sample,initial,val(guards_,"stationary_pose_drift_m"),val(guards_,"stationary_pose_drift_deg"));
    idle(deadline);const auto current=route_read(deadline);
    if(current.state || current.fault1 || current.fault2)throw std::runtime_error("route active/fault during pickup lift");
    // RPCs above can outlive a feedback sample: recheck the current cache before
    // accepting height or handing control to parameter restoration.
    sample=read(deadline);
    if(lift_epoch!=pause_epoch_) {stable.reset();previous=pause_resumed_;lift_epoch=pause_epoch_;}
    if(!reuse_stop(sample))throw std::runtime_error("stop evidence lost during pickup lift");
    verify_pickup(sample,goal);
    drift(sample,initial,val(guards_,"stationary_pose_drift_m"),val(guards_,"stationary_pose_drift_deg"));
    if(!sample.has_motion_feedback)throw std::runtime_error("pickup lift lost real 0x20 feedback");
    if(sample.height_requested>=began && sample.height_received>previous) {
      previous=sample.height_received;
      if(log_)log_("pickup_lift_feedback",sample_json(sample));
      if(stable.update(sample.height_received,sample.height)) {
        check_cancel();if(lift_epoch!=pause_epoch_)continue;
        fork_phase_=ForkPhase::ReturnHold;height_reference_=sample.height;verify_lifted(sample);
        if(log_)log_("pickup_lift_stable","{\"height_m\":"+std::to_string(sample.height)+",\"duration_s\":"+std::to_string(steady_seconds()-began)+"}");
        return sample;
      }
    }
    wait(val(hardware_,"poll_interval_s"));
  }
  throw std::runtime_error("pickup lift timeout");
}
VehicleSample VehicleSession::restoration_stop(double deadline,bool safety,bool route,const std::function<void(const VehicleSample &)> &verify) {
  VehicleSample sample;
  if(!safety) return require_stationary(deadline,false);
  bool valid=false;
  try {valid=reuse_stop(sample);}
  catch(const TransportError &) { /* bounded reacquisition, never reuse stale proof */ }
  if(!valid) {
    const double began=steady_seconds();
    if(log_)log_("stop_evidence_reacquire_begin","{}");
    sample=confirm_stop(deadline,route,began);
    if(log_)log_("stop_evidence_reacquired","{}");
  }
  if(verify)verify(sample);
  return sample;
}
VehicleSample VehicleSession::restore(bool safety,bool route,const std::function<void(const VehicleSample &)> &verify) {
  if(!safety && !stop_confirmed_) throw std::runtime_error("cannot restore parameters before actual stop");
  const double deadline=runtime_now()+val(hardware_,"feedback_recovery_stop_timeout_s");
  auto sample=restoration_stop(deadline,safety,route,verify);
  for(const auto &p:backup_) if(dirty_) {
    // New compensating writes, each sent once, followed by independent readback.
    sample=restoration_stop(deadline,safety,route,verify);
    if(!stopped(sample)) throw std::runtime_error("vehicle moved during profile restoration");
    write_parameter(p.first,p.second,deadline,false,false);
    sample=restoration_stop(deadline,safety,route,verify);
  }
  dirty_=false;
  if(collision_dirty_ && enabled(route_["table_change_480_enabled"])) {
    write_parameter("480",0,deadline,true,false);collision_dirty_=false;
    if(log_)log_("collision_register","{\"value\":0}");
  }
  log_("profile_restored","{}");
  return restoration_stop(deadline,safety,route,verify);
}
void VehicleSession::verify_pickup(const VehicleSample &sample,const Pose &goal) const {
  const auto e=goal_errors(sample.pose,goal);const auto g=config_.mission["goal_tolerance"];
  const bool axial=enabled(g["enabled"]);
  const bool contact=enabled(config_.mission["pickup_contact"]["enabled"]) && pickup_contact_pose_.has_value();
  if(contact) {
    const double bound=val(config_.mission["pickup_contact"],"max_extra_distance_m");
    if(e.longitudinal < -bound-val(g,"longitudinal_m") || e.longitudinal>val(config_.lidar["pickup"],"insertion_depth_m") ||
       std::abs(e.lateral)>val(g,"lateral_m") || std::abs(e.heading)>val(g,"heading_deg")*pi/180 || distance(sample.pose,*pickup_contact_pose_)>val(guards_,"stationary_pose_drift_m"))
      throw std::runtime_error("pickup contact pose outside acceptance envelope");
    if(fork_phase_!=ForkPhase::ReturnHold && (!sample.has_contact_feedback || sample.contact_input!=1 || !stopped(sample)))
      throw std::runtime_error("pickup contact/stop evidence lost before lift");
    if(fork_phase_==ForkPhase::PickupLow)verify_lowered(sample);
    else if(fork_phase_==ForkPhase::ReturnHold)verify_lifted(sample);
    return;
  }
  const bool inside=axial?std::abs(e.longitudinal)<=val(g,"longitudinal_m") && std::abs(e.lateral)<=val(g,"lateral_m"):e.distance<=val(config_.mission,"position_tolerance_m");
  if(!inside || std::abs(e.heading)>(axial?val(g,"heading_deg"):val(config_.mission,"heading_tolerance_deg"))*pi/180)throw std::runtime_error("pickup stop outside goal tolerance");
  if(fork_phase_==ForkPhase::PickupLow) verify_lowered(sample);
  else if(fork_phase_==ForkPhase::ReturnHold) verify_lifted(sample);
}
VehicleSample VehicleSession::finish_pickup(const Mission &mission,const std::function<void(const std::string &)> &phase) {
  check_cancel();if(!mission.target || mission.phase!="COMPLETE")throw std::runtime_error("pickup completion evidence missing");
  if(enabled(config_.mission["pickup_contact"]["enabled"])) {
    if(!mission.contact_confirmed())throw std::runtime_error("pickup contact completion evidence missing");
    const auto current=read();if(!current.has_contact_feedback || current.contact_input!=1 || !stopped(current))throw std::runtime_error("pickup contact lost before finish");
    pickup_contact_pose_=current.pose;pickup_extra_distance_=mission.contact_extra_distance();
    if(log_)log_("pickup_contact_confirmed","{\"extra_distance_m\":"+std::to_string(pickup_extra_distance_)+",\"sample\":"+sample_json(current)+"}");
  }
  const double began=steady_seconds();
  auto sample=confirm_stop(runtime_now()+val(hardware_,"stop_timeout_s"),false,mission.stop_started(),val(config_.mission,"settle_s"));verify_pickup(sample,mission.target->target.goal);
  if(log_)log_("pickup_stop_acceptance","{\"duration_s\":"+std::to_string(steady_seconds()-began)+"}");
  zero(true);const double center_begin=steady_seconds(),center_deadline=runtime_now()+val(hardware_,"steering_center_timeout_s");
  while(true) {
    check_cancel();if(!reuse_stop(sample))throw std::runtime_error("stop evidence lost during steering center");
    verify_pickup(sample,mission.target->target.goal);
    const double angle=sample.has_motion_feedback?sample.motion_feedback[1]:table_->read_float("24");
    if(std::abs(angle)<=val(hardware_,"steering_center_tolerance_rad"))break;
    if(runtime_now()>=center_deadline)throw std::runtime_error("steering center timeout");
    wait(val(hardware_,"poll_interval_s"));
  }
  if(log_)log_("pickup_center_finished","{\"duration_s\":"+std::to_string(steady_seconds()-center_begin)+"}");
  if(phase)phase("PICKUP_LIFT");
  sample=pickup_lift(mission.target->target.goal);
  zero(true);stop_drive();check_cancel();const double restoring=steady_seconds();
  if(!backup_.empty() || dirty_) {
    sample=restore(true,false,[&](const VehicleSample &s){verify_pickup(s,mission.target->target.goal);});
    if(log_)log_("pickup_restore_finished","{\"duration_s\":"+std::to_string(steady_seconds()-restoring)+"}");
  } else if(log_) {
    log_("pickup_restore_finished","{\"duration_s\":"+std::to_string(steady_seconds()-restoring)+",\"table_motion_profile\":false}");
  }
  verify_pickup(sample,mission.target->target.goal);idle();
  // Retain the selected 480 collision area through the handoff to either return mode.
  if(backup_.empty() && !dirty_) { owned_=true; finished_=false; }
  else { owned_=false; finished_=true; }
  return sample;
}
VehicleSample VehicleSession::recover_feedback(Mission &mission) {
  zero();invalidate_stop("feedback_recovery");predictor_->invalidate("stopped feedback recovery");mission.feedback_recovery();
  const double deadline=runtime_now()+val(hardware_,"feedback_recovery_timeout_s");
  const double requested=steady_seconds();
  // Each sampler recovers its own channel; preserve the healthy worker.
  feedback_cv_.notify_all();
  auto sample=confirm_stop(deadline,false,requested);mission.validate_recovery(steady_seconds(),sample);
  const double actual_steering=sample.has_motion_feedback?sample.motion_feedback[1]:table_->read_float("24");
  {std::lock_guard<std::mutex> lock(drive_mutex_);if(enabled(config_.mission["pose_prediction"]["enabled"]))predictor_->reset(sample,actual_steering);desired_steering_=actual_steering;feedback_hold_=false;}
  mission.resume_feedback();return sample;
}
std::vector<Pose> VehicleSession::finish_outbound_trajectory(const VehicleSample &origin,const VehicleSample &pickup) {
  record_outbound_=false;
  std::lock_guard<std::mutex> lock(feedback_mutex_);
  if(origin.map_name!=pickup.map_name || pickup.map_name!=map_)throw std::runtime_error("return trajectory map mismatch");
  auto path=outbound_trajectory_;
  if(path.empty())throw std::runtime_error("return_trajectory_missing");
  // Later rounds begin near the fixed origin. Never invent an untravelled
  // straight segment to the original baseline.
  if(distance(path.back(),pickup.pose)>.005)path.push_back(pickup.pose);
  return path;
}
ReturnResult VehicleSession::return_to(const VehicleSample &origin,const VehicleSample &pickup,const std::vector<Pose> &outbound,
                                      double extra_distance,const std::function<void(double)> &progress) {
  if(fork_phase_!=ForkPhase::ReturnHold)throw std::runtime_error("return requires stable pickup lift");
  const auto mode=route_["mode"].as<std::string>();
  if(log_)log_("return_mode_selected", "{\"mode\":"+json_string(mode)+"}");
  if(mode=="table_direct") return return_table_direct(origin,pickup,progress);
  if(mode=="remote_direct") return {false,true,return_remote_direct(origin,pickup,outbound,extra_distance,progress)};
  throw std::runtime_error("invalid return mode");
}
ReturnResult VehicleSession::return_table_direct(const VehicleSample &origin,const VehicleSample &pickup,const std::function<void(double)> &progress) {
  record_outbound_=false; finished_=false;
  if(!owned_) throw std::runtime_error("TABLE return session is not owned");
  auto start=stationary(); verify_lifted(start);
  drift(start,pickup,val(guards_,"submission_pose_drift_m"),val(guards_,"submission_pose_drift_deg"));
  if(start.map_name!=origin.map_name || start.map_name!=pickup.map_name)
    throw std::runtime_error("return map/distance invalid");
  height_reference_=start.height;
  // TABLE return is the only phase that restores the TABLE motion profile.
  // Keep collision area 2 selected until the vehicle has physically left the pickup area.
  prepare(route_["motion_profile"],false,false);
  auto latest=stationary();
  drift(latest,start,val(guards_,"stationary_pose_drift_m"),val(guards_,"stationary_pose_drift_deg"));
  start=latest; height_reference_=start.height;
  const auto final_cfg=route_["final_approach"];
  const Pose target{final_cfg["target_pose"][0].as<double>(),final_cfg["target_pose"][1].as<double>(),final_cfg["target_pose"][2].as<double>()};
  if(distance(start.pose,target)>val(route_,"max_route_distance_m")) throw std::runtime_error("return target distance exceeded");
  if(start.map_name!=origin.map_name) throw std::runtime_error("return target map changed");
  route_owned_=true; invalidate_stop("return_route_start"); stop_confirmed_=false;
  check_cancel(); set_timeout(runtime_now()+val(route_,"rpc_timeout_s"),val(route_,"rpc_timeout_s"));
  table_->stage_return(start.pose,target,start.height,val(route_,"node_speed_mps"));
  const auto ready=route_read();
  drift(ready.vehicle,start,val(guards_,"stationary_pose_drift_m"),val(guards_,"stationary_pose_drift_deg"));
  if(ready.state || !stopped(ready.vehicle)) throw std::runtime_error("vehicle moved before route start");
  check_cancel(); invalidate_stop("table_return_start");
  // No legacy feedback collector or remote sender may gate TABLE execution.
  stop_feedback(); table_execution_=true;pause_enabled_=true;
  start_table_pose();
  set_timeout(runtime_now()+val(route_,"rpc_timeout_s"),val(route_,"rpc_timeout_s")); table_->write_u8("250",1);
  if(log_)log_("table_return_route_submitted", "{\"map\":"+json_string(start.map_name)+",\"start\":"+pose_json_local(start.pose)+",\"target\":"+pose_json_local(target)+",\"segment_type\":\"straight\"}");
  const double begun=steady_seconds(),run_begun=runtime_now(),deadline=run_begun+val(route_,"route_timeout_s");
  const double release_distance=val(route_,"table_release_distance_m");
  const bool release_480=enabled(route_["table_change_480_enabled"]);
  if(!release_480 && log_)log_("collision_register_release_disabled","{\"mode\":\"table_direct\",\"scope\":\"distance_completion_cleanup\",\"register_480_verified\":false}");
  bool running=false,released=false,completed=false; double previous_pose=0,progress_value=0;
  while(runtime_now()<deadline) {
    check_cancel();
    const auto epoch=pause_epoch_;
    const auto current=table_controller_read(deadline);
    check_cancel();
    if(epoch!=pause_epoch_)continue;
    if(table_paused_idle_) {
      if(current.state==1) {table_paused_idle_=false;table_resume_deadline_=0;}
      else {
        if(runtime_now()>=table_resume_deadline_)throw std::runtime_error("TABLE running state not observed after soft pause; start never retried");
        progress(progress_value);wait(val(route_,"poll_interval_s"));continue;
      }
    }
    if(current.state==1) {
      if(!running && log_)log_("return_start_ack","{\"mode\":\"table_direct\",\"state_211\":1}");
      running=true;
    } else if(running) {
      // Completion needs a new status response acquired after this idle flag.
      const double after=steady_seconds(),limit=after+val(hardware_,"status_request_timeout_s")+.2;
      for(;;) {
        check_cancel();double requested=0,received=0;(void)pause_status(requested,received);
        if(epoch!=pause_epoch_)break;
        if(requested>=after) {completed=true;break;}
        if(steady_seconds()>=limit)throw TransportError("TABLE completion soft-pause status unavailable");
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      if(completed)break;
      continue;
    }
    const auto sample=table_pose();
    if(sample && sample->pose_requested>=begun && sample->pose_received>previous_pose &&
       steady_seconds()-sample->pose_requested<=val(hardware_,"feedback_max_age_s")) {
      previous_pose=sample->pose_received;
      const double from_pickup=distance(sample->pose,pickup.pose);
      if(log_)log_("table_return_distance_from_pickup","{\"distance_m\":"+std::to_string(from_pickup)+",\"state_211\":"+std::to_string(current.state)+",\"sample\":"+sample_json(*sample)+"}");
      progress_value=std::clamp(1-distance(sample->pose,target)/std::max(distance(start.pose,target),1e-6),0.,1.);
      if(release_480 && !released && from_pickup>=release_distance) {
        collision(0);released=true;
        notify_person_detect(false,"table_distance",from_pickup);
        if(log_)log_("collision_register_released","{\"value\":0,\"phase\":\"table_distance\",\"distance_m\":"+std::to_string(from_pickup)+"}");
      }
    }
    progress(progress_value); // Deliver cancellation even when optional pose is unavailable.
    if(!running && runtime_now()-run_begun>=val(route_,"start_timeout_s"))
      throw std::runtime_error("route running state not observed; start never retried");
    wait(val(route_,"poll_interval_s"));
  }
  if(!completed) throw std::runtime_error("TABLE return route timeout");
  table_route_completed_=true;
  check_cancel();
  if(release_480) {
    collision(0);
    if(!released) notify_person_detect(false,"table_controller_completed");
    if(log_)log_("collision_register_released","{\"value\":0,\"phase\":\"table_controller_completed\"}");
  }
  restore_table_parameters(runtime_now()+val(hardware_,"feedback_recovery_stop_timeout_s"),true);
  progress(1.);check_cancel();
  if(log_)log_("table_return_completed","{\"target\":"+pose_json_local(target)+",\"480\":"+(release_480?"0":"null")+",\"release_480_enabled\":"+(release_480?"true":"false")+",\"controller_completed\":true,\"stop_verified\":false}");
  route_owned_=false;finished_=true;owned_=false;
  return {true,false,table_pose()};
}
RouteSample VehicleSession::table_controller_read(double deadline,bool faults) {
  RouteSample out;
  for(auto item:std::vector<std::pair<const char *,unsigned *>>{{"211",&out.state},{"212",&out.fault1},{"213",&out.fault2}}) {
    set_timeout(deadline,val(route_,"rpc_timeout_s"));*item.second=table_->read_u8(item.first);
  }
  if(log_)log_("return_controller_snapshot","{\"state_211\":"+std::to_string(out.state)+",\"fault_212\":"+std::to_string(out.fault1)+",\"fault_213\":"+std::to_string(out.fault2)+",\"verification\":\"controller_flags\"}");
  if(out.state>1)throw std::runtime_error("invalid TABLE 211 state");
  if(faults && (out.fault1 || out.fault2))throw std::runtime_error("TABLE route fault during return");
  return out;
}
void VehicleSession::table_controller_idle(double deadline,bool faults,bool cancellable) {
  while(runtime_now()<deadline) {
    if(cancellable)check_cancel();
    if(!table_)connect(std::min(remaining(deadline),val(route_,"rpc_timeout_s")));
    if(table_controller_read(deadline,faults).state==0)return;
    wait(std::min(remaining(deadline),val(route_,"poll_interval_s")),cancellable);
  }
  throw std::runtime_error("TABLE controller idle unconfirmed");
}
void VehicleSession::restore_table_parameters(double deadline,bool cancellable) {
  table_controller_idle(deadline,cancellable,cancellable);
  for(const auto &p:backup_) if(dirty_) {
    table_controller_idle(deadline,cancellable,cancellable);
    write_parameter(p.first,p.second,deadline,false,cancellable);
  }
  table_controller_idle(deadline,cancellable,cancellable);dirty_=false;
  if(log_)log_("profile_restored","{\"verification\":\"controller_idle\",\"stop_verified\":false}");
}
void VehicleSession::start_table_pose() {
  {std::lock_guard<std::mutex> lock(feedback_mutex_);table_pose_sample_.reset();table_status_.reset();table_status_error_.clear();}
  feedback_stop_=false;
  motion_thread_=std::thread([this]{table_pose_loop();});
  feedback_thread_=std::thread([this]{table_status_loop();});
  const double deadline=steady_seconds()+val(hardware_,"status_request_timeout_s")+.2;
  for(;;) {
    double requested=0,received=0;const auto raw=pause_status(requested,received);
    if(raw && !raw.IsNull())break;
    if(steady_seconds()>=deadline)throw TransportError("TABLE initial soft-pause status unavailable");
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  check_cancel();
}
void VehicleSession::table_status_loop() {
  while(!feedback_stop_) {
    const double requested=steady_seconds();
    try {
      if(!feedback_table_)feedback_table_=std::make_unique<TableClient>(hardware_["table_url"].as<std::string>(),val(hardware_,"status_request_timeout_s"),false,log_,"table_soft_pause");
      const auto raw=feedback_table_->status(false,val(hardware_,"status_request_timeout_s"));
      const double received=steady_seconds();
      observe_soft_pause(raw,received);
      {std::lock_guard<std::mutex> lock(feedback_mutex_);table_status_.reset();table_status_.emplace(YAML::Clone(raw));table_status_requested_=requested;table_status_received_=received;table_status_error_.clear();}
      feedback_cv_.notify_all();
    } catch(const std::exception &e) {
      std::lock_guard<std::mutex> lock(feedback_mutex_);table_status_error_=e.what();feedback_table_.reset();
    }
    const double left=requested+.1-steady_seconds();
    if(left>0) {std::unique_lock<std::mutex> lock(feedback_mutex_);feedback_cv_.wait_for(lock,std::chrono::duration<double>(left),[this]{return feedback_stop_.load();});}
  }
}
std::optional<VehicleSample> VehicleSession::table_pose() const {
  std::lock_guard<std::mutex> lock(feedback_mutex_);return table_pose_sample_;
}
void VehicleSession::table_pose_loop() {
  const double period=1/val(hardware_,"feedback_poll_hz");
  while(!feedback_stop_) {
    const double started=steady_seconds();
    try {
      if(!motion_table_)motion_table_=std::make_unique<TableClient>(hardware_["table_url"].as<std::string>(),val(hardware_,"feedback_request_timeout_s"),false,log_,"table_pose");
      VehicleSample sample;sample.pose_only=true;sample.map_name=map_;sample.pose_requested=steady_seconds();
      sample.pose=motion_table_->read_pose();sample.pose_received=steady_seconds();
      {std::lock_guard<std::mutex> lock(feedback_mutex_);table_pose_sample_=sample;}
      if(observer_)observer_(sample);
    } catch(const std::exception &e) {
      motion_table_.reset();
      if(log_)log_("table_pose_unavailable","{\"reason\":"+json_string(e.what())+",\"blocking\":false}");
    }
    const double left=started+period-steady_seconds();
    if(left>0){std::unique_lock<std::mutex> lock(feedback_mutex_);feedback_cv_.wait_for(lock,std::chrono::duration<double>(left),[this]{return feedback_stop_.load();});}
  }
}
VehicleSample VehicleSession::return_remote_direct(const VehicleSample &origin,const VehicleSample &pickup,const std::vector<Pose> &outbound,
                                      double extra_distance,const std::function<void(double)> &progress) {
  if(enabled(config_.mission["pose_prediction"]["enabled"]))throw std::runtime_error("remote return requires real high-rate feedback");
  Config returning=config_;returning.return_route=YAML::Clone(config_.return_route);
  const double endpoint_gap=outbound.empty()?INFINITY:distance(outbound.front(),origin.pose);
  if(endpoint_gap>.01)returning.return_route["remote_tracking"]["stop_remaining_m"]=.01;
  ReturnController controller(returning,outbound,extra_distance);
  if(distance(controller.path().front(),pickup.pose)>.1 || distance(controller.path().back(),origin.pose)>val(route_,"position_tolerance_m"))throw std::runtime_error("return trajectory endpoints invalid");
  record_outbound_=false;finished_=false;
  auto start=stationary();verify_lifted(start);drift(start,pickup,val(guards_,"submission_pose_drift_m"),val(guards_,"submission_pose_drift_deg"));
  if(start.map_name!=origin.map_name || distance(start.pose,origin.pose)>val(route_,"max_route_distance_m"))throw std::runtime_error("return map/distance invalid");
  if(!owned_) throw std::runtime_error("remote return session is not owned");
  // Remote return must not program the TABLE route motion profile.  The
  // profile values remain internal software limits only.
  remote_return_=true;start_drive();zero();
  const double begun=steady_seconds(),run_begun=runtime_now(),deadline=run_begun+val(route_,"route_timeout_s");double previous=begun;
  const auto baseline=read();bool observed=false;std::optional<VehicleSample> previous_sample,previous_real;double stall=begun;
  auto resume_epoch=pause_epoch_;
  if(log_) {
    std::ostringstream path;path<<"{\"map\":"<<json_string(start.map_name)<<",\"extra_distance_m\":"<<extra_distance<<",\"poses\":[";
    bool first=true;for(const auto &pose:controller.path()){if(!first)path<<',';first=false;path<<'['<<std::setprecision(14)<<pose[0]<<','<<pose[1]<<','<<pose[2]<<']';}
    log_("return_reference_trajectory",path.str()+"]}");
    log_("remote_return_start","{\"speed_cap_mps\":"+std::to_string(val(route_,"node_speed_mps"))+",\"baseline\":"+sample_json(baseline)+"}");
  }
  while(runtime_now()<deadline) {
    check_cancel();VehicleSample sample;
    try {sample=moving_read();}
    catch(const TransportError &e) {zero();throw TransportError("return_feedback_stale: "+std::string(e.what()));}
    const double now=steady_seconds();verify_lifted(sample);
    if(resume_epoch!=pause_epoch_) {
      controller.resume_after_pause(sample.motion_feedback[1]);
      previous=now;stall=now;previous_sample=sample;resume_epoch=pause_epoch_;
    }
    if(previous_real && sample.pose_received>previous_real->pose_received) {
      const auto guard=config_.mission["pose_jump_guard"];
      const double elapsed=std::clamp(pose_time(sample)-pose_time(*previous_real),val(guard,"min_update_interval_s"),val(guard,"max_update_interval_s"));
      const double speed=std::max(std::abs(sample.linear),std::abs(previous_real->linear));
      const double limit=enabled(guard["enabled"])?std::min(val(guard,"hard_limit_m"),val(config_.mission,"max_pose_jump_m")+(speed+val(guard,"speed_margin_mps"))*elapsed):val(config_.mission,"max_pose_jump_m");
      if(distance(sample.pose,previous_real->pose)>limit || std::abs(wrap(sample.pose[2]-previous_real->pose[2]))>val(config_.mission,"max_pose_jump_deg")*pi/180)
        throw std::runtime_error("return_pose_jump");
    }
    if(!previous_real || sample.pose_received>previous_real->pose_received)previous_real=sample;
    if(!previous_sample || distance(sample.pose,previous_sample->pose)>val(config_.mission["runtime_guards"],"pose_stall_min_translation_m") ||
       std::abs(wrap(sample.pose[2]-previous_sample->pose[2]))>val(config_.mission["runtime_guards"],"pose_stall_min_yaw_rad")) {previous_sample=sample;stall=now;}
    if(std::abs(sample.linear)>val(config_.mission["runtime_guards"],"pose_stall_motion_speed_mps") && now-stall>val(config_.mission,"pose_stall_s"))throw std::runtime_error("return_pose_stalled");
    const bool independent=sample.motion_requested>=begun && sample.pose_requested>=begun;
    if(!observed && independent && (std::abs(sample.motion_feedback[0])>val(hardware_,"stop_speed_mps") || distance(sample.pose,baseline.pose)>val(route_,"motion_start_min_displacement_m"))) {
      observed=true;if(log_)log_("return_motion_observed","{\"elapsed_s\":"+std::to_string(now-begun)+"}");
    }
    if(!observed && runtime_now()-run_begun>=val(route_,"motion_start_timeout_s"))throw std::runtime_error("return_started_without_motion");
    const auto cmd=controller.step(sample,now-previous);previous=now;
    if(log_)log_("return_feedback","{\"sample\":"+sample_json(sample)+",\"progress\":"+std::to_string(cmd.progress)+",\"remaining_m\":"+std::to_string(cmd.remaining)+",\"cross_track_m\":"+std::to_string(cmd.cross_track)+",\"heading_error_rad\":"+std::to_string(cmd.heading_error)+",\"command_center_mps\":"+std::to_string(cmd.speed)+",\"steering_rad\":"+std::to_string(cmd.steering)+"}");
    progress(cmd.progress);
    if(cmd.origin_transition && enabled(route_["table_change_480_enabled"])) {
      if(log_) log_("return_origin_transition","{\"remaining_m\":"+std::to_string(cmd.remaining)+"}");
      // Keep the 1202 command alive while the independent TABLE write clears
      // the laser/collision mask at the origin transition.
      collision(0);
      if(log_) log_("collision_register_released","{\"value\":0,\"phase\":\"origin_transition\"}");
    }
    if(cmd.done) {
      zero();const double stop=steady_seconds();
      auto confirmed=confirm_stop(runtime_now()+val(hardware_,"stop_timeout_s"),false,stop);
      idle();zero(true);
      const double centered=runtime_now()+val(hardware_,"steering_center_timeout_s");
      while(std::abs(confirmed.motion_feedback[1])>val(hardware_,"steering_center_tolerance_rad")) {
        check_cancel();if(runtime_now()>centered)throw std::runtime_error("return steering center timeout");
        wait(val(hardware_,"poll_interval_s"));confirmed=require_stationary(centered);verify_lifted(confirmed);
      }
      stop_drive();
      const auto final_cfg=route_["final_approach"];
      const bool final_done=cmd.final_approach && final_cfg && final_cfg["enabled"].as<int>()!=0;
      const auto verify=[&](const VehicleSample &s){
        verify_lifted(s);
        if(final_done) {
          const Pose target{final_cfg["target_pose"][0].as<double>(),final_cfg["target_pose"][1].as<double>(),final_cfg["target_pose"][2].as<double>()};
          if(distance(s.pose,target)>final_cfg["position_tolerance_m"].as<double>() || std::abs(wrap(s.pose[2]-target[2]))>final_cfg["heading_tolerance_deg"].as<double>()*pi/180) throw std::runtime_error("final approach completed outside target tolerance");
        } else if(distance(s.pose,origin.pose)>val(route_,"position_tolerance_m") || std::abs(wrap(s.pose[2]-origin.pose[2]))>val(route_,"heading_tolerance_deg")*pi/180) throw std::runtime_error("return completed outside origin tolerance");
      };
      verify(confirmed);confirmed=restore(true,false,verify);idle();verify(confirmed);finished_=true;owned_=false;return confirmed;
    }
    command(cmd.speed,cmd.steering,val(hardware_,"steering_rate_rps"));
    wait(1/val(config_.mission,"control_hz"));
  }
  throw std::runtime_error("remote return timeout");
}
void VehicleSession::abort() {
  aborting_=true;pause_enabled_=false;runtime_clock_.resume(steady_seconds());soft_pause_hold_=false;
  if(!writes_ || !owned_ || finished_) return;
  std::string errors;
  auto attempt=[&](const std::function<void()> &f) { try { f(); } catch(const std::exception &e) { errors+=std::string(e.what())+"; "; } };
  if(table_execution_) {
    stop_feedback();stop_drive();
    if(route_owned_)attempt([&]{connect();table_->cancel_route();});
    attempt([&]{connect();table_->soft_stop();});
    bool controller_idle=false;
    attempt([&]{table_controller_idle(runtime_now()+val(hardware_,"stop_timeout_s"),false,false);controller_idle=true;});
    if(controller_idle) {
      if(enabled(route_["table_change_480_enabled"]))attempt([&]{collision(0);});
      attempt([&]{restore_table_parameters(runtime_now()+val(hardware_,"feedback_recovery_stop_timeout_s"),false);});
    }
    if(log_)log_("abort_cleanup","{\"stop_confirmed\":false,\"controller_idle\":"+std::string(controller_idle?"true":"false")+",\"verification\":\"controller_flags\",\"errors\":"+json_string(errors)+"}");
    finished_=true;if(!errors.empty())throw std::runtime_error(errors);return;
  }
  attempt([&]{zero();}); stop_drive();
  // An uncertain route-start acknowledgement closes its channel. Cancellation
  // is a new compensating command on a fresh connection, never a start replay.
  if(route_owned_) attempt([&]{ connect(); table_->set_timeout(val(hardware_,"request_timeout_s")); table_->cancel_route(); });
  // Never clear a soft stop. A new connection is allowed only for this stop,
  // never to replay the command whose acknowledgement was uncertain.
  attempt([&]{
    stop_feedback(); connect();
    try { table_->soft_stop(); }
    catch(...) { start_feedback(); throw; }
    start_feedback();
  });
  attempt([&]{confirm_stop(runtime_now()+val(hardware_,"stop_timeout_s"),route_owned_,0,0,false,false);});
  // Release only when automatic register control is enabled.
  if(stop_confirmed_ && enabled(route_["table_change_480_enabled"])) attempt([&]{collision(0);});
  if(stop_confirmed_) attempt([&]{restore(false);});
  log_("abort_cleanup","{\"stop_confirmed\":"+std::string(stop_confirmed_?"true":"false")+",\"errors\":"+json_string(errors)+"}");
  finished_=true; if(!errors.empty()) throw std::runtime_error(errors);
}
}
