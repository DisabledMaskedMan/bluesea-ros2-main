#include "nav6_cpp/motion_control.hpp"
#include "nav6_cpp/webserver.hpp"
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <iostream>
#include <fstream>
#include <cmath>
#include <thread>
using namespace nav6_cpp;
int main(int argc,char **argv) {
 try {
  if(argc!=5) return 2;
  auto config=Config::load(argv[1]); const auto oracle=YAML::LoadFile(argv[2]); const std::string scenario=argv[3];
  for(const char *key:{"table_url","drive_url"})
    if(config.mission["hardware"][key].as<std::string>().rfind("ws://127.0.0.1:",0)!=0)
      throw std::runtime_error("integration driver requires loopback vehicle endpoints");
  Scan prototype;
  for(const auto &t:oracle["geometry"]) if(t["name"].as<std::string>()=="front_0_noise_0_corner_False") {
    const auto n=t["scan"]; prototype.angle_min=n["angle_min"].as<double>();prototype.angle_increment=n["angle_increment"].as<double>();prototype.range_min=n["range_min"].as<double>();prototype.range_max=n["range_max"].as<double>();
    for(const auto &r:n["ranges"]) prototype.ranges.push_back(r.IsNull()?INFINITY:r.as<float>());
  }
  if(prototype.ranges.empty()) throw std::runtime_error("missing integration scan");
  Detection detection(config.detection); Perception perception(config);
  MotionControl motion(config,perception,[&]{const double now=steady_seconds();return detection.healthy(static_cast<std::int64_t>(now*1e9),now);},
    [&](bool value,const std::string &phase,double) {
      std::cout<<"PERSON_DETECT "<<(value?"true":"false")<<" "<<phase<<'\n';
      if((scenario=="person_true_failure" && value) || (scenario=="person_reset_failure" && phase=="cycle_end"))
        throw std::runtime_error("injected person_detect publication failure");
    });
  std::atomic<bool> stop{false};
  std::thread scans([&] { while(!stop) {
    const double now=steady_seconds();Scan scan=prototype;scan.stamp_ns=static_cast<std::int64_t>(now*1e9);
    try {
      const auto real=YAML::LoadFile(argv[4]);const double x=real[0].as<double>(),y=real[1].as<double>(),yaw=real[2].as<double>()+3.14159265358979323846;
      static double tracking_started=0.;
      if(scenario.rfind("target_neighbor_",0)==0 && tracking_started==0 && motion.json().find("\"stage\":\"TRACK")!=std::string::npos) tracking_started=now;
      const double elapsed=tracking_started>0?now-tracking_started:0.;
      const bool neighbor=tracking_started>0 && elapsed>.3 && (scenario=="target_neighbor_persistent" || elapsed<.8);
      for(std::size_t i=0;i<scan.ranges.size();++i) {
        const double a=scan.angle_min+i*scan.angle_increment;
        const double dx=std::cos(yaw)*std::cos(a)+std::sin(yaw)*std::sin(a),dy=std::sin(yaw)*std::cos(a)-std::cos(yaw)*std::sin(a);
        // Start outside the 4 m early-freeze gate to exercise 1 Hz replanning.
        const double r=(4.5-x)/dx,hit=y+r*dy;
        const double rack_y=scenario=="remote_left"?.35:scenario=="remote_right"?-.35:0;
        scan.ranges[i]=(r>0 && std::abs(hit-(neighbor?.98:rack_y))<=.48)?r:INFINITY;
      }
    }catch(...) {continue;}
    if(scenario=="wait_sensor" && motion.json().find("\"stage\":\"WAIT_")!=std::string::npos) scan.ranges.assign(scan.ranges.size(),INFINITY);
    if(detection.ingest(scan,scan.stamp_ns,now)) perception.scan(std::move(scan),static_cast<std::int64_t>(now*1e9),now);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
  } });
  const TaskRequest request{config.motion.default_cycles,config.motion.default_pause_s,1};
  std::mutex mutex;std::condition_variable cv;bool finished=false;TaskResult result;
  unsigned cycle_notifications=0;
  for(int invocation=0;invocation<(scenario=="repeat_manual"?2:1);++invocation) {
  finished=false;
  if(!motion.admit(request).accepted || motion.admit(request).accepted) {stop=true;scans.join();throw std::runtime_error("concurrent reservation not rejected");}
  unsigned control_updates=0;std::string parked_snapshot;
  motion.start(request,[&](const TaskFeedback &f) {
    if(f.stage=="PAUSE_BEFORE_RETURN")parked_snapshot=YAML::Dump(YAML::Load(motion.json())["pickup_arrival"]);
    if(scenario=="command_expiry" && (f.stage=="TRACK" || f.stage=="TRACK_CACHED") && ++control_updates==3)
      std::this_thread::sleep_for(std::chrono::milliseconds(650));
    if((scenario=="cancel" && f.stage=="TRACK") || ((scenario=="cancel_return" || scenario=="remote_cancel") && f.stage=="REMOTE_RETURN" && f.progress>0)) motion.cancel();
    std::cout<<f.stage<<" "<<f.progress<<'\n';
  },[&](const TaskResult &r){std::lock_guard<std::mutex> lock(mutex);result=r;finished=true;cv.notify_one();},
  [&](std::uint32_t cycle){++cycle_notifications;std::cout<<"ROUNDTRIP_DONE "<<cycle<<'\n';
    if(scenario=="notify_throw") throw std::runtime_error("injected notification failure");});
  const int wait_seconds=(scenario=="cycles_two" || scenario=="cycles_second_fail")?180:95;
  {std::unique_lock<std::mutex> lock(mutex);if(!cv.wait_for(lock,std::chrono::seconds(wait_seconds),[&]{return finished;})) motion.cancel();}
  while(motion.busy())std::this_thread::sleep_for(std::chrono::milliseconds(2));
  if(result.success && result.completed_cycles) {
    const auto arrival=YAML::Load(motion.json())["pickup_arrival"];
    if(arrival.IsNull() || YAML::Dump(arrival)!=parked_snapshot) {stop=true;scans.join();throw std::runtime_error("pickup arrival snapshot missing");}
    const auto v=arrival["vehicle_pose"].as<Pose>(),g=arrival["target_pose"].as<Pose>();
    const double dx=v[0]-g[0],dy=v[1]-g[1],yaw=v[2]+3.14159265358979323846;
    const auto m=arrival["map_error_m"].as<std::array<double,2>>(),b=arrival["body_error_m"].as<std::array<double,2>>();
    if(std::abs(m[0]-dx)>1e-8 || std::abs(m[1]-dy)>1e-8 || std::abs(b[0]-std::cos(yaw)*dx-std::sin(yaw)*dy)>1e-8 || std::abs(b[1]+std::sin(yaw)*dx-std::cos(yaw)*dy)>1e-8 || arrival["cycle"].as<unsigned>()!=result.completed_cycles) {stop=true;scans.join();throw std::runtime_error("pickup error snapshot frame/value/cycle mismatch");}
  }
  if(scenario=="repeat_manual") {
    if(!finished || !result.success || result.completed_cycles!=1) {stop=true;scans.join();throw std::runtime_error("manual single-trip failed");}
    const auto snapshot=YAML::Load(motion.json());
    if(snapshot["busy"].as<bool>() || snapshot["planned_path"].IsNull()) {stop=true;scans.join();throw std::runtime_error("completed task snapshot missing");}
    std::cout<<"MANUAL_TASK "<<invocation+1<<" "<<motion.json()<<'\n';
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    if(motion.busy() || YAML::Load(motion.json())["record_path"].as<std::string>()!=snapshot["record_path"].as<std::string>()) {stop=true;scans.join();throw std::runtime_error("task restarted automatically");}
  }
  }
  stop=true;scans.join();
  if(!finished) throw std::runtime_error("task integration deadline");
  if(scenario!="person_reset_failure" && cycle_notifications!=result.completed_cycles*(scenario=="repeat_manual"?2:1)) throw std::runtime_error("incorrect per-cycle notification count");
  std::cout<<"RESULT success="<<result.success<<" canceled="<<result.canceled<<" completed="<<result.completed_cycles<<" stage="<<result.failed_stage<<" message="<<result.message<<'\n';
  if((scenario=="normal" || scenario=="slow_read" || scenario=="feedback_gap" || scenario=="feedback_jitter" || scenario=="status_lag_return") && (!result.success || result.completed_cycles!=1)) return 1;
  if(scenario=="shadow" && (!result.success || result.completed_cycles!=0)) return 1;
  if(scenario=="cancel" || scenario=="cancel_return") {if(!result.canceled || result.success) return 1;}
  if(scenario=="lost_fork_ack" || scenario=="lost_start_ack" || scenario=="route_fault" || scenario=="pose_freeze" || scenario=="map_change" || scenario=="feedback_outage" || scenario=="send_failure" || scenario=="wait_sensor" || scenario=="pose_outage" || scenario=="motion_outage" || scenario=="feedback_bad_length" || scenario=="feedback_nonfinite") {if(result.success) return 1;}
  return 0;
 } catch(const std::exception &e) {std::cerr<<e.what()<<'\n';return 1;}
}
