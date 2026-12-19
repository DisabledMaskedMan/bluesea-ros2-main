#include "nav6_cpp/config.hpp"
#include "nav6_cpp/detection.hpp"
#include "nav6_cpp/geometry.hpp"
#include "nav6_cpp/motion_control.hpp"
#include "nav6_cpp/vehicle_runtime.hpp"
#include <cmath>
#include <iostream>
#include <limits>
#include <filesystem>
#include <fstream>
#include <unistd.h>
#include <stdexcept>

namespace { void require(bool ok, const char *message) { if (!ok) throw std::runtime_error(message); } }
int main(int argc, char **argv) {
  try {
    require(argc == 2, "config path required");
    const auto config = nav6_cpp::Config::load(argv[1]);
    require(config.ros.roundtrip_done_topic=="/agv/navigation_status","completion topic default");
    require(config.ros.trigger_topic=="/agv/pickup_status","pickup trigger topic");
    for(int variant=0;variant<10;++variant) {
      auto root=YAML::LoadFile(argv[1]);auto mission=root["motion_control"]["mission"];auto lift=mission["pickup_lift"];
      if(variant==0)mission.remove("pickup_lift");
      if(variant==1)lift["target_height_m"]=.12;
      if(variant==2)lift["target_height_m"]=.05;
      if(variant==3)lift["target_height_m"]=.30;
      if(variant==4)lift["tolerance_m"]=0.;
      if(variant==5)lift["timeout_s"]=-1.;
      if(variant==6)lift["target_height_m"]=std::numeric_limits<double>::quiet_NaN();
      if(variant==7)lift["timeout_s"]=std::numeric_limits<double>::infinity();
      if(variant==8)lift["tolerance_m"]=.0001;
      if(variant==9)lift.remove("timeout_s");
      char name[]="/tmp/nav6-lift-config-XXXXXX";int fd=mkstemp(name);require(fd>=0,"lift config temp");close(fd);std::ofstream(name)<<root;
      bool rejected=false;try {
        const auto loaded=nav6_cpp::Config::load(name);
        require(loaded.mission["pickup_lift"]["target_height_m"].as<double>()==(variant==1?.12:.08),"pickup lift defaults/custom");
      }catch(const std::exception &){rejected=true;}
      std::filesystem::remove(name);require(rejected==(variant>=2),"pickup lift config validation");
    }
    for(int variant=0;variant<8;++variant) {
      auto root=YAML::LoadFile(argv[1]);auto mission=root["motion_control"]["mission"];
      if(variant==0)mission.remove("startup_lift");
      else mission["startup_lift"]["enabled"]=variant==1?0:variant==2?1:variant==3?2:-1;
      if(variant==4)mission["startup_lift"]["enabled"]=true;
      if(variant==5)mission["startup_lift"]["enabled"]=0.5;
      if(variant==6)mission["startup_lift"].remove("enabled");
      if(variant==7)mission["startup_lift"]["unexpected"]=0;
      char name[]="/tmp/nav6-startup-config-XXXXXX";int fd=mkstemp(name);require(fd>=0,"startup config temp");close(fd);std::ofstream(name)<<root;
      bool rejected=false;
      try {const auto loaded=nav6_cpp::Config::load(name);require(loaded.mission["startup_lift"]["enabled"].as<int>()==(variant==1?0:1),"startup lift default/custom");}
      catch(const std::exception &){rejected=true;}
      std::filesystem::remove(name);require(rejected==(variant>=3),"startup lift config validation");
    }
    for(double boundary:{.07,.09}) {
      nav6_cpp::HeightStability height(.07,.09,.3,.002,3);
      require(!height.update(10,boundary),"one sample accepted");
      require(!height.update(10,boundary),"duplicate height counted");
      require(!height.update(10.15,boundary),"two samples accepted");
      require(!height.update(10.299,boundary),"short settle accepted");
      require(height.update(10.3,boundary),"exact height/time boundary rejected");
      require(!height.update(10.35,boundary==.07?.069999:.090001),"outside height boundary accepted");
    }
    {
      nav6_cpp::HeightStability height(.07,.09,.3,.002,3);
      for(int i=0;i<10;++i)require(!height.update(10+i*.05,i%2?.083:.08),"unstable fork span accepted");
    }

    {
      nav6_cpp::VehicleSample s;s.map_name="baseline-test";s.has_motion_feedback=true;s.movement=true;
      s.requested=s.received=s.height_received=10.;
      s.status=YAML::Load("{pos: {mapname: baseline-test}, agvSpeed: {x: 0.2, t: 0.1}, movement: true, emgstop: false, issoftpause: false, collisionwarning: false, wheellock: false, errorcode: [60001], errcode: [], motorcode: [0,0,0,0,0,0,0,0], currentFv: -1, currentBv: -1}");
      nav6_cpp::BatchSafety safety(config);safety.baseline({s});safety.check(s.status);
      auto healthy=YAML::Clone(s.status);healthy["errorcode"]=YAML::Load("[]");safety.observe(healthy);
      bool rejected=false;try{safety.check(s.status);}catch(const std::exception &){rejected=true;}
      require(rejected,"60001 must not regain exemption after disappearance");
      nav6_cpp::BatchSafety moving(config);s.motion_feedback[0]=.2;rejected=false;
      try{moving.baseline({s});}catch(const std::exception &){rejected=true;}
      require(rejected,"single baseline must reject real wheel motion");
    }
    for(const std::string name:{std::string(),std::string("/custom/done"),std::string("relative"),config.ros.trigger_topic}) {
      auto root=YAML::LoadFile(argv[1]);
      if(name.empty())root["ros_communication"].remove("roundtrip_done_topic");
      else root["ros_communication"]["roundtrip_done_topic"]=name;
      char path[]="/tmp/nav6-done-config-XXXXXX";int fd=mkstemp(path);require(fd>=0,"temp config");close(fd);std::ofstream(path)<<root;
      bool rejected=false;
      try {auto loaded=nav6_cpp::Config::load(path);require(loaded.ros.roundtrip_done_topic==(name.empty()?"/agv/navigation_status":name),"done topic mismatch");}
      catch(const std::exception &){rejected=true;}
      std::filesystem::remove(path);require(rejected==(name=="relative" || name==config.ros.trigger_topic),"done topic validation");
    }
    require(config.mission["hardware"]["request_timeout_s"].as<double>()==.30,"parameter RPC budget");
    require(config.mission["hardware"]["feedback_request_timeout_s"].as<double>()==.10,"feedback RPC budget");
    require(config.mission["hardware"]["drive_send_timeout_s"].as<double>()==.10,"drive send budget");
    require(config.mission["pose_prediction"]["max_center_speed_mps"].as<double>()==.40,"outbound center cap");
    {
      auto root=YAML::LoadFile(argv[1]);auto h=root["motion_control"]["mission"]["hardware"];
      h.remove("feedback_request_timeout_s");h.remove("drive_send_timeout_s");h["request_timeout_s"]=.10;
      char name[]="/tmp/nav6-legacy-budget-XXXXXX";const int fd=mkstemp(name);require(fd>=0,"config temp");close(fd);std::ofstream(name)<<root;
      const auto legacy=nav6_cpp::Config::load(name);std::filesystem::remove(name);
      require(legacy.mission["hardware"]["feedback_request_timeout_s"].as<double>()==.10 && legacy.mission["hardware"]["drive_send_timeout_s"].as<double>()==.10,"legacy timeout fallback");
    }
    for(const char *key:{"feedback_request_timeout_s","drive_send_timeout_s"})for(double value:{0.,-.1,std::numeric_limits<double>::quiet_NaN()}) {
      auto root=YAML::LoadFile(argv[1]);root["motion_control"]["mission"]["hardware"][key]=value;
      char name[]="/tmp/nav6-invalid-budget-XXXXXX";const int fd=mkstemp(name);require(fd>=0,"config temp");close(fd);std::ofstream(name)<<root;
      bool rejected=false;try{(void)nav6_cpp::Config::load(name);}catch(const std::exception &){rejected=true;}std::filesystem::remove(name);require(rejected,"invalid request budget accepted");
    }
    require(config.motion.default_pause_s==0.,"default return pause must be zero");
    require(config.mission["hardware"]["feedback_max_age_s"].as<double>()==.30,"real feedback age must be 0.30 s");
    require(config.mission["hardware"]["runtime_guards"]["lower_feedback_sample_max_age_s"].as<double>()==.15,"lowering freshness must remain 0.15 s");
    require(config.motion.default_cycles==1,"manual trigger must default to one trip");
    require(config.mission["prealignment"]["terminal_straight_front_clearance_m"].as<double>()==1., "terminal clearance default changed");
    for(double value : {0.,-1.,std::numeric_limits<double>::infinity(),std::numeric_limits<double>::quiet_NaN()}) {
      auto root=YAML::LoadFile(argv[1]);
      root["motion_control"]["mission"]["prealignment"]["terminal_straight_front_clearance_m"]=value;
      char name[]="/tmp/nav6-terminal-config-XXXXXX";const int fd=mkstemp(name);require(fd>=0,"config temp failed");close(fd);
      std::ofstream(name)<<root;
      bool rejected=false;try { (void)nav6_cpp::Config::load(name); } catch(const std::exception &) { rejected=true; }
      std::filesystem::remove(name);require(rejected,"invalid terminal clearance accepted");
    }
    // Real-feedback age boundaries are independent of network request budgets.
    nav6_cpp::VehicleSample lowering;
    lowering.pose_requested=lowering.pose_received=98.5; lowering.height_received=98.5;
    require(nav6_cpp::lowering_feedback_fresh(lowering,100,1.5), "exact lower age boundary rejected");
    require(nav6_cpp::lowering_feedback_fresh(lowering,99.9,1.5), "valid 1 Hz feedback rejected");
    require(!nav6_cpp::lowering_feedback_fresh(lowering,100.00001,1.5), "expired lower feedback accepted");
    lowering.pose_requested=lowering.pose_received=99; lowering.height_received=98.49;
    require(!nav6_cpp::lowering_feedback_fresh(lowering,100,1.5), "stale fork feedback accepted");
    lowering.pose_requested=lowering.pose_received=98.49; lowering.height_received=99;
    require(!nav6_cpp::lowering_feedback_fresh(lowering,100,1.5), "stale real pose accepted");
    lowering.pose_received=std::numeric_limits<double>::quiet_NaN();
    require(!nav6_cpp::lowering_feedback_fresh(lowering,100,1.5), "nonfinite lower feedback accepted");
    for(double limit : {0.,.30001}) {
      auto root=YAML::LoadFile(argv[1]);
      root["motion_control"]["mission"]["hardware"]["runtime_guards"]["lower_feedback_sample_max_age_s"]=limit;
      char name[]="/tmp/nav6-config-test-XXXXXX";const int fd=mkstemp(name);require(fd>=0,"config temp failed");close(fd);
      std::ofstream(name)<<root;
      bool rejected=false;try { (void)nav6_cpp::Config::load(name); } catch(const std::exception &) { rejected=true; }
      std::filesystem::remove(name);require(rejected,"invalid lowering age configuration accepted");
    }
    nav6_cpp::Detection detection(config.detection, config.lidar);
    const auto geometry = nav6_cpp::roi_geometry(config.lidar);
    for (std::size_t i = 0; i < geometry.body_corners.size(); ++i) {
      const auto roundtrip = nav6_cpp::transform_lu_to_body(
        nav6_cpp::transform_body_to_lu(geometry.body_corners[i], config.lidar["extrinsics"]), config.lidar["extrinsics"]);
      require(std::hypot(roundtrip.x - geometry.body_corners[i].x, roundtrip.y - geometry.body_corners[i].y) < 1e-8,
        "ROI rigid transform roundtrip");
    }
    const auto body_center = nav6_cpp::transform_body_to_lu({
      (config.lidar["beam"]["roi"][0].as<double>() + config.lidar["beam"]["roi"][1].as<double>()) / 2.0,
      (config.lidar["beam"]["roi"][2].as<double>() + config.lidar["beam"]["roi"][3].as<double>()) / 2.0, 0}, config.lidar["extrinsics"]);
    require(nav6_cpp::point_in_convex_polygon(body_center, geometry.radar_corners), "ROI center outside transformed polygon");
    require(!nav6_cpp::point_in_convex_polygon({body_center.x + 20, body_center.y, 0}, geometry.radar_corners),
      "ROI outside point accepted");
    nav6_cpp::Scan scan;
    scan.stamp_ns = 10000000000LL;
    scan.frame_id = "laser\n\"";
    scan.range_min = .1; scan.range_max = 10; scan.angle_increment = .01;
    scan.ranges = {1, std::numeric_limits<float>::infinity(), std::numeric_limits<float>::quiet_NaN()};
    require(!detection.healthy(scan.stamp_ns, 1), "empty cache must be unhealthy");
    require(!detection.ingest(scan, scan.stamp_ns + 1000000000LL, 1), "stale scan accepted");
    require(!detection.ingest(scan, scan.stamp_ns - 1000000000LL, 1), "future scan accepted");
    require(detection.ingest(scan, scan.stamp_ns, 2), "fresh scan rejected");
    require(detection.healthy(scan.stamp_ns, 2), "fresh cache unhealthy");
    require(!detection.healthy(scan.stamp_ns, 4), "stream silence not detected");
    require(!detection.healthy(scan.stamp_ns - 1000000000LL, 2), "backwards ROS clock not detected");
    const auto snapshot = detection.state_json(scan.stamp_ns, 2, true);
    require(snapshot.find("\"coordinate_frames\":{\"radar\":\"Lu\",\"body\":\"B\"}") != std::string::npos,
      "ROI coordinate frames missing");
    require(snapshot.find("\"radar_corners\"") != std::string::npos, "radar ROI missing");
    require(snapshot.find("\"body_corners\"") != std::string::npos, "body ROI missing");
    require(snapshot.find("[1,null,null]") != std::string::npos, "nonfinite JSON range encoding");
    require(snapshot.find("laser\\n\\\"") != std::string::npos, "JSON escaping");
    nav6_cpp::VehicleSample sample;
    sample.status = YAML::Load("emgstop: false\nissoftpause: true\ncollisionwarning: false\nwheellock: false\ncurrentFv: -1\ncurrentBv: 0\n");
    const auto sample_json = nav6_cpp::sample_json(sample);
    require(sample_json.find("\"movement\":false") != std::string::npos, "movement feedback missing");
    require(sample_json.find("\"issoftpause\":true") != std::string::npos, "soft-pause feedback missing");
    require(sample_json.find("\"collisionwarning\":false") != std::string::npos, "collision feedback missing");
    require(sample_json.find("\"currentBv\":0") != std::string::npos, "collision current feedback missing");
    scan.angle_increment = 0;
    require(!detection.ingest(scan, scan.stamp_ns, 2), "invalid geometry accepted");
    require(nav6_cpp::MotionControl::validate({1, 0, 1}).accepted, "valid task rejected");
    require(nav6_cpp::MotionControl::validate({0, 0, 1}).reason.find("invalid_goal") == 0, "zero cycles admitted");
    require(nav6_cpp::MotionControl::validate({1, 0, std::numeric_limits<double>::quiet_NaN()}).reason.find("invalid_goal") == 0, "NaN goal admitted");
    std::cout << "core checks passed\n";
  } catch (const std::exception &e) { std::cerr << e.what() << '\n'; return 1; }
  return 0;
}
