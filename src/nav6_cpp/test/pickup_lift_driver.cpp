#include "nav6_cpp/vehicle_runtime.hpp"
#include <atomic>
#include <cmath>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <mutex>
#include <thread>
using namespace nav6_cpp;
int main(int argc,char **argv) {
  try {
    if(argc!=5)return 2;
    auto config=Config::load(argv[1]);config.mission["pickup_contact"]["enabled"]=0;const std::string scenario=argv[2];
    for(const char *key:{"table_url","drive_url"})
      if(config.mission["hardware"][key].as<std::string>().rfind("ws://127.0.0.1:",0)!=0)
        throw std::runtime_error("pickup lift regression requires loopback endpoints");
    std::ofstream events(argv[3]);std::mutex mutex;std::atomic<bool> cancel{false};
    auto log=[&](const std::string &event,const std::string &data) {
      std::lock_guard<std::mutex> lock(mutex);
      events<<"{\"time\":"<<std::setprecision(16)<<steady_seconds()<<",\"event\":"<<json_string(event)<<",\"data\":"<<data<<"}\n";events.flush();
      if(scenario=="return_cancel" && event=="return_feedback")cancel=true;
      if(scenario=="lift_cancel" && event=="pickup_lift_feedback")cancel=true;
    };
    BatchSafety safety(config);VehicleSession session(config,safety,cancel,{},log,true);
    const auto origin=session.stationary(true);session.prepare(YAML::Node(YAML::NodeType::Map),true);
    session.lower(session.read());
    Mission mission(config);mission.phase="COMPLETE";TargetEvent target;target.target.goal=origin.pose;mission.target=target;
    bool success=false;std::string failure;
    try {
      const auto pickup=session.finish_pickup(mission,[&](const std::string &phase) {
        log("stage","{\"name\":"+json_string(phase)+"}");std::ofstream(argv[4])<<phase;
        if(scenario=="lift_already")std::this_thread::sleep_for(std::chrono::milliseconds(160));
      });
      auto destination=origin;if(scenario.rfind("return_",0)==0 && scenario!="return_wheel_only")destination.pose[0]-=1.;
      std::vector<Pose> path;
      const double d=std::hypot(pickup.pose[0]-destination.pose[0],pickup.pose[1]-destination.pose[1]);
      for(int i=0;i<=20;++i){const double f=i/20.;path.push_back({destination.pose[0]+f*(pickup.pose[0]-destination.pose[0]),destination.pose[1]+f*(pickup.pose[1]-destination.pose[1]),pickup.pose[2]});}
      if(d>.1)session.return_to(destination,pickup,path,0,[](double){});
      success=true;
    } catch(const std::exception &e) {failure=e.what();try{session.abort();}catch(const std::exception &cleanup){log("cleanup_error",json_string(cleanup.what()));}}
    std::cout<<"RESULT success="<<success<<" message="<<failure<<'\n';
    const bool expected=scenario=="return_normal" || scenario=="return_delay" || scenario=="return_map_only" || scenario=="return_wheel_only" || scenario=="return_feedback_gap" || scenario=="lift_normal" || scenario=="lift_custom" || scenario=="lift_low_boundary" || scenario=="lift_high_boundary" || scenario=="lift_already";
    if(success!=expected)throw std::runtime_error("unexpected lift outcome: "+failure);
    return 0;
  }catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}
}
