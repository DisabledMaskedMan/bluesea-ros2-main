#include "nav6_cpp/vehicle_runtime.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
using namespace nav6_cpp;
int main(int argc,char **argv) {
  try {
    if(argc!=5)return 2;
    const auto config=Config::load(argv[1]);const std::string scenario=argv[2];
    for(const char *key:{"table_url","drive_url"})
      if(config.mission["hardware"][key].as<std::string>().rfind("ws://127.0.0.1:",0)!=0)throw std::runtime_error("loopback endpoints required");
    std::ofstream events(argv[3]);std::mutex mutex;std::atomic<bool> cancel{false};
    const auto log=[&](const std::string &event,const std::string &data){
      std::lock_guard<std::mutex> lock(mutex);
      events<<"{\"monotonic\":"<<std::setprecision(16)<<steady_seconds()<<",\"event\":"<<json_string(event)<<",\"data\":"<<data<<"}\n";events.flush();
    };
    BatchSafety safety(config);VehicleSession session(config,safety,cancel,{},log,true,
      [&](bool value,const std::string &phase,double) {
        log("person_detect_transport","{\"value\":"+std::string(value?"true":"false")+",\"phase\":"+json_string(phase)+"}");
        if(scenario=="person_distance_failure" && phase=="table_distance")throw std::runtime_error("injected person_detect failure");
      });
    session.pause_observer([&](bool waiting,double,double){if(waiting && scenario=="pause_cancel")cancel=true;});
    auto origin=session.stationary(true);session.prepare(YAML::Node(YAML::NodeType::Map),true);
    session.lower(session.read());
    Mission mission(config);mission.phase="COMPLETE";TargetEvent target;target.target.goal=origin.pose;mission.target=target;
    bool success=false;std::string message;
    try {
      const auto pickup=session.finish_pickup(mission);
      // A deliberately different original start proves TABLE uses configured target.
      origin.pose={2.,1.,0.};
      const auto returned=session.return_to(origin,pickup,{},0,[&](double p){if(scenario=="cancel" || scenario=="release_disabled_cancel")cancel=true;});
      if(session.stop_confirmed() || returned.stop_verified || !returned.controller_completed)throw std::runtime_error("TABLE completion must use controller flags only");
      log("table_return_result","{\"controller_completed\":true,\"stop_verified\":false}");success=true;
    } catch(const std::exception &e) {message=e.what();try{session.abort();}catch(const std::exception &cleanup){message+="; cleanup: "+std::string(cleanup.what());}}
    std::ofstream(argv[4])<<"{\"success\":"<<(success?"true":"false")<<",\"message\":"<<json_string(message)<<"}\n";
    return 0;
  }catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}
}
