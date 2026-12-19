#include "nav6_cpp/vehicle_runtime.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
using namespace nav6_cpp;
int main(int argc,char **argv) {
  try {
    if(argc!=5)return 2;
    auto config=Config::load(argv[1]);const std::string scenario=argv[2];
    for(const char *key:{"table_url","drive_url"})
      if(config.mission["hardware"][key].as<std::string>().rfind("ws://127.0.0.1:",0)!=0)throw std::runtime_error("startup tests require loopback endpoints");
    std::ofstream events(argv[3]);std::mutex mutex;std::atomic<bool> cancel{false};
    auto log=[&](const std::string &event,const std::string &data){
      std::lock_guard<std::mutex> lock(mutex);
      events<<"{\"time\":"<<std::setprecision(16)<<steady_seconds()<<",\"event\":"<<json_string(event)<<",\"data\":"<<data<<"}\n";events.flush();
      if(event=="startup_height_skipped") {
        std::ofstream(argv[4])<<"skipped";
        if(scenario=="disabled_cancel")cancel=true;
      }
    };
    BatchSafety safety(config);VehicleSession session(config,safety,cancel,{},log,true);
    session.stationary(true);session.prepare(YAML::Node(YAML::NodeType::Map),true);
    bool success=false;std::string message;
    try {const auto sample=session.startup_height();log("test_startup_result",sample_json(sample));success=true;}
    catch(const std::exception &e){message=e.what();}
    try {session.abort();}
    catch(const std::exception &e) {
      log("cleanup_error",json_string(e.what()));
      if(scenario!="disabled_outage")throw;
    }
    const bool expected=scenario=="enabled" || scenario=="disabled_low" || scenario=="disabled_high";
    if(success!=expected)throw std::runtime_error("unexpected startup outcome: "+message);
    std::cout<<"RESULT success="<<success<<" message="<<message<<'\n';return 0;
  }catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}
}
