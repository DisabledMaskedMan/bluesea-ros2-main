#include "nav6_cpp/vehicle_runtime.hpp"
#include <atomic>
#include <fstream>
#include <iostream>
#include <mutex>
#include <stdexcept>
using namespace nav6_cpp;
int main(int argc,char **argv) {
  try {
    if(argc!=4) return 2;
    const auto config=Config::load(argv[1]);const std::string scenario=argv[2];
    for(const char *key:{"table_url","drive_url"})
      if(config.mission["hardware"][key].as<std::string>().rfind("ws://127.0.0.1:",0)!=0)
        throw std::runtime_error("lowering regression requires loopback endpoints");
    std::ofstream events(argv[3]);std::mutex mutex;std::atomic<bool> cancel{false};bool waiting=false;
    BatchSafety safety(config);
    VehicleSession session(config,safety,cancel,{},[&](const std::string &event,const std::string &data) {
      std::lock_guard<std::mutex> lock(mutex);
      events<<"{\"event\":"<<json_string(event)<<",\"data\":"<<data<<"}\n";events.flush();
      if(event=="lower_feedback_check") waiting=YAML::Load(data)["waiting_for_fresh_feedback"].as<bool>();
      // Cancel after zero is physically sent, before the fresh-cache wait can lower.
      if(scenario=="lower_wait_cancel" && waiting && event=="drive_command_sent" &&
          YAML::Load(data)["source"].as<std::string>()=="explicit_zero") cancel=true;
    },true);
    session.stationary(true);
    session.prepare(YAML::Node(YAML::NodeType::Map),true);
    auto input=session.read();const double old=steady_seconds()-2;
    if(scenario!="lower_stale_height") input.pose_requested=input.pose_received=old;
    if(scenario!="lower_stale_pose") input.height_received=old;
    bool canceled=false;
    try {
      const auto result=session.lower(input);
      if(!lowering_feedback_fresh(result,steady_seconds(),1.5)) throw std::runtime_error("lower used stale data");
      bool repeated=false;
      try {session.lower(result);} catch(const std::exception &e) {repeated=std::string(e.what())=="lower fork command repeated";}
      if(!repeated) throw std::runtime_error("repeated lowering not rejected");
    } catch(const std::exception &e) {
      if(scenario!="lower_wait_cancel" || std::string(e.what())!="task canceled") throw;
      canceled=true;
    }
    session.abort();
    if(!waiting || !session.stop_confirmed() || canceled!=(scenario=="lower_wait_cancel"))
      throw std::runtime_error("wait/cancel/cleanup regression");
    std::cout<<"lower feedback wait and cleanup passed: "<<scenario<<'\n';
    return 0;
  } catch(const std::exception &e) {std::cerr<<e.what()<<'\n';return 1;}
}
