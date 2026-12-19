#include "nav6_cpp/vehicle_runtime.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
using namespace nav6_cpp;
int main(int argc,char **argv) {
  try {
    if(argc!=5)return 2;
    auto config=Config::load(argv[1]);const std::string scenario=argv[2];
    for(const char *key:{"table_url","drive_url"})
      if(config.mission["hardware"][key].as<std::string>().rfind("ws://127.0.0.1:",0)!=0)throw std::runtime_error("origin tests require loopback endpoints");
    std::ofstream events(argv[3]);std::mutex mutex;std::atomic<bool> cancel{false};
    auto log=[&](const std::string &event,const std::string &data) {
      std::lock_guard<std::mutex> lock(mutex);
      events<<"{\"time\":"<<std::setprecision(16)<<steady_seconds()<<",\"event\":"<<json_string(event)<<",\"data\":"<<data<<"}\n";events.flush();
    };
    BatchSafety safety(config);VehicleSession session(config,safety,cancel,{},log,true);
    std::thread canceller;
    if(scenario=="cancel")canceller=std::thread([&]{std::this_thread::sleep_for(std::chrono::milliseconds(300));cancel=true;});
    bool success=false;std::string message;
    try {auto sample=session.stationary(true);log("test_origin_result",sample_json(sample));success=true;}
    catch(const std::exception &e) {message=e.what();}
    if(canceller.joinable())canceller.join();
    // Establishing the baseline does not acquire ownership, even on failure.
    session.abort();
    std::ofstream(argv[4])<<"{\"success\":"<<(success?"true":"false")<<",\"message\":"<<json_string(message)<<"}";
    std::cout<<"RESULT success="<<success<<" message="<<message<<'\n';
    return 0;
  } catch(const std::exception &e) {std::cerr<<e.what()<<'\n';return 1;}
}
