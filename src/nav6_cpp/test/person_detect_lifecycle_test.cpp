#include "nav6_cpp/motion_control.hpp"
#include <condition_variable>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <unistd.h>
using namespace nav6_cpp;
int main(int argc,char **argv) {
  try {
    if(argc!=2)return 2;
    const auto root=std::filesystem::temp_directory_path()/("nav6-person-lifecycle-"+std::to_string(getpid()));
    std::filesystem::create_directories(root);
    for(const std::string scenario:{"prepare_failure","cancel","start_failure","publish_failure"}) {
      auto config=Config::load(argv[1]);
      config.motion.record_directory=(root/scenario).string();
      config.motion.original_project=(root/"unused_original").string();
      config.mission["scan_prewarm"]["ready_timeout_s"]=.02;
      if(scenario=="start_failure")std::ofstream(config.motion.record_directory)<<"blocked";
      Perception perception(config);
      std::vector<std::string> phases;
      MotionControl motion(config,perception,[]{return false;},[&](bool value,const std::string &phase,double) {
        if(value)throw std::runtime_error("unexpected true before pickup preparation");
        phases.push_back(phase);
        if(scenario=="publish_failure")throw std::runtime_error("injected false publish failure");
      });
      const TaskRequest request{1,0.,1.};
      if(!motion.admit(request).accepted)throw std::runtime_error("admission failed");
      if(scenario=="cancel")motion.cancel();
      std::mutex mutex;std::condition_variable cv;bool ended=false;TaskResult result;unsigned notices=0;
      motion.start(request,{},[&](const TaskResult &r) {
        std::lock_guard<std::mutex> lock(mutex);result=r;ended=true;cv.notify_one();
      },[&](std::uint32_t){++notices;});
      std::unique_lock<std::mutex> lock(mutex);
      if(!cv.wait_for(lock,std::chrono::seconds(3),[&]{return ended;}))throw std::runtime_error("lifecycle deadline");
      if(result.success || result.completed_cycles || notices || phases.size()!=1)
        throw std::runtime_error("failed task must reset false once without completion ok");
      if(scenario=="cancel" && (!result.canceled || phases[0]!="task_canceled"))throw std::runtime_error("cancel reset missing");
      if(scenario=="start_failure" && phases[0]!="task_start_failed")throw std::runtime_error("startup reset missing");
      if(scenario=="publish_failure" && result.message.find("person_detect reset publish failed")==std::string::npos)
        throw std::runtime_error("reset failure was suppressed");
    }
    std::filesystem::remove_all(root);
    std::cout<<"person_detect preparation failure, cancel, startup failure and reset exception PASS\n";
    return 0;
  } catch(const std::exception &e) {std::cerr<<e.what()<<'\n';return 1;}
}
