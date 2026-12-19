#include "nav6_cpp/mission.hpp"
#include <iostream>
#include <stdexcept>
#include <cmath>
using namespace nav6_cpp;
namespace {
constexpr double pi=3.14159265358979323846;
void check(bool ok,const char *message){if(!ok)throw std::runtime_error(message);}
VehicleSample sample(double time,double height=.035) {
 VehicleSample s;s.pose={0,0,pi};s.map_name="stop-test";s.height=height;
 s.requested=s.received=s.status_requested=s.status_received=100;
 s.pose_requested=s.pose_received=s.height_requested=s.height_received=s.motion_requested=s.motion_received=time;
 s.has_motion_feedback=true;s.motion_feedback={0,0,height};s.movement=true;return s;
}
Mission prepared(const Config &c) {
 Mission m(c);TargetEvent e;e.target.goal={.03,0,pi};e.map_name="stop-test";
 for(int i=0;i<5;++i){double t=100+i*.05;e.sequence=i+1;e.measured=e.received=t;m.step(t,sample(t,.1),e,true);}
 m.freeze(100.25,sample(100.25,.1));return m;
}
void acceptance(const Config &c) {
 auto m=prepared(c);MissionCommand cmd;double first_settle=0;
 for(int i=0;i<20;++i) {
  const double t=100.3+i*.05;auto s=sample(t);cmd=m.step(t,s,{},true);
  if(m.phase=="SETTLE" && !first_settle)first_settle=t;
  if(i==2)for(int j=0;j<3;++j)check(!m.step(t+.001*j,s,{},true).done,"duplicate feedback counted as fresh");
  if(cmd.done){check(t-first_settle>=.5-1e-8,"settle window shortened");check(t-first_settle<.7,"settle still waits for 1 Hz status");return;}
 }
 throw std::runtime_error("high-rate acceptance failed with fixed low-rate status timestamp");
}
void age(const Config &c) {
 for(double delay:{.20,.299,.301}) {
  auto m=prepared(c);auto s=sample(100.3,.1);bool rejected=false;
  try{m.step(100.3+delay,s,{},true);}catch(const std::exception &){rejected=true;}
  check(rejected==(delay>.30),"0.30 second high-rate age boundary incorrect");
 }
}

void replay(const YAML::Node &data) {
 check(data["runs"].size()==2,"two field runs required");
 for(const auto &run:data["runs"]) {
  unsigned count=0;double first=0,last_motion=0;bool verified=false,moved=false;
  for(const auto &v:run["samples"]) {
   if(v["kind"].as<std::string>()!="return_feedback")continue;
   if(v["movement"].as<bool>())moved=true;
   if(!moved)continue;
   const double stamp=v["motion_received"].as<double>();
   if(stamp<=last_motion)continue;last_motion=stamp;
   if(std::abs(v["wheel"].as<double>())>.001 || std::abs(v["angular"].as<double>())>.04){count=0;continue;}
   if(count++==0)first=v["time"].as<double>();
   if(count>=3 && !v["movement"].as<bool>()) {
    if(run["name"].as<std::string>()=="run_20261111111453") {
     const auto p=v["pose"],o=run["origin"];
     check(std::hypot(p[0].as<double>()-o[0].as<double>(),p[1].as<double>()-o[1].as<double>())<.8,"field origin tolerance");
     check(v["time"].as<double>()-first<4.,"field stop cannot fit in unchanged four-second window");
     verified=true;break;
    }
   }
  }
  if(run["name"].as<std::string>()=="run_20261111111453")check(verified,"returned field record not accepted");
 }
}
}
int main(int argc,char **argv){try{
 check(argc==3,"config and field stop fixture required");auto c=Config::load(argv[1]);c.mission["pickup_contact"]["enabled"]=0;acceptance(c);age(c);replay(YAML::LoadFile(argv[2]));
 std::cout<<"high-rate independent samples, preserved 0.5 s window and 0.30 s age passed\n";
}catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}return 0;}
