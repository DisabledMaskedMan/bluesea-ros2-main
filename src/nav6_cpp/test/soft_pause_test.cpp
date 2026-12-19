#include "nav6_cpp/vehicle_runtime.hpp"
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <cmath>
#include <iostream>
using namespace nav6_cpp;
int main(int argc,char **argv) {
  assert(argc==2);const auto config=Config::load(argv[1]);
  auto raw=YAML::Load(R"({pos: {mapname: test}, agvSpeed: {x: 0, t: 0}, movement: false, emgstop: false, issoftpause: false, collisionwarning: false, wheellock: false, errorcode: [60001], errcode: [], motorcode: [0,0,0,0,0,0,0,0], currentFv: -1, currentBv: -1})");
  VehicleSample s=TableClient::decode_status(raw);s.requested=s.received=s.height_received=10;
  BatchSafety safety(config);safety.baseline({s});
  raw["issoftpause"]=true;raw["errorcode"]="[60001,10003]";
  const auto before=YAML::Dump(raw);assert(TableClient::soft_pause_active(raw));
  safety.check(TableClient::without_soft_pause(raw));assert(YAML::Dump(raw)==before);
  raw["issoftpause"]=false;assert(TableClient::soft_pause_active(raw));
  raw["errorcode"]=YAML::Load("[60001]");assert(!TableClient::soft_pause_active(raw));
  safety.check(raw);
  auto alias=YAML::Clone(raw);alias.remove("issoftpause");alias["isSoftPause"]=true;assert(TableClient::soft_pause_active(alias));
  alias["issoftpause"]=false;bool failed=false;try{TableClient::soft_pause_active(alias);}catch(...){failed=true;}assert(failed);
  for(const char *key:{"emgstop","collisionwarning","wheellock"}) {
    auto bad=YAML::Clone(raw);bad[key]=true;failed=false;try{safety.check(TableClient::without_soft_pause(bad));}catch(...){failed=true;}assert(failed);
  }
  auto bad=YAML::Clone(raw);bad["errorcode"]=YAML::Load("[10003,10040]");failed=false;try{TableClient::check_status(TableClient::without_soft_pause(bad));}catch(...){failed=true;}assert(failed);
  RuntimeClock clock;clock.pause(100);assert(clock.at(150)==100);assert(clock.resume(200)==100);assert(clock.at(220)==120);
  clock.pause(230);assert(clock.at(250)==130);assert(clock.resume(260)==30);assert(clock.at(280)==150);
  auto shortc=config;shortc.mission=YAML::Clone(config.mission);
  shortc.mission["max_duration_s"]=1.;shortc.mission["lower_timeout_s"]=.6;shortc.mission["pickup_contact"]["timeout_s"]=.6;
  auto sample=[](double t,double height) {
    VehicleSample v;v.pose={0,0,3.141592653589793};v.map_name="test";v.height=height;
    v.requested=v.received=v.status_requested=v.status_received=v.pose_requested=v.pose_received=v.height_requested=v.height_received=v.motion_requested=v.motion_received=v.contact_requested=v.contact_received=t;
    v.has_motion_feedback=v.has_contact_feedback=true;return v;
  };
  Mission mission(shortc);TargetEvent target;target.target.goal={.03,0,3.141592653589793};target.map_name="test";
  for(int i=0;i<5;++i) {const double t=100+i*.05;target.sequence=i+1;target.measured=target.received=t;mission.step(t,sample(t,.1),target,true);}
  mission.freeze(100.25,sample(100.25,.1));
  mission.step(100.3,sample(100.3,.035),{},true);
  mission.resume_soft_pause(100.4,110.4);
  auto resumed=sample(110.45,.035);const double stamp=resumed.pose_received;
  assert(mission.step(110.45,resumed,{},true).speed>0);assert(resumed.pose_received==stamp);
  mission.resume_soft_pause(110.5,120.5);
  assert(mission.step(120.55,sample(120.55,.035),{},true).speed>0);
  std::cout<<"soft-pause parsing, raw preservation, baseline and overlapping budgets PASS\n";
}
