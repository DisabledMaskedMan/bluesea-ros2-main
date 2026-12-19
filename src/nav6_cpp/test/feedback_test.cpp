#include "nav6_cpp/vehicle_runtime.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace nav6_cpp;
namespace {
constexpr double pi=3.14159265358979323846;
void check(bool ok,const std::string &msg) {if(!ok)throw std::runtime_error(msg);}
template<class F> void rejects(F f) {bool caught=false;try{f();}catch(const std::exception &){caught=true;}check(caught,"invalid feedback accepted");}
Pose pose(const YAML::Node &n){return {n[0].as<double>(),n[1].as<double>(),n[2].as<double>()};}
VehicleSample sample(double now,Pose p,double height=.1) {
 VehicleSample s;s.pose=p;s.height=height;s.map_name="field-replay";
 s.requested=s.received=s.status_requested=s.status_received=now;
 s.pose_requested=s.pose_received=s.height_requested=s.height_received=s.motion_requested=s.motion_received=now;
 s.has_motion_feedback=true;s.motion_feedback={0,0,height};return s;
}
void protocol() {
 const auto valid=YAML::Load(R"({code: 0, data: [{address: '20', value: [-0.1, 1.2, 0.1]}, {address: '100', value: [1, 2, 3]}, {address: '55', value: [0]}]})");
 auto out=TableClient::decode_feedback(valid);check(out.pose==Pose{1,2,3} && out.motion_feedback==Pose{-.1,1.2,.1} && out.height==.1,"feedback fields/order");
 for(const std::string &text:{
 "{code: 1, data: []}","{data: []}",
 "{code: 0, data: [{address: '20', value: [0,0,0]}]}",
 "{code: 0, data: [{address: '20', value: [0,0,0]}, {address: '20', value: [0,0,0]}]}",
 "{code: 0, data: [{address: '100', value: [0,0,0]}, {address: '24', value: [0,0,0]}]}",
 "{code: 0, data: [{address: '100', value: [0,0]}, {address: '20', value: [0,0,0]}]}",
 "{code: 0, data: [{address: '100', value: [0,0,.nan]}, {address: '20', value: [0,0,0]}]}",
 "{code: 0, data: [{address: '100', value: [0,0,0]}, {address: '20', value: [0,true,0]}]}"}) rejects([&]{TableClient::decode_feedback(YAML::Load(text));});
}
void replay(const Config &c,const YAML::Node &data) {
 const double depth=c.lidar["pickup"]["insertion_depth_m"].as<double>(),entry=depth+.65,terminal=depth+1.;int i=0;
 for(const auto &d:data["attempts"]) {
  PrealignmentPath fixed(c.mission["prealignment"]);fixed.configure(pose(d["departure_pose"]),pose(d["goal_pose"]),entry+.1,entry,terminal);
  check(fixed.feasible && fixed.prepoint==terminal,"recorded attempt rejected by fixed 75-degree path");
  check(std::abs(fixed.diagnostic.best_candidate.entry_lateral)<1e-12 && std::abs(fixed.diagnostic.best_candidate.entry_heading_deg)<1e-12,"terminal not straight at entry");
  auto old=YAML::Clone(c.mission["prealignment"]);old["planning_max_steering_rad"]=.6;
  PrealignmentPath legacy(old);legacy.configure(pose(d["departure_pose"]),pose(d["goal_pose"]),entry+.1,entry);
  check(legacy.feasible==d["feasible"].as<bool>(),"legacy field failure not reproduced");++i;
 }
 check(i==7,"missing field attempts");std::cout<<"seven field attempts replayed; old seventh fails and fixed 75-degree paths pass\n";
}
void run(Config c,const Pose &start,const Pose &goal) {
 Mission mission(c);Pose p=start;MissionCommand cmd;double angle=0,wheel=0,frozen=0;unsigned frozen_plans=0;
 const double dt=.05,L=.9,rate=.6;bool curve=false,straight=false;double max_angle=0;
 for(int i=0;i<4200;++i) {
  const double now=100+i*dt,height=frozen && now-frozen>2?.035:.1;
  auto s=sample(now,p,height);s.motion_feedback={-wheel,angle,height};s.linear=-wheel*std::cos(angle);s.angular=-wheel*std::sin(angle)/L;s.movement=wheel>1e-5;
  if(i%2==0) {
   TargetEvent e;e.target.goal=goal;e.map_name=s.map_name;e.sequence=i+1;e.measured=e.received=now;
   cmd=mission.step(now,s,e,true);
   if(cmd.freeze){mission.freeze(now,s);frozen=now;frozen_plans=mission.replan_sequence;}
   if(mission.frozen)check(mission.replan_sequence==frozen_plans,"real mode changed frozen path");
   check(cmd.speed<=c.mission["pose_prediction"]["max_center_speed_mps"].as<double>()+1e-9 && std::abs(cmd.steering)<=1.308996939+1e-9,"command exceeds working limits");
   const auto epos=goal_errors(p,goal);curve|=epos.longitudinal>1.563 && std::abs(cmd.steering)>.01;straight|=epos.longitudinal<1.4 && cmd.speed>0;
   if(cmd.done){check(curve && straight,"missing path phases");std::cout<<"field dynamic pickup passed elapsed="<<now-100<<" max_steering_deg="<<max_angle*180/pi<<" final_lateral="<<epos.lateral<<'\n';return;}
  }
  const double cosine=angle*cmd.steering<=0?1.:std::max(std::cos(angle),std::cos(cmd.steering));
  const double want=cmd.speed/std::max(.01,cosine);wheel=cmd.speed<=0?0:std::min({1.,want,wheel+.6*dt});
  angle+=std::clamp(cmd.steering-angle,-rate*dt,rate*dt);max_angle=std::max(max_angle,std::abs(angle));
  const double v=-wheel*std::cos(angle),w=-wheel*std::sin(angle)/L;check(std::abs(v)<=c.mission["pose_prediction"]["max_center_speed_mps"].as<double>()+1e-4,"actual center speed cap violated");
  p[0]+=v*std::cos(p[2]+w*dt/2)*dt;p[1]+=v*std::sin(p[2]+w*dt/2)*dt;p[2]=wrap(p[2]+w*dt);
 }
 throw std::runtime_error("field dynamic pickup deadline");
}
void real_pairing(const Config &c) {
 Perception perception(c);perception.begin_round(10);
 Scan scan;scan.angle_min=-.3;scan.angle_increment=.001;scan.range_min=.1;scan.range_max=10;
 for(int i=0;i<601;++i){const double a=scan.angle_min+i*scan.angle_increment;const double r=3/std::cos(a);scan.ranges.push_back(std::abs(r*std::sin(a))<.477?r:INFINITY);}
 // Use a scan centered at 10.025, bracketed by independent 20 Hz poses.
 scan.stamp_ns=10025000000LL;perception.pose(sample(10,{0,0,pi}));perception.scan(scan,scan.stamp_ns,10.025);
 check(!perception.evaluate(10.025),"real mode extrapolated without a following pose");
 perception.pose(sample(10.05,{0,0,pi}));auto e=perception.evaluate(10.05);
 check(e && e->pose_source=="real_pose_interpolation","20 Hz real interpolation failed");
 const auto revision=e->pose_revision;perception.pose(sample(10.10,{0,0,pi}));
 check(perception.latest() && perception.latest()->pose_revision==revision,"normal pose cleared detector window");
 TargetTracker tracker(c.mission);for(int i=0;i<3;++i){auto frame=*e;frame.sequence=i+1;frame.measured=frame.received=10.05+i*.03;tracker.update(frame,frame.measured);}
 check(bool(tracker.locked),"real pose tracker failed to accumulate stable frames");
}
void high_steering(const Config &c) {
 for(double degrees:{-75.,-60.,60.,75.}) {
  const double angle=degrees*pi/180;SteeringController controller(c.mission);controller.steering=angle;
  auto cmd=controller.update({0,1,pi},{5,0,pi},.1,false);
  check(std::isfinite(cmd.speed) && cmd.speed<=c.mission["pose_prediction"]["max_center_speed_mps"].as<double>()+1e-9 && std::abs(cmd.steering)<=1.308996939+1e-8,"large-angle controller cap");
  const double cosine=std::cos(angle),wheel=std::min(1.,.2/cosine);check(wheel*cosine<=.2+1e-9,"large-angle wheel conversion");
 }
}
}
int main(int argc,char **argv) {try {
 check(argc==3,"config and field replay required");auto c=Config::load(argv[1]);c.mission["pickup_contact"]["enabled"]=0;check(!c.mission["pose_prediction"]["enabled"].as<int>(),"real mode default missing");
 protocol();const auto data=YAML::LoadFile(argv[2]);replay(c,data);high_steering(c);real_pairing(c);
 for(int i:{0,6}) {const auto d=data["attempts"][i];run(c,pose(d["departure_pose"]),pose(d["goal_pose"]));}
 const Pose goal{4.,-2.,-.7};const double nx=-std::cos(goal[2]),ny=-std::sin(goal[2]);
 for(double sign:{-1.,1.})run(c,{goal[0]-6*nx+sign*.5*ny,goal[1]-6*ny-sign*.5*nx,wrap(goal[2]-sign*.35)},goal);
 std::cout<<"feedback protocol, 75-degree limits, field replay and real-mode tracking passed\n";
 }catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}return 0;}
