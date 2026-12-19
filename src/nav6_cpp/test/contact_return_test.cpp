#include "nav6_cpp/mission.hpp"
#include "nav6_cpp/return_control.hpp"
#include <iostream>
#include <algorithm>
#include <cmath>
#include <stdexcept>
using namespace nav6_cpp;
namespace {
constexpr double pi=3.14159265358979323846;
void check(bool ok,const char *m){if(!ok)throw std::runtime_error(m);}
template<class F>void rejects(F f,const char *m){bool bad=false;try{f();}catch(const std::exception &){bad=true;}check(bad,m);}
VehicleSample sample(double t,Pose pose={0,0,pi},double height=.035,unsigned contact=0,double wheel=0) {
 VehicleSample s;s.pose=pose;s.map_name="test";s.height=height;s.linear=wheel;
 s.requested=s.received=s.status_requested=s.status_received=s.pose_requested=s.pose_received=s.height_requested=s.height_received=s.motion_requested=s.motion_received=s.contact_requested=s.contact_received=t;
 s.has_motion_feedback=s.has_contact_feedback=true;s.contact_input=contact;s.motion_feedback={wheel,0,height};return s;
}
Mission prepared(Config c,double lowered_height=.035) {
 Mission m(c);TargetEvent e;e.target.goal={.03,0,pi};e.map_name="test";
 for(int i=0;i<5;++i){double t=100+i*.05;e.sequence=i+1;e.measured=e.received=t;m.step(t,sample(t,{0,0,pi},.1),e,true);}
 m.freeze(100.25,sample(100.25,{0,0,pi},.1));
 const auto waiting=m.step(100.26,sample(100.26,{0,0,pi},.1),{},true);
 check(m.phase=="WAIT_FORK" && waiting.speed==0 && !waiting.done,"fork wait must command zero until lowered");
 const auto ready=m.step(100.3,sample(100.3,{0,0,pi},lowered_height),{},true);
 check(m.phase=="PICKUP_CONTACT" && ready.speed>0,"first in-range height must release fork wait immediately");
 return m;
}
void lowering_height_only(Config c) {
 const auto h=c.mission["hardware"];
 const double low=h["lowered_height_min_m"].as<double>(),high=h["lowered_height_max_m"].as<double>();
 for(double boundary:{low,high}) {
  auto m=prepared(c,boundary);
  auto wait=m.step(100.31,sample(100.31,{0,0,pi},high+.00001),{},true);
  check(wait.speed==0 && m.phase=="WAIT_FORK","height above window must wait again");
  auto ready=m.step(100.32,sample(100.32,{0,0,pi},low),{},true);
  check(ready.speed>0 && m.phase!="WAIT_FORK","in-range height must not wait for duration or span");
  m.feedback_recovery();m.validate_recovery(100.33,sample(100.33,{0,0,pi},high));m.resume_feedback();
  check(m.step(100.34,sample(100.34,{0,0,pi},high),{},true).speed>0,"recovery must accept first in-range height");
 }
 {auto m=prepared(c);rejects([&]{m.step(100.31,sample(100.31,{0,0,pi},low-.00001),{},true);},"fork below minimum accepted");}
 {auto m=prepared(c);auto s=sample(100.31);s.height_received=99;rejects([&]{m.step(100.31,s,{},true);},"stale fork height accepted");}
 {auto m=prepared(c);m.phase="WAIT_FORK";
  auto a=m.step(100.31,sample(100.31,{-.72,0,pi},high),{},true);
  check(a.speed>0 && m.phase!="WAIT_FORK","ready fork must clear waiting phase before final contact");}
}
void contact(Config c) {
 auto m=prepared(c);auto creep=m.step(100.8,sample(100.8),{},true);
 check(m.phase=="PICKUP_CONTACT" && creep.speed==.05,"zero contact must creep");
 for(int i=0;i<10;++i){double t=100.85+i*.05;auto cmd=m.step(t,sample(t,{.02,0,pi},.035,1,-.05),{},true);check(!cmd.done && cmd.speed==0,"creep falsely treated as stopped");}
 auto dup=sample(101.35,{.02,0,pi},.035,1);
 check(!m.step(101.35,dup,{},true).done,"first stop accepted");
 for(int i=0;i<10;++i)check(!m.step(101.35,dup,{},true).done,"duplicate accepted");
 check(!m.step(101.40,sample(101.40,{.02,0,pi},.035,0),{},true).done,"bounce accepted");
 bool done=false;for(int i=0;i<6;++i){double t=101.45+i*.05;auto a=m.step(t,sample(t,{.02,0,pi},.035,1),{},true);check(a.speed==0,"contact did not stop");done|=a.done;}
 check(done && m.contact_confirmed(),"stable contact not accepted");
 {auto n=prepared(c);n.step(100.8,sample(100.8),{},true);
  for(int i=1;i<=7;++i){double t=100.8+i*.1;n.step(t,sample(t,{i*.04,0,pi}),{},true);}
  bool bounded=false;try{n.step(101.6,sample(101.6,{.32,0,pi}),{},true);}catch(const std::exception &e){bounded=std::string(e.what())=="pickup_contact_distance_exceeded";}
  check(bounded,"creep distance limit not enforced");}
 {auto n=prepared(c);auto s=sample(100.8);s.has_contact_feedback=false;rejects([&]{n.step(100.8,s,{},true);},"missing contact accepted");}
 {auto n=prepared(c);auto s=sample(100.8);s.contact_received=100;rejects([&]{n.step(100.8,s,{},true);},"stale contact accepted");}
 {auto n=prepared(c);auto s=sample(100.8);s.contact_received=101.8;rejects([&]{n.step(100.8,s,{},true);},"future contact accepted");}
 {auto n=prepared(c);auto s=sample(100.8);s.contact_requested=NAN;rejects([&]{n.step(100.8,s,{},true);},"nonfinite contact timestamp accepted");}
 {auto n=prepared(c);rejects([&]{n.step(100.8,sample(100.8,{0,0,pi},.035,2),{},true);},"invalid contact accepted");}
 {Mission n(c);rejects([&]{n.step(100,sample(100,{0,0,pi},.1,1),{},true);},"early contact accepted");}
 {auto shortc=c;shortc.mission=YAML::Clone(c.mission);shortc.mission["pickup_contact"]["timeout_s"]=.15;auto n=prepared(shortc);rejects([&]{n.step(100.95,sample(100.95),{},true);},"contact timeout ignored");}
}
void protocol() {
 const auto text=R"({code: 0, data: [{address: '100', value: [1,2,3]}, {address: '20', value: [-.05,0,.035]}, {address: '55', value: [1]}]})";
 auto n=YAML::Load(text);check(TableClient::decode_feedback(n).contact_input==1,"contact decode");
 for(int v:{-1,2,255}){auto bad=YAML::Load(text);bad["data"][2]["value"][0]=v;rejects([&]{TableClient::decode_feedback(bad);},"invalid IO value accepted");}
 auto absent=YAML::Load(text);absent["data"]=YAML::Load("[{address: '100', value: [1,2,3]}, {address: '20', value: [0,0,.035]}]");rejects([&]{TableClient::decode_feedback(absent);},"missing IO row accepted");
 auto payload=YAML::Load(drive_payload(-.8,.1,.6));check(payload["msg"]["xvel"].as<double>()==.8,"reverse wire sign wrong");
}
void reverse(Config c,double bend) {
 c.return_route["final_approach"]["enabled"]=0;
 std::vector<Pose> path;Pose p{0,0,pi};const double ds=.02;
 for(int i=0;i<=400;++i){path.push_back(p);const double k=i<280?bend:0;p[0]+=-std::cos(p[2])*ds;p[1]+=-std::sin(p[2])*ds;p[2]=wrap(p[2]+k*ds);}
 ReturnController ctrl(c,path,.15);auto s=sample(200,path.back(),.08);double maxspeed=0,maxerr=0,angle=0;double lastprogress=0;
 bool done=false;for(int i=0;i<6000;++i){const double dt=.02;auto a=ctrl.step(s,dt);check(a.progress+1e-9>=lastprogress,"reverse progress regressed");lastprogress=a.progress;maxspeed=std::max(maxspeed,std::abs(a.speed));maxerr=std::max(maxerr,a.cross_track);
 check(a.speed<=0 && std::abs(a.speed)<=.8+1e-9,"reverse speed direction/cap");
 if(a.done){done=true;break;}
 angle+=std::clamp(a.steering-angle,-.6*dt,.6*dt);const double omega=-a.speed*std::tan(angle)/.9;
 s.pose[0]+=-a.speed*std::cos(s.pose[2]+omega*dt/2)*dt;s.pose[1]+=-a.speed*std::sin(s.pose[2]+omega*dt/2)*dt;s.pose[2]=wrap(s.pose[2]+omega*dt);s.motion_feedback[1]=angle;
 }
 check(done,"reverse tracking did not finish");check(std::hypot(s.pose[0]-path.front()[0],s.pose[1]-path.front()[1])<.8,"origin tolerance");
 if(bend==0)check(maxspeed>.7,"return still clipped to outbound .4");
 std::cout<<"reverse bend="<<bend<<" maxspeed="<<maxspeed<<" maxerr="<<maxerr<<'\n';
 auto bad=sample(200,path.back(),.08);bad.pose[1]+=1;ReturnController reject(c,path,0);rejects([&]{reject.step(bad,.1);},"cross-track guard bypassed");
}
void final_approach(Config c) {
 c.return_route["final_approach"]["enabled"]=1;
  c.return_route["node_speed_mps"]=.8;
  c.return_route["final_approach"]["speed_mps"]=.30;
 c.return_route["final_approach"]["target_pose"]=YAML::Load("[-1.0, 0.0, 3.141592653589793]");
 c.return_route["final_approach"]["position_tolerance_m"]=.20;
 std::vector<Pose> path;for(int i=0;i<=100;++i)path.push_back({i*.02,0,pi});
 ReturnController ctrl(c,path,0);auto s=sample(200,path.back(),.08);bool transitioned=false,done=false;double previous=0;
 double max_speed=0;
 for(int i=0;i<4000;++i){auto a=ctrl.step(s,.02);if(a.origin_transition)transitioned=true;check(a.progress+1e-9>=previous,"final progress regressed");previous=a.progress;if(a.final_approach)max_speed=std::max(max_speed,std::abs(a.speed));if(a.done){done=true;break;}check(a.speed<=0,"final approach must retain reverse wire direction");s.pose[0]+=a.speed*.02;s.motion_feedback[1]=a.steering;}
 check(transitioned,"final approach did not transition at origin");check(done,"final approach did not finish");check(s.pose[0]<-.79 && s.pose[0]>-1.01,"final approach target miss");
 check(max_speed<=.30+1e-9,"final approach speed cap ignored");
}
}
int main(int argc,char **argv){try{check(argc==2,"config required");auto c=Config::load(argv[1]);protocol();lowering_height_only(c);contact(c);for(double b:{0.,-.08,.08})reverse(c,b);final_approach(c);std::cout<<"contact and reverse controller checks passed\n";}catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}return 0;}
