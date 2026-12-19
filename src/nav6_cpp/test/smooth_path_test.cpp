#include "nav6_cpp/mission.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <algorithm>
using namespace nav6_cpp;
constexpr double pi=3.141592653589793;
void check(bool ok,const char *m){if(!ok)throw std::runtime_error(m);}
void near(double a,double b,double eps=1e-7){check(std::isfinite(a)&&std::abs(a-b)<eps,"numeric mismatch");}
Pose pose(const YAML::Node &n){return {n[0].as<double>(),n[1].as<double>(),n[2].as<double>()};}
VehicleSample sample(double t,const Pose &p,double angle=0,double wheel=0,double height=.1){VehicleSample s;s.pose=p;s.map_name="smooth";s.height=height;s.requested=s.received=s.status_requested=s.status_received=s.pose_requested=s.pose_received=s.height_requested=s.height_received=s.motion_requested=s.motion_received=t;s.has_motion_feedback=true;s.motion_feedback={-wheel,angle,height};s.linear=-wheel*std::cos(angle);s.angular=-wheel*std::sin(angle)/.9;s.movement=wheel>1e-5;return s;}
TargetEvent target(double t,const Pose &p,int seq){TargetEvent e;e.target.goal=p;e.sequence=seq;e.map_name="smooth";e.measured=e.received=t;return e;}
void replay(const Config &c,const YAML::Node &data){
 double last_old=0;unsigned i=0;
 for(const auto &attempt:data["attempts"]){const auto d=attempt["diagnostic"];auto old=YAML::Clone(c.mission["prealignment"]);old["algorithm"]="cubic";
  PrealignmentPath legacy(old),smooth(c.mission["prealignment"]);auto start=pose(d["departure_pose"]),goal=pose(d["goal_pose"]);
  legacy.configure(start,goal,1.313,1.213,1.563);smooth.configure(start,goal,1.313,1.213,1.563,std::tan(attempt["real_sample"]["motion_feedback_raw"][1].as<double>())/.9);
  check(legacy.feasible&&smooth.feasible,"recorded curve rejected");last_old=std::atan(.9*legacy.maximum_curvature)*180/pi;
  const auto e=goal_errors(start,goal);const auto begin=smooth.reference(e.longitudinal,1.5);near(begin.lateral,e.lateral);near(begin.heading,-e.heading);
  near(begin.curvature,std::tan(attempt["real_sample"]["motion_feedback_raw"][1].as<double>())/.9);
  auto join=smooth.reference(1.563+1e-7,0);near(join.lateral,0);near(join.heading,0);near(join.curvature,0,1e-5);
  for(int k=0;k<=100;++k){auto v=smooth.reference(1.563*k/100,2);near(v.lateral,0);near(v.heading,0);near(v.feedforward,0);}
  const auto points=smooth.sample();check(points.size()>30,"path snapshot missing");near(points.front().pose[0],start[0]);near(points.front().pose[1],start[1]);near(points.back().remaining,0);
  for(size_t k=1;k<points.size();++k)check(std::hypot(points[k].pose[0]-points[k-1].pose[0],points[k].pose[1]-points[k-1].pose[1])<=.05001,"path spacing exceeded");
  const double rr=(e.longitudinal+1.563)/2,eps=1e-5;
  const auto left=smooth.reference(rr+eps,0),right=smooth.reference(rr-eps,0),at=smooth.reference(rr,0);
  const double ds=2*eps/std::cos(at.heading);
  near((right.curvature-left.curvature)/ds,at.curvature_derivative,1e-5);
  near((right.feedforward-left.feedforward)/ds,at.steering_gradient,1e-5);
  const double speed_cap=smooth.steering_speed_cap(rr,1.5,.5,1.);
  check(speed_cap*std::abs(at.steering_gradient)<=.25+1e-6,"feedforward rate budget exceeded");
  const auto middle=smooth.reference((e.longitudinal+1.563)/2,0),preview=smooth.reference((e.longitudinal+1.563)/2,1.5);near(middle.feedforward,preview.feedforward);
  if(i==0){check(std::atan(.9*smooth.maximum_curvature)*180/pi<29,"initial curve not improved");std::cout<<"initial quintic peak steering="<<std::atan(.9*smooth.maximum_curvature)*180/pi<<" deg\n";}++i;
 }
 check(i==78&&last_old>60,"old curvature growth not reproduced");
}
void lifecycle(Config c){
 Mission m(c);Pose p{0,.05,pi+.02},g{6.063,0,pi};
 for(int i=0;i<6;++i)m.step(10+i*.05,sample(10+i*.05,p),target(10+i*.05,g,i+1),true);
 check(m.replan_sequence==1,"initial plan missing");
 const auto before=m.controller().path.sample();
 for(int i=0;i<5;++i)m.step(10.4+i*.05,sample(10.4+i*.05,{.05+i*.01,.05,pi+.02}),{},true);
 check(m.replan_sequence==1,"ordinary localization changed path");near(m.controller().path.sample().front().pose[0],before.front().pose[0]);
 g[1]=.08;
 for(int i=0;i<6;++i)m.step(11+i*.05,sample(11+i*.05,{.1,.05,pi+.02},.08),target(11+i*.05,g,100+i),true);
 check(m.replan_sequence==2,"stable target update did not replan");near(m.controller().path.diagnostic.initial_curvature,std::tan(.08)/.9);
 m.freeze(11.4,sample(11.4,p));const auto seq=m.replan_sequence;
 m.step(11.5,sample(11.5,p),target(11.5,{6.063,.2,pi},200),true);check(m.replan_sequence==seq,"frozen path changed");
 PrealignmentPath short_path(c.mission["prealignment"]);short_path.configure({0,0,pi},{1.8,0,pi},1.313,1.213,1.563);check(!short_path.feasible,"short curve accepted");
 short_path.configure({0,0,pi},{1.2,0,pi},1.313,1.213,1.563);check(!short_path.active&&short_path.feasible,"inside terminal not straight");
 auto strict=YAML::Clone(c.mission["prealignment"]);strict["planning_max_steering_rad"]=.05;PrealignmentPath impossible(strict);impossible.configure({0,1,pi},{3,0,pi},1.313,1.213,1.563);check(!impossible.feasible,"curvature failure lost");
}
void simulate(Config c,Pose p,const Pose &g,bool drift,double lag){
 c.mission=YAML::Clone(c.mission);c.mission["target_jump_m"]=.6; // Historical 0.13 m drift fixture, independent of field tuning.
 Mission m(c);MissionCommand cmd;double angle=0,wheel=0,frozen=0,last_command=0,max_angle=0,total=0;unsigned plans=0;const double dt=.05;
 for(int i=0;i<4200;++i){double t=100+i*dt,height=frozen&&t-frozen>2?.035:.1;auto s=sample(t,p,angle,wheel,height);
  if(i%2==0){Pose live_goal=g;if(drift&&t>101)live_goal[1]+=.065;if(drift&&t>106)live_goal[1]+=.065;
   try {cmd=m.step(t,s,target(t,live_goal,i+1),true);}catch(const std::exception &e){std::cerr<<"phase="<<m.phase<<" t="<<t<<" pose="<<p[0]<<","<<p[1]<<","<<p[2]<<" speed="<<cmd.speed<<" wheel="<<wheel<<" errors="<<m.errors.longitudinal<<","<<m.errors.lateral<<","<<m.errors.heading<<std::endl;throw;}
   if(cmd.freeze){m.freeze(t,s);frozen=t;plans=m.replan_sequence;}
   if(frozen)check(plans==m.replan_sequence,"simulation frozen replan");
   check(std::abs(cmd.steering-last_command)<=cmd.rate*.100001+1e-6,"steering command rate exceeded");total+=std::abs(cmd.steering-last_command);last_command=cmd.steering;
   check(cmd.speed<=c.mission["pose_prediction"]["max_center_speed_mps"].as<double>()+1e-6&&std::abs(cmd.steering)<=1.308997,"command bound");
   if(cmd.done){check(m.replan_sequence<=3,"localization replanning returned");std::cout<<"dynamic complete seconds="<<t-100<<" plans="<<m.replan_sequence<<" peak_deg="<<max_angle*180/pi<<" cumulative_deg="<<total*180/pi<<" lag="<<lag<<"\n";return;}
  }
  const double cosine=angle*cmd.steering<=0?1:std::max(std::cos(angle),std::cos(cmd.steering));wheel=cmd.speed<=0?0:std::min({1.,cmd.speed/std::max(.01,cosine),wheel+.6*dt});
  angle+=std::clamp((cmd.steering-angle)*dt/std::max(dt,lag),-cmd.rate*dt,cmd.rate*dt);max_angle=std::max(max_angle,std::abs(angle));
  const double v=-wheel*std::cos(angle),w=-wheel*std::sin(angle)/.9;check(std::abs(v)<=c.mission["pose_prediction"]["max_center_speed_mps"].as<double>()+1e-4,"center speed bound");p[0]+=v*std::cos(p[2]+w*dt/2)*dt;p[1]+=v*std::sin(p[2]+w*dt/2)*dt;p[2]=wrap(p[2]+w*dt);
 }
 throw std::runtime_error("dynamic deadline");
}
int main(int argc,char **argv){try{check(argc==3,"args");auto c=Config::load(argv[1]);c.mission["pickup_contact"]["enabled"]=0;auto data=YAML::LoadFile(argv[2]);check(c.motion.default_cycles==1,"single-trip default missing");replay(c,data);lifecycle(c);const auto d=data["attempts"][0]["diagnostic"];
 for(double cap:{.2,.4})for(double lag:{.05,.3}){auto variant=c;variant.mission=YAML::Clone(c.mission);variant.mission["pose_prediction"]["max_center_speed_mps"]=cap;simulate(variant,pose(d["departure_pose"]),pose(d["goal_pose"]),true,lag);}
 for(double side:{-1.,1.}){const Pose g{4,-2,-.7};simulate(c,{g[0]+6*std::cos(g[2])-side*.5*std::sin(g[2]),g[1]+6*std::sin(g[2])+side*.5*std::cos(g[2]),g[2]-side*.35},g,false,.3);}
 std::cout<<"quintic replay, curvature continuity, lifecycle and delayed tracking passed\n";
}catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}return 0;}
