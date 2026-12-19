#include "nav6_cpp/mission.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>
using namespace nav6_cpp;
namespace {
constexpr double pi=3.14159265358979323846;
void require(bool ok,const char *message) { if(!ok) throw std::runtime_error(message); }
void near(double actual,double expected,double tolerance=1e-8) {
  if(!std::isfinite(actual) || std::abs(actual-expected)>tolerance)
    throw std::runtime_error("numeric mismatch: "+std::to_string(actual)+" != "+std::to_string(expected));
}
// Construct a map pose from independent rack-frame errors.
Pose at(const Pose &goal,double remaining,double lateral=0,double heading=0) {
  const double nx=-std::cos(goal[2]),ny=-std::sin(goal[2]);
  return {goal[0]-remaining*nx+lateral*ny,goal[1]-remaining*ny-lateral*nx,wrap(goal[2]-heading)};
}
VehicleSample sample(double time,const Pose &pose,double height) {
  VehicleSample s;s.pose=pose;s.height=height;s.map_name="terminal_test";
  s.requested=s.received=s.status_requested=s.status_received=time;
  s.pose_requested=s.pose_received=s.height_requested=s.height_received=time;
  return s;
}
TargetEvent event(double time,const Pose &goal,long sequence) {
  TargetEvent e;e.target.goal=goal;e.map_name="terminal_test";e.sequence=sequence;e.measured=e.received=time;return e;
}
void straight(const PrealignmentPath &path,double terminal) {
  for(int i=0;i<=200;++i) for(double lookahead:{0.,.2,2.}) {
    const auto ref=path.reference(terminal*i/200,lookahead);
    near(ref.lateral,0,0);near(ref.heading,0,0);near(ref.feedforward,0,0);near(ref.progress,1,0);
  }
}
void geometry(const Config &config) {
  const auto pre=config.mission["prealignment"];
  const double depth=config.lidar["pickup"]["insertion_depth_m"].as<double>();
  const double clearance=pre["terminal_straight_front_clearance_m"].as<double>();
  const double terminal=depth+clearance,entry=depth+config.mission["entry_front_clearance_m"].as<double>();
  near(terminal,1.563);
  for(double yaw:{pi,-2.,-.3,1.2}) for(double lateral:{-.5,.05,.5}) for(double heading:{-.2,.02,.2}) {
    const Pose goal{4.2,-1.1,yaw},departure=at(goal,6.063,lateral,heading);
    PrealignmentPath path(pre);path.configure(departure,goal,entry+.1,entry,terminal);
    require(path.feasible && path.active,"ordinary fixed path rejected");
    const auto &d=path.diagnostic;
    require(d.fixed_terminal_straight && !d.adaptive && d.has_candidate,"fixed diagnostic missing");
    near(path.prepoint,terminal);near(d.selected_completion_remaining,terminal);near(d.terminal_straight_remaining,terminal);
    const Pose front=at(goal,depth);const auto &completion=d.completion_pose;
    near(std::hypot(completion[0]-front[0],completion[1]-front[1]),clearance);
    near(goal_errors(completion,goal).longitudinal,terminal);near(goal_errors(completion,goal).lateral,0);
    const auto begin=path.reference(6.063,0);near(begin.lateral,lateral);near(begin.heading,-heading);
    require(std::abs(path.reference(4.,0).lateral)>1e-6,"front curve was replaced by a straight line");
    const auto boundary=path.reference(terminal+1e-6,0);
    near(boundary.lateral,0,1e-10);near(boundary.heading,0,1e-6);
    straight(path,terminal);
    double dense=0;
    for(int i=0;i<20000;++i) {
      const auto ref=path.reference(6.063-(6.063-terminal)*i/20000,0);
      dense=std::max(dense,std::abs(std::tan(ref.feedforward))/pre["planning_wheelbase_m"].as<double>());
    }
    require(dense<=path.curvature_limit+1e-7,"accepted curve violates curvature limit");
  }
  PrealignmentPath path(pre);const Pose goal{3,0,pi};
  for(double yaw:{pi,-2.,-.3,1.2}) {
    const Pose rotated{4.2,-1.1,yaw};
    path.configure(at(rotated,terminal,.15,.1),rotated,entry+.1,entry,terminal);
    require(path.feasible && !path.active,"rotated boundary must use straight reference");
    straight(path,terminal);
  }
  for(double remaining:{terminal,terminal-.2,.1}) {
    path.configure(at(goal,remaining,.15,.1),goal,entry+.1,entry,terminal);
    require(path.feasible && !path.active,"inside terminal region must use straight reference");
    near(path.maximum_curvature,0);near(path.prepoint,terminal);straight(path,terminal);
  }
  path.configure(at(goal,terminal+.499),goal,entry+.1,entry,terminal);
  require(!path.feasible && !path.active && path.diagnostic.failure_reason=="insufficient_curve_length","short curve silently accepted");
  near(path.prepoint,terminal);
  path.configure(at(goal,terminal+.5,.001),goal,entry+.1,entry,terminal);
  require(path.feasible && path.active,"exact minimum curve length rejected");
  path.configure({0,1.5,pi+.5},{6.063,0,pi},entry+.1,entry,terminal);
  require(!path.feasible && path.diagnostic.best_candidate.curvature_ratio>1,"impossible curvature accepted");
  near(path.prepoint,terminal);near(path.diagnostic.best_candidate.point,terminal);
  // Only the curve-side endpoint exceeds this threshold at 31 samples.
  // Checking the straight side would return zero and miss the violation.
  auto sparse=YAML::Clone(pre);sparse["curvature_samples"]=31;
  sparse["curvature_utilization"]=.59*.9/std::tan(.6);
  PrealignmentPath endpoint(sparse);
  endpoint.configure(at(goal,terminal+2.,.5,-std::atan(.15)),goal,entry+.1,entry,terminal);
  near(endpoint.maximum_curvature,.6);require(!endpoint.feasible,"curve-side endpoint curvature was skipped");
  for(double bad:{0.,-1.,std::numeric_limits<double>::infinity(),std::numeric_limits<double>::quiet_NaN()}) {
    bool rejected=false;try {path.configure(at(goal,5),goal,entry+.1,entry,bad);}catch(const std::invalid_argument &){rejected=true;}
    require(rejected,"invalid fixed distance accepted");
  }
  auto altered=YAML::Clone(pre);altered["adaptive_enabled"]=0;altered["progress_ratio"]=.2;
  altered["minimum_completion_remaining_m"]=.01;
  PrealignmentPath fixed(altered);fixed.configure(at(goal,5,.2),goal,entry+2,entry,terminal);
  near(fixed.prepoint,terminal);require(fixed.feasible,"legacy knobs changed fixed mode");
  fixed.configure({0,.05,pi+.02},{6.063,0,pi},entry+.1,entry);
  require(!fixed.diagnostic.fixed_terminal_straight,"legacy call retained fixed-mode state");
  SteeringController controller(config.mission);
  controller.path.configure(at(goal,5,.2),goal,entry+.1,entry,terminal);
  const auto corrected=controller.update(at(goal,1.,.1,.05),goal,.1,true);
  require(std::abs(corrected.steering)>1e-6,"straight segment lost closed-loop steering correction");
}
void lifecycle(const Config &config) {
  std::vector<PathDiagnostic> reports;std::vector<std::string> sources;
  Mission mission(config,[&](const PathDiagnostic &d,const std::string &source,unsigned){reports.push_back(d);sources.push_back(source);});
  const Pose goal{6.063,0,pi},departure{0,.05,pi+.02};auto real=sample(10,departure,.1);
  PoseEstimate estimate{real.pose,10,10};
  for(int i=0;i<20;++i) {double now=10+i*.03;estimate.time=now;mission.step(now,real,event(now,goal,i+1),true,false,&estimate);}
  require(reports.size()==1 && mission.replan_sequence==1,"cached pose replanned");
  real=sample(11,{.05,.05,pi+.02},.1);estimate={real.pose,11,11};mission.step(11,real,{},true,false,&estimate);
  require(reports.size()==2 && sources.back()=="localization_update_replan","fresh localization did not replan");
  auto updated=goal;updated[1]=.08;
  real=sample(12,{.1,.05,pi+.02},.1);estimate={real.pose,12,12};
  mission.step(12,real,event(12,goal,99),true,false,&estimate);
  for(int i=0;i<20;++i) {double now=12.03+i*.03;estimate.time=now;mission.step(now,real,event(now,updated,100+i),true,false,&estimate);}
  require(mission.target && std::abs(mission.target->target.goal[1]-.08)<1e-8,"confirmed target update not accepted");
  require(sources.back()=="target_update_replan","confirmed target did not replan with cached real pose");
  near(reports.back().completion_pose[1],.08);
  real=sample(13,{.15,.05,pi+.02},.1);estimate={real.pose,13,13};mission.step(13,real,{},true,false,&estimate);
  near(reports.back().goal[1],.08);near(reports.back().completion_pose[1],.08);
  for(const auto &d:reports) {require(d.fixed_terminal_straight && d.feasible,"mission did not use fixed terminal path");near(d.selected_completion_remaining,1.563);}
  const auto count=reports.size();mission.freeze(13,real);
  real=sample(14,{.2,.05,pi+.02},.1);estimate={real.pose,14,14};mission.step(14,real,event(14,goal,200),true,false,&estimate);
  require(reports.size()==count && mission.frozen,"frozen path was replanned");near(mission.target->target.goal[1],.08);
  auto changed=config;changed.lidar.reset(YAML::Clone(config.lidar));changed.lidar["pickup"]["insertion_depth_m"]=.7;
  std::vector<PathDiagnostic> changed_reports;
  Mission deeper(changed,[&](const PathDiagnostic &d,const std::string &,unsigned){changed_reports.push_back(d);});
  real=sample(20,departure,.1);estimate={real.pose,20,20};
  for(int i=0;i<20;++i) {double now=20+i*.03;estimate.time=now;deeper.step(now,real,event(now,goal,i+1),true,false,&estimate);}
  require(!changed_reports.empty(),"changed geometry not planned");near(changed_reports.back().selected_completion_remaining,1.7);
  Mission short_path(config);const Pose short_goal{1.8,0,pi};real=sample(30,{0,0,pi},.1);estimate={real.pose,30,30};
  bool failed=false;
  try {for(int i=0;i<20;++i){double now=30+i*.03;short_path.step(now,real,event(now,short_goal,i+1),true,false,&estimate);}}
  catch(const std::runtime_error &e){failed=std::string(e.what())=="no curvature-feasible pickup path";}
  require(failed,"short Mission path did not preserve planning error");
  // Starting inside the straight must still obey fork and alignment guards.
  std::vector<PathDiagnostic> inside_reports;
  Mission inside(config,[&](const PathDiagnostic &d,const std::string &,unsigned){inside_reports.push_back(d);});
  const Pose inside_goal{1.1,.3,pi};real=sample(40,{0,0,pi},.1);estimate={real.pose,40,40};
  for(int i=0;i<20;++i){double now=40+i*.03;inside.step(now,real,event(now,inside_goal,i+1),true,false,&estimate);}
  require(!inside_reports.empty() && inside_reports.back().feasible,"inside-terminal Mission rejected");
  near(inside_reports.back().selected_completion_remaining,1.563);near(inside_reports.back().curve_length,0);
  inside.freeze(40.6,real);
  auto holding=inside.step(40.6,real,{},true,false,&estimate);
  require(inside.phase=="WAIT_FORK" && holding.speed==0,"inside-terminal fork guard bypassed");
  bool alignment_failed=false;
  try {
    for(int i=0;i<6;++i){double now=41+i;real=sample(now,{0,0,pi},config.mission["target_height_m"].as<double>());estimate={real.pose,now,now};inside.step(now,real,{},true,false,&estimate);}
  }catch(const std::runtime_error &e){alignment_failed=std::string(e.what())=="entry alignment blocked";}
  require(alignment_failed,"inside-terminal alignment guard bypassed");
}
void simulate(const Config &config,double yaw,double lateral,double heading,double lowering_delay) {
  const Pose goal{6.063,0,yaw};Pose pose=at(goal,6.063,lateral,heading);
  unsigned plans=0;
  Mission mission(config,[&](const PathDiagnostic &d,const std::string &,unsigned){require(d.feasible && d.fixed_terminal_straight,"simulation planned invalid path");near(d.selected_completion_remaining,1.563);++plans;});
  auto real=sample(100,pose,.1);MissionCommand command;double frozen_at=0;
  unsigned frozen_plans=0;bool saw_curve=false,saw_terminal=false;
  const double wheelbase=config.mission["prealignment"]["planning_wheelbase_m"].as<double>();
  for(int i=0;i<1800;++i) {
    const double now=100+i*.1;
    if(i%10==0) {
      const double height=frozen_at && now-frozen_at>=lowering_delay?config.mission["target_height_m"].as<double>():.1;
      real=sample(now,pose,height);real.linear=-command.speed;real.angular=-command.speed*std::tan(command.steering)/wheelbase;real.movement=command.speed>1e-5;
    }
    PoseEstimate estimate{pose,real.pose_received,now};
    command=mission.step(now,real,event(now,goal,i+1),true,false,&estimate);
    if(command.freeze){mission.freeze(now,real);frozen_at=now;frozen_plans=plans;}
    if(mission.frozen)require(plans==frozen_plans,"simulation changed frozen path");
    require(std::isfinite(command.speed) && std::isfinite(command.steering),"nonfinite simulation command");
    require(command.speed>=0 && command.speed<=config.mission["pose_prediction"]["max_center_speed_mps"].as<double>()+1e-9,"simulation exceeded center speed limit");
    const auto e=goal_errors(pose,goal);
    if(e.longitudinal>1.563 && std::abs(command.steering)>1e-4)saw_curve=true;
    if(e.longitudinal<1.4 && command.speed>0)saw_terminal=true;
    if(command.done) {
      require(saw_curve && saw_terminal && frozen_at>0,"simulation missed curve/straight/lowering phases");
      require(std::abs(e.longitudinal)<=config.mission["goal_tolerance"]["longitudinal_m"].as<double>() &&
        std::abs(e.lateral)<=config.mission["goal_tolerance"]["lateral_m"].as<double>(),"simulation missed goal");
      std::cout<<"offline curve/straight pickup complete yaw="<<yaw<<" lateral="<<lateral<<" lowering_delay="<<lowering_delay<<" elapsed="<<now-100<<'\n';return;
    }
    const double angular=-command.speed*std::tan(command.steering)/wheelbase;
    const double mid=pose[2]+angular*.05;
    pose[0]-=command.speed*std::cos(mid)*.1;pose[1]-=command.speed*std::sin(mid)*.1;pose[2]=wrap(pose[2]+angular*.1);
  }
  throw std::runtime_error("offline pickup simulation deadline");
}
}
int main(int argc,char **argv) {
  try {
    require(argc==2,"config path required");auto config=Config::load(argv[1]);config.mission["pickup_contact"]["enabled"]=0;
    config.mission["prealignment"]["algorithm"]="cubic"; // Immutable v2 comparison.
    config.mission["pose_prediction"]["enabled"]=1;
    config.mission["prealignment"]["planning_max_steering_rad"]=.6;config.mission["servo"]["max_steering_rad"]=.6;
    geometry(config);lifecycle(config);
    simulate(config,pi,.25,.05,3.);simulate(config,-.7,-.25,-.05,15.);
    std::cout<<"fixed terminal geometry, curvature, replanning, correction and Mission checks passed\n";
  }catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}
  return 0;
}
