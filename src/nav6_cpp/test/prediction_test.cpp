#include "nav6_cpp/mission.hpp"
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
using namespace nav6_cpp;
namespace {
constexpr double pi=3.14159265358979323846;
void require(bool b,const char *s){if(!b)throw std::runtime_error(s);}
void near(double a,double b,double e=1e-7){if(!std::isfinite(a)||std::abs(a-b)>e)throw std::runtime_error("numeric mismatch: "+std::to_string(a)+" != "+std::to_string(b));}
template<class F> void fails(F f){bool caught=false;try{f();}catch(const std::exception &){caught=true;}require(caught,"invalid prediction unexpectedly accepted");}
VehicleSample sample(double t,Pose pose={0,0,0}) {
  VehicleSample s;s.pose=pose;s.map_name="test";s.height=.1;
  s.requested=s.status_requested=s.pose_requested=s.height_requested=t;
  s.received=s.status_received=s.pose_received=s.height_received=t;
  return s;
}
void commands(PosePredictor &p,double begin,double end,double u,double d,double rate=2.) {
  for(double t=begin;t<end-1e-8;t+=.1)p.sent(t,u,d,rate);
}
}
int main(int argc,char **argv){try{
  require(argc==3,"config and oracle required");auto config=Config::load(argv[1]);config.mission["pickup_contact"]["enabled"]=0;
  config.mission["pose_prediction"]["enabled"]=1;config.mission["perception"]["max_pose_gap_s"]=1.5;
  near(config.mission["prealignment"]["planning_wheelbase_m"].as<double>(),.9);
  for(double u:{-.2,.2})for(double d:{-.4,0.,.4}) {
    PosePredictor p(config);p.reset(sample(10,{1,2,3.13}),d);commands(p,10,11,u,d);
    const auto e=p.at(11);const double v=u*std::cos(d),w=u*std::sin(d)/.9;
    near(e.pose[2],wrap(3.13+w));
    near(e.pose[0],1+(std::abs(w)<1e-9?v*std::cos(3.13):v/w*(std::sin(3.13+w)-std::sin(3.13))));
    near(e.pose[1],2+(std::abs(w)<1e-9?v*std::sin(3.13):v/w*(std::cos(3.13)-std::cos(3.13+w))));
    near(std::hypot(v,w*.9),std::abs(u));
  }
  PosePredictor p(config);p.reset(sample(10),0);commands(p,10,10.5,-.1,0);commands(p,10.5,11,-.2,0);
  near(p.at(11).pose[0],-.15);
  p.sent(11,0,0,1);near(p.at(11.4).pose[0],-.15);
  auto actual=sample(11,{-.13,0,0});actual.pose_requested=10.9;actual.pose_received=11.1;
  require(p.observe(actual),"new real pose not accepted");near(p.at(11.2).pose[0],-.13);
  near(p.at(11.2).correction_m,.02);require(!p.observe(actual),"cached pose treated as new");
  near(p.at(10.5).pose[0],-.065);require(p.at(10.5).source=="real_pose_interpolation","real bracket not preferred");
  fails([&]{p.at(12.51);});auto older=sample(10.5);fails([&]{p.observe(older);});
  auto changed=actual;changed.pose[0]+=.01;fails([&]{p.observe(changed);});
  PosePredictor delayed(config);delayed.reset(sample(10),0);commands(delayed,10,11.3,-.2,0);
  auto truth=sample(11,{-.19,0,0});truth.pose_requested=10.9;truth.pose_received=11.1;
  delayed.observe(truth);near(delayed.at(11.3).pose[0],-.25);near(truth.pose[0],-.19);
  PosePredictor turn(config);turn.reset(sample(10),0);commands(turn,10,11,-.2,.5,.5);
  Pose expected{};const double dt=.00001;
  for(int i=0;i<100000;++i){double a=std::min(.5,i*dt*.5),v=-.2*std::cos(a),w=-.2*std::sin(a)/.9;expected[0]+=v*std::cos(expected[2])*dt;expected[1]+=v*std::sin(expected[2])*dt;expected[2]+=w*dt;}
  const auto ramp=turn.at(11);for(int i=0;i<3;++i)near(ramp.pose[i],expected[i],2e-6);
  PosePredictor ttl(config);ttl.reset(sample(10),0);ttl.sent(10,-.1,0,1);fails([&]{ttl.at(10.36);});
  PosePredictor stopped(config);stopped.reset(sample(10),.2);
  for(int second=11;second<=14;++second) {
    commands(stopped,second-1,second,0,.2);
    require(stopped.observe(sample(second)),"stop wait lost an independent real pose");
    require(!stopped.observe(sample(second)),"stop wait counted cached feedback twice");
  }
  near(stopped.at(14.1).base_time,14);
  PosePredictor gap(config);gap.reset(sample(10),0);
  bool prediction_gap=false;
  try {gap.observe(sample(12));}
  catch(const TransportError &) {throw std::runtime_error("prediction gap misclassified as network fault");}
  catch(const PredictionError &) {prediction_gap=true;}
  require(prediction_gap,"prediction gap not classified");
  PosePredictor error(config);error.reset(sample(10),0);commands(error,10,11,-.1,0);fails([&]{error.observe(sample(11,{.3,0,0}));});fails([&]{error.at(11);});
  PosePredictor angle(config);angle.reset(sample(10),0);commands(angle,10,11,0,0);fails([&]{angle.observe(sample(11,{0,0,.2}));});
  PosePredictor map(config);map.reset(sample(10),0);auto other=sample(11);other.map_name="changed";fails([&]{map.observe(other);});
  PosePredictor missing(config);fails([&]{missing.at(10);});fails([&]{missing.sent(10,.1,0,1);});
  PosePredictor nan(config);auto n=sample(10);n.pose[0]=std::numeric_limits<double>::quiet_NaN();fails([&]{nan.reset(n,0);});
  HeightStability heights(.09,.11,.3,.002,3);for(int i=0;i<20;++i)heights.update(10,.1);require(!heights.stable(),"duplicate height satisfied stability");heights.update(11,.1);require(heights.update(12,.1),"distinct heights not accepted");
  auto waiting=config;waiting.mission=YAML::Clone(config.mission);waiting.mission["initial_wait_s"]=.5;Mission wait(waiting);
  auto s=sample(10);PoseEstimate stationary{s.pose,10,10};wait.step(10,s,{},false,false,&stationary);
  fails([&]{wait.step(10.6,s,{},false,false,&stationary);});
  config.mission["prealignment"]["algorithm"]="cubic"; // Legacy replanning diagnostics.
  Mission mission(config);TargetEvent e;e.target.goal={3,0,pi};e.map_name="test";
  for(int i=0;i<20;++i){const double t=10+i*.03;auto raw=sample(10,{0,0,pi});e.sequence=i+1;e.measured=e.received=t;e.pose_revision=10;PoseEstimate pos{raw.pose,10,t};mission.step(t,raw,e,true,false,&pos);}
  require(mission.target.has_value(),"stable target not locked");require(mission.replan_sequence==1,"duplicate pose replanned");
  auto raw=sample(11,{.05,0,pi});PoseEstimate pos{raw.pose,11,11};mission.step(11,raw,{},true,false,&pos);require(mission.replan_sequence==2,"new real pose not replanned");
  mission.freeze(11,raw);raw=sample(12,{.1,0,pi});pos={raw.pose,12,12};mission.step(12,raw,{},true,false,&pos);require(mission.replan_sequence==2,"frozen path was replanned");
  // Entry is now straight. Force a physical curvature failure instead of
  // relying on the former curve's residual entry-heading error.
  auto replanning=config;replanning.mission=YAML::Clone(config.mission);replanning.mission["prealignment"]["curvature_utilization"]=.01;
  std::vector<std::pair<std::string,unsigned>> diagnostics;std::vector<PathDiagnostic> path_reports;
  Mission observed(replanning,[&](const PathDiagnostic &d,const std::string &source,unsigned attempt) {
    require(std::isfinite(d.departure[0]) && d.curvature_limit>0,"path diagnostic data invalid");diagnostics.emplace_back(source,attempt);path_reports.push_back(d);
  });
  TargetEvent observed_target;observed_target.target.goal={3,0,pi};observed_target.map_name="test";
  for(int i=0;i<20;++i) { const double t=10+i*.03;auto fixed=sample(10,{0,0,pi});observed_target.sequence=i+1;observed_target.measured=observed_target.received=t;PoseEstimate fixed_estimate{fixed.pose,10,t};observed.step(t,fixed,observed_target,true,false,&fixed_estimate); }
  require(!diagnostics.empty() && diagnostics.front().first=="initial_localization" && diagnostics.front().second==1,"initial path attempt source/sequence missing");
  auto changed_pose=sample(11,{0,.3,pi+.2});PoseEstimate changed_estimate{changed_pose.pose,11,11};
  std::string replan_error;try { observed.step(11,changed_pose,{},true,false,&changed_estimate); }
  catch(const std::exception &e) { replan_error=e.what(); }
  require(replan_error=="no curvature-feasible pickup path",("replanning failure did not preserve the path error: "+replan_error+" reports="+std::to_string(path_reports.size())+(path_reports.empty()?"":" feasible="+std::to_string(path_reports.back().feasible)+" score="+std::to_string(path_reports.back().best_candidate.score))).c_str());
  require(diagnostics.size()>=2 && diagnostics.back().first=="localization_update_replan" && diagnostics.back().second==2,"failed replan source/sequence missing");
  const auto data=YAML::LoadFile(argv[2]);Scan scan;
  for(const auto &t:data["geometry"])if(t["name"].as<std::string>()=="front_0_noise_0_corner_False"){
    auto v=t["scan"];scan.angle_min=v["angle_min"].as<double>();scan.angle_increment=v["angle_increment"].as<double>();scan.range_min=v["range_min"].as<double>();scan.range_max=v["range_max"].as<double>();for(const auto &r:v["ranges"])scan.ranges.push_back(r.IsNull()?INFINITY:r.as<float>());
  }
  auto shared=std::make_shared<PosePredictor>(config);shared->reset(sample(10),0);Perception perception(config);perception.predictor(shared);perception.begin_round(10);perception.pose(sample(10));
  scan.stamp_ns=10300000000LL;perception.scan(scan,scan.stamp_ns,10.3);auto event=perception.evaluate(10.3);require(bool(event),"fresh scan waited for next 1 Hz pose");require(event->pose_source=="command_prediction","incorrect pairing source");require(!perception.evaluate(10.81),"expired scan reused");
  shared->observe(sample(11));perception.pose(sample(11));require(!perception.latest(),"old predicted candidate survived real correction");
  SteeringController controller(config.mission);for(int i=0;i<100;++i){auto c=controller.update({0,0,pi},{5,0,pi},.1,true);require(c.speed<=config.mission["pose_prediction"]["max_center_speed_mps"].as<double>()+1e-9,"center speed exceeded cap");}
  std::cout<<"prediction kinematics, midpoint replay, faults, 1 Hz pairing, replanning and independent observations passed\n";
}catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}return 0;}
