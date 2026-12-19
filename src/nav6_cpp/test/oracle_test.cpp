#include "nav6_cpp/mission.hpp"
#include <iostream>
#include <cmath>
#include <stdexcept>
using namespace nav6_cpp;
namespace {
constexpr double pi=3.14159265358979323846;
void near(double a,double b,const std::string &label,double tolerance=1e-8) {
  if(!std::isfinite(a) || !std::isfinite(b) || std::abs(a-b)>tolerance)
    throw std::runtime_error(label+": C++="+std::to_string(a)+" Python="+std::to_string(b));
}
Pose pose(const YAML::Node &n) { return {n[0].as<double>(),n[1].as<double>(),n[2].as<double>()}; }
}
int main(int argc,char **argv) {
 try {
  if(argc!=3) return 2;
  auto config=Config::load(argv[1]);
  config.mission=YAML::Clone(config.mission);
  config.mission["prealignment"]["planning_wheelbase_m"]=1.0;
  config.mission["pose_prediction"]["enabled"]=0; // Original Python oracle model, deliberately unchanged.
  config.mission["prealignment"]["planning_max_steering_rad"]=.6;
  config.mission["servo"]["max_steering_rad"]=.6;
  config.mission["pose_prediction"]["max_center_speed_mps"]=1.; // Historical speed oracle had no 0.2 cap.
  const auto data=YAML::LoadFile(argv[2]);
  for(const auto &test:data["geometry"]) {
    const auto n=test["scan"],expected=test["expected"];
    Scan scan; scan.angle_min=n["angle_min"].as<double>(); scan.angle_increment=n["angle_increment"].as<double>();
    scan.range_min=n["range_min"].as<double>(); scan.range_max=n["range_max"].as<double>();
    for(const auto &r:n["ranges"]) scan.ranges.push_back(r.IsNull()?INFINITY:r.as<float>());
    const auto lidar=test["lidar"]?test["lidar"]:config.lidar;
    const auto result=detect_beam(scan,lidar); const auto name=test["name"].as<std::string>();
    if(bool(result.beam)!=!expected.IsNull()) throw std::runtime_error(name+": detection acceptance differs: "+result.reason);
    if(!result.beam) continue;
    const auto &b=*result.beam; const auto goal=solve_pickup(b,pose(test["pose"]),lidar).goal;
    for(int i=0;i<2;++i) { near(b.center[i],expected["center"][i].as<double>(),name+" center"); near(b.normal[i],expected["normal"][i].as<double>(),name+" normal"); }
    near(b.length,expected["length"].as<double>(),name+" length"); near(b.rmse,expected["rmse"].as<double>(),name+" rmse");
    near(b.coverage,expected["coverage"].as<double>(),name+" coverage");
    for(int i=0;i<3;++i) near(goal[i],expected["goal"][i].as<double>(),name+" goal");
  }
  for(const auto &t:data["speeds"]) {
    const auto base=plan_speed(config.mission,t["remaining"].as<double>(),t["boost"].as<bool>());
    const auto a=plan_adaptive_speed(config.mission,t["remaining"].as<double>(),t["quality"].as<double>(),t["boost"].as<bool>());
    near(base.cap,t["base_cap"].as<double>(),"base speed"); near(a.cap,t["cap"].as<double>(),"adaptive speed"); near(a.scheduled,t["scheduled"].as<double>(),"scheduled speed");
    near(base.index,t["stage"].as<double>(),"speed stage");
  }
  for(const auto &t:data["paths"]) {
    PrealignmentPath path(config.mission["prealignment"]); path.configure(pose(t["pose"]),pose(t["goal"]),t["entry"].as<double>()+.1,t["entry"].as<double>());
    near(path.prepoint,t["prepoint"].as<double>(),"path prepoint"); near(path.maximum_curvature,t["curvature"].as<double>(),"path curvature");
    if(path.feasible!=t["feasible"].as<bool>()) throw std::runtime_error("path feasibility differs");
    near(path.diagnostic.errors.longitudinal,goal_errors(pose(t["pose"]),pose(t["goal"])).longitudinal,"path diagnostic longitudinal");
    near(path.diagnostic.curvature_limit,path.curvature_limit,"path diagnostic curvature limit");
    if(path.diagnostic.curvature_samples<31 || path.diagnostic.search_step<=0 || !path.diagnostic.has_candidate)
      throw std::runtime_error("path diagnostic search summary missing");
    if(!path.feasible && (path.diagnostic.best_candidate.feasible || path.diagnostic.best_candidate.score<=1))
      throw std::runtime_error("infeasible path closest candidate diagnostic invalid");
  }
  auto strict=YAML::Clone(config.mission["prealignment"]); strict["planned_entry_lateral_m"]=1e-9; strict["planned_entry_heading_deg"]=1e-9;
  PrealignmentPath impossible(strict); impossible.configure({0,0,pi-.5},{3,.2,pi},.6,.5);
  if(impossible.feasible || !impossible.diagnostic.has_candidate || impossible.diagnostic.best_candidate.score<=1)
    throw std::runtime_error("infeasible candidate ranking missing or inconsistent");
  const auto closest=impossible.diagnostic.best_candidate;
  impossible.configure({0,0,pi-.5},{3,.2,pi},.6,.5);
  near(impossible.diagnostic.best_candidate.point,closest.point,"closest candidate determinism");
  near(impossible.diagnostic.best_candidate.score,closest.score,"closest score determinism");
  // Original oracle predates the wheel-cosine cap: isolate its controller numerics.
  config.mission["hardware"]["max_speed_mps"]=1e6;
  SteeringController controller(config.mission);
  const auto first=data["paths"][0]; controller.path.configure(pose(first["pose"]),pose(first["goal"]),first["entry"].as<double>()+.1,first["entry"].as<double>());
  for(const auto &t:data["controls"]) {
    const auto a=controller.update(pose(t["pose"]),pose(t["goal"]),.1,t["boost"].as<bool>());
    near(a.speed,t["speed"].as<double>(),"controller speed"); near(a.steering,t["steering"].as<double>(),"controller steering"); near(a.speed_cap,t["cap"].as<double>(),"controller cap");
  }
  // Immutable Python Mission traces describe the former adaptive path.
  // The fixed-terminal Mission is covered by nav6_terminal_path_test and
  // loopback integrations. Do not rewrite oracle.json to match new behavior.
  std::cout<<"Python/C++ geometry, speed, legacy path and steering agree\n"; return 0;
 } catch(const std::exception &e) { std::cerr<<e.what()<<'\n'; return 1; }
}
