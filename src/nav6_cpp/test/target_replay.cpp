#include "nav6_cpp/perception.hpp"
#include <cmath>
#include <fstream>
#include <iostream>
#include <stdexcept>
using namespace nav6_cpp;
int main(int argc,char **argv) {try {
  if(argc!=3)throw std::runtime_error("usage: nav6_target_replay CONFIG EVENTS_JSONL");
  auto config=Config::load(argv[1]);TargetTracker tracker(config.mission);std::ifstream input(argv[2]);
  if(!input)throw std::runtime_error("cannot read field events");
  std::string line;unsigned frames=0,accepted=0,rejected=0,plans=0;double max_position=0,max_heading=0,max_body_angle=0;
  Pose recorded_final{};bool frozen=false;
  std::vector<Pose> recorded_goals,adopted_goals;
  while(std::getline(input,line)) {
    auto e=YAML::Load(line);const auto name=e["event"].as<std::string>();auto data=e["data"];
    if(name=="frozen_target") {for(int i=0;i<3;++i)recorded_final[i]=data["goal"][i].as<double>();frozen=true;break;}
    if(name=="pickup_path_diagnostic") {
      ++plans;Pose goal{};for(int i=0;i<3;++i)goal[i]=data["diagnostic"]["goal_pose"][i].as<double>();recorded_goals.push_back(goal);
    }
    if(name!="pickup_feedback" || !data["perception"]["target"] || data["perception"]["target"].IsNull())continue;
    auto target=data["perception"]["target"];TargetEvent observation;
    for(int i=0;i<3;++i)observation.target.goal[i]=target["pose_head_map"][i].as<double>();
    observation.sequence=target["sequence"].as<std::int64_t>();observation.map_name=target["map"].as<std::string>();
    // Old records omit scan steady timestamps. This replays target association at
    // logged control times; it does not claim raw-scan or sensor-age parity.
    const double now=e["monotonic"].as<double>();observation.measured=observation.received=now;
    const double alpha=wrap(observation.target.goal[2]-data["sample"]["pose_head_map"][2].as<double>());
    observation.target.normal_body={std::cos(alpha),std::sin(alpha)};max_body_angle=std::max(max_body_angle,std::abs(alpha)*180/3.14159265358979323846);
    ++frames;if(auto adopted=tracker.update(observation,now)) {++accepted;adopted_goals.push_back(adopted->target.goal);}
    if(tracker.reason=="rejected_anchor_target_jump" || tracker.reason=="rejected_large_target_jump" || tracker.reason=="initial_fork_angle")++rejected;
    if(tracker.context().anchor) {const auto goal=tracker.context().anchor->target.goal;
      max_position=std::max(max_position,std::hypot(observation.target.goal[0]-goal[0],observation.target.goal[1]-goal[1]));
      max_heading=std::max(max_heading,std::abs(wrap(observation.target.goal[2]-goal[2]))*180/3.14159265358979323846);}
  }
  if(!frozen || !tracker.locked || !frames)throw std::runtime_error("incomplete field replay");
  const auto final=tracker.locked->target.goal;const double error=std::hypot(final[0]-recorded_final[0],final[1]-recorded_final[1]);
  if(rejected || error>2e-6 || accepted!=plans)throw std::runtime_error("field target replay changed normal acceptance");
  double max_adopted_error=0;
  for(std::size_t i=0;i<recorded_goals.size();++i) {
    const double delta=std::hypot(recorded_goals[i][0]-adopted_goals[i][0],recorded_goals[i][1]-adopted_goals[i][1]);
    max_adopted_error=std::max(max_adopted_error,delta);
    if(delta>2e-6 || std::abs(wrap(recorded_goals[i][2]-adopted_goals[i][2]))>2e-6)throw std::runtime_error("intermediate accepted goal changed");
  }
  std::cout<<"{\"success\":true,\"replay_level\":\"recorded_map_targets\",\"raw_scan_replay\":false,\"sensor_age_parity\":false,\"frames\":"<<frames
    <<",\"accepted_targets\":"<<accepted<<",\"recorded_path_versions\":"<<plans<<",\"rejected\":"<<rejected
    <<",\"final_goal_error_m\":"<<error<<",\"max_adopted_goal_error_m\":"<<max_adopted_error<<",\"max_anchor_position_m\":"<<max_position
    <<",\"max_anchor_heading_deg\":"<<max_heading<<",\"max_body_angle_deg\":"<<max_body_angle<<"}\n";
}catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}return 0;}
