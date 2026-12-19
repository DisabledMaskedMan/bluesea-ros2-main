#include "nav6_cpp/mission.hpp"
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <unistd.h>
using namespace nav6_cpp;
namespace {
constexpr double pi=3.14159265358979323846;
void check(bool ok,const char *message) {if(!ok)throw std::runtime_error(message);}
void near(double a,double b,double tolerance=1e-8) {check(std::isfinite(a) && std::abs(a-b)<=tolerance,"numeric mismatch");}
TargetEvent event(double now,long sequence,Pose goal={6,0,pi},double body_angle=0) {
  TargetEvent e;e.target.goal=goal;e.target.normal_body={std::cos(body_angle),std::sin(body_angle)};
  e.map_name="guard-test";e.sequence=sequence;e.measured=e.received=now;return e;
}
void seed(TargetTracker &tracker,double now=100,Pose goal={6,0,pi}) {
  for(int i=0;i<3;++i)tracker.update(event(now+i*.1,i+1,goal),now+i*.1);
  check(bool(tracker.locked),"initial lock failed");
}
void tracker_checks(const Config &c) {
  for(double shift:{.2,.3,.5,.6})for(double angle:{3.,8.,10.}) {
    TargetTracker tracker(c.mission);seed(tracker);
    const Pose goal{6,shift,wrap(pi+angle*pi/180)};
    for(int i=0;i<3;++i) {auto accepted=tracker.update(event(100.3+i*.1,4+i,goal),100.3+i*.1);check(bool(accepted)==(i==2),"update did not require three frames");}
    near(tracker.locked->target.goal[1],shift);near(wrap(tracker.locked->target.goal[2]-goal[2]),0);
    near(tracker.context().anchor->target.goal[1],0);
  }
  for(const Pose goal: {Pose{6,.600001,pi},Pose{6,.98,pi},Pose{6,0,wrap(pi+10.0001*pi/180)}}) {
    TargetTracker tracker(c.mission);seed(tracker);const double supported=tracker.supported_at;
    for(int i=0;i<20;++i)check(!tracker.update(event(100.3+i*.1,4+i,goal),100.3+i*.1),"large jump accepted");
    near(tracker.locked->target.goal[1],0);near(tracker.supported_at,supported);
  }
  TargetTracker gradual(c.mission);seed(gradual);long sequence=3;
  for(int step=1;step<=8;++step) for(int i=0;i<3;++i) {double now=100.3+(sequence-3)*.1;gradual.update(event(now,++sequence,{6,.12*step,pi}),now);}
  near(gradual.locked->target.goal[1],.6);near(gradual.context().anchor->target.goal[1],0);
  check(gradual.reason=="rejected_anchor_target_jump","cumulative drift not rejected");
  TargetTracker opposite(c.mission);seed(opposite);
  for(int i=0;i<3;++i)opposite.update(event(100.3+i*.1,4+i,{6,.5,pi}),100.3+i*.1);
  check(!opposite.update(event(100.6,7,{6,-.5,pi}),100.6) && opposite.reason=="rejected_large_target_jump","current adopted guard missing");
  const auto supported=opposite.supported_at;auto repeated=event(100.6,7,{6,.5,pi});
  opposite.clear_candidates();opposite.update(repeated,100.6);near(opposite.supported_at,supported);
  auto revised=event(100.7,8,{6,.5,pi});revised.pose_revision=101;opposite.update(revised,100.7);
  near(opposite.context().anchor->target.goal[1],0);
  for(int i=0;i<5;++i){auto duplicate=revised;duplicate.measured=duplicate.received=100.8+i*.01;opposite.update(duplicate,duplicate.measured);}
  near(opposite.supported_at,100.7);
  auto wrong_map=event(100.8,9,{6,.5,pi});wrong_map.map_name="another-map";opposite.update(wrong_map,100.8);near(opposite.supported_at,100.7);
  TargetTracker turning(c.mission);seed(turning);turning.update(event(100.3,4,{6,0,pi},36.4*pi/180),100.3);near(turning.supported_at,100.3);
  for(double sign:{-1.,1.}) {
    TargetTracker boundary(c.mission);for(int i=0;i<3;++i)boundary.update(event(100+i*.1,i+1,{6,0,pi},sign*20*pi/180),100+i*.1);check(bool(boundary.locked),"20 degree boundary refused");
    TargetTracker invalid(c.mission);for(int i=0;i<3;++i)invalid.update(event(100+i*.1,i+1,{6,0,pi},sign*20.001*pi/180),100+i*.1);check(!invalid.locked,"initial angle gate missing");
  }
  TargetTracker reset(c.mission);check(!reset.context().anchor,"new mission inherited anchor");
  // An initial mean averages independent observations; deadband holds the adopted target.
  TargetTracker mean(c.mission);for(int i=0;i<3;++i)mean.update(event(100+i*.1,i+1,{6,(i-1)*.15,pi}),100+i*.1);near(mean.context().anchor->target.goal[1],0);
  mean.update(event(100.3,4,{6,.04,pi+.02}),100.3);near(mean.locked->target.goal[1],0);near(mean.supported_at,100.3);
  // Turning off smoothing cannot turn off the immutable mission reference.
  auto legacy=YAML::Clone(c.mission);legacy["target_lock"]["enabled"]=0;TargetTracker no_smoothing(legacy);seed(no_smoothing);
  for(int step=1;step<=8;++step)for(int i=0;i<3;++i){long n=4+(step-1)*3+i;no_smoothing.update(event(100+n*.1,n,{6,.12*step,pi}),100+n*.1);}
  check(no_smoothing.locked->target.goal[1]<=.6+1e-10,"legacy smoothing bypassed anchor");
  const auto diagnostic=YAML::Load(gradual.json(104));check(diagnostic["anchor"] && diagnostic["candidate"] && diagnostic["anchor_delta"] && diagnostic["support_age_s"],"association diagnostics incomplete");
}
using Edge=std::array<Point,2>;
Edge face(double x,double y,double angle,double length=.954) {
  const double a=angle*pi/180,dx=-std::sin(a)*length/2,dy=std::cos(a)*length/2;
  return {Point{x-dx,y-dy,0},Point{x+dx,y+dy,0}};
}
Scan rays(const YAML::Node &lidar,const std::vector<Edge> &edges) {
  Scan scan;scan.angle_min=-pi;scan.angle_increment=2*pi/12000;scan.range_min=.01;scan.range_max=30;
  std::vector<Edge> local;for(const auto &edge:edges)local.push_back({transform_body_to_lu(edge[0],lidar["extrinsics"]),transform_body_to_lu(edge[1],lidar["extrinsics"])});
  for(int i=0;i<12000;++i) {
    double a=scan.angle_min+i*scan.angle_increment,dx=std::cos(a),dy=std::sin(a)*(lidar["beam"]["upside_down"].as<bool>()?-1:1),distance=INFINITY;
    for(const auto &e:local) {double ex=e[1].x-e[0].x,ey=e[1].y-e[0].y,det=dx*ey-dy*ex;if(std::abs(det)<1e-12)continue;
      double r=(e[0].x*ey-e[0].y*ex)/det,f=(e[0].x*dy-e[0].y*dx)/det;if(r>0 && f>=0 && f<=1)distance=std::min(distance,r);}
    scan.ranges.push_back(distance);
  }return scan;
}
VehicleSample sample(double time,Pose pose={0,0,pi}) {
  VehicleSample s;s.pose=pose;s.height=.1;s.map_name="guard-test";
  s.requested=s.received=s.status_requested=s.status_received=s.pose_requested=s.pose_received=s.height_requested=s.height_received=time;return s;
}
std::optional<TargetEvent> evaluate(Perception &p,Scan scan,double time,const TargetSelectionContext &context={},Pose pose={0,0,pi}) {
  p.pose(sample(time-.025,pose));p.pose(sample(time+.025,pose));scan.stamp_ns=std::llround(time*1e9);p.scan(scan,scan.stamp_ns,time);return p.evaluate(time+.025,context);
}
void geometry_checks(const Config &c) {
  const auto pose=Pose{0,0,pi};auto old=rays(c.lidar,{face(4,-.49,0,.84)});
  auto fitted=detect_beam(old,c.lidar);check(bool(fitted.beam),"original face absent");
  TargetEvent anchor;anchor.target=solve_pickup(*fitted.beam,pose,c.lidar);anchor.map_name="guard-test";TargetSelectionContext context{anchor,anchor};
  auto combined=rays(c.lidar,{face(4,-.49,0,.84),face(4,.49,0)});
  auto unfiltered=detect_beam(combined,c.lidar);check(unfiltered.beam && solve_pickup(*unfiltered.beam,pose,c.lidar).center_body[1]>0,"scene did not prefer neighbor");
  Perception p(c);p.begin_round(99);auto selected=evaluate(p,combined,100,context);
  check(selected && selected->target.center_body[1]<0,"neighbor displaced original during score ranking");
  auto neighbor=evaluate(p,rays(c.lidar,{face(4,.49,0)}),100.1,context);
  check(!neighbor && p.rejected_target(100.125) && p.rejection_reason()=="rejected_anchor_target_jump","no-match fell back to neighbor");
  check(!p.evaluate(100.13,context) && p.rejected_target(100.13),"cached rejection lost its classification");
  check(!p.rejected_target(100.7),"stale rejected scan treated as healthy");
  check(evaluate(p,old,100.8,context).has_value(),"original face did not reacquire");
  Perception initial(c);initial.begin_round(99);
  check(!evaluate(initial,rays(c.lidar,{face(4,0,25)}),100),"25 degree initial face accepted");
  Perception ambiguous(c);ambiguous.begin_round(99);
  check(!evaluate(ambiguous,rays(c.lidar,{face(4,-.8,0),face(4,.8,0)}),100) && ambiguous.rejection_reason()=="ambiguous_beams","initial ambiguity force-selected");
  // First lock uses goal lateral position, independent of candidate fit score,
  // map orientation or left/right scan order. Neighbor separation includes .98m.
  for(double sign:{-1.,1.})for(double spacing:{.98,1.25}) {
    Perception choice(c);choice.begin_round(99);
    const auto scene=rays(c.lidar,{face(4,sign*.2,0,.84),face(4,-sign*(spacing-.2),0)});
    auto chosen=evaluate(choice,scene,100,{},Pose{12,-8,.7});
    check(chosen && sign*chosen->target.center_body[1]>0,"first lock did not choose centerline");
    const auto details=YAML::Load(choice.json())["selection_candidates"];unsigned count=0;
    for(const auto &d:details) {check(d["y_goal_body_m"] && d["centerline_rank"],"candidate lateral/rank missing");
        if(d["selected"].as<bool>()) {++count;check(d["selection_reason"].as<std::string>()=="nearest_centerline" && d["centerline_rank"].as<int>()==1,"wrong selection diagnostic");}}
    check(count==1,"candidate diagnostic winner missing");
    check(choice.evaluate(100.04).has_value(),"repeat scan lost candidate");
    TargetTracker tracker(c.mission);tracker.update(chosen,100.025);
    for(int i=0;i<4;++i)tracker.update(chosen,100.03+i*.001);
    check(!tracker.locked,"duplicate first selection established baseline");
    for(int i=1;i<=2;++i)tracker.update(evaluate(choice,scene,100+i*.1,{},Pose{12,-8,.7}),100.025+i*.1);
    check(bool(tracker.context().anchor),"three centerline frames failed to lock");
    const auto anchor=tracker.context().anchor->target.goal;
    auto wrong=evaluate(choice,rays(c.lidar,{face(4,-sign*(spacing-.2),0)}),100.4,tracker.context(),Pose{12,-8,.7});
    check(!wrong && choice.rejection_reason()=="rejected_anchor_target_jump","locked neighbor bypassed identity guard");
    check(tracker.context().anchor->target.goal==anchor,"neighbor moved reference");
  }
  // The legacy X-first strategy remains supported when explicitly selected.
  for(double sign:{-1.,1.}) {
    auto x_first=c;x_first.mission=YAML::Clone(c.mission);x_first.mission["target_lock"]["initial_selection"]="nearest_x_then_centerline";
    Perception nearer(x_first);nearer.begin_round(99);
    auto chosen=evaluate(nearer,rays(c.lidar,{face(4,sign*1.2,0),face(4.4,-sign*.1,0)}),100,{},Pose{12,-8,.7});
    check(chosen && sign*chosen->target.center_body[1]>1.,"centerline overrode nearer longitudinal cargo");
    const auto details=YAML::Load(nearer.json())["selection_candidates"];
    for(const auto &d:details)check(d["x_goal_body_m"] && d["selection_rank"],"X priority diagnostics missing");
    Perception same_row(x_first);same_row.begin_round(99);
    auto row=evaluate(same_row,rays(c.lidar,{face(4,sign*1.2,0),face(4.04,-sign*.1,0)}),100);
    check(row && sign*row->target.center_body[1]<0,"same X band did not compare centerline");
    Perception other_row(x_first);other_row.begin_round(99);
    auto outside=evaluate(other_row,rays(c.lidar,{face(4,sign*1.2,0),face(4.06,-sign*.1,0)}),100);
    check(outside && sign*outside->target.center_body[1]>1.,"farther X band bypassed primary distance");
  }
  Perception near_tie(c);near_tie.begin_round(99);
  check(!evaluate(near_tie,rays(c.lidar,{face(4,-.59,0),face(4,.61,0)}),100) && near_tie.rejection_reason()=="ambiguous_beams","noise-level tie force selected");
  // Insertion heading changes goal y: select the actual goal, not face center.
  Perception angled(c);angled.begin_round(99);
  auto a=evaluate(angled,rays(c.lidar,{face(4,-.56,-18),face(4,.62,-18)}),100);
  check(a && a->target.center_body[1]>0,"ranking ignored insertion offset/normal");
  auto y_only=c;y_only.mission=YAML::Clone(c.mission);y_only.mission["target_lock"]["initial_selection"]="centerline";
  Perception previous_strategy(y_only);previous_strategy.begin_round(99);
  auto closest_y=evaluate(previous_strategy,rays(c.lidar,{face(4,1.2,0),face(4.4,-.1,0)}),100);
  check(closest_y && closest_y->target.center_body[1]<0,"explicit centerline strategy changed");
  auto legacy=c;legacy.mission=YAML::Clone(c.mission);legacy.mission["target_lock"]["initial_selection"]="score";
  Perception score(legacy);score.begin_round(99);
  check(!evaluate(score,rays(c.lidar,{face(4,.2,0),face(4,-.9,0)}),100),"legacy score ambiguity policy changed");
  Perception reject_side(c);reject_side.begin_round(99);
  auto valid_front=evaluate(reject_side,rays(c.lidar,{face(4,.05,25),face(4,-1.1,0)}),100);
  check(valid_front && valid_front->target.center_body[1]<-.9,"closer initial angle-rejected face selected");
  auto front=face(4,0,0);Edge side{front[1],Point{front[1].x+1.33,front[1].y,0}};
  Perception corner(c);corner.begin_round(99);check(evaluate(corner,rays(c.lidar,{front,side}),100).has_value(),"corner lost valid front");
  check(!detect_beam(rays(c.lidar,{face(4,0,75)}),c.lidar).beam,"side face accepted");
  // Same physical rack, changing range and body heading, same map goal.
  const Pose map_goal{6.563,0,pi};TargetEvent fixed=event(100,1,map_goal);TargetSelectionContext fixed_context{fixed,fixed};
  Perception moving(c);moving.begin_round(99);
  for(int i=0;i<4;++i) {
    Pose vehicle{double(i)*.8,0,wrap(pi-i*.14)};const double a=vehicle[2]+pi,cs=std::cos(a),sn=std::sin(a);
    Edge world{Point{6,-.477,0},Point{6,.477,0}},body;
    for(int j=0;j<2;++j) {double dx=world[j].x-vehicle[0],dy=world[j].y-vehicle[1];body[j]={cs*dx+sn*dy,-sn*dx+cs*dy,0};}
    auto found=evaluate(moving,rays(c.lidar,{body}),100+i*.1,fixed_context,vehicle);
    check(found.has_value(),"vehicle turn/range change rejected fixed rack");
    near(found->target.goal[0],map_goal[0],.01);near(found->target.goal[1],0,.01);near(wrap(found->target.goal[2]-pi),0,.001);
  }
  // Scan at 101 must use the interpolated pose at 101, not the latest pose at 101.05.
  Perception interpolation(c);interpolation.begin_round(99);interpolation.pose(sample(100.95,{0,0,pi}));interpolation.pose(sample(101.05,{.1,0,pi}));
  auto scan=rays(c.lidar,{face(5.95,0,0)});scan.stamp_ns=101000000000LL;interpolation.scan(scan,scan.stamp_ns,101);
  auto target=interpolation.evaluate(101.05,fixed_context);check(bool(target),"scan-time pairing failed");near(target->target.goal[0],6.563,.01);
}
void mission_checks(const Config &c) {
  Mission mission(c);double time=100;long sequence=0;
  auto step=[&](bool bad) {auto s=sample(time);auto command=mission.step(time,s,bad?std::optional<TargetEvent>{}:event(time,++sequence),true,false,nullptr,bad?"rejected_anchor_target_jump":"");time+=.1;return command;};
  for(int i=0;i<4;++i)step(false);const auto goal=mission.target->target.goal;const auto version=mission.replan_sequence;
  for(int i=0;i<5;++i) {auto cmd=step(true);check(cmd.speed>0,"short rejected detection stopped immediately");}
  for(int i=0;i<8;++i)step(true);check(mission.phase=="WAIT_REACQUIRE","no stop after support expiry");
  near(step(true).speed,0);check(mission.target->target.goal==goal && mission.replan_sequence==version,"rejection changed target/path");
  step(false);check(mission.phase=="TRACK_CACHED","original target did not resume");
  mission.feedback_recovery();mission.resume_feedback();check(mission.target_context().anchor->target.goal==goal,"feedback recovery reset reference");
  bool timeout=false;for(int i=0;i<100 && !timeout;++i)try{step(true);}catch(const std::runtime_error &e){timeout=std::string(e.what())=="target reacquisition timeout";if(!timeout)throw;}
  check(timeout,"persistent unrelated target did not time out");
  Mission frozen(c);for(int i=0;i<3;++i)frozen.step(200+i*.1,sample(200+i*.1),event(200+i*.1,i+1),true);
  frozen.freeze(200.3,sample(200.3));const auto plans=frozen.replan_sequence;
  frozen.step(200.4,sample(200.4),event(200.4,20,{6,.98,pi}),true);check(frozen.target->target.goal[1]==0 && frozen.replan_sequence==plans,"frozen target changed");
  // The pairing-continuity switch cannot disable stale-target protection.
  // Rejected candidates must not provoke even legacy localization replanning.
  for(const std::string algorithm:{"quintic_hermite","cubic"}) {
    auto isolated=c;isolated.mission=YAML::Clone(c.mission);
    isolated.mission["sensor_continuity"]["enabled"]=0;
    isolated.mission["prealignment"]["algorithm"]=algorithm;
    Mission guarded(isolated);
    for(int i=0;i<3;++i)guarded.step(300+i*.1,sample(300+i*.1),event(300+i*.1,i+1),true);
    const auto previous_goal=guarded.target->target.goal;const auto previous_version=guarded.replan_sequence;
    for(int i=0;i<15;++i) {
      const double now=300.3+i*.1;auto feedback=sample(now,{.001*i,0,pi});
      const auto bad=i%2?std::optional<TargetEvent>{event(now,4+i,{6,.98,pi})}:std::optional<TargetEvent>{};
      const auto command=guarded.step(now,feedback,bad,true,false,nullptr,bad?"":"rejected_anchor_target_jump");
      check(guarded.target->target.goal==previous_goal && guarded.replan_sequence==previous_version,"rejection changed legacy target/path");
      if(i<5)check(command.speed>0,"disabled pairing caused premature rejection stop");
      if(i>10)check(command.speed==0 && guarded.phase=="WAIT_REACQUIRE","pairing switch bypassed target expiry");
    }
  }
}
void config_checks(const char *path) {
  auto root=YAML::LoadFile(path);root["detection"]["target_lock"].remove("initial_max_fork_angle_deg");
  char name[]="/tmp/nav6-target-config-XXXXXX";int fd=mkstemp(name);check(fd>=0,"temp config");close(fd);
  std::ofstream(name)<<root;auto legacy=Config::load(name);near(legacy.mission["target_lock"]["initial_max_fork_angle_deg"].as<double>(),20);
  for(double bad:{0.,45.01,std::numeric_limits<double>::quiet_NaN()}) {
    root["detection"]["target_lock"]["initial_max_fork_angle_deg"]=bad;std::ofstream(name)<<root;bool rejected=false;
    try{Config::load(name);}catch(const std::exception &){rejected=true;}check(rejected,"invalid initial angle allowed");
  }
  root=YAML::LoadFile(path);root["detection"]["target_lock"].remove("initial_selection");root["detection"]["target_lock"].remove("initial_centerline_margin_m");root["detection"]["target_lock"].remove("initial_longitudinal_margin_m");
  root["motion_control"]["return_route"].remove("motion_start_timeout_s");root["motion_control"]["return_route"].remove("motion_start_min_displacement_m");
  root["motion_control"]["return_route"].remove("mode");root["motion_control"]["return_route"].remove("table_release_distance_m");
  std::ofstream(name)<<root;const auto defaults=Config::load(name);
  check(defaults.mission["target_lock"]["initial_selection"].as<std::string>()=="centerline","strategy default");
  near(defaults.mission["target_lock"]["initial_centerline_margin_m"].as<double>(),.05);
  near(defaults.return_route["motion_start_timeout_s"].as<double>(),8);near(defaults.return_route["motion_start_min_displacement_m"].as<double>(),.005);
  // Existing final-approach tuning survives unrelated legacy defaults.
  near(defaults.return_route["final_approach"]["speed_mps"].as<double>(),root["motion_control"]["return_route"]["final_approach"]["speed_mps"].as<double>());
  check(defaults.return_route["mode"].as<std::string>()=="table_direct","return mode default");
  near(defaults.return_route["table_release_distance_m"].as<double>(),3.0);
  root["motion_control"]["return_route"]["mode"]="remote_direct";std::ofstream(name)<<root;
  check(Config::load(name).return_route["mode"].as<std::string>()=="remote_direct","remote mode load");
  for(int i=0;i<11;++i) {
    root=YAML::LoadFile(path);
    if(i==0)root["detection"]["target_lock"]["initial_selection"]="random";
    if(i==1)root["detection"]["target_lock"]["initial_centerline_margin_m"]=-.01;
    if(i==2)root["motion_control"]["return_route"]["motion_start_timeout_s"]=0;
    if(i==3)root["motion_control"]["return_route"]["motion_start_timeout_s"]=120;
    if(i==4)root["motion_control"]["return_route"]["motion_start_min_displacement_m"]=-.001;
    if(i==6)root["detection"]["target_lock"]["initial_longitudinal_margin_m"]=-.01;
    if(i==5)root["motion_control"]["return_route"]["motion_start_min_displacement_m"]=13;
    if(i==7)root["motion_control"]["return_route"]["mode"]="table";
    if(i==8)root["motion_control"]["return_route"]["table_release_distance_m"]=0;
    if(i==9)root["motion_control"]["return_route"]["table_release_distance_m"]=13;
    if(i==10)root["motion_control"]["return_route"]["mode"]=YAML::Null;
    std::ofstream(name)<<root;bool rejected=false;try{Config::load(name);}catch(const std::exception &){rejected=true;}check(rejected,"invalid selection/watchdog config accepted");
  }
  std::filesystem::remove(name);
}
}
int main(int argc,char **argv) {try {
  check(argc==2,"config required");auto c=Config::load(argv[1]);c.mission["pickup_contact"]["enabled"]=0;
  // This test exercises the historical 0.6 m guard boundaries independently
  // of the field tuning (currently 0.1 m).
  c.mission["target_jump_m"]=.6;
  config_checks(argv[1]);tracker_checks(c);geometry_checks(c);mission_checks(c);
  std::cout<<"target guard: correction, drift, angle boundaries, candidate ranking, scan-time pairing, recovery and expiry passed\n";
}catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}return 0;}
