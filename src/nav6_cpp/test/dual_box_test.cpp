#include "nav6_cpp/perception.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <filesystem>
#include <fstream>
#include <limits>
#include <unistd.h>
using namespace nav6_cpp;
namespace {
constexpr double pi=3.14159265358979323846;
using Edge=std::array<Point,2>;
void check(bool value,const std::string &why) {if(!value)throw std::runtime_error(why);}
void near(double a,double b,double tolerance,const std::string &why) {check(std::isfinite(a) && std::abs(a-b)<=tolerance,why+": "+std::to_string(a)+" != "+std::to_string(b));}
Edge face(double x,double y,double width,double angle=0) {
  double a=angle*pi/180;return {Point{x+std::sin(a)*width/2,y-std::cos(a)*width/2,0},Point{x-std::sin(a)*width/2,y+std::cos(a)*width/2,0}};
}
std::vector<Edge> pair(double x=4,double center=.27,double angle=0,double gap=.015) {
  const double a=angle*pi/180,shift=(.954+gap)/2;
  return {face(x+std::sin(a)*shift,center-std::cos(a)*shift,.954,angle),face(x-std::sin(a)*shift,center+std::cos(a)*shift,.954,angle)};
}
Scan rays(const Config &c,const std::vector<Edge> &edges,double phase=0,double step_deg=.15,double start=-pi,int count=2400) {
  Scan scan;scan.angle_min=start+phase*step_deg*pi/180;scan.angle_increment=step_deg*pi/180;scan.range_min=.01;scan.range_max=30;
  std::vector<Edge> local;for(auto edge:edges)local.push_back({transform_body_to_lu(edge[0],c.lidar["extrinsics"]),transform_body_to_lu(edge[1],c.lidar["extrinsics"])});
  for(int i=0;i<count;++i) {
    const double a=scan.angle_min+i*scan.angle_increment,dx=std::cos(a),dy=std::sin(a)*(c.lidar["beam"]["upside_down"].as<bool>()?-1:1);double best=INFINITY;
    for(auto e:local) {
      double ex=e[1].x-e[0].x,ey=e[1].y-e[0].y,det=dx*ey-dy*ex;if(std::abs(det)<1e-12)continue;
      double r=(e[0].x*ey-e[0].y*ex)/det,f=(e[0].x*dy-e[0].y*dx)/det;
      if(r>0 && f>=0 && f<=1)best=std::min(best,r);
    }scan.ranges.push_back(best);
  }return scan;
}
BeamResult detect(const Config &c,const Scan &scan) {
  return detect_beam(scan,c.lidar,{},[&](const Beam &b){return std::array<double,2>{0,std::abs(solve_pickup(b,{0,0,pi},c.lidar).center_body[1])};},{0,.05});
}
const DualBoxEvidence &evidence(const BeamResult &r) {
  check(r.beam && r.beam->dual_box,"dual detection missing: "+r.reason+(r.dual_boxes.empty()?"":" "+dual_box_json(r.dual_boxes[0])));return *r.beam->dual_box;
}
VehicleSample sample(double time,Pose pose,const std::string &map) {
  VehicleSample s;s.pose=pose;s.map_name=map;s.requested=s.received=s.pose_requested=s.pose_received=time;return s;
}
std::optional<TargetEvent> evaluate(Perception &p,Scan scan,double time,Pose pose={0,0,pi},const std::string &map="test",const TargetSelectionContext &context={}) {
  p.pose(sample(time-.02,pose,map));p.pose(sample(time+.02,pose,map));scan.stamp_ns=std::llround(time*1e9);p.scan(scan,scan.stamp_ns,time);return p.evaluate(time+.02,context);
}
void geometry(Config c) {
  unsigned measured=0,inferred=0;
  for(double range:{2.,4.,6.,8.})for(double angle:{-12.,0.,12.})for(double phase:{0.,.25,.5,.75}) {
    auto scene=pair(range,.27,angle);auto r=detect(c,rays(c,scene,phase));const auto &e=evidence(r);
    if(e.source=="inferred_width")++inferred;else {++measured;check(e.seam_interval[0]<=.015+1e-5 && e.seam_interval[1]>=.015-1e-5,"seam interval excludes physical gap");}
    near(e.total_width,1.923,.05,"outer width");
    auto target=solve_pickup(*r.beam,{0,0,pi},c.lidar);near(target.center_body[1],.27-std::cos(angle*pi/180)*.4845,.025,"selected center");
    check(e.widths[0]>.90 && e.widths[1]>.90,"child width");
    scene.push_back(face(range+1,.27,2.5,angle));auto behind=detect(c,rays(c,scene,phase));const auto &b=evidence(behind);
    if(b.source!="inferred_width")check(b.source=="measured_background","background was fitted as front");
    near(solve_pickup(*behind.beam,{0,0,pi},c.lidar).center_body[0],target.center_body[0],.001,"background contaminated front");
  }
  check(measured>0 && inferred>0,"did not exercise both measured and inferred split");
  auto single=detect(c,rays(c,{face(4,.2,.954)}));check(single.beam && !single.beam->dual_box,"single-box behavior changed");
  auto front=face(4,.2,.954);auto corner=detect(c,rays(c,{front,{front[1],Point{5.3,front[1].y,0}}}));check(corner.beam && !corner.beam->dual_box,"ordinary corner lost");
  auto tie=detect(c,rays(c,pair(4,0)));check(!tie.beam && tie.reason=="ambiguous_beams","equal-centerline pair force selected");
  auto wall=detect(c,rays(c,{face(4,.27,1.923)}));check(evidence(wall).source=="inferred_width","same-size solid plate limitation not represented");
  check(!detect(c,rays(c,{face(4,.27,1.70)})).beam,"short incomplete pair inferred");
  auto disabled=c;disabled.lidar.reset(YAML::Clone(c.lidar));disabled.lidar["beam"]["dual_box"]["enabled"]=0;
  check(!detect(disabled,rays(disabled,pair())).beam,"disabled dual path accepted long front");
  auto clipped=c;clipped.lidar.reset(YAML::Clone(c.lidar));clipped.lidar["beam"]["roi"][3]=1.18;
  check(!detect(clipped,rays(clipped,{face(4,.27,2.2)})).beam,"ROI-clipped long face inferred");
  auto occluded=std::vector<Edge>{face(4,.27,2.3),face(3,-.9,.2)};
  check(!detect(c,rays(c,occluded)).beam,"foreground-clipped face inferred");
  check(!detect(c,rays(c,{face(4,-.55,.7),face(4,.42,1.21)})).beam,"invalid child accepted");
  auto multiple=std::vector<Edge>{face(4,-.40,.80),face(4,.41,.80),face(4,1.02,.40)};
  check(!detect(c,rays(c,multiple)).beam,"multiple split explanations selected");
  auto cropped=rays(c,{face(4,.27,2.4)},0,.15,-.2,180);check(!detect(c,cropped).beam,"scan boundary inferred");
  auto wrapped=rays(c,pair(),0,.15,0);check(evidence(detect(c,wrapped)).source!="inferred_width","360-degree wrap lost seam");
  auto reversed=rays(c,pair(),0,-.15,pi);check(evidence(detect(c,reversed)).source!="inferred_width","reversed scan lost seam");
  // A raw invalid/foreground ray is not evidence of an open seam.
  const auto open_seam=rays(c,pair()),closed_seam=rays(c,{face(4,.27,1.923)});
  for(double invalid:{std::numeric_limits<double>::quiet_NaN(),0.,31.,-1.}) {
    auto unknown=open_seam;unsigned changed=0;
    for(std::size_t i=0;i<unknown.ranges.size();++i)
      if(!std::isfinite(open_seam.ranges[i]) && std::isfinite(closed_seam.ranges[i])){unknown.ranges[i]=invalid;++changed;}
    check(changed>0,"unknown seam test had no sampled seam");
    auto result=detect(c,unknown);check(!result.beam,"unknown seam ray accepted as opening");
    check(!result.dual_boxes.empty() && result.dual_boxes[0].reason=="dual_gap_unknown_or_occluded","unknown seam rejection absent");
  }
  auto blocked=open_seam;
  for(std::size_t i=0;i<blocked.ranges.size();++i)
    if(!std::isfinite(open_seam.ranges[i]) && std::isfinite(closed_seam.ranges[i]))blocked.ranges[i]=closed_seam.ranges[i]-.15;
  check(!detect(c,blocked).beam,"foreground seam ray accepted as opening");
  auto misaligned=pair();misaligned[1]=face(4,.27+.4845,.954,6);
  check(!detect(c,rays(c,misaligned)).beam,"nonparallel fronts accepted");
  auto offset=pair();offset[1]=face(4.05,.27+.4845,.954);
  check(!detect(c,rays(c,offset)).beam,"offset fronts accepted");
  std::vector<Edge> ambiguous{face(4,-.53,.85),face(4,-.05,.08),face(4,.435,.86)};
  auto ambiguous_result=detect(c,rays(c,ambiguous,0,.03,-pi,12000));
  check(!ambiguous_result.beam,"multiple admissible seams selected");
  check(!ambiguous_result.dual_boxes.empty(),"ambiguous test did not form long parent");
  check(ambiguous_result.dual_boxes[0].reason=="dual_ambiguous_seams","ambiguous splits not diagnosed: "+dual_box_json(ambiguous_result.dual_boxes[0]));
  std::cout<<"dual geometry: "<<measured<<" measured, "<<inferred<<" inferred range/angle/phase cases PASS\n";
}
void temporal(const Config &c) {
  auto scene=rays(c,pair());Perception p(c);p.begin_round(99);
  check(!evaluate(p,scene,100),"first dual frame accepted");
  check(!p.evaluate(100.03),"duplicate dual frame counted");
  check(!evaluate(p,scene,100.1),"second dual frame accepted");
  auto found=evaluate(p,scene,100.2);check(bool(found),"third frame not accepted: "+p.json());
  TargetSelectionContext context{*found,*found};
  check(evaluate(p,scene,100.3,{0,0,pi},"test",context).has_value(),"locking reset stable dual evidence");
  auto neighbor=rays(c,{pair()[1]});check(!evaluate(p,neighbor,100.4,{0,0,pi},"test",context),"neighbor displaced locked box");
  check(!evaluate(p,scene,100.5),"failed split did not reset confirmation");
  check(!evaluate(p,scene,101.2),"scan gap did not reset confirmation");
  check(!evaluate(p,scene,101.3,{0,0,pi},"other"),"map change did not reset confirmation");
  check(!evaluate(p,scene,101.4,{0,0,pi},"other"),"second map frame accepted");
  check(evaluate(p,scene,101.5,{0,0,pi},"other").has_value(),"new map did not reconfirm");
  auto solid=rays(c,{face(4,.27,1.923)});
  check(!evaluate(p,solid,101.6,{0,0,pi},"other"),"measured/inferred switch retained confirmation");
  check(!evaluate(p,solid,101.7,{0,0,pi},"other"),"inferred second frame accepted");
  check(evaluate(p,solid,101.8,{0,0,pi},"other").has_value(),"inference did not reconfirm");
  check(!evaluate(p,scene,101.9,{.08,0,pi},"other"),"position jump retained confirmation");
  const auto diagnostic=YAML::Load(p.json());check(diagnostic["dual_box_candidates"].size()>0 && diagnostic["selection_candidates"].size()==2,"dual diagnostics missing");
  Perception moving(c);moving.begin_round(99);
  for(int i=0;i<3;++i) {
    const double x=i*.08;auto result=evaluate(moving,rays(c,pair(4-x)),100+i*.1,{x,0,pi});
    check(bool(result)==(i==2),"map-space stability failed while vehicle moved");
  }
  Perception turning(c);turning.begin_round(99);
  for(int i=0;i<3;++i) {
    const double yaw=i*.015,x=i*.05,cs=std::cos(yaw),sn=std::sin(yaw);auto edges=pair();
    for(auto &edge:edges)for(auto &p:edge){double dx=p.x-x,dy=p.y;p.x=cs*dx+sn*dy;p.y=-sn*dx+cs*dy;}
    check(bool(evaluate(turning,rays(c,edges),100+i*.1,{x,0,pi+yaw}))==(i==2),"turning vehicle map landmarks unstable");
  }
  Perception drift(c);drift.begin_round(99);
  check(!evaluate(drift,scene,100),"drift seed accepted");
  check(!evaluate(drift,scene,100.1,{.03,0,pi}),"drift second accepted");
  check(!evaluate(drift,scene,100.2,{.06,0,pi}),"cumulative landmark drift exceeded 5cm");
  Perception flicker(c);flicker.begin_round(99);auto missing=rays(c,{face(4,.27,1.923)});
  std::size_t k=0;for(std::size_t i=1;i<missing.ranges.size()-1;++i)if(std::isfinite(missing.ranges[i]) && std::isfinite(missing.ranges[i-1]) && std::isfinite(missing.ranges[i+1])){k=i;break;}
  check(k>0,"dropout ray absent");missing.ranges[k]=INFINITY;
  check(!evaluate(flicker,missing,100),"isolated missing ray accepted");
  check(!evaluate(flicker,solid,100.1),"dropout and inferred frames mixed");
  check(!evaluate(flicker,scene,100.2),"alternating interpretations accumulated");
  std::cout<<"dual temporal identity, reset, map and isolated-dropout checks PASS\n";
}
void configuration(const char *path) {
  const auto file=std::filesystem::temp_directory_path()/("nav6-dual-config-"+std::to_string(getpid())+".yaml");
  auto root=YAML::LoadFile(path);root["detection"]["lidar"]["beam"].remove("dual_box");
  {std::ofstream out(file);out<<YAML::Dump(root);}
  check(Config::load(file.string()).lidar["beam"]["dual_box"]["enabled"].as<int>()==0,"missing dual configuration enabled feature");
  root=YAML::LoadFile(path);root["detection"]["lidar"]["beam"]["dual_box"]["nominal_seam_m"]=.1;
  {std::ofstream out(file);out<<YAML::Dump(root);}
  bool rejected=false;try{Config::load(file.string());}catch(const std::exception &){rejected=true;}
  std::filesystem::remove(file);check(rejected,"invalid seam configuration accepted");
}
}
int main(int argc,char **argv) {
  try {if(argc!=2)return 2;auto c=Config::load(argv[1]);geometry(c);temporal(c);configuration(argv[1]);return 0;}
  catch(const std::exception &e) {std::cerr<<e.what()<<'\n';return 1;}
}
