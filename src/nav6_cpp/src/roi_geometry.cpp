#include "nav6_cpp/geometry.hpp"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <locale>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace nav6_cpp {
namespace {
constexpr double pi = 3.14159265358979323846;
using Matrix = std::array<std::array<double, 3>, 3>;

double value(const YAML::Node &node, const char *key) { return node[key].as<double>(); }

Matrix rotation(const YAML::Node &e) {
  const double roll=value(e,"roll_B_from_Lu_deg")*pi/180.0;
  const double pitch=value(e,"pitch_B_from_Lu_deg")*pi/180.0;
  const double yaw=value(e,"yaw_B_from_Lu_deg")*pi/180.0;
  const double cr=std::cos(roll), sr=std::sin(roll), cp=std::cos(pitch), sp=std::sin(pitch),
    cy=std::cos(yaw), sy=std::sin(yaw);
  return {{{cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr},
           {sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr},
           {-sp, cp*sr, cp*cr}}};
}

Point transform(const Point &point, const YAML::Node &e, bool to_body) {
  const auto r=rotation(e);
  const auto t=e["translation_B_from_Lu_m"];
  std::array<double,3> p{point.x,point.y,0.0};
  std::array<double,3> out{};
  if(to_body) {
    for(int i=0;i<3;++i) out[i]=r[i][0]*p[0]+r[i][1]*p[1]+r[i][2]*p[2]+t[i].as<double>();
  } else {
    const std::array<double,3> q{p[0]-t[0].as<double>(),p[1]-t[1].as<double>(),p[2]-t[2].as<double>()};
    for(int i=0;i<3;++i) out[i]=r[0][i]*q[0]+r[1][i]*q[1]+r[2][i]*q[2];
  }
  return {out[0],out[1],point.index};
}

double cross(const Point &a,const Point &b,const Point &p) {
  return (b.x-a.x)*(p.y-a.y)-(b.y-a.y)*(p.x-a.x);
}

std::string point_json(const Point &p) {
  std::ostringstream out; out.imbue(std::locale::classic()); out<<std::setprecision(12)<<'['<<p.x<<','<<p.y<<']'; return out.str();
}
}

Point transform_lu_to_body(const Point &point, const YAML::Node &extrinsics) { return transform(point,extrinsics,true); }
Point transform_body_to_lu(const Point &point, const YAML::Node &extrinsics) { return transform(point,extrinsics,false); }

RoiGeometry roi_geometry(const YAML::Node &lidar) {
  const auto roi=lidar["beam"]["roi"];
  if(!roi || roi.size()!=4) throw std::runtime_error("检测 ROI 必须包含四个 AGV B 坐标边界");
  const double xmin=roi[0].as<double>(), xmax=roi[1].as<double>(), ymin=roi[2].as<double>(), ymax=roi[3].as<double>();
  RoiGeometry result;
  result.body_corners={Point{xmin,ymin,0},Point{xmax,ymin,1},Point{xmax,ymax,2},Point{xmin,ymax,3}};
  for(std::size_t i=0;i<result.body_corners.size();++i)
    result.radar_corners[i]=transform_body_to_lu(result.body_corners[i],lidar["extrinsics"]);
  return result;
}

bool point_in_convex_polygon(const Point &point, const std::array<Point,4> &polygon) {
  double sign=0;
  for(std::size_t i=0;i<polygon.size();++i) {
    const double c=cross(polygon[i],polygon[(i+1)%polygon.size()],point);
    if(std::abs(c)<=1e-10) continue;
    if(sign==0) sign=c;
    else if(sign*c<0) return false;
  }
  return true;
}

double polygon_boundary_distance(const Point &point, const std::array<Point,4> &polygon) {
  double best=std::numeric_limits<double>::infinity();
  for(std::size_t i=0;i<polygon.size();++i) {
    const auto &a=polygon[i],&b=polygon[(i+1)%polygon.size()];
    const double dx=b.x-a.x,dy=b.y-a.y,len2=dx*dx+dy*dy;
    const double u=len2>0?std::clamp(((point.x-a.x)*dx+(point.y-a.y)*dy)/len2,0.0,1.0):0.0;
    best=std::min(best,std::hypot(point.x-(a.x+u*dx),point.y-(a.y+u*dy)));
  }
  return best;
}

std::string roi_geometry_json(const YAML::Node &lidar) {
  const auto g=roi_geometry(lidar);
  const auto roi=lidar["beam"]["roi"],e=lidar["extrinsics"];
  std::ostringstream out; out.imbue(std::locale::classic()); out<<std::setprecision(12);
  out<<"\"coordinate_frames\":{\"radar\":\"Lu\",\"body\":\"B\"},\"roi\":{";
  out<<"\"body_bounds\":["<<roi[0].as<double>()<<','<<roi[1].as<double>()<<','<<roi[2].as<double>()<<','<<roi[3].as<double>()<<"],\"body_corners\":[";
  for(std::size_t i=0;i<g.body_corners.size();++i) { if(i) out<<','; out<<point_json(g.body_corners[i]); }
  out<<"],\"radar_corners\":[";
  for(std::size_t i=0;i<g.radar_corners.size();++i) { if(i) out<<','; out<<point_json(g.radar_corners[i]); }
  out<<"]},\"extrinsics\":{";
  out<<"\"yaw_deg\":"<<e["yaw_B_from_Lu_deg"].as<double>()<<",\"pitch_deg\":"<<e["pitch_B_from_Lu_deg"].as<double>()
    <<",\"roll_deg\":"<<e["roll_B_from_Lu_deg"].as<double>()<<",\"translation_m\":[";
  for(std::size_t i=0;i<3;++i) { if(i) out<<','; out<<e["translation_B_from_Lu_m"][i].as<double>(); }
  out<<"],\"upside_down\":"<<(lidar["beam"]["upside_down"].as<bool>()?"true":"false")<<'}';
  return out.str();
}
}
