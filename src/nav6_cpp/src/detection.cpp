#include "nav6_cpp/detection.hpp"
#include "nav6_cpp/geometry.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <locale>
#include <sstream>
#include <numeric>
#include <set>
#include <stdexcept>
#include <utility>

namespace nav6_cpp {
double steady_seconds() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
std::string json_string(const std::string &input) {
  std::ostringstream out;
  out << '"';
  for (unsigned char c : input) {
    switch (c) {
      case '"': out << "\\\""; break;
      case '\\': out << "\\\\"; break;
      case '\n': out << "\\n"; break;
      case '\r': out << "\\r"; break;
      case '\t': out << "\\t"; break;
      default:
        if (c < 0x20) out << "\\u" << std::hex << std::setw(4) << std::setfill('0') << int(c) << std::dec;
        else out << c;
    }
  }
  out << '"';
  return out.str();
}
Detection::Detection(Config::Detection config, YAML::Node lidar) : config_(config), lidar_(std::move(lidar)) {}
bool Detection::ingest(Scan scan, std::int64_t ros_now_ns, double steady_now) {
  std::lock_guard<std::mutex> lock(mutex_);
  const double age = (static_cast<double>(ros_now_ns) - static_cast<double>(scan.stamp_ns)) / 1e9;
  std::string reason;
  if (scan.stamp_ns <= 0 || ros_now_ns <= 0 || !std::isfinite(steady_now)) reason = "invalid_clock";
  else if (scan.stamp_ns <= previous_stamp_) reason = "duplicate_or_out_of_order_scan";
  else if (age > config_.max_scan_age_s) reason = "stale_scan";
  else if (age < -config_.future_tolerance_s) reason = "future_scan";
  else if (scan.ranges.size() < 2 || scan.ranges.size() > config_.max_scan_points) reason = "invalid_scan_size";
  else if (!std::isfinite(scan.angle_min) || !std::isfinite(scan.angle_increment) || scan.angle_increment == 0 ||
           !std::isfinite(scan.time_increment) || scan.time_increment < 0 || scan.time_increment > 2 ||
           !std::isfinite(scan.scan_time) || scan.scan_time < 0 || scan.scan_time > 2 ||
           !std::isfinite(scan.range_min) || !std::isfinite(scan.range_max) ||
           scan.range_min < 0 || scan.range_max <= scan.range_min) reason = "invalid_scan_geometry";
  if (reason.empty() && -age+scan.scan_time/2>config_.future_tolerance_s) reason="future_scan_midpoint";
  if (!reason.empty()) {
    ++rejected_;
    last_rejection_ = reason;
    return false;
  }
  // No target is generated from this cache. Timestamps are retained without conversion.
  latest_ = std::move(scan);
  previous_stamp_ = latest_.stamp_ns;
  received_at_ = steady_now;
  received_ = true;
  ++accepted_;
  return true;
}
bool Detection::healthy_locked(std::int64_t ros_now_ns, double steady_now) const {
  if (!received_ || ros_now_ns <= 0 || !std::isfinite(steady_now)) return false;
  const double age = (static_cast<double>(ros_now_ns) - static_cast<double>(latest_.stamp_ns)) / 1e9;
  const double silence = steady_now - received_at_;
  return age >= -config_.future_tolerance_s && age <= config_.max_scan_age_s &&
    silence >= 0 && silence <= config_.stream_timeout_s;
}
bool Detection::healthy(std::int64_t ros_now_ns, double steady_now) const {
  std::lock_guard<std::mutex> lock(mutex_);
  return healthy_locked(ros_now_ns, steady_now);
}
std::string Detection::state_json(std::int64_t ros_now_ns, double steady_now, bool snapshot) const {
  std::lock_guard<std::mutex> lock(mutex_);
  std::ostringstream out;
  out.imbue(std::locale::classic());
  out << std::setprecision(12) << "{\"scan_healthy\":"
      << (healthy_locked(ros_now_ns, steady_now) ? "true" : "false")
      << ",\"accepted_scans\":" << accepted_ << ",\"rejected_scans\":" << rejected_
      << ",\"last_rejection\":" << json_string(last_rejection_);
  if(lidar_ && lidar_["beam"] && lidar_["extrinsics"]) out << ',' << roi_geometry_json(lidar_);
  out << ",\"scan\":";
  if (!received_) out << "null";
  else {
    out << "{\"stamp_ns\":" << latest_.stamp_ns << ",\"frame_id\":" << json_string(latest_.frame_id)
        << ",\"angle_min\":" << latest_.angle_min << ",\"angle_increment\":" << latest_.angle_increment
        << ",\"time_increment\":" << latest_.time_increment << ",\"scan_time\":" << latest_.scan_time << ",\"range_min\":" << latest_.range_min
        << ",\"range_max\":" << latest_.range_max << ",\"point_count\":" << latest_.ranges.size();
    if (snapshot) {
      out << ",\"ranges\":[";
      for (std::size_t i = 0; i < latest_.ranges.size(); ++i) {
        if (i) out << ',';
        if (std::isfinite(latest_.ranges[i])) out << latest_.ranges[i];
        else out << "null";
      }
      out << ']';
    }
    out << '}';
  }
  out << '}';
  return out.str();
}

std::string dual_box_json(const DualBoxEvidence &e) {
  std::ostringstream out;out.imbue(std::locale::classic());out<<std::setprecision(12);
  out<<"{\"source\":"<<json_string(e.source)<<",\"reason\":"<<json_string(e.reason)<<",\"total_width_m\":"<<e.total_width
     <<",\"seam_interval_m\":["<<e.seam_interval[0]<<','<<e.seam_interval[1]<<"],\"endpoints_complete\":"<<(e.endpoints_complete?"true":"false")
     <<",\"widths_m\":["<<e.widths[0]<<','<<e.widths[1]<<"],\"split_lu\":["<<e.split[0]<<','<<e.split[1]<<"],\"endpoints_lu\":[";
  for(int i=0;i<2;++i){if(i)out<<',';out<<'['<<e.endpoints[i][0]<<','<<e.endpoints[i][1]<<']';}
  out<<"],\"centers_lu\":[";for(int i=0;i<2;++i){if(i)out<<',';out<<'['<<e.centers[i][0]<<','<<e.centers[i][1]<<']';}out<<"]}";return out.str();
}
double wrap(double angle) { return std::atan2(std::sin(angle), std::cos(angle)); }
namespace {
constexpr double pi = 3.14159265358979323846;
double parameter(const YAML::Node &n, const char *key) { return n[key].as<double>(); }
// CPython Random(210), including init_by_array and sample(range(n), 2).
// This preserves the original RANSAC candidate order on noisy scans.
class PythonRandom {
  std::array<std::uint32_t, 624> mt_{};
  std::size_t index_ = 624;
  std::uint32_t next() {
    if (index_ == 624) {
      for (std::size_t i = 0; i < 624; ++i) {
        const std::uint32_t y = (mt_[i] & 0x80000000U) | (mt_[(i + 1) % 624] & 0x7fffffffU);
        mt_[i] = mt_[(i + 397) % 624] ^ (y >> 1) ^ ((y & 1U) ? 0x9908b0dfU : 0U);
      }
      index_ = 0;
    }
    auto y = mt_[index_++];
    y ^= y >> 11; y ^= (y << 7) & 0x9d2c5680U; y ^= (y << 15) & 0xefc60000U; y ^= y >> 18;
    return y;
  }
 public:
  PythonRandom() {
    mt_[0] = 19650218U;
    for (std::size_t i = 1; i < 624; ++i) mt_[i] = 1812433253U * (mt_[i - 1] ^ (mt_[i - 1] >> 30)) + i;
    std::size_t i = 1;
    for (int k = 0; k < 624; ++k) {
      mt_[i] = (mt_[i] ^ ((mt_[i - 1] ^ (mt_[i - 1] >> 30)) * 1664525U)) + 210U;
      if (++i == 624) { mt_[0] = mt_[623]; i = 1; }
    }
    for (int k = 0; k < 623; ++k) {
      mt_[i] = (mt_[i] ^ ((mt_[i - 1] ^ (mt_[i - 1] >> 30)) * 1566083941U)) - i;
      if (++i == 624) { mt_[0] = mt_[623]; i = 1; }
    }
    mt_[0] = 0x80000000U;
  }
  std::size_t below(std::size_t n) {
    unsigned bits = 0;
    for (auto v = n; v; v >>= 1) ++bits;
    std::size_t value;
    do { value = next() >> (32 - bits); } while (value >= n);
    return value;
  }
  std::pair<std::size_t, std::size_t> sample(std::size_t n) {
    auto a = below(n);
    if (n <= 21) { auto b = below(n - 1); if (b == a) b = n - 1; return {a, b}; }
    auto b = below(n);
    while (b == a) b = below(n);
    return {a, b};
  }
};
struct Line { double cx, cy, tx, ty, nx, ny; };
std::optional<Line> tls(const std::vector<Point> &points) {
  double cx = 0, cy = 0, xx = 0, yy = 0, xy = 0;
  for (const auto &p : points) { cx += p.x; cy += p.y; }
  cx /= points.size(); cy /= points.size();
  for (const auto &p : points) { xx += (p.x-cx)*(p.x-cx); yy += (p.y-cy)*(p.y-cy); xy += (p.x-cx)*(p.y-cy); }
  if (xx + yy < 1e-12) return std::nullopt;
  const double a = .5 * std::atan2(2 * xy, xx - yy), tx = std::cos(a), ty = std::sin(a);
  double nx = -ty, ny = tx;
  if (nx * cx + ny * cy < 0) { nx = -nx; ny = -ny; }
  return Line{cx, cy, tx, ty, nx, ny};
}
double residual(const Line &m, const Point &p) { return std::abs(m.nx * (p.x - m.cx) + m.ny * (p.y - m.cy)); }
std::pair<std::optional<Beam>, std::string> fit_cluster(const std::vector<Point> &points, const YAML::Node &c) {
  const auto minimum = c["min_points"].as<std::size_t>();
  if (points.size() < minimum) return {std::nullopt, "insufficient_points"};
  const double threshold = parameter(c, "residual");
  PythonRandom rng;
  std::vector<std::pair<std::size_t, std::size_t>> pairs{{0, points.size() - 1}};
  for (int k = 0; k < 100; ++k) pairs.push_back(rng.sample(points.size()));
  std::vector<std::size_t> best;
  double best_error = std::numeric_limits<double>::infinity();
  for (const auto &pair : pairs) {
    const auto p = points[pair.first], q = points[pair.second];
    const double dx = q.x-p.x, dy = q.y-p.y, distance = std::hypot(dx, dy);
    if (distance < parameter(c, "expected_length") * parameter(c, "min_factor") * .25) continue;
    std::vector<std::size_t> found;
    double score = 0;
    for (std::size_t k = 0; k < points.size(); ++k) {
      const double error = std::abs(dx * (points[k].y-p.y)-dy * (points[k].x-p.x))/distance;
      if (error <= threshold) { found.push_back(k); score += error*error; }
    }
    if (found.size() > best.size() || (found.size() == best.size() && score < best_error)) { best = found; best_error = score; }
  }
  const auto required = std::max(minimum, static_cast<std::size_t>(std::ceil(points.size()*.70)));
  if (best.size() < required) return {std::nullopt, "inliers_below_70_percent"};
  std::vector<Point> inliers;
  for (auto i : best) inliers.push_back(points[i]);
  for (int iteration = 0; iteration < 5; ++iteration) {
    auto model = tls(inliers);
    if (!model) return {std::nullopt, "degenerate_line"};
    std::vector<Point> refined;
    for (auto p : points) if (residual(*model, p) <= threshold) refined.push_back(p);
    if (refined.size() < required) return {std::nullopt, "refined_inliers_below_70_percent"};
    const bool same = refined.size() == inliers.size() && std::equal(refined.begin(), refined.end(), inliers.begin(),
      [](auto a, auto b) { return a.index == b.index; });
    if (same) break;
    inliers = std::move(refined);
  }
  auto model = tls(inliers);
  if (!model) return {std::nullopt, "degenerate_line"};
  const auto m = *model;
  auto project = [&](Point p) { return (p.x-m.cx)*m.tx+(p.y-m.cy)*m.ty; };
  double lo = std::numeric_limits<double>::infinity(), hi = -lo, all_lo = lo, all_hi = hi, sum_sq = 0, maximum = 0;
  for (auto p : points) { all_lo = std::min(all_lo, project(p)); all_hi = std::max(all_hi, project(p)); }
  for (auto p : inliers) {
    lo = std::min(lo, project(p)); hi = std::max(hi, project(p));
    const double e = residual(m, p); sum_sq += e*e; maximum = std::max(maximum, e);
  }
  Beam beam;
  beam.center = {m.cx+(lo+hi)/2*m.tx, m.cy+(lo+hi)/2*m.ty};
  beam.first = {m.cx+lo*m.tx, m.cy+lo*m.ty}; beam.last = {m.cx+hi*m.tx, m.cy+hi*m.ty};
  beam.normal = {m.nx, m.ny}; beam.length = hi-lo; beam.count = inliers.size();
  beam.rmse = std::sqrt(sum_sq/inliers.size()); beam.coverage = (hi-lo)/std::max(1e-12, all_hi-all_lo);
  if (beam.coverage < .85) return {beam, "partial_cluster_coverage"};
  if (maximum > threshold*1.05 || beam.rmse > parameter(c, "max_rmse")) return {beam, "residual_exceeded"};
  return {beam, ""};
}
using Group = std::vector<Point>;
void split_faces(const Group &points, double threshold, std::vector<Group> &output, int depth = 0) {
  if (points.size() < 6 || depth >= 20) { output.push_back(points); return; }
  const auto p = points.front(), q = points.back();
  const double dx=q.x-p.x, dy=q.y-p.y, length=std::hypot(dx,dy);
  if (length < 1e-9) { output.push_back(points); return; }
  double maximum = -1;
  std::size_t index = 1;
  for (std::size_t k=1; k+1<points.size(); ++k) {
    const double e = std::abs(dx*(points[k].y-p.y)-dy*(points[k].x-p.x))/length;
    if (e>maximum) { maximum=e; index=k; }
  }
  if (maximum<=threshold || index<2 || index>points.size()-3) { output.push_back(points); return; }
  split_faces(Group(points.begin(),points.begin()+index+1),threshold,output,depth+1);
  split_faces(Group(points.begin()+index,points.end()),threshold,output,depth+1);
}
Pose rotate(const Pose &p, const YAML::Node &e) {
  const double roll=parameter(e,"roll_B_from_Lu_deg")*pi/180, pitch=parameter(e,"pitch_B_from_Lu_deg")*pi/180,
    yaw=parameter(e,"yaw_B_from_Lu_deg")*pi/180;
  const double cr=std::cos(roll),sr=std::sin(roll),cp=std::cos(pitch),sp=std::sin(pitch),cy=std::cos(yaw),sy=std::sin(yaw);
  return {cy*cp*p[0]+(cy*sp*sr-sy*cr)*p[1]+(cy*sp*cr+sy*sr)*p[2],
    sy*cp*p[0]+(sy*sp*sr+cy*cr)*p[1]+(sy*sp*cr-cy*sr)*p[2], -sp*p[0]+cp*sr*p[1]+cp*cr*p[2]};
}
std::pair<std::array<double,2>,Pose> surface(const Beam &beam, const YAML::Node &e) {
  const double length=std::hypot(beam.normal[0],beam.normal[1]);
  if (length<1e-9) throw std::runtime_error("degenerate_normal");
  const auto tangent=rotate({-beam.normal[1]/length,beam.normal[0]/length,0},e);
  const double projected=std::hypot(tangent[0],tangent[1]);
  if (projected<1e-6) throw std::runtime_error("degenerate_horizontal_projection");
  return {{tangent[1]/projected,-tangent[0]/projected},tangent};
}
std::string qualify_face(const Beam &beam,const YAML::Node &lidar) {
  const auto c=lidar["beam"],face=c["face_filter"];
  const double ratio=beam.length/parameter(c,"expected_length");
  if(ratio<parameter(c,"min_factor") || ratio>parameter(c,"max_factor"))return "length_outside_bounds";
  if(face["enabled"].as<bool>()) {
    const auto normal=surface(beam,lidar["extrinsics"]).first;
    if(std::abs(std::atan2(normal[1],normal[0])*180/pi)>=parameter(face,"max_fork_normal_angle_deg")-1e-10)return "fork_normal_angle";
  } else if(std::abs(std::atan2(beam.normal[1],beam.normal[0])*180/pi)>parameter(c,"max_normal_angle_deg"))return "normal_angle";
  const auto geometry=roi_geometry(lidar);
  for(const auto &p:{beam.first,beam.last})if(polygon_boundary_distance({p[0],p[1],0},geometry.radar_corners)<=parameter(c,"roi_margin"))return "roi_boundary";
  return {};
}
struct DualDetection {
  std::vector<Beam> children,parents;
  std::vector<DualBoxEvidence> diagnostics;
};
DualDetection detect_dual_boxes(const Scan &scan,const YAML::Node &lidar,const Group &selected,const std::vector<Group> &groups) {
  DualDetection out;const auto c=lidar["beam"],cfg=c["dual_box"];
  if(!cfg || !cfg["enabled"].as<int>())return out;
  const auto geometry=roi_geometry(lidar);
  const double epsilon=parameter(c,"residual"),seam_min=parameter(cfg,"seam_min_m"),seam_max=parameter(cfg,"seam_max_m");
  const double nominal=parameter(cfg,"nominal_seam_m"),deep=std::max(.03,3*epsilon);
  const auto n=scan.ranges.size();if(n<4)return out;
  const bool full=std::abs(std::abs(scan.angle_increment)*n-2*pi)<.03;
  const double flip=c["upside_down"].as<bool>()?-1:1;
  std::set<std::pair<std::size_t,std::size_t>> seen;
  for(const auto &seed:groups) {
    const auto initial=fit_cluster(seed,c);if(!initial.first || !initial.second.empty())continue;
    const auto &b=*initial.first;
    Line line{b.center[0],b.center[1],-b.normal[1],b.normal[0],b.normal[0],b.normal[1]};
    Group on;for(const auto &p:selected)if(residual(line,p)<=epsilon)on.push_back(p);
    if(on.size()<2*c["min_points"].as<std::size_t>())continue;
    const auto delta=[&](std::size_t a,std::size_t z){return (z+n-a)%n;};
    const auto connected=[&](const Point &a,const Point &z) {
      const auto d=delta(a.index,z.index);if(!d || d>n/2)return false;
      const double r=std::max(std::hypot(a.x,a.y),std::hypot(z.x,z.y));
      const double incidence=std::max(.25,(line.nx*a.x+line.ny*a.y)/std::hypot(a.x,a.y));
      return std::hypot(a.x-z.x,a.y-z.y)<=std::max(parameter(c,"gap"),seam_max+2*r*std::abs(scan.angle_increment)/incidence);
    };
    std::vector<Group> runs;for(auto p:on){if(runs.empty() || !connected(runs.back().back(),p))runs.emplace_back();runs.back().push_back(p);}
    if(full && runs.size()>1 && connected(runs.back().back(),runs.front().front())) {
      Group joined=runs.back();joined.insert(joined.end(),runs.front().begin(),runs.front().end());runs.front()=std::move(joined);runs.pop_back();
    }
    for(const auto &points:runs) {
      if(points.size()<2*c["min_points"].as<std::size_t>())continue;
      auto fitted=fit_cluster(points,c);if(!fitted.first || !fitted.second.empty())continue;
      Beam parent=*fitted.first;
      if(parent.length<parameter(cfg,"total_width_min_m") || parent.length>parameter(cfg,"total_width_max_m"))continue;
      const auto key=std::make_pair(points.front().index,points.back().index);if(!seen.insert(key).second)continue;
      out.parents.push_back(parent);
      auto model=tls(points);if(!model)continue;auto m=*model;
      if(m.tx*(points.back().x-points.front().x)+m.ty*(points.back().y-points.front().y)<0){m.tx=-m.tx;m.ty=-m.ty;}
      auto project=[&](const Point &p){return (p.x-m.cx)*m.tx+(p.y-m.cy)*m.ty;};
      auto at=[&](double t){return std::array<double,2>{m.cx+t*m.tx,m.cy+t*m.ty};};
      auto index=[&](long i)->std::optional<std::size_t>{if(!full && (i<0 || i>=long(n)))return {};return std::size_t((i%long(n)+long(n))%long(n));};
      auto hit=[&](long i)->std::optional<Point>{
        auto j=index(i);if(!j)return {};double a=scan.angle_min+*j*scan.angle_increment,dx=std::cos(a),dy=flip*std::sin(a);
        double denominator=m.nx*dx+m.ny*dy;if(denominator<=1e-6)return {};
        double r=(m.nx*m.cx+m.ny*m.cy)/denominator;if(r<=0)return {};return Point{r*dx,r*dy,*j};
      };
      // Unknown/invalid/foreground data never proves an opening.
      auto open=[&](long i) {
        auto p=hit(i);if(!p)return 0;double r=scan.ranges[p->index];
        if(std::isinf(r) && r>0)return 1;
        if(!std::isfinite(r) || r<scan.range_min || r>scan.range_max || r<=0)return 0;
        const double expected=std::hypot(p->x,p->y),a=scan.angle_min+p->index*scan.angle_increment;
        return (r-expected)*(m.nx*std::cos(a)+m.ny*flip*std::sin(a))>=deep?2:0;
      };
      const double lo=project(points.front()),hi=project(points.back());
      DualBoxEvidence info;info.total_width=hi-lo;info.endpoints={at(lo),at(hi)};
      auto endpoint=[&](const Point &p,int direction) {
        for(int step=1;step<=2;++step) {
          auto q=hit(long(p.index)+direction*step);if(!q || !point_in_convex_polygon(*q,geometry.radar_corners) || !open(long(p.index)+direction*step))return false;
        }
        return polygon_boundary_distance(p,geometry.radar_corners)>parameter(c,"roi_margin");
      };
      info.endpoints_complete=endpoint(points.front(),-1) && endpoint(points.back(),1);
      // Any continuation of this front plane beyond either endpoint means
      // that the apparent end was a dropout/ROI fragment, not a complete face.
      for(std::size_t i=0;i<n && info.endpoints_complete;++i) {
        double r=scan.ranges[i];if(!std::isfinite(r) || r<scan.range_min || r>scan.range_max || r<=0)continue;
        double a=scan.angle_min+i*scan.angle_increment;Point p{r*std::cos(a),flip*r*std::sin(a),i};
        const double t=project(p);
        if(residual(m,p)<=epsilon && (t<lo-parameter(c,"gap") || t>hi+parameter(c,"gap")))info.endpoints_complete=false;
      }
      struct Hypothesis {std::array<Beam,2> beams;DualBoxEvidence evidence;};
      std::vector<Hypothesis> valid;bool holes=false;std::string failure;
      std::optional<DualBoxEvidence> attempted;
      auto pair=[&](const Group &left,const Group &right,DualBoxEvidence evidence,bool inferred,double a,double z) {
        evidence.split=at((a+z)/2);attempted=evidence;
        auto lf=fit_cluster(left,c),rf=fit_cluster(right,c);
        if(lf.first){attempted->widths[0]=lf.first->length;attempted->centers[0]=lf.first->center;}
        if(rf.first){attempted->widths[1]=rf.first->length;attempted->centers[1]=rf.first->center;}
        if(!lf.first || !rf.first || !lf.second.empty() || !rf.second.empty()){failure="dual_child_fit_failed";return;}
        auto l=*lf.first,r=*rf.first;
        const double dot=std::clamp(l.normal[0]*r.normal[0]+l.normal[1]*r.normal[1],-1.,1.);
        if(std::acos(dot)*180/pi>3+1e-9){failure="dual_front_angle";return;}
        const double dx=r.center[0]-l.center[0],dy=r.center[1]-l.center[1];
        if(std::max(std::abs(l.normal[0]*dx+l.normal[1]*dy),std::abs(r.normal[0]*dx+r.normal[1]*dy))>epsilon+1e-9){failure="dual_front_offset";return;}
        if(inferred) {
          auto set=[&](Beam &beam,double first,double last){beam.first=at(first);beam.last=at(last);beam.center=at((first+last)/2);beam.length=last-first;};
          set(l,lo,a);set(r,z,hi);
        }
        for(const auto &beam:{l,r}) {auto why=qualify_face(beam,lidar);if(!why.empty()){failure="dual_child_"+why;return;}}
        evidence.widths={l.length,r.length};evidence.centers={l.center,r.center};evidence.split=at((a+z)/2);
        evidence.headings={std::atan2(l.normal[1],l.normal[0]),std::atan2(r.normal[1],r.normal[0])};
        evidence.reason="qualified_dual_box";valid.push_back({{l,r},evidence});
      };
      for(std::size_t k=1;k<points.size();++k) {
        const auto &a=points[k-1],&z=points[k];const auto d=delta(a.index,z.index);if(d<=1)continue;holes=true;
        bool ok=true,behind=false;for(std::size_t j=1;j<d;++j){const int state=open(long(a.index)+long(j));if(!state)ok=false;behind|=state==2;}
        auto first=hit(long(a.index)+1),last=hit(long(z.index)-1);
        if(!ok || !first || !last){failure="dual_gap_unknown_or_occluded";continue;}
        DualBoxEvidence evidence=info;evidence.source=behind?"measured_background":"measured_no_return";
        evidence.seam_interval={std::max(0.,project(*last)-project(*first)),project(z)-project(a)};
        attempted=evidence;attempted->split=at((project(a)+project(z))/2);
        if(evidence.seam_interval[1]<seam_min || evidence.seam_interval[0]>seam_max){failure="dual_seam_width";continue;}
        pair(Group(points.begin(),points.begin()+k),Group(points.begin()+k,points.end()),evidence,false,
          (project(a)+project(*first))/2,(project(*last)+project(z))/2);
      }
      if(!holes) {
        info.source="inferred_width";info.seam_interval={nominal,nominal};
        const double expected=2*parameter(c,"expected_length")+nominal;
        if(!info.endpoints_complete)failure="dual_endpoints_incomplete";
        else if(std::abs(info.total_width-expected)>parameter(cfg,"total_width_tolerance_m"))failure="dual_total_width";
        else {
          const double middle=(lo+hi)/2,a=middle-nominal/2,z=middle+nominal/2;Group left,right;
          for(auto p:points){const double t=project(p);if(t<=a)left.push_back(p);else if(t>=z)right.push_back(p);}
          pair(left,right,info,true,a,z);
        }
      }
      if(valid.empty() && attempted)info=*attempted;
      if(info.source.empty())info.source=holes?"measured_rejected":"inferred_width";
      if(valid.size()==1) {
        auto shared=std::make_shared<DualBoxEvidence>(valid[0].evidence);
        for(int i=0;i<2;++i){auto beam=valid[0].beams[i];beam.dual_box=shared;beam.dual_index=i;out.children.push_back(beam);}
        out.diagnostics.push_back(*shared);
      } else {
        info.reason=valid.size()>1?"dual_ambiguous_seams":failure.empty()?"dual_no_valid_split":failure;out.diagnostics.push_back(info);
        if(valid.size()>1)for(const auto &hypothesis:valid) {
          auto rejected=hypothesis.evidence;rejected.reason="dual_ambiguous_seams";out.diagnostics.push_back(rejected);
        }
      }
    }
  }
  // Near-parallel seed fits can propose different overlapping parent regions.
  // Never rank conflicting interpretations as if they were independent boxes.
  std::set<const DualBoxEvidence *> conflicts;
  for(std::size_t i=0;i<out.children.size();i+=2)for(std::size_t j=i+2;j<out.children.size();j+=2) {
    const auto &a=out.children[i],&b=out.children[j];
    const auto &ea=*a.dual_box,&eb=*b.dual_box;
    const double dx=eb.split[0]-ea.split[0],dy=eb.split[1]-ea.split[1];
    if(std::abs(a.normal[0]*dx+a.normal[1]*dy)<=epsilon &&
       std::abs(-a.normal[1]*dx+a.normal[0]*dy)<(ea.total_width+eb.total_width)/2) {
      conflicts.insert(&ea);conflicts.insert(&eb);
    }
  }
  if(!conflicts.empty()) {
    for(auto &diagnostic:out.diagnostics)for(const auto *e:conflicts)
      if(diagnostic.source==e->source && diagnostic.endpoints==e->endpoints && diagnostic.split==e->split)
        diagnostic.reason="dual_overlapping_explanations";
    out.children.erase(std::remove_if(out.children.begin(),out.children.end(),[&](const Beam &b){return conflicts.count(b.dual_box.get())!=0;}),out.children.end());
  }
  return out;
}
}
BeamResult detect_beam(const Scan &scan, const YAML::Node &lidar, const BeamFilter &candidate_filter, const BeamPriority &priority, std::array<double,2> priority_margin) {
  const auto c=lidar["beam"], roi=c["roi"], face=c["face_filter"];
  const auto geometry=roi_geometry(lidar);
  const bool upside=c["upside_down"].as<bool>(), filter=face["enabled"].as<bool>();
  Group selected;
  for (std::size_t i=0;i<scan.ranges.size();++i) {
    const double r=scan.ranges[i];
    if (!std::isfinite(r) || r<=0 || r<scan.range_min || r>scan.range_max) continue;
    const double angle=scan.angle_min+i*scan.angle_increment,x=r*std::cos(angle),y=r*std::sin(angle)*(upside?-1:1);
    const Point point{x,y,i};
    if (point_in_convex_polygon(point,geometry.radar_corners)) selected.push_back(point);
  }
  BeamResult result;
  if (selected.size()<c["min_points"].as<std::size_t>()) { result.reason="insufficient_roi_points"; return result; }
  std::vector<Group> groups;
  const double gap=parameter(c,"gap");
  for (auto p:selected) {
    if (groups.empty() || p.index-groups.back().back().index>3 ||
      std::hypot(p.x-groups.back().back().x,p.y-groups.back().back().y)>gap) groups.emplace_back();
    groups.back().push_back(p);
  }
  if (groups.size()>1 && std::abs(std::abs(scan.angle_increment)*scan.ranges.size()-2*pi)<.03) {
    auto a=groups.front().front(),b=groups.back().back();
    if (a.index+scan.ranges.size()-b.index<=3 && std::hypot(a.x-b.x,a.y-b.y)<=gap) {
      Group joined=groups.back(); joined.insert(joined.end(),groups.front().begin(),groups.front().end());
      groups.front()=std::move(joined); groups.pop_back();
    }
  }
  if (filter) {
    std::vector<Group> split;
    for (const auto &group:groups) {
      std::vector<Group> segments,merged;
      split_faces(group,parameter(face,"split_residual_m"),segments);
      for (const auto &segment:segments) {
        if (!merged.empty()) {
          auto a=tls(merged.back()),b=tls(segment);
          if (a && b) {
            const double angle=std::acos(std::min(1.,std::abs(a->tx*b->tx+a->ty*b->ty)))*180/pi;
            Group joined=merged.back();
            joined.insert(joined.end(),segment.begin()+(joined.back().index==segment.front().index?1:0),segment.end());
            auto model=tls(joined);
            double maximum=0;
            if (model) for (auto p:joined) maximum=std::max(maximum,residual(*model,p));
            if (model && angle<=parameter(face,"merge_angle_deg") && maximum<=parameter(face,"split_residual_m")) {
              merged.back()=std::move(joined); continue;
            }
          }
        }
        merged.push_back(segment);
      }
      split.insert(split.end(),merged.begin(),merged.end());
    }
    groups=std::move(split);
  }
  const auto dual=detect_dual_boxes(scan,lidar,selected,groups);
  result.dual_boxes=dual.diagnostics;
  std::vector<std::pair<Beam,std::string>> fitted_candidates;
  for(const auto &group:groups) {
    auto fitted=fit_cluster(group,c);if(!fitted.first)continue;
    auto beam=*fitted.first;auto reason=fitted.second;
    for(const auto &parent:dual.parents) {
      const double dx=beam.center[0]-parent.center[0],dy=beam.center[1]-parent.center[1];
      if(std::abs(parent.normal[0]*dx+parent.normal[1]*dy)<=parameter(c,"residual") &&
         std::abs(-parent.normal[1]*dx+parent.normal[0]*dy)<=parent.length/2+parameter(c,"gap"))reason="dual_parent_requires_verified_split";
    }
    fitted_candidates.push_back({beam,reason});
  }
  for(const auto &beam:dual.children)fitted_candidates.push_back({beam,{}});
  std::vector<Beam> accepted;
  std::string association_rejection;
  for (const auto &fitted:fitted_candidates) {
    auto beam=fitted.first;
    std::string reason=fitted.second;
    const double maximum_length=parameter(c,"expected_length")*parameter(c,"max_factor");
    if (reason.empty() && filter && !beam.dual_box) {
      std::vector<double> projected;
      for (auto p:selected) if (std::abs(beam.normal[0]*(p.x-beam.center[0])+beam.normal[1]*(p.y-beam.center[1]))<=parameter(c,"residual"))
        projected.push_back(-beam.normal[1]*(p.x-beam.center[0])+beam.normal[0]*(p.y-beam.center[1]));
      std::sort(projected.begin(),projected.end());
      for (std::size_t i=0;i<projected.size();) {
        std::size_t end=i+1;
        while(end<projected.size() && projected[end]-projected[end-1]<=gap) ++end;
        if(projected[i]<=1e-8 && projected[end-1]>=-1e-8 && projected[end-1]-projected[i]>maximum_length)
          reason="connected_collinear_support_too_long";
        i=end;
      }
    }
    const double ratio=beam.length/parameter(c,"expected_length");
    if(reason.empty())reason=qualify_face(beam,lidar);
    result.candidates.push_back(beam);
    if(reason.empty() && candidate_filter) {
      reason=candidate_filter(beam);
      if(!reason.empty()) association_rejection=reason;
    }
    if(reason.empty()) {
      const double tolerance=std::max(.01,ratio>=1?parameter(c,"max_factor")-1:1-parameter(c,"min_factor"));
      beam.score=std::abs(ratio-1)/tolerance+.15*beam.rmse/parameter(c,"max_rmse");
      accepted.push_back(beam);
    }
  }
  if(priority) {
    // Invalid priorities cannot be ordered reliably; never fall back to score.
    for(const auto &beam:accepted) for(double value:priority(beam)) if(!std::isfinite(value)) {result.reason="ambiguous_beams";return result;}
    std::stable_sort(accepted.begin(),accepted.end(),[&](const auto &a,const auto &b){return priority(a)<priority(b);});
    // Compare y only within the nearest x band. A tolerance comparator would
    // not be transitive; select a fixed band relative to the minimum instead.
    if(!accepted.empty()) {
      const double nearest=priority(accepted.front())[0];
      const auto end=std::find_if(accepted.begin(),accepted.end(),[&](const auto &b){return priority(b)[0]-nearest>priority_margin[0]+1e-10;});
      std::stable_sort(accepted.begin(),end,[&](const auto &a,const auto &b){return priority(a)[1]<priority(b)[1];});
      if(end-accepted.begin()>1 && priority(accepted[1])[1]-priority(accepted[0])[1]<=priority_margin[1]+1e-10) {result.reason="ambiguous_beams";return result;}
    }
  } else std::stable_sort(accepted.begin(),accepted.end(),[](const auto &a,const auto &b){return a.score<b.score;});
  if(accepted.empty()) result.reason=association_rejection.empty()?"no_qualified_beam":association_rejection;
  else if(accepted.size()>1 && (!priority && accepted[1].score-accepted[0].score<=parameter(c,"ambiguity_margin"))) result.reason="ambiguous_beams";
  else { result.beam=accepted[0]; result.reason="qualified_beam"; }
  return result;
}
PickupTarget solve_pickup(const Beam &beam,const Pose &pose,const YAML::Node &lidar) {
  const auto ext=lidar["extrinsics"],pickup=lidar["pickup"];
  const auto geometry=surface(beam,ext);
  PickupTarget target;
  target.normal_body=geometry.first; target.tangent_body=geometry.second;
  target.projected_length=beam.length*std::hypot(target.tangent_body[0],target.tangent_body[1]);
  target.center_body=rotate({beam.center[0],beam.center[1],0},ext);
  for(std::size_t i=0;i<3;++i) target.center_body[i]+=ext["translation_B_from_Lu_m"][i].as<double>();
  const double alpha=std::atan2(target.normal_body[1],target.normal_body[0]);
  if(target.normal_body[0]<=0 || target.center_body[0]<=0 || std::abs(alpha*180/pi)>parameter(pickup,"max_abs_yaw_B_deg"))
    throw std::runtime_error("beam_does_not_face_forks");
  target.front_body=target.center_body;
  Pose goal_body{};
  for(std::size_t i=0;i<2;++i) {
    target.front_body[i]+=parameter(pickup,"front_reference_offset_m")*target.normal_body[i];
    goal_body[i]=target.front_body[i]+parameter(pickup,"insertion_depth_m")*target.normal_body[i];
  }
  const double c=std::cos(pose[2]+pi),s=std::sin(pose[2]+pi);
  target.front_map={pose[0]+c*target.front_body[0]-s*target.front_body[1],pose[1]+s*target.front_body[0]+c*target.front_body[1]};
  target.normal_map={c*target.normal_body[0]-s*target.normal_body[1],s*target.normal_body[0]+c*target.normal_body[1]};
  target.goal={pose[0]+c*goal_body[0]-s*goal_body[1],pose[1]+s*goal_body[0]+c*goal_body[1],wrap(pose[2]+alpha)};
  return target;
}
}
