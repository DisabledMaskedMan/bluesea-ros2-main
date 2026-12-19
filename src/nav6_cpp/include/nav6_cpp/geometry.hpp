#pragma once
#include "nav6_cpp/detection.hpp"
#include <yaml-cpp/yaml.h>
#include <array>
#include <optional>
#include <vector>
#include <string>
#include <functional>
#include <memory>
namespace nav6_cpp {
using Pose = std::array<double, 3>;
struct Point { double x, y; std::size_t index; };
struct DualBoxEvidence {
  std::string source,reason;
  std::array<std::array<double,2>,2> endpoints{},centers{};
  std::array<double,2> split{},widths{},seam_interval{};
  std::array<double,2> headings{};
  double total_width=0;
  bool endpoints_complete=false;
};
struct Beam {
  std::array<double, 2> center{}, normal{}, first{}, last{};
  double length = 0, rmse = 0, coverage = 0, score = 0;
  std::size_t count = 0;
  std::shared_ptr<const DualBoxEvidence> dual_box;
  int dual_index=-1;
};
struct BeamResult { std::optional<Beam> beam; std::string reason; std::vector<Beam> candidates; std::vector<DualBoxEvidence> dual_boxes; };
std::string dual_box_json(const DualBoxEvidence &evidence);
struct PickupTarget {
  Pose goal{}, center_body{}, front_body{}, tangent_body{};
  std::array<double, 2> normal_body{}, front_map{}, normal_map{};
  double projected_length = 0;
};

struct RoiGeometry {
  std::array<Point, 4> body_corners{};
  std::array<Point, 4> radar_corners{};
};

// The radar frame used here is Lu: LaserScan points after the configured
// upside_down correction, before the rigid B<-Lu extrinsic transform.
RoiGeometry roi_geometry(const YAML::Node &lidar);
Point transform_lu_to_body(const Point &point, const YAML::Node &extrinsics);
Point transform_body_to_lu(const Point &point, const YAML::Node &extrinsics);
bool point_in_convex_polygon(const Point &point, const std::array<Point, 4> &polygon);
double polygon_boundary_distance(const Point &point, const std::array<Point, 4> &polygon);
std::string roi_geometry_json(const YAML::Node &lidar);
double wrap(double angle);
// Runs after geometric qualification, before score ranking and ambiguity checks.
using BeamFilter = std::function<std::string(const Beam &)>;
// Optional task-specific ranking runs only after geometry and association pass.
using BeamPriority = std::function<std::array<double,2>(const Beam &)>;
BeamResult detect_beam(const Scan &scan, const YAML::Node &lidar, const BeamFilter &filter = {},
                       const BeamPriority &priority = {}, std::array<double,2> priority_margin = {0,0});
PickupTarget solve_pickup(const Beam &beam, const Pose &pose, const YAML::Node &lidar);
}
