#pragma once
#include "nav6_cpp/config.hpp"
#include "nav6_cpp/geometry.hpp"
#include "nav6_cpp/pose_prediction.hpp"
#include <memory>
#include <deque>
#include <mutex>
#include <optional>
namespace nav6_cpp {
struct TargetEvent {
  PickupTarget target;
  Beam beam;
  std::string map_name;
  std::int64_t sequence=0;
  double measured=0,received=0;
  double pose_revision=0;
  std::string pose_source="real_pose_interpolation";
};
struct TargetSelectionContext {
  std::optional<TargetEvent> anchor, adopted;
};
std::string target_rejection(const PickupTarget &target,const std::string &map,
  const TargetSelectionContext &context,const YAML::Node &mission);
class TargetTracker {
 public:
  explicit TargetTracker(YAML::Node mission);
  std::optional<TargetEvent> update(const std::optional<TargetEvent> &event,double now,const std::string &rejection = {});
  void clear_candidates();
  TargetSelectionContext context() const { return {anchor_,locked}; }
  std::string json(double now) const;
  double supported_at=0;
  std::string reason="waiting_initial_target";
  std::optional<TargetEvent> locked;
 private:
  YAML::Node config_;
  std::optional<TargetEvent> anchor_,candidate_;
  std::deque<TargetEvent> samples_,pending_;
  std::int64_t previous_=0;
  double revision_=0;
};
class Perception {
 public:
  explicit Perception(const Config &config);
  void scan(Scan scan,std::int64_t ros_now,double received);
  void pose(VehicleSample sample);
  void predictor(std::shared_ptr<PosePredictor> source);
  void begin_round(double gate);
  void disable();
  std::optional<TargetEvent> evaluate(double now,const TargetSelectionContext &context = {});
  std::optional<TargetEvent> latest() const;
  std::string json() const;
  bool healthy(double now) const;
  bool rejected_target(double now) const;
  std::string rejection_reason() const;
  bool waiting_pair(double now) const;
 private:
  struct TimedScan { Scan scan; double measured,received,first; };
  Config config_;
  mutable std::mutex mutex_;
  bool enabled_=false;
  double gate_=0;
  std::int64_t last_processed_=0;
  std::deque<TimedScan> scans_;
  std::deque<VehicleSample> poses_;
  std::optional<TargetEvent> event_;
  TargetSelectionContext context_;
  bool association_rejected_=false;
  double evaluated_measured_=0,evaluated_received_=0;
  std::string candidate_diagnostics_="[]";
  struct DualFrame {
    std::array<std::array<double,2>,5> landmarks{}; // outer ends, split, both centers (map)
    std::array<double,2> headings{};
    std::int64_t sequence=0;
    double measured=0;
  };
  struct DualHistory { std::string map,source; std::deque<DualFrame> frames; };
  std::vector<DualHistory> dual_history_;
  std::int64_t dual_processed_=0;
  std::string dual_diagnostics_="[]";
  std::shared_ptr<PosePredictor> predictor_;
  double pose_revision_=0;
  std::string pairing_source_="none";
  std::string state_="waiting_detection_height";
};
}
