#pragma once
#include "nav6_cpp/mission.hpp"
#include "nav6_cpp/person_detect.hpp"
#include "nav6_cpp/runtime_clock.hpp"
#include <atomic>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <condition_variable>
#include <mutex>
#include <optional>
#include <thread>
namespace nav6_cpp {
using SampleObserver=std::function<void(const VehicleSample &)>;
using EventLogger=std::function<void(const std::string &,const std::string &)>;
class BatchSafety {
 public:
  explicit BatchSafety(const Config &config);
  bool candidate(const YAML::Node &status) const;
  void baseline(const std::vector<VehicleSample> &samples);
  void check(const YAML::Node &status);
  void observe(const YAML::Node &status);
 private:
  YAML::Node guards_;
  std::string map_;
  bool established_=false,allowed_=false,revoked_=false;
};
struct RouteSample { VehicleSample vehicle; unsigned state=0,fault1=0,fault2=0; };
struct ReturnResult {
  bool controller_completed=false,stop_verified=false;
  std::optional<VehicleSample> sample;
};
// One task owns a session. Read RPCs can reconnect; actuator writes are sent once.
class VehicleSession {
 public:
  VehicleSession(const Config &config,BatchSafety &safety,std::atomic<bool> &cancel,
                 SampleObserver observer,EventLogger logger,bool writes,
                 PersonDetectNotifier person_detect={});
  ~VehicleSession();
  VehicleSample read(double deadline=0,bool safety=true);
  VehicleSample moving_read();
  void pause_observer(std::function<void(bool,double,double)> observer) {pause_observer_=std::move(observer);}
  void enable_soft_pause() {pause_enabled_=true;}
  double runtime_now() const {return runtime_clock_.now();}
  std::uint64_t pause_generation() const {return pause_epoch_;}
  VehicleSample recover_feedback(Mission &mission);
  RouteSample route_read(double deadline=0,bool safety=true);
  VehicleSample stationary(bool establish_baseline=false);
  void idle(double deadline=0);
  void prepare(const YAML::Node &profile,bool pickup,bool release_collision=true);
  VehicleSample startup_height();
  void start_drive();
  void command(double speed,double steering,double rate);
  void zero(bool center=false);
  void initialize_prediction(const VehicleSample &stationary_sample);
  VehicleSample lower(const VehicleSample &sample);
  std::shared_ptr<PosePredictor> predictor() const { return config_.mission["pose_prediction"]["enabled"].as<int>()?predictor_:nullptr; }
  PoseEstimate estimate(double now) const;
  VehicleSample finish_pickup(const Mission &mission,const std::function<void(const std::string &)> &phase={});
  ReturnResult return_to(const VehicleSample &origin,const VehicleSample &pickup,
                         const std::vector<Pose> &outbound,double extra_distance,
                         const std::function<void(double)> &progress);
  std::vector<Pose> finish_outbound_trajectory(const VehicleSample &origin,const VehicleSample &pickup);
  void abort();
  bool stopped(const VehicleSample &sample) const;
  bool stop_confirmed() const { return stop_confirmed_.load(); }
 private:
  ReturnResult return_table_direct(const VehicleSample &origin,const VehicleSample &pickup,const std::function<void(double)> &progress);
  VehicleSample return_remote_direct(const VehicleSample &origin,const VehicleSample &pickup,const std::vector<Pose> &outbound,
                                    double extra_distance,const std::function<void(double)> &progress);
  void check_cancel();
  void wait(double seconds,bool cancellable=true);
  void pause_checkpoint();
  void observe_soft_pause(const YAML::Node &status,double received);
  void table_status_loop();
  YAML::Node pause_status(double &requested,double &received);
  void connect(double timeout=0);
  void retry_read(const std::function<void()> &operation,double deadline,bool cancellable=true,bool reconnect=true);
  void stop_drive();
  VehicleSample confirm_stop(double deadline,bool route=false,double since=0,double duration=0,bool safety=true,bool release=true);
  void invalidate_stop(const std::string &reason,bool clear_samples=true);
  bool reuse_stop(VehicleSample &sample);
  void verify_pickup(const VehicleSample &sample,const Pose &goal) const;
  VehicleSample require_stationary(double deadline,bool safety=true);
  VehicleSample restore(bool safety=true,bool route=false,const std::function<void(const VehicleSample &)> &verify={});
  VehicleSample restoration_stop(double deadline,bool safety,bool route,const std::function<void(const VehicleSample &)> &verify);
  void write_parameter(const std::string &address,double value,double deadline,bool integer=false,bool cancellable=true);
  void verify_lowered(const VehicleSample &sample) const;
  void verify_lifted(const VehicleSample &sample) const;
  VehicleSample pickup_lift(const Pose &goal);
  void collision(unsigned value);
  void notify_person_detect(bool value,const std::string &phase,double distance_m=std::numeric_limits<double>::quiet_NaN());
  double remaining(double deadline) const;
  void set_timeout(double deadline,double maximum);
  void check_background() const;
  VehicleSample read_direct(double deadline=0,bool safety=true);
  void start_feedback();
  void stop_feedback();
  void feedback_loop();
  void motion_feedback_loop();
  void merge_feedback_locked();
  RouteSample table_controller_read(double deadline,bool faults=true);
  void table_controller_idle(double deadline,bool faults,bool cancellable);
  void restore_table_parameters(double deadline,bool cancellable);
  void start_table_pose();
  void table_pose_loop();
  std::optional<VehicleSample> table_pose() const;
  Config config_;
  YAML::Node hardware_,route_,guards_;
  BatchSafety &safety_;
  std::atomic<bool> &cancel_;
  SampleObserver observer_;
  EventLogger log_;
  PersonDetectNotifier person_detect_;
  bool writes_,owned_=false,dirty_=false,collision_dirty_=false,route_owned_=false;
  std::atomic<bool> stop_confirmed_{false};
  bool finished_=false,lower_sent_=false,table_execution_=false;
  std::optional<VehicleSample> table_pose_sample_;
  enum class ForkPhase { PickupLow, PickupLift, ReturnHold };
  ForkPhase fork_phase_=ForkPhase::PickupLow;
  std::optional<double> lower_initial_,height_reference_;
  std::string map_;
  std::map<std::string,double> backup_;
  std::map<std::string,double> uncertain_parameter_writes_;
  std::shared_ptr<PosePredictor> predictor_;
  std::unique_ptr<TableClient> table_;
  std::unique_ptr<TableClient> feedback_table_;
  std::unique_ptr<TableClient> motion_table_;
  mutable std::mutex table_mutex_;
  mutable std::mutex feedback_mutex_;
  std::condition_variable feedback_cv_;
  std::optional<VehicleSample> feedback_sample_,status_sample_,motion_sample_;
  struct StopProof { double since=0,first=0,last=0,status_requested=0,status_received=0; std::size_t count=0; std::uint64_t epoch=0; std::string map; Pose pose{}; };
  std::optional<StopProof> stop_proof_;
  std::deque<std::pair<double,double>> stopped_motion_samples_;
  std::uint64_t stop_epoch_=0;
  std::string feedback_error_;
  std::thread feedback_thread_,motion_thread_;
  std::atomic<bool> feedback_stop_{false};
  std::unique_ptr<WebSocketChannel> drive_;
  mutable std::mutex drive_mutex_;
  std::thread sender_;
  std::atomic<bool> sender_stop_{false};
  double last_status_poll_=0;
  std::uint64_t status_request_count_=0;
  double last_zero_request_=0,last_send_time_=0,last_wheel_speed_=0;
  std::uint64_t drive_command_sequence_=0;
  bool feedback_hold_=false;
  std::atomic<bool> remote_return_{false},record_outbound_{false};
  std::vector<Pose> outbound_trajectory_;
  std::optional<Pose> pickup_contact_pose_;
  double pickup_extra_distance_=0;
  double desired_speed_=0,desired_steering_=0,desired_rate_=0,expires_=0;
  std::string background_error_;
  RuntimeClock runtime_clock_;
  std::atomic<bool> pause_enabled_{false},soft_pause_hold_{false};
  bool handling_pause_=false,reacquiring_stop_=false;
  std::atomic<bool> aborting_{false};
  std::function<void(bool,double,double)> pause_observer_;
  std::uint64_t pause_epoch_=0;
  double pause_resumed_=0;
  double pause_signal_received_=0;
  std::optional<YAML::Node> table_status_;
  double table_status_requested_=0,table_status_received_=0;
  std::string table_status_error_;
  bool table_paused_idle_=false;
  bool table_route_completed_=false;
  double table_resume_deadline_=0;
};
class LiveSessionLock {
 public:
  explicit LiveSessionLock(const std::string &original_project);
  ~LiveSessionLock();
 private:
  std::vector<int> files_;
};
// Uses independent real feedback timestamps, never the command estimate.
bool lowering_feedback_fresh(const VehicleSample &sample,double now,double max_age);
std::string sample_json(const VehicleSample &sample);
}
