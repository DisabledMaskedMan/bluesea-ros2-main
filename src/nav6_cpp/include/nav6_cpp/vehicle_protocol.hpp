#pragma once
#include "nav6_cpp/geometry.hpp"
#include <yaml-cpp/yaml.h>
#include <functional>
#include <array>
#include <vector>
#include <memory>
#include <string>
#include <stdexcept>
namespace nav6_cpp {
struct TransportError : std::runtime_error { using std::runtime_error::runtime_error; };
class WebSocketChannel {
 public:
  using Matcher = std::function<bool(const YAML::Node &)>;
  explicit WebSocketChannel(const std::string &url, double timeout);
  ~WebSocketChannel();
  // Exactly one send. A timeout closes the channel; it is never retried here.
  YAML::Node request(const std::string &payload, Matcher matcher, double timeout);
  void send(const std::string &payload, double timeout);
 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
struct VehicleSample {
  Pose pose{};
  std::string map_name;
  double height=0, linear=0, angular=0, requested=0, received=0, height_received=0;
  double status_requested=0, status_received=0;
  double pose_requested=0, pose_received=0;
  double height_requested=0;
  // 0x20 = [signed wheel speed m/s, steering rad, fork height m].
  std::array<double,3> motion_feedback{};
  double motion_requested=0,motion_received=0;
  bool pose_only=false;  // TABLE telemetry contains only a measured pose.
  bool has_motion_feedback=false;
  bool has_contact_feedback=false;
  unsigned contact_input=0;
  double contact_requested=0,contact_received=0;
  bool movement=false;
  YAML::Node status;
};
class TableClient {
 public:
  using RpcObserver=std::function<void(const std::string &,const std::string &)>;
  TableClient(std::string url, double timeout, bool writes_allowed = false, RpcObserver observer={}, std::string channel_name="control");
  YAML::Node status(bool control=false, double timeout=-1);
  void set_timeout(double timeout);
  double timeout() const { return timeout_; }
  double read_float(const std::string &address);
  std::vector<double> read_floats(const std::string &address, int length);
  std::array<double,3> read_pose();
  VehicleSample read_feedback();
  static VehicleSample decode_feedback(const YAML::Node &reply);
  unsigned read_u8(const std::string &address);
  unsigned read_u16(const std::string &address);
  void write_float(const std::string &address, double value);
  void write_u8(const std::string &address, unsigned value);
  void write_u16(const std::string &address, unsigned value);
  void soft_stop();
  void cancel_route();
  void stage_return(const Pose &start,const Pose &goal,double height,double speed);
  VehicleSample sample(bool safety=true, double status_timeout=-1, double height_timeout=-1, double deadline=0);
  static VehicleSample decode_status(const YAML::Node &status);
  static void check_idle(const YAML::Node &control);
  static void check_status(const YAML::Node &status);
  static bool soft_pause_active(const YAML::Node &status);
  static YAML::Node without_soft_pause(const YAML::Node &status);
 private:
  YAML::Node request(const std::string &payload,WebSocketChannel::Matcher matcher,double timeout);
  YAML::Node values(const std::string &address, int length, const char *type);
  void write(const std::string &rows);
  std::string url_;
  double timeout_;
  bool writes_allowed_;
  std::unique_ptr<WebSocketChannel> channel_;
  RpcObserver observer_;
  std::string channel_name_;
};
std::string drive_payload(double speed,double steering,double steering_rate);
}
