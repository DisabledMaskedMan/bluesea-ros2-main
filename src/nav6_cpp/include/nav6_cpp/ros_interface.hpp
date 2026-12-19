#pragma once
#include "nav6_cpp/config.hpp"
#include "nav6_cpp/ok_timing.hpp"
#include "nav6_cpp/detection.hpp"
#include "nav6_cpp/perception.hpp"
#include "nav6_cpp/motion_control.hpp"
#include "nav6_cpp/webserver.hpp"
#include "nav6_cpp/action/roundtrip.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/bool.hpp>
namespace nav6_cpp {
class Nav6Node : public rclcpp::Node {
 public:
  Nav6Node();
  ~Nav6Node() override;
 private:
  using Roundtrip=nav6_cpp::action::Roundtrip;
  std::string state_json(bool snapshot=false) const;
  void publish_roundtrip_done(std::uint32_t cycle,bool topic_timing=false);
  void finish_topic_timing(const char *result);
  void publish_person_detect(bool value,const std::string &phase,double distance_m);
  OkTiming ok_timing_;
  Config config_;
  std::unique_ptr<Detection> detection_;
  std::unique_ptr<Perception> perception_;
  std::unique_ptr<MotionControl> motion_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr trigger_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr roundtrip_done_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr person_detect_;
  rclcpp::TimerBase::SharedPtr timer_,ok_timer_;
  rclcpp_action::Server<Roundtrip>::SharedPtr action_;
  std::unique_ptr<WebServer> web_;
};
}
