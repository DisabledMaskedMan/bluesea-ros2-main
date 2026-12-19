#include "nav6_cpp/ros_interface.hpp"
#include <cstdio>
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  int result = 0;
  try { rclcpp::spin(std::make_shared<nav6_cpp::Nav6Node>()); }
  catch (const std::exception &e) { std::fprintf(stderr, "nav6: %s\n", e.what()); result = 1; }
  rclcpp::shutdown();
  return result;
}
