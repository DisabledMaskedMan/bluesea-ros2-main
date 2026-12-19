#include "nav6_cpp/config.hpp"
#include "nav6_cpp/detection.hpp"
#include "nav6_cpp/webserver.hpp"
#include <atomic>
#include <chrono>
#include <csignal>
#include <iostream>
#include <thread>
namespace { volatile std::sig_atomic_t stop_requested = 0; void stop(int) { stop_requested = 1; } }
int main(int argc, char **argv) {
  if (argc != 3) { std::cerr << "usage: nav6_shadow_probe CONFIG WEB_DIRECTORY\n"; return 2; }
  try {
    auto config = nav6_cpp::Config::load(argv[1]);
    config.web.static_root = argv[2];
    nav6_cpp::Detection detection(config.detection, config.lidar);
    const auto ros_now = [] { return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count(); };
    nav6_cpp::WebServer web(config.web,
      [&](bool snapshot) { return detection.state_json(ros_now(), nav6_cpp::steady_seconds(), snapshot); },
      [&] { return detection.healthy(ros_now(), nav6_cpp::steady_seconds()); });
    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);
    std::cout << "shadow probe: HTTP only, no ROS/vehicle connection" << std::endl;
    while (!stop_requested) std::this_thread::sleep_for(std::chrono::milliseconds(50));
  } catch (const std::exception &e) { std::cerr << e.what() << '\n'; return 1; }
  return 0;
}
