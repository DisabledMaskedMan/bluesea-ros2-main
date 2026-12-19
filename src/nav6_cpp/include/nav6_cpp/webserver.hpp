#pragma once
#include "nav6_cpp/config.hpp"
#include <functional>
#include <memory>
#include <string>
namespace nav6_cpp {
class WebServer {
 public:
  using State = std::function<std::string(bool)>;
  using Health = std::function<bool()>;
  WebServer(const Config::Web &config, State state, Health health);
  ~WebServer();
  WebServer(const WebServer &) = delete;
  WebServer &operator=(const WebServer &) = delete;
 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}
