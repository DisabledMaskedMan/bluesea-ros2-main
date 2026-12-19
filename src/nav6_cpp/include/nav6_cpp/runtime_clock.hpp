#pragma once
#include "nav6_cpp/pose_prediction.hpp"
#include <mutex>
#include <algorithm>
namespace nav6_cpp {
// Only operation budgets use this clock. Telemetry and command TTL stay real.
class RuntimeClock {
 public:
  double now() const { return at(steady_seconds()); }
  double at(double real) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return real-total_-(paused_?std::max(0.,real-began_):0.);
  }
  void pause(double real) {
    std::lock_guard<std::mutex> lock(mutex_);
    if(!paused_) {paused_=true;began_=real;}
  }
  double resume(double real) {
    std::lock_guard<std::mutex> lock(mutex_);
    if(!paused_)return 0;
    const double elapsed=std::max(0.,real-began_);total_+=elapsed;paused_=false;return elapsed;
  }
  double began() const {std::lock_guard<std::mutex> lock(mutex_);return began_;}
  double total() const {std::lock_guard<std::mutex> lock(mutex_);return total_;}
 private:
  mutable std::mutex mutex_;
  bool paused_=false;
  double began_=0,total_=0;
};
}
