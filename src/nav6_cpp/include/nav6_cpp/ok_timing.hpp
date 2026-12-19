#pragma once
#include <cstdint>
#include <mutex>
#include <optional>
namespace nav6_cpp {
// Explicit timestamps let tests exercise clock and publication outcomes without ROS.
class OkTiming {
 public:
  struct Snapshot { double elapsed_s;std::uint32_t sent,failed; };
  void begin(double received) {std::lock_guard<std::mutex> lock(mutex_);start_=received;next_=received+1;sent_=failed_=0;active_=true;}
  std::optional<Snapshot> tick(double now) {
    std::lock_guard<std::mutex> lock(mutex_);
    if(!active_ || now<next_)return {};
    next_=start_+static_cast<unsigned long long>(now-start_)+1;
    return snapshot(now);
  }
  std::optional<Snapshot> published(double now) {
    std::lock_guard<std::mutex> lock(mutex_);if(!active_)return {};++sent_;return snapshot(now);
  }
  void publish_failed() {std::lock_guard<std::mutex> lock(mutex_);if(active_)++failed_;}
  std::optional<Snapshot> finish(double now) {
    std::lock_guard<std::mutex> lock(mutex_);if(!active_)return {};active_=false;return snapshot(now);
  }
 private:
  Snapshot snapshot(double now) const {return {now-start_,sent_,failed_};}
  std::mutex mutex_;double start_=0,next_=0;std::uint32_t sent_=0,failed_=0;bool active_=false;
};
}
