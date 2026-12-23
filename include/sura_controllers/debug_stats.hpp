#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <limits>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "sura_msgs/msg/controller_debug.hpp"

namespace sura_controllers
{

// Execution time statistics of a controller, published once per second when debug.enabled
// is true. With debug disabled it does nothing.
class DebugStats
{
public:
  using DebugMsg = sura_msgs::msg::ControllerDebug;
  using TimePoint = std::chrono::steady_clock::time_point;

  void configure(
    rclcpp_lifecycle::LifecycleNode & node, bool enabled, const std::string & topic)
  {
    timer_.reset();
    publisher_.reset();
    enabled_ = enabled;
    clock_ = node.get_clock();
    controller_name_ = node.get_name();
    reset();

    if (enabled_) {
      publisher_ = node.create_publisher<DebugMsg>(topic, 10);
      timer_ = node.create_wall_timer(std::chrono::seconds(1), [this]() {publish();});
    }
  }

  void activate()
  {
    active_.store(true, std::memory_order_relaxed);
    reset();
  }

  void deactivate()
  {
    active_.store(false, std::memory_order_relaxed);
    publish();
  }

  void setChainedMode(bool chained_mode)
  {
    chained_mode_.store(chained_mode, std::memory_order_relaxed);
  }

  // Call at the beginning of update().
  TimePoint start() const
  {
    return enabled_ ? std::chrono::steady_clock::now() : TimePoint{};
  }

  // Call at the end of update().
  void record(const TimePoint & update_start, const rclcpp::Duration & period)
  {
    if (!enabled_) {
      return;
    }

    const auto elapsed = std::chrono::duration_cast<std::chrono::microseconds>(
      std::chrono::steady_clock::now() - update_start).count();
    const uint64_t elapsed_us = static_cast<uint64_t>(std::max<int64_t>(elapsed, 0));
    const uint64_t target_period_us = static_cast<uint64_t>(
      std::max<int64_t>(period.nanoseconds() / 1000, 0));

    desired_period_us_.store(target_period_us, std::memory_order_relaxed);
    cycle_count_.fetch_add(1, std::memory_order_relaxed);
    total_update_us_.fetch_add(elapsed_us, std::memory_order_relaxed);
    last_update_us_.store(elapsed_us, std::memory_order_relaxed);
    // record() is the only writer while the controller is active.
    if (elapsed_us > max_update_us_.load(std::memory_order_relaxed)) {
      max_update_us_.store(elapsed_us, std::memory_order_relaxed);
    }
    if (elapsed_us < min_update_us_.load(std::memory_order_relaxed)) {
      min_update_us_.store(elapsed_us, std::memory_order_relaxed);
    }
    if (target_period_us > 0 && elapsed_us > target_period_us) {
      deadline_miss_count_.fetch_add(1, std::memory_order_relaxed);
    }
  }

private:
  void reset()
  {
    desired_period_us_.store(0, std::memory_order_relaxed);
    cycle_count_.store(0, std::memory_order_relaxed);
    deadline_miss_count_.store(0, std::memory_order_relaxed);
    total_update_us_.store(0, std::memory_order_relaxed);
    last_update_us_.store(0, std::memory_order_relaxed);
    max_update_us_.store(0, std::memory_order_relaxed);
    min_update_us_.store(std::numeric_limits<uint64_t>::max(), std::memory_order_relaxed);
  }

  void publish()
  {
    if (!enabled_ || !publisher_) {
      return;
    }

    const uint64_t cycle_count = cycle_count_.load(std::memory_order_relaxed);
    const uint64_t total_update_us = total_update_us_.load(std::memory_order_relaxed);
    const uint64_t min_update_us = min_update_us_.load(std::memory_order_relaxed);

    DebugMsg msg;
    msg.header.stamp = clock_->now();
    msg.controller_name = controller_name_;
    msg.active = active_.load(std::memory_order_relaxed);
    msg.chained_mode = chained_mode_.load(std::memory_order_relaxed);
    msg.desired_period_us =
      static_cast<double>(desired_period_us_.load(std::memory_order_relaxed));
    msg.last_update_us = static_cast<double>(last_update_us_.load(std::memory_order_relaxed));
    msg.avg_update_us = cycle_count > 0 ?
      static_cast<double>(total_update_us) / static_cast<double>(cycle_count) : 0.0;
    msg.max_update_us = static_cast<double>(max_update_us_.load(std::memory_order_relaxed));
    msg.min_update_us = static_cast<double>(
      min_update_us == std::numeric_limits<uint64_t>::max() ? 0ULL : min_update_us);
    msg.deadline_miss_count = deadline_miss_count_.load(std::memory_order_relaxed);
    msg.cycle_count = cycle_count;
    publisher_->publish(msg);
  }

  bool enabled_{false};
  std::string controller_name_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Publisher<DebugMsg>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::atomic<bool> active_{false};
  std::atomic<bool> chained_mode_{false};
  std::atomic<uint64_t> desired_period_us_{0};
  std::atomic<uint64_t> cycle_count_{0};
  std::atomic<uint64_t> deadline_miss_count_{0};
  std::atomic<uint64_t> total_update_us_{0};
  std::atomic<uint64_t> last_update_us_{0};
  std::atomic<uint64_t> max_update_us_{0};
  std::atomic<uint64_t> min_update_us_{std::numeric_limits<uint64_t>::max()};
};

}  // namespace sura_controllers
