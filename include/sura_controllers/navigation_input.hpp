#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "sura_msgs/msg/navigator.hpp"

namespace sura_controllers
{

// Navigation subscription shared by the controllers. If navigation stops for longer than
// kTimeout, lost() is true and the controller must command zero; it resumes by itself as
// soon as a new message arrives.
class NavigationInput
{
public:
  using NavigatorMsg = sura_msgs::msg::Navigator;

  static constexpr std::chrono::milliseconds kTimeout{500};

  void configure(rclcpp_lifecycle::LifecycleNode & node, const std::string & topic)
  {
    logger_ = node.get_logger();
    subscription_ = node.create_subscription<NavigatorMsg>(
      topic, rclcpp::SystemDefaultsQoS(),
      [this](const NavigatorMsg::SharedPtr message)
      {
        buffer_.writeFromNonRT(message);
        last_message_ns_.store(steadyNanoseconds(), std::memory_order_release);
      });
  }

  // Real-time safe. Returns nullptr until the first message arrives.
  const NavigatorMsg * read()
  {
    const auto * message = buffer_.readFromRT();
    return message && *message ? message->get() : nullptr;
  }

  // Real-time safe. Only meaningful once read() has returned a message.
  bool lost()
  {
    const int64_t age_ns =
      steadyNanoseconds() - last_message_ns_.load(std::memory_order_acquire);
    const bool is_lost =
      age_ns > std::chrono::duration_cast<std::chrono::nanoseconds>(kTimeout).count();

    if (is_lost && !was_lost_) {
      RCLCPP_WARN(
        logger_, "No navigation for more than %.1f s: commanding zero until it returns.",
        std::chrono::duration<double>(kTimeout).count());
    } else if (!is_lost && was_lost_) {
      RCLCPP_WARN(logger_, "Navigation is back: control resumed.");
    }
    was_lost_ = is_lost;
    return is_lost;
  }

private:
  static int64_t steadyNanoseconds()
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  rclcpp::Logger logger_{rclcpp::get_logger("navigation_input")};
  rclcpp::Subscription<NavigatorMsg>::SharedPtr subscription_;
  realtime_tools::RealtimeBuffer<std::shared_ptr<NavigatorMsg>> buffer_;
  std::atomic<int64_t> last_message_ns_{0};
  bool was_lost_{false};
};

}  // namespace sura_controllers
