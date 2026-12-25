#pragma once

#include <atomic>

#include "controller_interface/controller_interface_base.hpp"
#include "rclcpp/rclcpp.hpp"

namespace sura_controllers
{

// Since ROS 2 Jazzy the controller manager does not update the controllers in the order in
// which they were loaded. If a controller is updated before the one that commands it, the
// command waits for the next control cycle.
//
// With this class, a controller that is about to read its command first asks the controller
// that writes it to update. When the controller manager reaches the writer in that same
// cycle, it finds that its turn has already passed. Each controller still runs once per cycle.
//
// Everything runs in the control thread, except configure().
class UpdateTurn
{
public:
  using ReturnType = controller_interface::return_type;

  void configure(controller_interface::ControllerInterfaceBase & controller)
  {
    active_ = false;
    controller_ = &controller;
    update_rate_ = controller.get_update_rate();
    is_async_ = controller.is_async();
  }

  // Call them at the end of a successful on_activate and at the start of on_deactivate.
  void activate()
  {
    ran_ = Ran::No;
    active_ = true;
  }
  void deactivate() {active_ = false;}

  // --- For the controller itself ---

  // True if this is the call of the controller manager and a reader already requested the
  // update of this cycle.
  bool passed() const {return ran_ == Ran::ForReader && !running_for_reader_;}

  // Call it when passed() is true, instead of updating.
  ReturnType finish()
  {
    ran_ = Ran::No;
    return result_;
  }

  // Call it at the beginning of the update.
  void start()
  {
    if (!running_for_reader_) {
      ran_ = Ran::ForManager;
    }
  }

  // --- For the reader of its commands ---

  // The reader starts now, so an update that nobody was waiting for must not count.
  void restart() {ran_ = Ran::No;}

  void runBefore(
    const controller_interface::ControllerInterfaceBase & reader,
    const rclcpp::Time & time, const rclcpp::Duration & period)
  {
    // An inactive controller may be being destroyed: do not touch it.
    if (!active_ || is_async_ || reader.is_async() || reader.get_update_rate() != update_rate_) {
      return;
    }
    if (ran_ == Ran::ForManager) {
      ran_ = Ran::No;
      return;
    }
    if (ran_ == Ran::ForReader) {
      return;
    }

    ran_ = Ran::ForReader;
    running_for_reader_ = true;
    try {
      result_ = controller_->update(time, period);
    } catch (...) {
      running_for_reader_ = false;
      ran_ = Ran::No;
      throw;
    }
    running_for_reader_ = false;
  }

private:
  enum class Ran { No, ForManager, ForReader };

  controller_interface::ControllerInterfaceBase * controller_{nullptr};
  unsigned int update_rate_{0};
  bool is_async_{false};
  std::atomic<bool> active_{false};

  Ran ran_{Ran::No};
  bool running_for_reader_{false};
  ReturnType result_{ReturnType::OK};
};

}  // namespace sura_controllers
