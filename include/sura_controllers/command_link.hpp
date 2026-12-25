#pragma once

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <iterator>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "realtime_tools/mutex.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"

#include "sura_controllers/update_turn.hpp"

namespace sura_controllers
{

// The controllers stay independent: each one keeps its own command topic, and anything
// (the arbitrator, teleop, a script...) can write to that topic at any moment.
//
// What these classes add is a direct path in memory for the commands that travel between
// two controllers of the same controller_manager. The upstream controller still publishes
// its topic, but the downstream one reads the value in the same control cycle instead of
// waiting for the message to go through DDS and the executor. Before reading it, the
// downstream controller lets the upstream one update (update_turn.hpp).

template<typename MessageT>
struct CommandSample
{
  MessageT message{};
  uint64_t sequence{0};
  int64_t stamp_ns{0};
};

inline int64_t commandClockNanoseconds()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

// Last command written to a topic from inside this process. One per topic name.
template<typename MessageT>
class CommandLink
{
public:
  static std::shared_ptr<CommandLink> get(const std::string & resolved_topic)
  {
    static std::mutex registry_mutex;
    static std::map<std::string, std::weak_ptr<CommandLink>> registry;

    std::lock_guard<std::mutex> lock(registry_mutex);
    auto link = registry[resolved_topic].lock();
    if (!link) {
      link = std::make_shared<CommandLink>();
      registry[resolved_topic] = link;
    }
    return link;
  }

  // Publishers whose messages also travel through this link.
  void addWriter(const rmw_gid_t & gid)
  {
    std::lock_guard<std::mutex> lock(writers_mutex_);
    writers_.push_back(gid);
  }

  bool isWriter(const rmw_gid_t & gid) const
  {
    std::lock_guard<std::mutex> lock(writers_mutex_);
    return std::any_of(
      writers_.begin(), writers_.end(), [&gid](const rmw_gid_t & writer) {
        return std::equal(std::begin(writer.data), std::end(writer.data), std::begin(gid.data));
      });
  }

  // Controllers that write to this link.
  void addTurn(const std::shared_ptr<UpdateTurn> & turn)
  {
    std::lock_guard<realtime_tools::prio_inherit_mutex> lock(mutex_);
    turns_.erase(
      std::remove_if(
        turns_.begin(), turns_.end(), [&turn](const std::weak_ptr<UpdateTurn> & other) {
          const auto locked = other.lock();
          return !locked || locked == turn;
        }),
      turns_.end());
    turns_.push_back(turn);
  }

  // Update the active writers that have not run yet in this control cycle.
  void runWriters(
    const controller_interface::ControllerInterfaceBase & reader,
    const rclcpp::Time & time, const rclcpp::Duration & period)
  {
    for (std::size_t index = 0; ; ++index) {
      std::shared_ptr<UpdateTurn> turn;
      {
        // Not held during the update: that controller writes to this link.
        std::lock_guard<realtime_tools::prio_inherit_mutex> lock(mutex_);
        if (index >= turns_.size()) {
          return;
        }
        turn = turns_[index].lock();
      }
      if (turn) {
        turn->runBefore(reader, time, period);
      }
    }
  }

  // Call it when the reader is activated: what the writers did until then does not count.
  void restartTurns()
  {
    std::lock_guard<realtime_tools::prio_inherit_mutex> lock(mutex_);
    for (const auto & weak_turn : turns_) {
      if (const auto turn = weak_turn.lock()) {
        turn->restart();
      }
    }
  }

  void write(const MessageT & message)
  {
    std::lock_guard<realtime_tools::prio_inherit_mutex> lock(mutex_);
    sample_.message = message;
    sample_.stamp_ns = commandClockNanoseconds();
    ++sample_.sequence;
  }

  CommandSample<MessageT> read() const
  {
    std::lock_guard<realtime_tools::prio_inherit_mutex> lock(mutex_);
    return sample_;
  }

private:
  // Writers and readers normally run in the same control thread, so it is never contended.
  mutable realtime_tools::prio_inherit_mutex mutex_;
  CommandSample<MessageT> sample_;
  std::vector<std::weak_ptr<UpdateTurn>> turns_;

  mutable std::mutex writers_mutex_;  // never taken in the control thread
  std::vector<rmw_gid_t> writers_;
};

// Command output of a controller: topic plus direct path.
template<typename MessageT>
class CommandOutput
{
public:
  void configure(
    controller_interface::ControllerInterfaceBase & controller, const std::string & topic,
    const std::shared_ptr<UpdateTurn> & turn)
  {
    auto & node = *controller.get_node();
    turn->configure(controller);
    publisher_ = node.create_publisher<MessageT>(topic, rclcpp::SystemDefaultsQoS());
    realtime_publisher_ =
      std::make_shared<realtime_tools::RealtimePublisher<MessageT>>(publisher_);
    link_ = CommandLink<MessageT>::get(publisher_->get_topic_name());
    link_->addWriter(publisher_->get_gid());
    link_->addTurn(turn);
  }

  // Real-time safe.
  void send(const MessageT & message)
  {
    if (!link_) {
      return;
    }
    link_->write(message);
    if (realtime_publisher_->trylock()) {
      realtime_publisher_->msg_ = message;
      realtime_publisher_->unlockAndPublish();
    }
  }

private:
  typename rclcpp::Publisher<MessageT>::SharedPtr publisher_;
  std::shared_ptr<realtime_tools::RealtimePublisher<MessageT>> realtime_publisher_;
  std::shared_ptr<CommandLink<MessageT>> link_;
};

// Command input of a controller. The last command received wins, wherever it comes from.
// A message from any other publisher is always applied for at least one control cycle, even
// if an upstream controller is writing on every cycle.
template<typename MessageT>
class CommandInput
{
public:
  void configure(rclcpp_lifecycle::LifecycleNode & node, const std::string & topic)
  {
    const auto resolved_topic =
      node.get_node_topics_interface()->resolve_topic_name(topic);
    link_ = CommandLink<MessageT>::get(resolved_topic);
    // The queue also receives the messages of the link writers. With a single place they would
    // overwrite the external ones before the callback reads them.
    subscription_ = node.create_subscription<MessageT>(
      topic, rclcpp::SystemDefaultsQoS().keep_last(10),
      [this](const typename MessageT::SharedPtr message, const rclcpp::MessageInfo & info)
      {
        // The commands of the link writers were already read in their own cycle.
        if (link_->isWriter(info.get_rmw_message_info().publisher_gid)) {
          return;
        }
        external_.writeFromNonRT(
          CommandSample<MessageT>{*message, ++received_, commandClockNanoseconds()});
      });
  }

  // Call it from on_activate. Commands received while the controller was inactive are
  // sorted by arrival time.
  void activate()
  {
    if (link_) {
      link_->restartTurns();
    }
    just_activated_ = true;
  }

  // Forget every command received so far. It can replace activate() in on_activate.
  void clear()
  {
    if (link_) {
      link_->restartTurns();
      seen_external_ = external_.readFromRT()->sequence;
      seen_local_ = link_->read().sequence;
    }
    has_command_ = false;
    just_activated_ = false;
  }

  // Real-time safe. Returns nullptr until the first command arrives. `reader` is the
  // controller that calls it, with the arguments of its update.
  const MessageT * read(
    const controller_interface::ControllerInterfaceBase & reader,
    const rclcpp::Time & time, const rclcpp::Duration & period)
  {
    if (!link_) {
      return nullptr;
    }

    link_->runWriters(reader, time, period);

    const CommandSample<MessageT> & external = *external_.readFromRT();
    const CommandSample<MessageT> local = link_->read();
    const bool external_is_new = external.sequence != seen_external_;
    const bool local_is_new = local.sequence != seen_local_;
    const bool local_is_later =
      just_activated_ && local_is_new && local.stamp_ns > external.stamp_ns;

    if (external_is_new && !local_is_later) {
      command_ = external.message;
      has_command_ = true;
    } else if (local_is_new) {
      command_ = local.message;
      has_command_ = true;
    }

    seen_external_ = external.sequence;
    seen_local_ = local.sequence;
    just_activated_ = false;
    return has_command_ ? &command_ : nullptr;
  }

private:
  typename rclcpp::Subscription<MessageT>::SharedPtr subscription_;
  std::shared_ptr<CommandLink<MessageT>> link_;
  realtime_tools::RealtimeBuffer<CommandSample<MessageT>> external_;
  uint64_t received_{0};  // only touched by the subscription callback

  MessageT command_{};
  uint64_t seen_external_{0};
  uint64_t seen_local_{0};
  bool has_command_{false};
  bool just_activated_{false};
};

}  // namespace sura_controllers
