#pragma once

#include <array>
#include <atomic>
#include <memory>
#include <string>

#include "controller_interface/controller_interface.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "sura_controllers/command_link.hpp"
#include "sura_controllers/debug_stats.hpp"
#include "sura_controllers/navigation_input.hpp"
#include "sura_msgs/msg/navigator.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace sura_controllers::usv
{

class PositionHoldController : public controller_interface::ControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override;

  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::return_type update(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

private:
  using NavigatorMsg = sura_msgs::msg::Navigator;
  using PoseStampedMsg = geometry_msgs::msg::PoseStamped;
  using TwistMsg = geometry_msgs::msg::Twist;
  using Float64MultiArrayMsg = std_msgs::msg::Float64MultiArray;
  using MarkerArrayMsg = visualization_msgs::msg::MarkerArray;

  struct ActiveTarget
  {
    double x{0.0};
    double y{0.0};
    double yaw{0.0};
  };

  static double normalizeAngle(double angle);
  static double clampAbs(double value, double limit);
  static double yawFromPose(const geometry_msgs::msg::Pose & pose);
  static geometry_msgs::msg::Quaternion quaternionFromYaw(double yaw);

  bool setActiveTarget(double x, double y, double yaw, bool hold_current_position);
  void publishCurrentSetpoint(const rclcpp::Time & stamp);
  void publishThresholdMarkers();
  void publishTelemetry(
    const TwistMsg & command,
    const std::array<double, 6> & control_terms);

  rclcpp::Subscription<PoseStampedMsg>::SharedPtr setpoint_sub_;
  rclcpp::Subscription<TwistMsg>::SharedPtr feedforward_sub_;
  rclcpp::Subscription<TwistMsg>::SharedPtr reposition_feedforward_sub_;
  rclcpp::Publisher<PoseStampedMsg>::SharedPtr setpoint_pub_;
  rclcpp::Publisher<TwistMsg>::SharedPtr output_pub_;
  rclcpp::Publisher<Float64MultiArrayMsg>::SharedPtr pid_terms_pub_;
  rclcpp::Publisher<MarkerArrayMsg>::SharedPtr threshold_marker_pub_;

  std::shared_ptr<realtime_tools::RealtimePublisher<PoseStampedMsg>> setpoint_rt_pub_;
  std::shared_ptr<UpdateTurn> update_turn_{std::make_shared<UpdateTurn>()};
  CommandOutput<TwistMsg> body_velocity_output_;
  std::shared_ptr<realtime_tools::RealtimePublisher<TwistMsg>> output_rt_pub_;
  std::shared_ptr<realtime_tools::RealtimePublisher<Float64MultiArrayMsg>> pid_terms_rt_pub_;

  NavigationInput navigation_;
  realtime_tools::RealtimeBuffer<std::shared_ptr<PoseStampedMsg>> setpoint_buffer_;
  realtime_tools::RealtimeBuffer<std::shared_ptr<TwistMsg>> feedforward_buffer_;
  realtime_tools::RealtimeBuffer<std::shared_ptr<TwistMsg>> reposition_feedforward_buffer_;

  std::string navigator_topic_{"navigator/navigation"};
  std::string setpoint_topic_{"position_hold/setpoint"};
  std::string feedforward_topic_{"position_hold/feedforward"};
  std::string reposition_feedforward_topic_{"position_hold/reposition_feedforward"};
  std::string body_velocity_setpoint_topic_{"body_velocity/setpoint"};
  std::string output_topic_{"position_hold/output"};
  std::string pid_terms_topic_{"position_hold/pid_terms"};
  std::string threshold_markers_topic_{"position_hold/threshold_markers"};
  std::string setpoint_frame_id_{"world_ned"};

  double kp_position_{0.0};
  double kp_yaw_{0.0};
  double max_linear_speed_{0.0};
  double max_angular_speed_{0.0};
  double position_hold_radius_{0.0};
  double slow_down_radius_{0.0};
  double heading_error_stop_{0.0};
  double reverse_distance_threshold_{0.0};
  double max_reverse_speed_{0.0};
  double position_release_radius_{0.60};
  double hold_position_deadband_{0.12};
  double hold_yaw_deadband_{0.12};
  double hold_kp_position_{0.25};
  double hold_kp_yaw_{0.6};
  double hold_max_linear_speed_{0.05};
  double hold_max_angular_speed_{0.10};
  double linear_feedforward_threshold_{1e-3};
  double angular_feedforward_threshold_{1e-3};
  double feedforward_timeout_{0.25};

  ActiveTarget active_target_{};
  std::string active_target_frame_id_{"world_ned"};
  DebugStats debug_stats_;
  bool has_active_target_{false};
  bool holding_current_position_{false};
  bool feedforward_active_{false};
  bool reposition_feedforward_active_{false};

  std::atomic<bool> new_setpoint_requested_{false};
  std::atomic<int64_t> last_feedforward_time_ns_{0};
  std::atomic<int64_t> last_reposition_feedforward_time_ns_{0};
};

}  // namespace sura_controllers::usv
