#pragma once

#include <array>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "controller_interface/chainable_controller_interface.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/wrench.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "realtime_tools/mutex.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "sura_controllers/command_link.hpp"
#include "sura_controllers/debug_stats.hpp"
#include "sura_controllers/navigation_input.hpp"
#include "sura_msgs/msg/navigator.hpp"

namespace sura_controllers::usv
{

class BodyVelocityController : public controller_interface::ChainableControllerInterface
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

protected:
  std::vector<hardware_interface::CommandInterface> on_export_reference_interfaces() override;

  bool on_set_chained_mode(bool chained_mode) override;

  controller_interface::return_type update_reference_from_subscribers(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

  controller_interface::return_type update_and_write_commands(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

private:
  using TwistMsg = geometry_msgs::msg::Twist;
  using WrenchMsg = geometry_msgs::msg::Wrench;
  using Float64MultiArrayMsg = std_msgs::msg::Float64MultiArray;
  using NavigatorMsg = sura_msgs::msg::Navigator;

  rcl_interfaces::msg::SetParametersResult parametersCallback(
    const std::vector<rclcpp::Parameter> & params);
  void publishTelemetry(
    const WrenchMsg & wrench,
    const std::array<double, 6> & pid_terms);

  rclcpp::Publisher<WrenchMsg>::SharedPtr output_pub_;
  rclcpp::Publisher<Float64MultiArrayMsg>::SharedPtr pid_terms_pub_;
  std::shared_ptr<UpdateTurn> update_turn_{std::make_shared<UpdateTurn>()};
  CommandOutput<WrenchMsg> feedforward_output_;
  std::shared_ptr<realtime_tools::RealtimePublisher<WrenchMsg>> output_rt_pub_;
  std::shared_ptr<realtime_tools::RealtimePublisher<Float64MultiArrayMsg>> pid_terms_rt_pub_;

  CommandInput<TwistMsg> setpoint_input_;
  NavigationInput navigation_;

  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;

  std::string setpoint_topic_{"body_velocity/setpoint"};
  std::string navigator_topic_{"/navigator_msg"};
  std::string feedforward_topic_{"body_force/command"};
  std::string output_topic_{"body_velocity/output"};
  std::string pid_terms_topic_{"body_velocity/pid_terms"};

  std::vector<std::string> reference_interface_names_;

  double kp_u_{0.0};
  double ki_u_{0.0};
  double kd_u_{0.0};
  double integral_limit_u_{0.0};
  double max_force_x_{0.0};

  double kp_r_{0.0};
  double ki_r_{0.0};
  double kd_r_{0.0};
  double integral_limit_r_{0.0};

  double integral_u_{0.0};
  double integral_r_{0.0};

  double prev_error_u_{0.0};
  double prev_error_r_{0.0};

  DebugStats debug_stats_;
  // Gains can be changed from the parameter service while update() is running.
  realtime_tools::prio_inherit_mutex gains_mutex_;
  bool first_update_{true};
};

}  // namespace sura_controllers::usv
