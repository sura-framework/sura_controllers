#include "sura_controllers/usv/body_velocity_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "pluginlib/class_list_macros.hpp"

namespace sura_controllers::usv
{

void BodyVelocityController::publishTelemetry(
  const WrenchMsg & wrench,
  const std::array<double, 6> & pid_terms)
{
  feedforward_output_.send(wrench);

  if (output_rt_pub_ && output_pub_->get_subscription_count() > 0 &&
    output_rt_pub_->trylock())
  {
    output_rt_pub_->msg_ = wrench;
    output_rt_pub_->unlockAndPublish();
  }

  if (pid_terms_rt_pub_ && pid_terms_pub_->get_subscription_count() > 0 &&
    pid_terms_rt_pub_->trylock())
  {
    auto & data = pid_terms_rt_pub_->msg_.data;
    for (size_t i = 0; i < pid_terms.size(); ++i) {
      data[i] = pid_terms[i];
    }
    pid_terms_rt_pub_->unlockAndPublish();
  }
}

controller_interface::CallbackReturn BodyVelocityController::on_init()
{
  try {
    auto_declare<std::string>("setpoint_topic", "body_velocity/setpoint");
    auto_declare<std::string>("navigator_topic", "/navigator_msg");
    auto_declare<std::string>("feedforward_topic", "body_force/command");
    auto_declare<std::string>("output_topic", "body_velocity/output");
    auto_declare<std::string>("pid_terms_topic", "body_velocity/pid_terms");

    auto_declare<double>("kp_u", 0.0);
    auto_declare<double>("ki_u", 0.0);
    auto_declare<double>("kd_u", 0.0);
    auto_declare<double>("integral_limit_u", 0.0);
    auto_declare<double>("max_force_x", 0.0);

    auto_declare<double>("kp_r", 0.0);
    auto_declare<double>("ki_r", 0.0);
    auto_declare<double>("kd_r", 0.0);
    auto_declare<double>("integral_limit_r", 0.0);
    auto_declare<bool>("debug.enabled", false);
    auto_declare<std::string>("debug.topic", "debug");

    reference_interface_names_ = {
      "linear.x",
      "angular.z"
    };
    reference_interfaces_.resize(
      reference_interface_names_.size(),
      std::numeric_limits<double>::quiet_NaN());
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Exception in on_init: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
BodyVelocityController::command_interface_configuration() const
{
  return {
    controller_interface::interface_configuration_type::NONE
  };
}

controller_interface::InterfaceConfiguration
BodyVelocityController::state_interface_configuration() const
{
  return {
    controller_interface::interface_configuration_type::NONE
  };
}

controller_interface::CallbackReturn BodyVelocityController::on_configure(
  const rclcpp_lifecycle::State &)
{
  setpoint_topic_ = get_node()->get_parameter("setpoint_topic").as_string();
  navigator_topic_ = get_node()->get_parameter("navigator_topic").as_string();
  feedforward_topic_ = get_node()->get_parameter("feedforward_topic").as_string();
  output_topic_ = get_node()->get_parameter("output_topic").as_string();
  pid_terms_topic_ = get_node()->get_parameter("pid_terms_topic").as_string();

  kp_u_ = get_node()->get_parameter("kp_u").as_double();
  ki_u_ = get_node()->get_parameter("ki_u").as_double();
  kd_u_ = get_node()->get_parameter("kd_u").as_double();
  integral_limit_u_ = get_node()->get_parameter("integral_limit_u").as_double();
  max_force_x_ = get_node()->get_parameter("max_force_x").as_double();

  kp_r_ = get_node()->get_parameter("kp_r").as_double();
  ki_r_ = get_node()->get_parameter("ki_r").as_double();
  kd_r_ = get_node()->get_parameter("kd_r").as_double();
  integral_limit_r_ = get_node()->get_parameter("integral_limit_r").as_double();

  setpoint_input_.configure(*get_node(), setpoint_topic_);

  navigation_.configure(*get_node(), navigator_topic_);

  feedforward_output_.configure(*this, feedforward_topic_, update_turn_);
  output_pub_ = get_node()->create_publisher<WrenchMsg>(
    output_topic_, rclcpp::SystemDefaultsQoS());
  output_rt_pub_ =
    std::make_shared<realtime_tools::RealtimePublisher<WrenchMsg>>(output_pub_);
  pid_terms_pub_ = get_node()->create_publisher<Float64MultiArrayMsg>(
    pid_terms_topic_, rclcpp::SystemDefaultsQoS());
  pid_terms_rt_pub_ =
    std::make_shared<realtime_tools::RealtimePublisher<Float64MultiArrayMsg>>(pid_terms_pub_);
  pid_terms_rt_pub_->msg_.data.resize(6, 0.0);

  param_callback_handle_ = get_node()->add_on_set_parameters_callback(
    std::bind(&BodyVelocityController::parametersCallback, this, std::placeholders::_1));

  debug_stats_.configure(
    *get_node(),
    get_node()->get_parameter("debug.enabled").as_bool(),
    get_node()->get_parameter("debug.topic").as_string());

  RCLCPP_INFO(get_node()->get_logger(), "Configured BodyVelocityController");
  RCLCPP_INFO(get_node()->get_logger(), "setpoint topic: %s", setpoint_topic_.c_str());
  RCLCPP_INFO(get_node()->get_logger(), "navigator topic: %s", navigator_topic_.c_str());
  RCLCPP_INFO(get_node()->get_logger(), "feedforward topic: %s", feedforward_topic_.c_str());
  RCLCPP_INFO(get_node()->get_logger(), "output topic: %s", output_topic_.c_str());
  RCLCPP_INFO(
    get_node()->get_logger(),
    "Initial gains: kp_u=%.3f ki_u=%.3f kd_u=%.3f | kp_r=%.3f ki_r=%.3f kd_r=%.3f",
    kp_u_, ki_u_, kd_u_, kp_r_, ki_r_, kd_r_);
  RCLCPP_INFO(
    get_node()->get_logger(),
    "Integral limits: u=%.3f r=%.3f",
    integral_limit_u_, integral_limit_r_);
  RCLCPP_INFO(
    get_node()->get_logger(),
    "Max force x: %.3f",
    max_force_x_);

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn BodyVelocityController::on_activate(
  const rclcpp_lifecycle::State &)
{
  integral_u_ = 0.0;
  integral_r_ = 0.0;
  prev_error_u_ = 0.0;
  prev_error_r_ = 0.0;
  first_update_ = true;
  debug_stats_.activate();
  setpoint_input_.activate();
  std::fill(
    reference_interfaces_.begin(),
    reference_interfaces_.end(),
    std::numeric_limits<double>::quiet_NaN());

  update_turn_->activate();
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn BodyVelocityController::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  update_turn_->deactivate();
  integral_u_ = 0.0;
  integral_r_ = 0.0;
  prev_error_u_ = 0.0;
  prev_error_r_ = 0.0;
  first_update_ = true;
  debug_stats_.deactivate();
  std::fill(
    reference_interfaces_.begin(),
    reference_interfaces_.end(),
    std::numeric_limits<double>::quiet_NaN());

  feedforward_output_.send(WrenchMsg{});

  return controller_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::CommandInterface>
BodyVelocityController::on_export_reference_interfaces()
{
  std::vector<hardware_interface::CommandInterface> exported_reference_interfaces;
  exported_reference_interfaces.reserve(reference_interface_names_.size());

  for (size_t i = 0; i < reference_interface_names_.size(); ++i) {
    exported_reference_interfaces.emplace_back(
      hardware_interface::CommandInterface(
        get_node()->get_name(),
        reference_interface_names_[i],
        &reference_interfaces_[i]));
  }

  return exported_reference_interfaces;
}

bool BodyVelocityController::on_set_chained_mode(bool chained_mode)
{
  debug_stats_.setChainedMode(chained_mode);
  if (chained_mode) {
    RCLCPP_INFO(get_node()->get_logger(), "BodyVelocityController switched to chained mode");
  } else {
    RCLCPP_INFO(get_node()->get_logger(), "BodyVelocityController switched to topic mode");
  }
  return true;
}

controller_interface::return_type BodyVelocityController::update_reference_from_subscribers(
  const rclcpp::Time & time,
  const rclcpp::Duration & period)
{
  if (update_turn_->passed()) {
    return controller_interface::return_type::OK;
  }

  const TwistMsg * setpoint_msg = setpoint_input_.read(*this, time, period);
  if (setpoint_msg) {
    reference_interfaces_[0] = setpoint_msg->linear.x;
    reference_interfaces_[1] = setpoint_msg->angular.z;
  }

  return controller_interface::return_type::OK;
}

rcl_interfaces::msg::SetParametersResult BodyVelocityController::parametersCallback(
  const std::vector<rclcpp::Parameter> & params)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  result.reason = "success";

  std::unique_lock<realtime_tools::prio_inherit_mutex> lock(gains_mutex_);
  for (const auto & param : params) {
    const auto & name = param.get_name();

    if (name == "kp_u") {
      kp_u_ = param.as_double();
    } else if (name == "ki_u") {
      ki_u_ = param.as_double();
      integral_u_ = 0.0;
    } else if (name == "kd_u") {
      kd_u_ = param.as_double();
    } else if (name == "integral_limit_u") {
      integral_limit_u_ = param.as_double();
    } else if (name == "kp_r") {
      kp_r_ = param.as_double();
    } else if (name == "ki_r") {
      ki_r_ = param.as_double();
      integral_r_ = 0.0;
    } else if (name == "kd_r") {
      kd_r_ = param.as_double();
    } else if (name == "integral_limit_r") {
      integral_limit_r_ = param.as_double();
    }
  }
  lock.unlock();

  RCLCPP_INFO(
    get_node()->get_logger(),
    "Updated gains: kp_u=%.3f ki_u=%.3f kd_u=%.3f | kp_r=%.3f ki_r=%.3f kd_r=%.3f",
    kp_u_, ki_u_, kd_u_, kp_r_, ki_r_, kd_r_);
  RCLCPP_INFO(
    get_node()->get_logger(),
    "Updated integral limits: u=%.3f r=%.3f",
    integral_limit_u_, integral_limit_r_);

  return result;
}

controller_interface::return_type BodyVelocityController::update_and_write_commands(
  const rclcpp::Time &,
  const rclcpp::Duration & period)
{
  if (update_turn_->passed()) {
    return update_turn_->finish();
  }
  update_turn_->start();

  const auto update_start = debug_stats_.start();
  std::lock_guard<realtime_tools::prio_inherit_mutex> lock(gains_mutex_);
  const NavigatorMsg * navigator = navigation_.read();
  if (!navigator) {
    return controller_interface::return_type::OK;
  }

  if (navigation_.lost()) {
    integral_u_ = 0.0;
    integral_r_ = 0.0;
    first_update_ = true;
    feedforward_output_.send(WrenchMsg{});
    debug_stats_.record(update_start, period);
    return controller_interface::return_type::OK;
  }

  const double u_ref = std::isnan(reference_interfaces_[0]) ? 0.0 : reference_interfaces_[0];
  const double r_ref = std::isnan(reference_interfaces_[1]) ? 0.0 : reference_interfaces_[1];

  const double u_meas = navigator->body_velocity.linear.x;
  const double r_meas = navigator->body_velocity.angular.z;

  const double error_u = u_ref - u_meas;
  const double error_r = r_ref - r_meas;

  const double dt = period.seconds();

  integral_u_ += error_u * dt;
  integral_r_ += error_r * dt;

  if (integral_limit_u_ > 0.0) {
    integral_u_ = std::clamp(integral_u_, -integral_limit_u_, integral_limit_u_);
  }
  if (integral_limit_r_ > 0.0) {
    integral_r_ = std::clamp(integral_r_, -integral_limit_r_, integral_limit_r_);
  }

  double derivative_u = 0.0;
  double derivative_r = 0.0;

  if (!first_update_ && dt > 0.0) {
    derivative_u = (error_u - prev_error_u_) / dt;
    derivative_r = (error_r - prev_error_r_) / dt;
  }

  prev_error_u_ = error_u;
  prev_error_r_ = error_r;
  first_update_ = false;

  const double force_x_raw =
    kp_u_ * error_u +
    ki_u_ * integral_u_ +
    kd_u_ * derivative_u;

  double force_x = force_x_raw;
  if (max_force_x_ > 0.0) {
    force_x = std::clamp(force_x_raw, -max_force_x_, max_force_x_);
    if (ki_u_ > 0.0 && dt > 0.0 && std::abs(force_x - force_x_raw) > 1.0e-9) {
      integral_u_ = (force_x - kp_u_ * error_u - kd_u_ * derivative_u) / ki_u_;
      if (integral_limit_u_ > 0.0) {
        integral_u_ = std::clamp(integral_u_, -integral_limit_u_, integral_limit_u_);
      }
    }
  }

  const double torque_z =
    kp_r_ * error_r +
    ki_r_ * integral_r_ +
    kd_r_ * derivative_r;

  WrenchMsg wrench;
  wrench.force.x = force_x;
  wrench.torque.z = torque_z;
  const std::array<double, 6> pid_terms{
    kp_u_ * error_u,
    ki_u_ * integral_u_,
    kd_u_ * derivative_u,
    kp_r_ * error_r,
    ki_r_ * integral_r_,
    kd_r_ * derivative_r};
  publishTelemetry(wrench, pid_terms);

  debug_stats_.record(update_start, period);

  return controller_interface::return_type::OK;
}

}  // namespace sura_controllers::usv

PLUGINLIB_EXPORT_CLASS(
  sura_controllers::usv::BodyVelocityController,
  controller_interface::ChainableControllerInterface)
