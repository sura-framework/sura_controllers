#include "sura_controllers/auv/mpc_4dof_controller.hpp"

#include <pthread.h>
#include <sched.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>

#include "pluginlib/class_list_macros.hpp"

namespace sura_controllers::auv
{

namespace
{

// The previous plan covers a few failed solves. After these, the wrench goes to zero.
constexpr int kMaxFailedSolves = 5;

double wrapAngle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

double quaternionToYaw(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

}  // namespace

Mpc4dofController::~Mpc4dofController()
{
  stopSolverThread();
}

controller_interface::CallbackReturn Mpc4dofController::on_init()
{
  try {
    auto_declare<std::string>("navigator_topic", "navigator/navigation");
    auto_declare<std::string>("setpoint_topic", "mpc_4dof/setpoint");
    auto_declare<std::string>("body_force_command_topic", "body_force/command");
    auto_declare<int>("prediction_horizon", 20);
    auto_declare<double>("prediction_dt", 0.1);
    auto_declare<double>("mpc_rate", 20.0);
    auto_declare<std::vector<double>>("q_state", {50.0, 50.0, 100.0, 40.0, 0.5, 0.5, 1.0, 0.4});
    auto_declare<std::vector<double>>("r_input", {0.05, 0.05, 0.05, 0.03});
    auto_declare<std::vector<double>>("s_delta_input", {0.2, 0.2, 0.2, 0.1});
    auto_declare<double>("terminal_weight_scale", 5.0);
    auto_declare<std::vector<double>>("wrench_min", {-40.0, -40.0, -40.0, -8.0});
    auto_declare<std::vector<double>>("wrench_max", {40.0, 40.0, 40.0, 8.0});
    auto_declare<std::vector<double>>("wrench_rate_limit", {100.0, 100.0, 100.0, 20.0});
    auto_declare<double>("navigator_timeout", 0.5);
    auto_declare<double>("setpoint_timeout", 1.0);
    auto_declare<double>("solver_time_limit_ms", 20.0);
    auto_declare<int>("solver_priority", 0);
    auto_declare<std::vector<bool>>("mpc_control_axes", {true, true, true, true});
    auto_declare<std::vector<double>>("inertia", {17.0, 24.2, 26.07, 0.28});
    auto_declare<std::vector<double>>("linear_damping", {4.03, 6.22, 5.18, 0.07});
    auto_declare<std::vector<double>>("quadratic_damping", {18.18, 21.66, 36.99, 1.55});
    auto_declare<std::vector<double>>("static_wrench", {0.0, 0.0, 0.0, 0.0});
    auto_declare<double>("disturbance_bandwidth", 1.0);
    auto_declare<std::vector<double>>("disturbance_limit", {20.0, 20.0, 20.0, 4.0});
    for (const std::string axis : {"roll", "pitch"}) {
      auto_declare<double>("kp_" + axis, 0.0);
      auto_declare<double>("ki_" + axis, 0.0);
      auto_declare<double>("kd_" + axis, 0.0);
      auto_declare<double>("antiwindup_" + axis, 0.0);
    }
    auto_declare<bool>("debug.enabled", false);
    auto_declare<std::string>("debug.topic", "debug");
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Exception in on_init: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
Mpc4dofController::command_interface_configuration() const
{
  return {controller_interface::interface_configuration_type::NONE};
}

controller_interface::InterfaceConfiguration
Mpc4dofController::state_interface_configuration() const
{
  return {controller_interface::interface_configuration_type::NONE};
}

bool Mpc4dofController::readVectorParameter(
  const std::string & name,
  double * values,
  size_t size) const
{
  const auto parameter = get_node()->get_parameter(name).as_double_array();
  if (parameter.size() != size) {
    RCLCPP_ERROR(
      get_node()->get_logger(), "Parameter '%s' must have %zu values, but it has %zu",
      name.c_str(), size, parameter.size());
    return false;
  }
  std::copy(parameter.begin(), parameter.end(), values);
  return true;
}

Mpc4dofController::PidGains Mpc4dofController::readGains(const std::string & axis) const
{
  PidGains gains;
  gains.kp = get_node()->get_parameter("kp_" + axis).as_double();
  gains.ki = get_node()->get_parameter("ki_" + axis).as_double();
  gains.kd = get_node()->get_parameter("kd_" + axis).as_double();
  gains.antiwindup = std::abs(get_node()->get_parameter("antiwindup_" + axis).as_double());
  return gains;
}

bool Mpc4dofController::configureSolver()
{
  MpcSolverConfig config;
  config.horizon = static_cast<int>(get_node()->get_parameter("prediction_horizon").as_int());
  config.prediction_dt = get_node()->get_parameter("prediction_dt").as_double();
  config.control_period = 1.0 / mpc_rate_;
  config.terminal_weight_scale = get_node()->get_parameter("terminal_weight_scale").as_double();
  config.time_limit_ms = get_node()->get_parameter("solver_time_limit_ms").as_double();

  MpcInputVector disturbance_limit;
  const bool valid =
    readVectorParameter("q_state", config.q_state.data(), kMpcStateSize) &&
    readVectorParameter("r_input", config.r_input.data(), kMpcInputSize) &&
    readVectorParameter("s_delta_input", config.s_delta_input.data(), kMpcInputSize) &&
    readVectorParameter("wrench_min", config.wrench_min.data(), kMpcInputSize) &&
    readVectorParameter("wrench_max", config.wrench_max.data(), kMpcInputSize) &&
    readVectorParameter("wrench_rate_limit", config.wrench_rate_limit.data(), kMpcInputSize) &&
    readVectorParameter("inertia", config.model.inertia.data(), kMpcInputSize) &&
    readVectorParameter("linear_damping", config.model.linear_damping.data(), kMpcInputSize) &&
    readVectorParameter(
    "quadratic_damping", config.model.quadratic_damping.data(), kMpcInputSize) &&
    readVectorParameter("static_wrench", config.model.static_wrench.data(), kMpcInputSize) &&
    readVectorParameter("disturbance_limit", disturbance_limit.data(), kMpcInputSize);
  if (!valid) {
    return false;
  }
  if ((config.model.inertia.array() <= 0.0).any()) {
    RCLCPP_ERROR(get_node()->get_logger(), "Every value of 'inertia' must be positive");
    return false;
  }

  const auto axes = get_node()->get_parameter("mpc_control_axes").as_bool_array();
  if (axes.size() != kMpcInputSize) {
    RCLCPP_ERROR(
      get_node()->get_logger(), "mpc_control_axes must have 4 values in order [x, y, z, yaw]");
    return false;
  }
  for (int i = 0; i < kMpcInputSize; ++i) {
    if (!axes[static_cast<size_t>(i)]) {
      config.wrench_min(i) = 0.0;
      config.wrench_max(i) = 0.0;
      config.q_state(i) = 0.0;
      config.q_state(4 + i) = 0.0;
    }
  }

  if (!solver_.configure(config)) {
    RCLCPP_ERROR(
      get_node()->get_logger(), "The MPC problem is not valid. Check its weights and limits.");
    return false;
  }
  disturbance_estimator_.configure(
    config.model, get_node()->get_parameter("disturbance_bandwidth").as_double(),
    disturbance_limit);
  return true;
}

controller_interface::CallbackReturn Mpc4dofController::on_configure(
  const rclcpp_lifecycle::State &)
{
  stopSolverThread();

  navigator_topic_ = get_node()->get_parameter("navigator_topic").as_string();
  setpoint_topic_ = get_node()->get_parameter("setpoint_topic").as_string();
  body_force_command_topic_ = get_node()->get_parameter("body_force_command_topic").as_string();
  mpc_rate_ = std::max(1.0, get_node()->get_parameter("mpc_rate").as_double());
  navigator_timeout_ = std::max(0.0, get_node()->get_parameter("navigator_timeout").as_double());
  setpoint_timeout_ = std::max(0.0, get_node()->get_parameter("setpoint_timeout").as_double());
  solver_priority_ = static_cast<int>(get_node()->get_parameter("solver_priority").as_int());
  roll_gains_ = readGains("roll");
  pitch_gains_ = readGains("pitch");

  if (navigator_topic_.empty() || setpoint_topic_.empty() || body_force_command_topic_.empty()) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "Mpc4dofController requires non-empty navigator_topic, setpoint_topic and "
      "body_force_command_topic");
    return controller_interface::CallbackReturn::ERROR;
  }
  if (!configureSolver()) {
    return controller_interface::CallbackReturn::ERROR;
  }

  navigator_sub_ = get_node()->create_subscription<NavigatorMsg>(
    navigator_topic_, rclcpp::SystemDefaultsQoS(),
    [this](const NavigatorMsg::SharedPtr msg) {navigatorCallback(*msg);});
  setpoint_sub_ = get_node()->create_subscription<PoseStampedMsg>(
    setpoint_topic_, rclcpp::SystemDefaultsQoS(),
    [this](const PoseStampedMsg::SharedPtr msg) {setpointCallback(*msg);});

  body_force_pub_ = get_node()->create_publisher<WrenchMsg>(
    body_force_command_topic_, rclcpp::SystemDefaultsQoS());
  body_force_rt_pub_ =
    std::make_shared<realtime_tools::RealtimePublisher<WrenchMsg>>(body_force_pub_);

  debug_pub_.reset();
  if (get_node()->get_parameter("debug.enabled").as_bool()) {
    debug_pub_ = get_node()->create_publisher<DebugMsg>(
      get_node()->get_parameter("debug.topic").as_string(), 10);
  }

  startSolverThread();

  RCLCPP_INFO(get_node()->get_logger(), "Configured Mpc4dofController");
  RCLCPP_INFO(get_node()->get_logger(), "Navigator topic: %s", navigator_topic_.c_str());
  RCLCPP_INFO(get_node()->get_logger(), "Setpoint topic: %s", setpoint_topic_.c_str());
  RCLCPP_INFO(
    get_node()->get_logger(), "Publishing body force commands to topic '%s'",
    body_force_command_topic_.c_str());

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn Mpc4dofController::on_activate(
  const rclcpp_lifecycle::State &)
{
  // This runs in the control loop, so it only marks the start. The solver thread does the rest.
  roll_integral_ = 0.0;
  pitch_integral_ = 0.0;
  activation_time_ = Clock::now();
  active_since_ns_.store(
    std::chrono::nanoseconds(activation_time_.time_since_epoch()).count(),
    std::memory_order_release);

  RCLCPP_INFO(get_node()->get_logger(), "Activated Mpc4dofController");
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn Mpc4dofController::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  // The solver thread publishes the last zero wrench: here the publisher can be busy, and
  // BodyForceController would keep the previous wrench.
  active_since_ns_.store(0, std::memory_order_release);
  RCLCPP_INFO(get_node()->get_logger(), "Deactivated Mpc4dofController");
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn Mpc4dofController::on_cleanup(
  const rclcpp_lifecycle::State &)
{
  stopSolverThread();
  navigator_sub_.reset();
  setpoint_sub_.reset();
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type Mpc4dofController::update(
  const rclcpp::Time &,
  const rclcpp::Duration & period)
{
  const auto now = Clock::now();
  const Attitude attitude = *attitude_buffer_.readFromRT();
  const Command command = *command_buffer_.readFromRT();

  WrenchMsg wrench;
  if (isFresh(attitude.time, now, navigator_timeout_)) {
    // A command from before the activation, or from a solver that has stopped, is not applied.
    if (command.time >= activation_time_ && isFresh(command.time, now, navigator_timeout_)) {
      wrench.force.x = command.tau[0];
      wrench.force.y = command.tau[1];
      wrench.force.z = command.tau[2];
      wrench.torque.z = command.tau[3];
    }
    const double dt = period.seconds();
    wrench.torque.x =
      levelTorque(roll_gains_, attitude.roll, attitude.roll_rate, dt, roll_integral_);
    wrench.torque.y =
      levelTorque(pitch_gains_, attitude.pitch, attitude.pitch_rate, dt, pitch_integral_);
  }

  if (body_force_rt_pub_ && body_force_rt_pub_->trylock()) {
    body_force_rt_pub_->msg_ = wrench;
    body_force_rt_pub_->unlockAndPublish();
  }

  return controller_interface::return_type::OK;
}

bool Mpc4dofController::isFresh(Clock::time_point stamp, Clock::time_point now, double timeout)
{
  return stamp != Clock::time_point{} &&
         std::chrono::duration<double>(now - stamp).count() <= timeout;
}

double Mpc4dofController::levelTorque(
  const PidGains & gains,
  double angle,
  double rate,
  double dt,
  double & integral)
{
  integral -= angle * dt;
  if (gains.antiwindup > 0.0) {
    integral = std::clamp(integral, -gains.antiwindup, gains.antiwindup);
  }
  return -gains.kp * angle + gains.ki * integral - gains.kd * rate;
}

void Mpc4dofController::navigatorCallback(const NavigatorMsg & msg)
{
  MpcStateVector state;
  state <<
    msg.position.position.x, msg.position.position.y, msg.position.position.z, msg.rpy.z,
    msg.body_velocity.linear.x, msg.body_velocity.linear.y, msg.body_velocity.linear.z,
    msg.body_velocity.angular.z;
  Attitude attitude;
  attitude.roll = msg.rpy.x;
  attitude.pitch = msg.rpy.y;
  attitude.roll_rate = msg.body_velocity.angular.x;
  attitude.pitch_rate = msg.body_velocity.angular.y;
  attitude.time = Clock::now();

  if (!state.allFinite() || !std::isfinite(attitude.roll) || !std::isfinite(attitude.pitch) ||
    !std::isfinite(attitude.roll_rate) || !std::isfinite(attitude.pitch_rate))
  {
    // It counts as missing navigation, so the wrench goes to zero after navigator_timeout.
    RCLCPP_WARN_THROTTLE(
      get_node()->get_logger(), *get_node()->get_clock(), 2000,
      "Ignoring navigation with non-finite values");
    return;
  }

  attitude_buffer_.writeFromNonRT(attitude);
  std::lock_guard<std::mutex> lock(inputs_mutex_);
  inputs_.state = state;
  inputs_.state_time = attitude.time;
}

void Mpc4dofController::setpointCallback(const PoseStampedMsg & msg)
{
  const auto & position = msg.pose.position;
  const auto & q = msg.pose.orientation;
  const double norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);

  MpcStateVector setpoint = MpcStateVector::Zero();
  setpoint.head<4>() << position.x, position.y, position.z, quaternionToYaw(q);
  if (!setpoint.allFinite() || std::abs(norm - 1.0) > 0.1) {
    RCLCPP_WARN_THROTTLE(
      get_node()->get_logger(), *get_node()->get_clock(), 2000,
      "Ignoring a setpoint with non-finite values or an orientation that is not a unit "
      "quaternion");
    return;
  }

  std::lock_guard<std::mutex> lock(inputs_mutex_);
  inputs_.setpoint = setpoint;
  inputs_.setpoint_time = Clock::now();
}

void Mpc4dofController::startSolverThread()
{
  solver_running_.store(true, std::memory_order_release);
  solver_thread_ = std::thread(&Mpc4dofController::solverLoop, this);
}

void Mpc4dofController::stopSolverThread()
{
  solver_running_.store(false, std::memory_order_release);
  if (solver_thread_.joinable()) {
    solver_thread_.join();
  }
}

void Mpc4dofController::raiseSolverPriority()
{
  if (solver_priority_ <= 0) {
    return;
  }
  sched_param parameters{};
  parameters.sched_priority = solver_priority_;
  const int error = pthread_setschedparam(pthread_self(), SCHED_FIFO, &parameters);
  if (error != 0) {
    RCLCPP_WARN(
      get_node()->get_logger(), "The MPC thread keeps its normal priority: %s",
      std::strerror(error));
  }
}

void Mpc4dofController::solverLoop()
{
  raiseSolverPriority();

  const auto period = std::chrono::duration_cast<Clock::duration>(
    std::chrono::duration<double>(1.0 / mpc_rate_));
  auto next_cycle = Clock::now();
  int64_t active_since_ns = 0;

  while (solver_running_.load(std::memory_order_acquire)) {
    const auto cycle_start = Clock::now();
    const int64_t activation_ns = active_since_ns_.load(std::memory_order_acquire);
    if (activation_ns != active_since_ns) {
      active_since_ns = activation_ns;
      hold_reference_captured_ = false;
      resetSolver();
      if (active_since_ns == 0) {
        body_force_rt_pub_->lock();
        body_force_rt_pub_->msg_ = WrenchMsg{};
        body_force_rt_pub_->unlockAndPublish();
      }
    }

    if (active_since_ns != 0) {
      const Clock::time_point active_since{
        std::chrono::duration_cast<Clock::duration>(std::chrono::nanoseconds(active_since_ns))};
      const MpcInputVector wrench = computeWrench(cycle_start, active_since);

      Command command;
      std::copy(wrench.data(), wrench.data() + kMpcInputSize, command.tau.begin());
      command.time = cycle_start;
      command_buffer_.writeFromNonRT(command);
      previous_wrench_ = wrench;
      recordSolverCycle(
        std::chrono::duration<double, std::micro>(Clock::now() - cycle_start).count());
    }

    // After an overrun it starts again from now, instead of running late cycles back to back.
    next_cycle = std::max(next_cycle + period, Clock::now());
    std::this_thread::sleep_until(next_cycle);
  }
}

void Mpc4dofController::resetSolver()
{
  previous_wrench_.setZero();
  solver_.reset(previous_wrench_);
  disturbance_estimator_.reset();
  last_solve_time_ = Clock::time_point{};
  failed_solves_ = 0;
}

MpcInputVector Mpc4dofController::computeWrench(
  Clock::time_point now,
  Clock::time_point active_since)
{
  Inputs inputs;
  {
    std::lock_guard<std::mutex> lock(inputs_mutex_);
    inputs = inputs_;
  }

  const bool navigator_fresh = isFresh(inputs.state_time, now, navigator_timeout_);
  // Until the first setpoint arrives, the vehicle holds the pose it had when activated.
  const bool has_setpoint = inputs.setpoint_time >= active_since;
  const bool setpoint_fresh = !has_setpoint || isFresh(inputs.setpoint_time, now, setpoint_timeout_);
  if (!navigator_fresh || !setpoint_fresh) {
    RCLCPP_WARN_THROTTLE(
      get_node()->get_logger(), *get_node()->get_clock(), 2000,
      "MPC without recent %s. The wrench is zero.",
      navigator_fresh ? "setpoint" : "navigation");
    // The plan and the estimated disturbance are no longer valid when the inputs come back.
    resetSolver();
    return MpcInputVector::Zero();
  }

  if (!hold_reference_captured_) {
    hold_reference_.head<4>() = inputs.state.head<4>();
    hold_reference_captured_ = true;
  }

  MpcStateVector reference = has_setpoint ? inputs.setpoint : hold_reference_;
  reference(3) = inputs.state(3) + wrapAngle(reference(3) - inputs.state(3));

  const double elapsed = last_solve_time_ == Clock::time_point{} ? 0.0 :
    std::chrono::duration<double>(now - last_solve_time_).count();
  last_solve_time_ = now;
  const MpcInputVector & disturbance =
    disturbance_estimator_.update(inputs.state, previous_wrench_, elapsed);

  MpcInputVector wrench;
  if (solver_.solve(inputs.state, reference, disturbance, previous_wrench_, wrench)) {
    failed_solves_ = 0;
    return wrench;
  }

  ++failed_solves_;
  RCLCPP_WARN_THROTTLE(
    get_node()->get_logger(), *get_node()->get_clock(), 2000,
    "The MPC solve failed %d times in a row", failed_solves_);
  return failed_solves_ <= kMaxFailedSolves ? wrench : MpcInputVector::Zero();
}

void Mpc4dofController::recordSolverCycle(double elapsed_us)
{
  if (!debug_pub_) {
    return;
  }

  const double period_us = 1e6 / mpc_rate_;
  total_solve_us_ += elapsed_us;
  ++debug_msg_.cycle_count;
  debug_msg_.last_update_us = elapsed_us;
  debug_msg_.max_update_us = std::max(debug_msg_.max_update_us, elapsed_us);
  debug_msg_.min_update_us = debug_msg_.cycle_count == 1 ?
    elapsed_us : std::min(debug_msg_.min_update_us, elapsed_us);
  debug_msg_.avg_update_us = total_solve_us_ / static_cast<double>(debug_msg_.cycle_count);
  if (elapsed_us > period_us) {
    ++debug_msg_.deadline_miss_count;
  }

  if (debug_msg_.cycle_count % static_cast<uint64_t>(std::ceil(mpc_rate_)) == 0) {
    debug_msg_.header.stamp = get_node()->now();
    debug_msg_.controller_name = get_node()->get_name();
    debug_msg_.active = true;
    debug_msg_.desired_period_us = period_us;
    debug_pub_->publish(debug_msg_);
  }
}

}  // namespace sura_controllers::auv

PLUGINLIB_EXPORT_CLASS(
  sura_controllers::auv::Mpc4dofController,
  controller_interface::ControllerInterface)
