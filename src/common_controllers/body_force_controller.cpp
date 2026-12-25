#include "sura_controllers/common/body_force_controller.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>
#include <sstream>
#include <string>
#include <vector>

#include "pluginlib/class_list_macros.hpp"

namespace sura_controllers::common
{

Eigen::Isometry3d BodyForceController::urdfPoseToEigen(const urdf::Pose & pose)
{
  Eigen::Quaterniond q(
    pose.rotation.w,
    pose.rotation.x,
    pose.rotation.y,
    pose.rotation.z);

  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = q.normalized().toRotationMatrix();
  T.translation() = Eigen::Vector3d(
    pose.position.x,
    pose.position.y,
    pose.position.z);

  return T;
}

std::vector<std::string> BodyForceController::extractThrusterJointsFromRos2Control(
  const std::string & robot_description) const
{
  tinyxml2::XMLDocument doc;
  if (doc.Parse(robot_description.c_str()) != tinyxml2::XML_SUCCESS) {
    throw std::runtime_error("Failed to parse robot_description XML");
  }

  const tinyxml2::XMLElement * robot = doc.FirstChildElement("robot");
  if (!robot) {
    throw std::runtime_error("robot_description does not contain a <robot> element");
  }

  std::vector<std::string> joint_names;

  for (
    const tinyxml2::XMLElement * ros2_control = robot->FirstChildElement("ros2_control");
    ros2_control != nullptr;
    ros2_control = ros2_control->NextSiblingElement("ros2_control"))
  {
    for (
      const tinyxml2::XMLElement * joint = ros2_control->FirstChildElement("gpio");
      joint != nullptr;
      joint = joint->NextSiblingElement("gpio"))
    {
      const char * joint_name = joint->Attribute("name");
      if (joint_name == nullptr) {
        continue;
      }

      bool has_effort_command_interface = false;
      for (
        const tinyxml2::XMLElement * command_interface = joint->FirstChildElement("command_interface");
        command_interface != nullptr;
        command_interface = command_interface->NextSiblingElement("command_interface"))
      {
        const char * interface_name = command_interface->Attribute("name");
        if (interface_name != nullptr && std::string(interface_name) == "effort") {
          has_effort_command_interface = true;
          break;
        }
      }

      if (has_effort_command_interface) {
        joint_names.emplace_back(joint_name);
      }
    }
  }

  if (joint_names.empty()) {
    throw std::runtime_error("No <gpio> with an effort command found under <ros2_control>");
  }

  return joint_names;
}

std::string BodyForceController::resolveBaseLink(
  const urdf::Model & model,
  const std::string & configured_base_link) const
{
  if (!configured_base_link.empty() && model.getLink(configured_base_link)) {
    return configured_base_link;
  }

  const auto root_link = model.getRoot();
  if (!root_link) {
    throw std::runtime_error("Failed to resolve the robot root link");
  }

  if (!configured_base_link.empty() && configured_base_link != root_link->name) {
    RCLCPP_WARN(
      get_node()->get_logger(),
      "Configured base_link '%s' was not found. Falling back to root link '%s'.",
      configured_base_link.c_str(),
      root_link->name.c_str());
  }

  return root_link->name;
}

Eigen::Isometry3d BodyForceController::jointPoseInBase(
  const urdf::Model & model,
  const std::string & joint_name,
  const std::string & base_link) const
{
  auto joint = model.getJoint(joint_name);
  if (!joint) {
    throw std::runtime_error("Joint not found: " + joint_name);
  }

  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();

  while (joint) {
    T = urdfPoseToEigen(joint->parent_to_joint_origin_transform) * T;

    if (joint->parent_link_name == base_link) {
      return T;
    }

    auto parent_link = model.getLink(joint->parent_link_name);
    if (!parent_link) {
      throw std::runtime_error(
        "Parent link not found while resolving chain for joint: " + joint_name);
    }

    joint = parent_link->parent_joint;
  }

  throw std::runtime_error(
    "Joint " + joint_name + " is not connected to base link " + base_link);
}

bool BodyForceController::buildThrusterAllocationMatrix(
  const urdf::Model & model,
  const std::string & base_link,
  const std::vector<std::string> & thruster_joints)
{
  const std::size_t n = thruster_joints.size();
  if (n == 0) {
    RCLCPP_ERROR(get_node()->get_logger(), "No thruster joints provided");
    return false;
  }

  thruster_allocation_matrix_.resize(6, static_cast<int>(n));

  for (std::size_t i = 0; i < n; ++i) {
    const auto & joint_name = thruster_joints[i];

    Eigen::Isometry3d T_base_thruster;
    try {
      T_base_thruster = jointPoseInBase(model, joint_name, base_link);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(
        get_node()->get_logger(), "Error resolving joint '%s': %s",
        joint_name.c_str(), e.what());
      return false;
    }

    const Eigen::Vector3d r = T_base_thruster.translation();
    const Eigen::Vector3d d = T_base_thruster.rotation() * Eigen::Vector3d::UnitX();
    const Eigen::Vector3d m = r.cross(d);

    thruster_allocation_matrix_.block<3, 1>(0, static_cast<int>(i)) = d;
    thruster_allocation_matrix_.block<3, 1>(3, static_cast<int>(i)) = m;

    RCLCPP_INFO(
      get_node()->get_logger(),
      "Thruster '%s': r = [%.3f %.3f %.3f], d = [%.3f %.3f %.3f], rxd = [%.3f %.3f %.3f]",
      joint_name.c_str(),
      r.x(), r.y(), r.z(),
      d.x(), d.y(), d.z(),
      m.x(), m.y(), m.z());
  }

  std::ostringstream oss;
  oss << "\nThruster Allocation Matrix B (6x" << n << "):\n" << thruster_allocation_matrix_;
  RCLCPP_INFO(get_node()->get_logger(), "%s", oss.str().c_str());

  return true;
}

Eigen::MatrixXd BodyForceController::pseudoInverse(
  const Eigen::MatrixXd & matrix,
  double tolerance) const
{
  Eigen::JacobiSVD<Eigen::MatrixXd> svd(
    matrix, Eigen::ComputeThinU | Eigen::ComputeThinV);

  const auto & singular_values = svd.singularValues();
  Eigen::MatrixXd singular_values_inv =
    Eigen::MatrixXd::Zero(svd.matrixV().cols(), svd.matrixU().cols());

  for (int i = 0; i < singular_values.size(); ++i) {
    if (singular_values(i) > tolerance) {
      singular_values_inv(i, i) = 1.0 / singular_values(i);
    }
  }

  return svd.matrixV() * singular_values_inv * svd.matrixU().transpose();
}

controller_interface::CallbackReturn BodyForceController::on_init()
{
  try {
    auto_declare<std::string>("input_topic", "body_force/command");
    auto_declare<std::string>("output_topic", "body_force/output");
    auto_declare<std::string>("wrench_output_topic", "body_force/wrench");
    auto_declare<std::string>("base_link", "base_link");
    auto_declare<bool>("debug.enabled", false);
    auto_declare<std::string>("debug.topic", "debug");
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Exception in on_init: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
BodyForceController::command_interface_configuration() const
{
  std::vector<std::string> names;

  std::vector<std::string> thruster_joints;
  const std::string & robot_description = get_robot_description();
  if (!robot_description.empty()) {
    try {
      thruster_joints = extractThrusterJointsFromRos2Control(robot_description);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "Failed to extract thruster joints from ros2_control: %s",
        e.what());
    }
  }

  names.reserve(thruster_joints.size());
  for (const auto & joint_name : thruster_joints) {
    names.push_back(joint_name + "/effort");
  }

  return {
    controller_interface::interface_configuration_type::INDIVIDUAL,
    names};
}

controller_interface::InterfaceConfiguration
BodyForceController::state_interface_configuration() const
{
  return {
    controller_interface::interface_configuration_type::NONE};
}

controller_interface::CallbackReturn BodyForceController::on_configure(
  const rclcpp_lifecycle::State &)
{
  input_topic_ = get_node()->get_parameter("input_topic").as_string();
  output_topic_ = get_node()->get_parameter("output_topic").as_string();
  wrench_output_topic_ = get_node()->get_parameter("wrench_output_topic").as_string();
  base_link_ = get_node()->get_parameter("base_link").as_string();

  const std::string & robot_description = get_robot_description();

  if (robot_description.empty()) {
    RCLCPP_ERROR(get_node()->get_logger(), "robot_description is empty");
    return controller_interface::CallbackReturn::ERROR;
  }

  urdf::Model model;
  if (!model.initString(robot_description)) {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to parse robot_description");
    return controller_interface::CallbackReturn::ERROR;
  }

  try {
    thruster_joints_ = extractThrusterJointsFromRos2Control(robot_description);
    base_link_ = resolveBaseLink(model, base_link_);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to configure thruster model: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  if (!buildThrusterAllocationMatrix(model, base_link_, thruster_joints_)) {
    return controller_interface::CallbackReturn::ERROR;
  }
  thruster_allocation_matrix_pinv_ = pseudoInverse(thruster_allocation_matrix_);
  thruster_forces_.resize(static_cast<Eigen::Index>(thruster_joints_.size()));
  thruster_forces_.setZero();

  command_input_.configure(*get_node(), input_topic_);

  output_pub_ = this->get_node()->create_publisher<Float64MultiArrayMsg>(
    output_topic_,
    rclcpp::SystemDefaultsQoS());
  std::string resolved_output_topic = output_topic_;
  if (resolved_output_topic.empty() || resolved_output_topic.front() != '/') {
    std::string node_namespace = get_node()->get_namespace();
    if (!node_namespace.empty() && node_namespace.back() == '/') {
      node_namespace.pop_back();
    }
    resolved_output_topic = node_namespace + "/" + resolved_output_topic;
  }
  const auto output_topic_separator = resolved_output_topic.find_last_of('/');
  const std::string allocation_matrix_topic =
    (output_topic_separator == std::string::npos ? std::string{} :
    resolved_output_topic.substr(0, output_topic_separator)) + "/allocation_matrix";
  allocation_matrix_pub_ = this->get_node()->create_publisher<Float64MultiArrayMsg>(
    allocation_matrix_topic,
    rclcpp::QoS(1).reliable().transient_local());
  allocation_matrix_msg_.layout.dim.resize(2);
  allocation_matrix_msg_.layout.dim[0].label = "wrench_axis";
  allocation_matrix_msg_.layout.dim[0].size = 6;
  allocation_matrix_msg_.layout.dim[0].stride =
    static_cast<uint32_t>(6 * thruster_joints_.size());
  std::ostringstream thruster_order;
  for (std::size_t index = 0; index < thruster_joints_.size(); ++index) {
    if (index > 0) {
      thruster_order << ",";
    }
    thruster_order << thruster_joints_[index];
  }
  allocation_matrix_msg_.layout.dim[1].label = thruster_order.str();
  allocation_matrix_msg_.layout.dim[1].size =
    static_cast<uint32_t>(thruster_joints_.size());
  allocation_matrix_msg_.layout.dim[1].stride =
    static_cast<uint32_t>(thruster_joints_.size());
  allocation_matrix_msg_.layout.data_offset = 0;
  allocation_matrix_msg_.data.reserve(6 * thruster_joints_.size());
  for (int row = 0; row < thruster_allocation_matrix_.rows(); ++row) {
    for (int col = 0; col < thruster_allocation_matrix_.cols(); ++col) {
      allocation_matrix_msg_.data.push_back(thruster_allocation_matrix_(row, col));
    }
  }
  allocation_matrix_pub_->publish(allocation_matrix_msg_);
  allocation_matrix_timer_ = get_node()->create_wall_timer(
    std::chrono::seconds(1),
    [this]()
    {
      if (allocation_matrix_pub_) {
        allocation_matrix_pub_->publish(allocation_matrix_msg_);
      }
    });
  RCLCPP_INFO(
    get_node()->get_logger(), "Published thruster allocation matrix on '%s'",
    allocation_matrix_topic.c_str());
  output_rt_pub_ =
    std::make_shared<realtime_tools::RealtimePublisher<Float64MultiArrayMsg>>(output_pub_);
  output_rt_pub_->msg_.data.resize(thruster_joints_.size(), 0.0);

  wrench_output_pub_ = this->get_node()->create_publisher<WrenchMsg>(
    wrench_output_topic_,
    rclcpp::SystemDefaultsQoS());
  wrench_output_rt_pub_ =
    std::make_shared<realtime_tools::RealtimePublisher<WrenchMsg>>(wrench_output_pub_);

  debug_stats_.configure(
    *get_node(),
    get_node()->get_parameter("debug.enabled").as_bool(),
    get_node()->get_parameter("debug.topic").as_string());

  reference_interface_names_ = {
    "force.x",
    "force.y",
    "force.z",
    "torque.x",
    "torque.y",
    "torque.z"
  };

  reference_interfaces_.resize(
    reference_interface_names_.size(),
    std::numeric_limits<double>::quiet_NaN());

  command_interfaces_.reserve(thruster_joints_.size());

  RCLCPP_INFO(get_node()->get_logger(), "Configured BodyForceController");
  RCLCPP_INFO(get_node()->get_logger(), "Input topic: %s", input_topic_.c_str());
  RCLCPP_INFO(
    get_node()->get_logger(), "Wrench output topic: %s", wrench_output_topic_.c_str());
  RCLCPP_INFO(get_node()->get_logger(), "Base link: %s", base_link_.c_str());
  RCLCPP_INFO(get_node()->get_logger(), "Thruster joints discovered: %zu", thruster_joints_.size());
  RCLCPP_INFO(get_node()->get_logger(), "Precomputed thruster allocation pseudoinverse");

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn BodyForceController::on_activate(
  const rclcpp_lifecycle::State &)
{
  command_input_.clear();
  debug_stats_.activate();

  std::fill(
    reference_interfaces_.begin(),
    reference_interfaces_.end(),
    std::numeric_limits<double>::quiet_NaN());

  RCLCPP_INFO(get_node()->get_logger(), "Activated BodyForceController");
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn BodyForceController::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  command_input_.clear();
  debug_stats_.deactivate();

  for (auto & command_interface : command_interfaces_) {
    if (!command_interface.set_value(0.0)) {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "Could not write the zero command of '%s'",
        command_interface.get_name().c_str());
    }
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::CommandInterface>
BodyForceController::on_export_reference_interfaces()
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

bool BodyForceController::on_set_chained_mode(bool chained_mode)
{
  debug_stats_.setChainedMode(chained_mode);
  if (chained_mode) {
    RCLCPP_INFO(get_node()->get_logger(), "BodyForceController switched to chained mode");
  } else {
    RCLCPP_INFO(get_node()->get_logger(), "BodyForceController switched to topic mode");
  }
  return true;
}

controller_interface::return_type BodyForceController::update_reference_from_subscribers(
  const rclcpp::Time & time,
  const rclcpp::Duration & period)
{
  const WrenchMsg * wrench_msg = command_input_.read(*this, time, period);
  if (wrench_msg) {
    reference_interfaces_[0] = wrench_msg->force.x;
    reference_interfaces_[1] = wrench_msg->force.y;
    reference_interfaces_[2] = wrench_msg->force.z;
    reference_interfaces_[3] = wrench_msg->torque.x;
    reference_interfaces_[4] = wrench_msg->torque.y;
    reference_interfaces_[5] = wrench_msg->torque.z;
  }

  return controller_interface::return_type::OK;
}

controller_interface::return_type BodyForceController::update_and_write_commands(
  const rclcpp::Time &,
  const rclcpp::Duration & period)
{
  const auto update_start = debug_stats_.start();

  BodyWrenchVector desired_wrench;
  desired_wrench.setZero();

  for (size_t i = 0; i < 6; ++i) {
    if (!std::isnan(reference_interfaces_[i])) {
      desired_wrench(static_cast<Eigen::Index>(i)) = reference_interfaces_[i];
    }
  }

  thruster_forces_.noalias() = thruster_allocation_matrix_pinv_ * desired_wrench;

  if (thruster_forces_.size() != static_cast<int>(command_interfaces_.size())) {
    RCLCPP_ERROR_THROTTLE(
      get_node()->get_logger(),
      *get_node()->get_clock(),
      2000,
      "Thruster force vector size does not match number of command interfaces");
    return controller_interface::return_type::ERROR;
  }

  for (int i = 0; i < thruster_forces_.size(); ++i) {
    if (!command_interfaces_[i].set_value(thruster_forces_(i))) {
      RCLCPP_WARN_THROTTLE(
        get_node()->get_logger(),
        *get_node()->get_clock(),
        2000,
        "Could not write the command of '%s'",
        command_interfaces_[i].get_name().c_str());
    }
  }

  if (output_rt_pub_ && output_pub_->get_subscription_count() > 0 &&
    output_rt_pub_->trylock())
  {
    auto & data = output_rt_pub_->msg_.data;
    for (int i = 0; i < thruster_forces_.size(); ++i) {
      data[static_cast<size_t>(i)] = thruster_forces_(i);
    }
    output_rt_pub_->unlockAndPublish();
  }

  if (wrench_output_rt_pub_ && wrench_output_pub_->get_subscription_count() > 0 &&
    wrench_output_rt_pub_->trylock())
  {
    wrench_output_rt_pub_->msg_.force.x = desired_wrench(0);
    wrench_output_rt_pub_->msg_.force.y = desired_wrench(1);
    wrench_output_rt_pub_->msg_.force.z = desired_wrench(2);
    wrench_output_rt_pub_->msg_.torque.x = desired_wrench(3);
    wrench_output_rt_pub_->msg_.torque.y = desired_wrench(4);
    wrench_output_rt_pub_->msg_.torque.z = desired_wrench(5);
    wrench_output_rt_pub_->unlockAndPublish();
  }

  debug_stats_.record(update_start, period);

  return controller_interface::return_type::OK;
}

}  // namespace sura_controllers::common

PLUGINLIB_EXPORT_CLASS(
  sura_controllers::common::BodyForceController,
  controller_interface::ChainableControllerInterface)
