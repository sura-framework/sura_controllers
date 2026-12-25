#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "controller_interface/controller_interface.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/wrench.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "sura_controllers/auv/mpc_4dof_solver.hpp"
#include "sura_msgs/msg/controller_debug.hpp"
#include "sura_msgs/msg/navigator.hpp"

namespace sura_controllers::auv
{

// Station keeping and pose tracking in x, y, z and yaw. The MPC runs in its own thread at
// `mpc_rate`; update() only forwards its last wrench and keeps roll and pitch level with a PID.
class Mpc4dofController : public controller_interface::ControllerInterface
{
public:
  ~Mpc4dofController() override;

  controller_interface::CallbackReturn on_init() override;

  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::return_type update(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

private:
  using Clock = std::chrono::steady_clock;
  using NavigatorMsg = sura_msgs::msg::Navigator;
  using PoseStampedMsg = geometry_msgs::msg::PoseStamped;
  using WrenchMsg = geometry_msgs::msg::Wrench;
  using DebugMsg = sura_msgs::msg::ControllerDebug;

  // Last inputs received. The callbacks write them and the solver thread reads them.
  struct Inputs
  {
    MpcStateVector state{MpcStateVector::Zero()};
    MpcStateVector setpoint{MpcStateVector::Zero()};
    Clock::time_point state_time{};
    Clock::time_point setpoint_time{};
  };

  struct Attitude
  {
    double roll{0.0};
    double pitch{0.0};
    double roll_rate{0.0};
    double pitch_rate{0.0};
    Clock::time_point time{};
  };

  struct Command
  {
    std::array<double, kMpcInputSize> tau{{0.0, 0.0, 0.0, 0.0}};
    Clock::time_point time{};
  };

  struct PidGains
  {
    double kp{0.0};
    double ki{0.0};
    double kd{0.0};
    double antiwindup{0.0};
  };

  static bool isFresh(Clock::time_point stamp, Clock::time_point now, double timeout);
  static double levelTorque(
    const PidGains & gains, double angle, double rate, double dt, double & integral);

  bool readVectorParameter(const std::string & name, double * values, size_t size) const;
  PidGains readGains(const std::string & axis) const;
  bool configureSolver();

  void navigatorCallback(const NavigatorMsg & msg);
  void setpointCallback(const PoseStampedMsg & msg);

  void startSolverThread();
  void stopSolverThread();
  void solverLoop();
  void raiseSolverPriority();
  // Computes the wrench for the current inputs, or zero when it is not safe to push.
  MpcInputVector computeWrench(Clock::time_point now, Clock::time_point active_since);
  void resetSolver();
  void recordSolverCycle(double elapsed_us);

  rclcpp::Subscription<NavigatorMsg>::SharedPtr navigator_sub_;
  rclcpp::Subscription<PoseStampedMsg>::SharedPtr setpoint_sub_;
  rclcpp::Publisher<WrenchMsg>::SharedPtr body_force_pub_;
  std::shared_ptr<realtime_tools::RealtimePublisher<WrenchMsg>> body_force_rt_pub_;
  rclcpp::Publisher<DebugMsg>::SharedPtr debug_pub_;

  std::mutex inputs_mutex_;
  Inputs inputs_;
  realtime_tools::RealtimeBuffer<Attitude> attitude_buffer_;
  realtime_tools::RealtimeBuffer<Command> command_buffer_;

  std::string navigator_topic_;
  std::string setpoint_topic_;
  std::string body_force_command_topic_;
  double mpc_rate_{20.0};
  double navigator_timeout_{0.5};
  double setpoint_timeout_{1.0};
  int solver_priority_{0};

  // update() state.
  PidGains roll_gains_;
  PidGains pitch_gains_;
  double roll_integral_{0.0};
  double pitch_integral_{0.0};
  Clock::time_point activation_time_{};

  // Solver thread state.
  Mpc4dofSolver solver_;
  DisturbanceEstimator disturbance_estimator_;
  MpcInputVector previous_wrench_{MpcInputVector::Zero()};
  MpcStateVector hold_reference_{MpcStateVector::Zero()};
  Clock::time_point last_solve_time_{};
  int failed_solves_{0};
  bool hold_reference_captured_{false};
  DebugMsg debug_msg_;
  double total_solve_us_{0.0};

  std::thread solver_thread_;
  std::atomic<bool> solver_running_{false};
  // Steady clock nanoseconds at activation, or zero while the controller is inactive.
  std::atomic<int64_t> active_since_ns_{0};
};

}  // namespace sura_controllers::auv
