#include "sura_controllers/auv/mpc_4dof_solver.hpp"

#include <algorithm>
#include <cmath>

extern "C"
{
#include "api.h"
#include "utils.h"
}

namespace sura_controllers::auv
{

namespace
{

constexpr double kMinInertia = 1e-6;
constexpr double kMinInputWeight = 1e-9;

// (1 - exp(-rate * dt)) / rate and its integral over dt, also valid when rate is close to zero.
void dampingIntegrals(double rate, double dt, double & phi1, double & phi2)
{
  const double z = rate * dt;
  if (std::abs(z) < 1e-4) {
    phi1 = dt * (1.0 - z / 2.0);
    phi2 = dt * dt * (0.5 - z / 6.0);
    return;
  }
  phi1 = -std::expm1(-z) / rate;
  phi2 = (dt - phi1) / rate;
}

}  // namespace

void linearizeModel(
  const MpcStateVector & x_bar,
  const MpcModel & model,
  const MpcInputVector & external_wrench,
  double dt,
  MpcStateMatrix & A,
  MpcInputMatrix & B,
  MpcStateVector & c)
{
  A.setIdentity();
  B.setZero();
  c.setZero();

  // Turning while moving couples surge and sway. It is held constant during the step.
  const double yaw_rate = x_bar(7);
  const MpcInputVector coriolis(
    model.inertia(1) * x_bar(5) * yaw_rate, -model.inertia(0) * x_bar(4) * yaw_rate, 0.0, 0.0);

  // Body velocities. Each axis is v' = -rate v + gain (tau + offset).
  Eigen::Vector4d travel_velocity;  // Displacement per unit of initial velocity.
  Eigen::Vector4d travel_input;     // Displacement per unit of wrench.
  Eigen::Vector4d travel_offset;
  for (int i = 0; i < kMpcInputSize; ++i) {
    const double v = x_bar(4 + i);
    const double gain = 1.0 / std::max(model.inertia(i), kMinInertia);
    const double rate =
      (model.linear_damping(i) + 2.0 * model.quadratic_damping(i) * std::abs(v)) * gain;
    const double offset = external_wrench(i) - model.static_wrench(i) + coriolis(i) +
      model.quadratic_damping(i) * std::abs(v) * v;
    double phi1 = 0.0;
    double phi2 = 0.0;
    dampingIntegrals(rate, dt, phi1, phi2);

    A(4 + i, 4 + i) = 1.0 - rate * phi1;
    B(4 + i, i) = phi1 * gain;
    c(4 + i) = phi1 * gain * offset;
    travel_velocity(i) = phi1;
    travel_input(i) = phi2 * gain;
    travel_offset(i) = phi2 * gain * offset;
  }

  // Heave and yaw displacements do not depend on the heading.
  for (const int i : {2, 3}) {
    A(i, 4 + i) = travel_velocity(i);
    B(i, i) = travel_input(i);
    c(i) = travel_offset(i);
  }

  // Surge and sway, rotated to the world with the heading halfway through the step.
  const double half_turn = 0.5 * travel_velocity(3) * yaw_rate;
  const double yaw = x_bar(3) + half_turn;
  const double cos_yaw = std::cos(yaw);
  const double sin_yaw = std::sin(yaw);
  Eigen::Matrix2d rotation;
  rotation << cos_yaw, -sin_yaw, sin_yaw, cos_yaw;
  A.block<2, 2>(0, 4) = rotation * travel_velocity.head<2>().asDiagonal();
  B.block<2, 2>(0, 0) = rotation * travel_input.head<2>().asDiagonal();
  c.head<2>() = rotation * travel_offset.head<2>();

  const double u = x_bar(4);
  const double v = x_bar(5);
  const Eigen::Vector2d heading_effect =
    dt * Eigen::Vector2d(-u * sin_yaw - v * cos_yaw, u * cos_yaw - v * sin_yaw);
  A.block<2, 1>(0, 3) = heading_effect;
  A.block<2, 1>(0, 7) = 0.5 * travel_velocity(3) * heading_effect;
  c.head<2>() -= yaw * heading_effect;
}

void DisturbanceEstimator::configure(
  const MpcModel & model,
  double bandwidth,
  const MpcInputVector & limit)
{
  model_ = model;
  bandwidth_ = std::max(0.0, bandwidth);
  limit_ = limit.cwiseMax(MpcInputVector::Zero());
  reset();
}

void DisturbanceEstimator::reset()
{
  estimate_.setZero();
  has_previous_state_ = false;
}

const MpcInputVector & DisturbanceEstimator::update(
  const MpcStateVector & state,
  const MpcInputVector & applied_wrench,
  double elapsed)
{
  if (has_previous_state_ && elapsed > 0.0) {
    MpcStateMatrix A;
    MpcInputMatrix B;
    MpcStateVector c;
    linearizeModel(previous_state_, model_, estimate_, elapsed, A, B, c);
    for (int i = 0; i < kMpcInputSize; ++i) {
      const double predicted =
        A(4 + i, 4 + i) * previous_state_(4 + i) + B(4 + i, i) * applied_wrench(i) + c(4 + i);
      const double unexplained_wrench = (state(4 + i) - predicted) / B(4 + i, i);
      const double gain = -std::expm1(-bandwidth_ * elapsed);
      estimate_(i) =
        std::clamp(estimate_(i) + gain * unexplained_wrench, -limit_(i), limit_(i));
    }
  }
  previous_state_ = state;
  has_previous_state_ = true;
  return estimate_;
}

struct Mpc4dofSolver::Qp
{
  explicit Qp(int horizon)
  : variables(kMpcInputSize * horizon),
    constraints(2 * variables - kMpcInputSize),
    hessian(Eigen::MatrixXd::Zero(variables, variables)),
    gradient(Eigen::VectorXd::Zero(variables)),
    lower(Eigen::VectorXd::Zero(constraints)),
    upper(Eigen::VectorXd::Zero(constraints)),
    rate_rows(RowMajorMatrix::Zero(constraints - variables, variables)),
    solution(Eigen::VectorXd::Zero(variables)),
    multipliers(Eigen::VectorXd::Zero(constraints)),
    sense(static_cast<size_t>(constraints), 0)
  {
    // The first `variables` constraints are the wrench limits; the rest, the wrench rates of the
    // second step onwards. The rate of the first step is part of its wrench limits.
    for (int row = 0; row < constraints - variables; ++row) {
      rate_rows(row, row) = -1.0;
      rate_rows(row, row + kMpcInputSize) = 1.0;
    }
    problem.n = variables;
    problem.m = constraints;
    problem.ms = variables;
    problem.H = hessian.data();
    problem.f = gradient.data();
    problem.A = rate_rows.data();
    problem.bupper = upper.data();
    problem.blower = lower.data();
    problem.sense = sense.data();
    result.x = solution.data();
    result.lam = multipliers.data();
  }

  ~Qp()
  {
    release();
  }

  void release()
  {
    if (ready) {
      free_daqp_workspace(&workspace);
      free_daqp_ldp(&workspace);
      workspace = DAQPWorkspace{};
      ready = false;
    }
  }

  bool setup(double time_limit_ms)
  {
    release();
    c_float setup_time = 0.0;
    ready = true;
    if (setup_daqp(&problem, &workspace, &setup_time) < 0) {
      return false;
    }
    workspace.settings->time_limit = std::max(0.0, time_limit_ms) * 1e-3;
    return true;
  }

  bool solve()
  {
    constexpr int kUpdateMask =
      DAQP_UPDATE_Rinv + DAQP_UPDATE_M + DAQP_UPDATE_v + DAQP_UPDATE_d;
    if (!ready || daqp_update_ldp(kUpdateMask, &workspace, &problem) < 0) {
      return false;
    }
    daqp_solve(&result, &workspace);
    return result.exitflag > 0 && solution.allFinite();
  }

  using RowMajorMatrix = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;

  int variables;
  int constraints;
  Eigen::MatrixXd hessian;
  Eigen::VectorXd gradient;
  Eigen::VectorXd lower;
  Eigen::VectorXd upper;
  RowMajorMatrix rate_rows;
  Eigen::VectorXd solution;
  Eigen::VectorXd multipliers;
  std::vector<int> sense;
  DAQPProblem problem{};
  DAQPWorkspace workspace{};
  DAQPResult result{};
  bool ready{false};
};

Mpc4dofSolver::Mpc4dofSolver() = default;
Mpc4dofSolver::~Mpc4dofSolver() = default;

bool Mpc4dofSolver::configure(const MpcSolverConfig & config)
{
  config_ = config;
  config_.horizon = std::max(2, config.horizon);
  config_.prediction_dt = std::max(1e-3, config.prediction_dt);
  config_.control_period = std::max(1e-3, config.control_period);
  config_.wrench_rate_limit = config.wrench_rate_limit.cwiseMax(MpcInputVector::Zero());
  config_.q_state = config.q_state.cwiseMax(MpcStateVector::Zero());
  config_.r_input = config.r_input.cwiseMax(MpcInputVector::Constant(kMinInputWeight));
  config_.s_delta_input = config.s_delta_input.cwiseMax(MpcInputVector::Zero());
  config_.terminal_weight_scale = std::max(0.0, config.terminal_weight_scale);
  if ((config_.wrench_min.array() > config_.wrench_max.array()).any()) {
    return false;
  }

  const auto horizon = static_cast<size_t>(config_.horizon);
  A_.assign(horizon, MpcStateMatrix::Identity());
  B_.assign(horizon, MpcInputMatrix::Zero());
  c_.assign(horizon, MpcStateVector::Zero());
  free_response_.assign(horizon + 1, MpcStateVector::Zero());
  sensitivity_.assign(horizon * horizon, MpcInputMatrix::Zero());
  plan_.assign(horizon, MpcInputVector::Zero());

  qp_ = std::make_unique<Qp>(config_.horizon);
  buildProblem(
    MpcStateVector::Zero(), MpcStateVector::Zero(), MpcInputVector::Zero(),
    MpcInputVector::Zero());
  return qp_->setup(config_.time_limit_ms);
}

void Mpc4dofSolver::reset(const MpcInputVector & wrench)
{
  std::fill(plan_.begin(), plan_.end(), wrench);
}

bool Mpc4dofSolver::solve(
  const MpcStateVector & state,
  const MpcStateVector & reference,
  const MpcInputVector & disturbance,
  const MpcInputVector & previous_wrench,
  MpcInputVector & wrench)
{
  shiftPlan();
  wrench = plan_.front();
  if (!qp_) {
    return false;
  }

  buildProblem(state, reference, disturbance, previous_wrench);
  if (!qp_->solve()) {
    return false;
  }

  for (int step = 0; step < config_.horizon; ++step) {
    plan_[static_cast<size_t>(step)] =
      qp_->solution.segment<kMpcInputSize>(kMpcInputSize * step);
  }
  wrench = plan_.front();
  return true;
}

int Mpc4dofSolver::iterations() const
{
  return qp_ ? qp_->result.iter : 0;
}

void Mpc4dofSolver::shiftPlan()
{
  // The plan is sampled every prediction_dt, but a new one is computed every control_period.
  const double fraction = std::min(1.0, config_.control_period / config_.prediction_dt);
  for (size_t step = 0; step + 1 < plan_.size(); ++step) {
    plan_[step] += fraction * (plan_[step + 1] - plan_[step]);
  }
}

void Mpc4dofSolver::buildProblem(
  const MpcStateVector & state,
  const MpcStateVector & reference,
  const MpcInputVector & disturbance,
  const MpcInputVector & previous_wrench)
{
  const int horizon = config_.horizon;
  const auto sensitivity = [this, horizon](int step, int input) -> MpcInputMatrix & {
      return sensitivity_[static_cast<size_t>(step * horizon + input)];
    };
  const auto stateWeights = [this, horizon](int step) -> MpcStateVector {
      return step == horizon - 1 ?
             MpcStateVector(config_.terminal_weight_scale * config_.q_state) : config_.q_state;
    };

  // Linearize along the trajectory that the previous plan produces from the current state.
  MpcStateVector x_bar = state;
  free_response_[0] = state;
  for (int step = 0; step < horizon; ++step) {
    const auto k = static_cast<size_t>(step);
    linearizeModel(
      x_bar, config_.model, disturbance, config_.prediction_dt, A_[k], B_[k], c_[k]);
    x_bar = (A_[k] * x_bar + B_[k] * plan_[k] + c_[k]).eval();
    free_response_[k + 1].noalias() = A_[k] * free_response_[k];
    free_response_[k + 1] += c_[k];
  }

  // Effect of the wrench of each step on every later state.
  for (int input = 0; input < horizon; ++input) {
    sensitivity(input, input) = B_[static_cast<size_t>(input)];
    for (int step = input + 1; step < horizon; ++step) {
      sensitivity(step, input).noalias() =
        A_[static_cast<size_t>(step)] * sensitivity(step - 1, input);
    }
  }

  // Tracking cost. The backward recursion reuses the products between steps.
  auto & H = qp_->hessian;
  auto & g = qp_->gradient;
  for (int input = 0; input < horizon; ++input) {
    MpcInputMatrix adjoint = MpcInputMatrix::Zero();
    for (int step = horizon - 1; step >= input; --step) {
      MpcInputMatrix next = stateWeights(step).asDiagonal() * sensitivity(step, input);
      if (step + 1 < horizon) {
        next.noalias() += A_[static_cast<size_t>(step + 1)].transpose() * adjoint;
      }
      adjoint = next;
      H.block<kMpcInputSize, kMpcInputSize>(kMpcInputSize * step, kMpcInputSize * input)
      .noalias() = B_[static_cast<size_t>(step)].transpose() * adjoint;
    }
  }
  MpcStateVector adjoint = MpcStateVector::Zero();
  for (int step = horizon - 1; step >= 0; --step) {
    const auto k = static_cast<size_t>(step);
    MpcStateVector next = stateWeights(step).cwiseProduct(free_response_[k + 1] - reference);
    if (step + 1 < horizon) {
      next.noalias() += A_[k + 1].transpose() * adjoint;
    }
    adjoint = next;
    g.segment<kMpcInputSize>(kMpcInputSize * step).noalias() = B_[k].transpose() * adjoint;
  }

  // Input cost and limits. The effort is penalized around the wrench that holds the vehicle
  // still, so compensating a disturbance does not cost position error.
  const MpcInputVector holding_wrench = (config_.model.static_wrench - disturbance)
    .cwiseMax(config_.wrench_min).cwiseMin(config_.wrench_max);
  const MpcInputVector first_rate = config_.control_period * config_.wrench_rate_limit;
  const MpcInputVector rate = config_.prediction_dt * config_.wrench_rate_limit;
  for (int step = 0; step < horizon; ++step) {
    for (int axis = 0; axis < kMpcInputSize; ++axis) {
      const int variable = kMpcInputSize * step + axis;
      const double s = config_.s_delta_input(axis);
      H(variable, variable) += config_.r_input(axis) + (step + 1 < horizon ? 2.0 * s : s);
      g(variable) -= config_.r_input(axis) * holding_wrench(axis);

      double lower = config_.wrench_min(axis);
      double upper = config_.wrench_max(axis);
      if (step == 0) {
        g(variable) -= s * previous_wrench(axis);
        const double previous = std::clamp(previous_wrench(axis), lower, upper);
        lower = std::max(lower, previous - first_rate(axis));
        upper = std::min(upper, previous + first_rate(axis));
      } else {
        H(variable, variable - kMpcInputSize) -= s;
        const int row = qp_->variables + variable - kMpcInputSize;
        qp_->lower(row) = -rate(axis);
        qp_->upper(row) = rate(axis);
      }
      qp_->lower(variable) = lower;
      qp_->upper(variable) = upper;
    }
  }
  H.triangularView<Eigen::StrictlyUpper>() = H.transpose();
}

}  // namespace sura_controllers::auv
