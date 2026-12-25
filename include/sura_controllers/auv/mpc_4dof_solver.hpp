#pragma once

#include <memory>
#include <vector>

#include <Eigen/Dense>

namespace sura_controllers::auv
{

// State: [x, y, z, yaw, u, v, w, r]. Input: [X, Y, Z, N].
constexpr int kMpcStateSize = 8;
constexpr int kMpcInputSize = 4;

using MpcStateVector = Eigen::Matrix<double, kMpcStateSize, 1>;
using MpcInputVector = Eigen::Matrix<double, kMpcInputSize, 1>;
using MpcStateMatrix = Eigen::Matrix<double, kMpcStateSize, kMpcStateSize>;
using MpcInputMatrix = Eigen::Matrix<double, kMpcStateSize, kMpcInputSize>;

struct MpcModel
{
  Eigen::Vector4d inertia{Eigen::Vector4d::Ones()};
  Eigen::Vector4d linear_damping{Eigen::Vector4d::Zero()};
  Eigen::Vector4d quadratic_damping{Eigen::Vector4d::Zero()};
  // Constant wrench that the thrusters have to overcome.
  Eigen::Vector4d static_wrench{Eigen::Vector4d::Zero()};
};

// Affine model x[k + 1] = A x[k] + B tau[k] + c, valid around (x_bar, tau_bar). The damping is
// integrated exactly, so the prediction stays stable with steps longer than the vehicle dynamics.
void linearizeModel(
  const MpcStateVector & x_bar,
  const MpcModel & model,
  const MpcInputVector & external_wrench,
  double dt,
  MpcStateMatrix & A,
  MpcInputMatrix & B,
  MpcStateVector & c);

// Estimates the wrench that the model does not explain (current, buoyancy, tether, model error)
// by comparing the measured body velocity with the predicted one.
class DisturbanceEstimator
{
public:
  void configure(const MpcModel & model, double bandwidth, const MpcInputVector & limit);
  void reset();
  const MpcInputVector & update(
    const MpcStateVector & state,
    const MpcInputVector & applied_wrench,
    double elapsed);
  const MpcInputVector & estimate() const {return estimate_;}

private:
  MpcModel model_;
  MpcInputVector limit_{MpcInputVector::Zero()};
  MpcInputVector estimate_{MpcInputVector::Zero()};
  MpcStateVector previous_state_{MpcStateVector::Zero()};
  double bandwidth_{0.0};
  bool has_previous_state_{false};
};

struct MpcSolverConfig
{
  int horizon{20};
  double prediction_dt{0.1};
  double control_period{0.05};
  MpcInputVector wrench_min{MpcInputVector::Constant(-40.0)};
  MpcInputVector wrench_max{MpcInputVector::Constant(40.0)};
  // Per second.
  MpcInputVector wrench_rate_limit{MpcInputVector::Constant(100.0)};
  MpcStateVector q_state{MpcStateVector::Ones()};
  MpcInputVector r_input{MpcInputVector::Ones()};
  MpcInputVector s_delta_input{MpcInputVector::Ones()};
  double terminal_weight_scale{5.0};
  double time_limit_ms{8.0};
  MpcModel model;
};

// Condensed linear time-varying MPC solved with DAQP (dual active set). All the memory is
// allocated in configure(); solve() does not allocate.
class Mpc4dofSolver
{
public:
  Mpc4dofSolver();
  ~Mpc4dofSolver();
  Mpc4dofSolver(const Mpc4dofSolver &) = delete;
  Mpc4dofSolver & operator=(const Mpc4dofSolver &) = delete;

  bool configure(const MpcSolverConfig & config);

  // Forgets the previous plan and assumes that `wrench` is being applied.
  void reset(const MpcInputVector & wrench);

  // Computes the wrench to apply now. When it returns false, `wrench` is the one that the
  // previous plan had for this instant.
  bool solve(
    const MpcStateVector & state,
    const MpcStateVector & reference,
    const MpcInputVector & disturbance,
    const MpcInputVector & previous_wrench,
    MpcInputVector & wrench);

  int iterations() const;

private:
  struct Qp;

  void shiftPlan();
  void buildProblem(
    const MpcStateVector & state,
    const MpcStateVector & reference,
    const MpcInputVector & disturbance,
    const MpcInputVector & previous_wrench);

  MpcSolverConfig config_;
  std::vector<MpcStateMatrix> A_;
  std::vector<MpcInputMatrix> B_;
  std::vector<MpcStateVector> c_;
  std::vector<MpcStateVector> free_response_;
  std::vector<MpcInputMatrix> sensitivity_;
  std::vector<MpcInputVector> plan_;
  std::unique_ptr<Qp> qp_;
};

}  // namespace sura_controllers::auv
