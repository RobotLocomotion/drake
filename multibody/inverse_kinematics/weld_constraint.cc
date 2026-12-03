#include "drake/multibody/inverse_kinematics/weld_constraint.h"

#include <cmath>

#include "drake/math/autodiff_gradient.h"
#include "drake/math/cross_product.h"
#include "drake/multibody/inverse_kinematics/kinematic_evaluator_utilities.h"

namespace drake {
namespace multibody {

using internal::RefFromPtrOrThrow;
using internal::UpdateContextConfiguration;
using math::RigidTransform;
using math::RigidTransformd;
using math::RotationMatrixd;

namespace {

// Returns the upper bound on g = [a_PQ; p_PoQo_P]. The lower bound is its
// negative.
Vector6d MakeUpperBound(double position_tolerance, double angle_tolerance) {
  DRAKE_THROW_UNLESS(position_tolerance >= 0);
  DRAKE_THROW_UNLESS(angle_tolerance >= 0);
  Vector6d upper;
  upper << Eigen::Vector3d::Constant(angle_tolerance),
      Eigen::Vector3d::Constant(position_tolerance);
  return upper;
}

// Calculates the Euler vector a = θk̂ of R_PQ, with θ ∈ [0, π]. If `N` is not
// null, also calculates the matrix N(a) that maps ω_PQ_P, the angular velocity
// of Q in P expressed in P, to the time derivative of a:
//
//   ȧ = N(a) ω_PQ_P,
//   N(a) = I − (θ/2)[k̂]× + (1 − (θ/2)cot(θ/2))[k̂]×²,
//
// where [k̂]× is the skew-symmetric matrix for which [k̂]× v = k̂ × v. N(a) is
// the inverse of what Lie group texts call the left Jacobian of SO(3); see
// e.g. J. Solà, J. Deray, and D. Atchuthan, "A micro Lie theory for state
// estimation in robotics," arXiv:1812.01537, 2018. Its singular values are 1
// (along k̂) and (θ/2)/sin(θ/2) (twice, perpendicular to k̂), which lie in
// [1, π/2] on [0, π], so it is well conditioned there.
//
// Written with the unit axis k̂, N(a) has no 1/θ² and needs no small-angle
// approximation. The only special case is θ = 0 exactly, where (θ/2)cot(θ/2)
// is 0/0; its limit there is 1, so N = I. We compute (θ/2)cot(θ/2) as
// (θ/2)/tan(θ/2), because forming cot(θ/2) = 1/tan(θ/2) first would overflow
// for a subnormal θ.
//
// We can't get ȧ by differentiating through ToAngleAxis() with autodiff. At the
// identity, Eigen sets the angle and axis to constants, so that derivative is
// zero exactly where the weld is satisfied.
Eigen::Vector3d CalcEulerVector(const RotationMatrixd& R_PQ,
                                Eigen::Matrix3d* N = nullptr) {
  const Eigen::AngleAxisd theta_k = R_PQ.ToAngleAxis();
  const double theta = theta_k.angle();
  const Eigen::Vector3d& k = theta_k.axis();
  if (N != nullptr) {
    if (theta == 0) {
      N->setIdentity();
    } else {
      const double half_theta = theta / 2;
      const double c = 1 - half_theta / std::tan(half_theta);
      const Eigen::Matrix3d K = math::VectorToSkewSymmetric(k);
      *N = Eigen::Matrix3d::Identity() - half_theta * K + c * K * K;
    }
  }
  return theta * k;
}

// Calculates g = [a_PQ; p_PoQo_P] with T = S = double.
void CalcWeldValue(const RigidTransformd& X_PQ, Eigen::VectorXd* y) {
  y->resize(6);
  *y << CalcEulerVector(X_PQ.rotation()), X_PQ.translation();
}

// Calculates g and its gradient for a double plant and an autodiff x. Since P
// is fixed in A and Q is fixed in B, ω_PQ = ω_AB and Qo's velocity in P is its
// velocity in A, so
//
//   ∂g/∂q = [N(a) R_PA Jq_w_AB_A ]
//           [     R_PA Jq_v_AQo_A],
//
// where [Jq_w_AB_A; Jq_v_AQo_A] = Jq_V_AQo_A is the Jacobian of Qo's spatial
// velocity in A, expressed in A, with respect to q̇.
void CalcWeldValueAndGradient(
    const systems::Context<double>& context,
    const MultibodyPlant<double>& plant, const Frame<double>& frameA,
    const RotationMatrixd& R_PA, const Frame<double>& frameB,
    const Eigen::Vector3d& p_BQ, const RigidTransformd& X_PQ,
    const Eigen::Ref<const AutoDiffVecXd>& x, AutoDiffVecXd* y) {
  Eigen::Matrix3d N;
  const Eigen::Vector3d a_PQ = CalcEulerVector(X_PQ.rotation(), &N);
  Eigen::MatrixXd Jq_V_AQo_A(6, plant.num_positions());
  plant.CalcJacobianSpatialVelocity(context, JacobianWrtVariable::kQDot, frameB,
                                    p_BQ, frameA, frameA, &Jq_V_AQo_A);
  Eigen::Matrix<double, 6, Eigen::Dynamic> dgdq(6, plant.num_positions());
  dgdq.topRows<3>() = N * R_PA.matrix() * Jq_V_AQo_A.topRows<3>();
  dgdq.bottomRows<3>() = R_PA.matrix() * Jq_V_AQo_A.bottomRows<3>();
  Vector6d g;
  g << a_PQ, X_PQ.translation();
  *y = math::InitializeAutoDiff(g, dgdq * math::ExtractGradient(x));
}

// Calculates g and its gradient from an autodiff X_PQ. p_PoQo_P is smooth, so
// its autodiff gradient is used as is. For a_PQ, each column of the gradient
// of R_PQ, ∂R_PQ/∂zⱼ, gives ∂ω_PQ_P/∂zⱼ as the vector of the skew-symmetric
// matrix (∂R_PQ/∂zⱼ) R_PQᵀ, and ∂a/∂zⱼ = N(a) ∂ω_PQ_P/∂zⱼ.
void CalcWeldValueAndGradient(const RigidTransform<AutoDiffXd>& X_PQ,
                              AutoDiffVecXd* y) {
  const Eigen::Matrix3d R_PQ = math::ExtractValue(X_PQ.rotation().matrix());
  const Eigen::MatrixXd dR_PQ = math::ExtractGradient(X_PQ.rotation().matrix());
  Eigen::Matrix3d N;
  const Eigen::Vector3d a_PQ =
      CalcEulerVector(RotationMatrixd::MakeUnchecked(R_PQ), &N);
  Eigen::Matrix3Xd dw_PQ_P(3, dR_PQ.cols());
  for (int j = 0; j < dR_PQ.cols(); ++j) {
    const Eigen::Matrix3d W =
        Eigen::Map<const Eigen::Matrix3d>(dR_PQ.col(j).data()) *
        R_PQ.transpose();
    dw_PQ_P.col(j) << (W(2, 1) - W(1, 2)) / 2, (W(0, 2) - W(2, 0)) / 2,
        (W(1, 0) - W(0, 1)) / 2;
  }
  y->resize(6);
  y->head<3>() = math::InitializeAutoDiff(a_PQ, N * dw_PQ_P);
  y->tail<3>() = X_PQ.translation();
}

// The supported combinations are
//   T = double, S = double
//   T = double, S = AutoDiffXd
//   T = AutoDiffXd, S = AutoDiffXd
template <typename T, typename S>
void DoEvalGeneric(const MultibodyPlant<T>& plant, systems::Context<T>* context,
                   FrameIndex frameA_index, const RigidTransformd& X_PA,
                   FrameIndex frameB_index, const RigidTransformd& X_BQ,
                   const Eigen::Ref<const VectorX<S>>& x, VectorX<S>* y) {
  UpdateContextConfiguration(context, plant, x);
  const Frame<T>& frameA = plant.get_frame(frameA_index);
  const Frame<T>& frameB = plant.get_frame(frameB_index);
  const RigidTransform<T> X_AB =
      plant.CalcRelativeTransform(*context, frameA, frameB);
  const RigidTransform<T> X_PQ = X_PA.cast<T>() * X_AB * X_BQ.cast<T>();
  if constexpr (std::is_same_v<T, AutoDiffXd>) {
    CalcWeldValueAndGradient(X_PQ, y);
  } else if constexpr (std::is_same_v<S, double>) {
    CalcWeldValue(X_PQ, y);
  } else {
    CalcWeldValueAndGradient(*context, plant, frameA, X_PA.rotation(), frameB,
                             X_BQ.translation(), X_PQ, x, y);
  }
}

template <typename T, typename U>
const MultibodyPlant<T>* MaybeMatchScalar(const MultibodyPlant<U>* instance) {
  if constexpr (std::is_same_v<T, U>) {
    return instance;
  } else {
    return nullptr;
  }
}

template <typename T, typename U>
systems::Context<T>* MaybeMatchScalar(systems::Context<U>* instance) {
  if constexpr (std::is_same_v<T, U>) {
    return instance;
  } else {
    return nullptr;
  }
}

}  // namespace

WeldConstraint::~WeldConstraint() = default;

WeldConstraint::WeldConstraint(
    const MultibodyPlant<double>* const plant, const Frame<double>& frameA,
    const RigidTransformd& X_AP, const Frame<double>& frameB,
    const RigidTransformd& X_BQ, systems::Context<double>* plant_context,
    double position_tolerance, std::optional<double> angle_tolerance)
    : WeldConstraint(plant, frameA, X_AP, frameB, X_BQ, plant_context,
                     position_tolerance,
                     angle_tolerance.value_or(position_tolerance), 0) {}

WeldConstraint::WeldConstraint(const MultibodyPlant<AutoDiffXd>* const plant,
                               const Frame<AutoDiffXd>& frameA,
                               const RigidTransformd& X_AP,
                               const Frame<AutoDiffXd>& frameB,
                               const RigidTransformd& X_BQ,
                               systems::Context<AutoDiffXd>* plant_context,
                               double position_tolerance,
                               std::optional<double> angle_tolerance)
    : WeldConstraint(plant, frameA, X_AP, frameB, X_BQ, plant_context,
                     position_tolerance,
                     angle_tolerance.value_or(position_tolerance), 0) {}

template <typename T>
WeldConstraint::WeldConstraint(
    const MultibodyPlant<T>* plant, const Frame<T>& frameA,
    const RigidTransformd& X_AP, const Frame<T>& frameB,
    const RigidTransformd& X_BQ, systems::Context<T>* plant_context,
    double position_tolerance, double angle_tolerance, int)
    : solvers::Constraint(6, RefFromPtrOrThrow(plant).num_positions(),
                          -MakeUpperBound(position_tolerance, angle_tolerance),
                          MakeUpperBound(position_tolerance, angle_tolerance)),
      plant_double_(MaybeMatchScalar<double>(plant)),
      frameA_index_(frameA.index()),
      X_PA_(X_AP.inverse()),
      frameB_index_(frameB.index()),
      X_BQ_(X_BQ),
      context_double_(MaybeMatchScalar<double>(plant_context)),
      plant_autodiff_(MaybeMatchScalar<AutoDiffXd>(plant)),
      context_autodiff_(MaybeMatchScalar<AutoDiffXd>(plant_context)) {
  if (plant_context == nullptr) {
    throw std::invalid_argument("WeldConstraint(): plant_context is nullptr.");
  }
}

void WeldConstraint::DoEval(const Eigen::Ref<const Eigen::VectorXd>& x,
                            Eigen::VectorXd* y) const {
  if (use_autodiff()) {
    AutoDiffVecXd y_t;
    Eval(x.cast<AutoDiffXd>(), &y_t);
    *y = math::ExtractValue(y_t);
  } else {
    DoEvalGeneric(*plant_double_, context_double_, frameA_index_, X_PA_,
                  frameB_index_, X_BQ_, x, y);
  }
}

void WeldConstraint::DoEval(const Eigen::Ref<const AutoDiffVecXd>& x,
                            AutoDiffVecXd* y) const {
  if (use_autodiff()) {
    DoEvalGeneric(*plant_autodiff_, context_autodiff_, frameA_index_, X_PA_,
                  frameB_index_, X_BQ_, x, y);
  } else {
    DoEvalGeneric(*plant_double_, context_double_, frameA_index_, X_PA_,
                  frameB_index_, X_BQ_, x, y);
  }
}

}  // namespace multibody
}  // namespace drake
