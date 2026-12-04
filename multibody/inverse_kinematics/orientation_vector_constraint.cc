#include "drake/multibody/inverse_kinematics/orientation_vector_constraint.h"

#include <cmath>

#include "drake/math/autodiff_gradient.h"
#include "drake/math/cross_product.h"
#include "drake/multibody/inverse_kinematics/kinematic_evaluator_utilities.h"

namespace drake {
namespace multibody {

using internal::RefFromPtrOrThrow;
using internal::ThrowIfFrameNotInPlant;
using internal::UpdateContextConfiguration;
using math::RotationMatrix;
using math::RotationMatrixd;

namespace {

// Returns the upper bound on a_AB. The lower bound is its negative.
Eigen::Vector3d MakeUpperBound(double angle_tolerance) {
  DRAKE_THROW_UNLESS(angle_tolerance >= 0);
  return Eigen::Vector3d::Constant(angle_tolerance);
}

// Calculates the Euler vector a = θk̂ of R_AB, with θ ∈ [0, π]. If `G` is not
// null, also calculates the matrix G(a) that maps ω_AB_A, the angular velocity
// of B in A expressed in A, to the time derivative of a:
//
//   ȧ = G(a) ω_AB_A,
//   G(a) = I − (θ/2)[k̂]× + (1 − (θ/2)cot(θ/2))[k̂]×²,
//
// where [k̂]× is the skew-symmetric matrix for which [k̂]× v = k̂ × v. G(a) is
// the inverse of what Lie group texts call the left Jacobian of SO(3); see
// e.g. J. Solà, J. Deray, and D. Atchuthan, "A micro Lie theory for state
// estimation in robotics," arXiv:1812.01537, 2018. Its singular values are 1
// (along k̂) and (θ/2)/sin(θ/2) (twice, perpendicular to k̂), which lie in
// [1, π/2] on [0, π], so it is well conditioned there.
//
// Written with the unit axis k̂, G(a) has no 1/θ² and needs no small-angle
// approximation. The only special case is θ = 0 exactly, where (θ/2)cot(θ/2)
// is 0/0; its limit there is 1, so G = I. We compute (θ/2)cot(θ/2) as
// (θ/2)/tan(θ/2), because cot(θ/2) would overflow for a subnormal θ.
//
// Near θ = 0, c = 1 − (θ/2)cot(θ/2) ≈ θ²/12 loses its relative accuracy to
// cancellation, but its absolute error stays at roundoff. Since c multiplies
// [k̂]×², whose norm is at most 1, G(a) is still accurate to roundoff. Likewise,
// k̂ itself is accurate only to about ε/θ, but apart from that term it enters
// G(a) only as (θ/2)[k̂]× = [a]×/2, and a = θk̂ is accurate to roundoff. In terms
// of a, the last term would be (c/θ²)[a]×² instead, whose coefficient is 0/0
// once θ² underflows, so that form would need a Taylor series near θ = 0.
//
// We can't get ȧ by differentiating through ToAngleAxis() with autodiff. At the
// identity, Eigen sets the angle and axis to constants, so that derivative is
// zero exactly where the constraint is satisfied.
Eigen::Vector3d CalcEulerVector(const RotationMatrixd& R_AB,
                                Eigen::Matrix3d* G) {
  const Eigen::AngleAxisd theta_k = R_AB.ToAngleAxis();
  const double theta = theta_k.angle();
  const Eigen::Vector3d& k = theta_k.axis();
  if (G != nullptr) {
    if (theta == 0) {
      G->setIdentity();
    } else {
      const double half_theta = theta / 2;
      const double c = 1 - half_theta / std::tan(half_theta);
      const Eigen::Matrix3d K = math::VectorToSkewSymmetric(k);
      *G = Eigen::Matrix3d::Identity() - half_theta * K + c * K * K;
    }
  }
  return theta * k;
}

// Calculates a_AB and its gradient for a double plant and an autodiff x. Since
// A is fixed in A̅ and B is fixed in B̅, ω_AB = ω_AbarBbar, so
//
//   ∂a/∂q = G(a) R_AAbar Jq_w_AbarBbar_Abar,
//
// where Jq_w_AbarBbar_Abar is the Jacobian of B̅'s angular velocity in A̅,
// expressed in A̅, with respect to q̇.
void CalcEulerVectorAndGradient(const systems::Context<double>& context,
                                const MultibodyPlant<double>& plant,
                                const Frame<double>& frameAbar,
                                const Frame<double>& frameBbar,
                                const RotationMatrixd& R_AAbar,
                                const RotationMatrixd& R_AB,
                                const Eigen::Ref<const AutoDiffVecXd>& x,
                                AutoDiffVecXd* y) {
  Eigen::Matrix3d G;
  const Eigen::Vector3d a_AB = CalcEulerVector(R_AB, &G);
  Eigen::Matrix3Xd Jq_w_AbarBbar(3, plant.num_positions());
  plant.CalcJacobianAngularVelocity(context, JacobianWrtVariable::kQDot,
                                    frameBbar, frameAbar, frameAbar,
                                    &Jq_w_AbarBbar);
  const Eigen::Matrix3Xd dadq = G * R_AAbar.matrix() * Jq_w_AbarBbar;
  *y = math::InitializeAutoDiff(a_AB, dadq * math::ExtractGradient(x));
}

// Calculates a_AB and its gradient from an autodiff R_AB. Each column of the
// gradient of R_AB, ∂R_AB/∂zⱼ, gives ∂ω_AB_A/∂zⱼ as the vector of the
// skew-symmetric matrix (∂R_AB/∂zⱼ) R_ABᵀ, and ∂a/∂zⱼ = G(a) ∂ω_AB_A/∂zⱼ.
void CalcEulerVectorAndGradient(const RotationMatrix<AutoDiffXd>& R_AB_ad,
                                AutoDiffVecXd* y) {
  const Eigen::Matrix3d R_AB = math::ExtractValue(R_AB_ad.matrix());
  const Eigen::MatrixXd dR_AB = math::ExtractGradient(R_AB_ad.matrix());
  Eigen::Matrix3d G;
  const Eigen::Vector3d a_AB =
      CalcEulerVector(RotationMatrixd::MakeUnchecked(R_AB), &G);
  Eigen::Matrix3Xd dw_AB_A(3, dR_AB.cols());
  for (int j = 0; j < dR_AB.cols(); ++j) {
    const Eigen::Matrix3d W =
        Eigen::Map<const Eigen::Matrix3d>(dR_AB.col(j).data()) *
        R_AB.transpose();
    dw_AB_A.col(j) <<             // BR
        (W(2, 1) - W(1, 2)) / 2,  // BR
        (W(0, 2) - W(2, 0)) / 2,  // BR
        (W(1, 0) - W(0, 1)) / 2;
  }
  *y = math::InitializeAutoDiff(a_AB, G * dw_AB_A);
}

// The supported combinations are
//   T = AutoDiffXd, S = AutoDiffXd
//   T = double, S = double
//   T = double, S = AutoDiffXd
template <typename T, typename S>
void DoEvalGeneric(const MultibodyPlant<T>& plant, systems::Context<T>* context,
                   FrameIndex frameAbar_index, FrameIndex frameBbar_index,
                   const RotationMatrixd& R_AAbar,
                   const RotationMatrixd& R_BbarB,
                   const Eigen::Ref<const VectorX<S>>& x, VectorX<S>* y) {
  UpdateContextConfiguration(context, plant, x);
  const Frame<T>& frameAbar = plant.get_frame(frameAbar_index);
  const Frame<T>& frameBbar = plant.get_frame(frameBbar_index);
  const RotationMatrix<T> R_AbarBbar =
      plant.CalcRelativeRotationMatrix(*context, frameAbar, frameBbar);
  const RotationMatrix<T> R_AB =
      R_AAbar.cast<T>() * R_AbarBbar * R_BbarB.cast<T>();
  if constexpr (std::is_same_v<T, AutoDiffXd>) {
    CalcEulerVectorAndGradient(R_AB, y);  // T=S=AutoDiffXd
  } else if constexpr (std::is_same_v<S, double>) {
    *y = CalcEulerVector(R_AB, nullptr);  // T=S=double; no gradient needed.
  } else {
    CalcEulerVectorAndGradient(*context, plant, frameAbar, frameBbar, R_AAbar,
                               R_AB, x, y);  // T=double, S=AutoDiffXd
  }
}

template <typename Return, typename Instance>
Return* MaybeMatch(Instance* instance) {
  if constexpr (std::is_same_v<Instance, Return>) {
    return instance;
  } else {
    return nullptr;
  }
}

}  // namespace

OrientationVectorConstraint::~OrientationVectorConstraint() = default;

OrientationVectorConstraint::OrientationVectorConstraint(
    const MultibodyPlant<double>* const plant, const Frame<double>& frameAbar,
    const RotationMatrixd& R_AbarA, const Frame<double>& frameBbar,
    const RotationMatrixd& R_BbarB, double angle_tolerance,
    systems::Context<double>* plant_context)
    : OrientationVectorConstraint(plant, frameAbar, R_AbarA, frameBbar, R_BbarB,
                                  angle_tolerance, plant_context, 0) {}

OrientationVectorConstraint::OrientationVectorConstraint(
    const MultibodyPlant<AutoDiffXd>* const plant,
    const Frame<AutoDiffXd>& frameAbar, const RotationMatrixd& R_AbarA,
    const Frame<AutoDiffXd>& frameBbar, const RotationMatrixd& R_BbarB,
    double angle_tolerance, systems::Context<AutoDiffXd>* plant_context)
    : OrientationVectorConstraint(plant, frameAbar, R_AbarA, frameBbar, R_BbarB,
                                  angle_tolerance, plant_context, 0) {}

template <typename T>
OrientationVectorConstraint::OrientationVectorConstraint(
    const MultibodyPlant<T>* plant, const Frame<T>& frameAbar,
    const RotationMatrixd& R_AbarA, const Frame<T>& frameBbar,
    const RotationMatrixd& R_BbarB, double angle_tolerance,
    systems::Context<T>* plant_context, int)
    : solvers::Constraint(3, RefFromPtrOrThrow(plant).num_positions(),
                          -MakeUpperBound(angle_tolerance),
                          MakeUpperBound(angle_tolerance)),
      plant_double_(MaybeMatch<const MultibodyPlant<double>>(plant)),
      frameAbar_index_(frameAbar.index()),
      frameBbar_index_(frameBbar.index()),
      R_AAbar_(R_AbarA.inverse()),
      R_BbarB_(R_BbarB),
      context_double_(MaybeMatch<systems::Context<double>>(plant_context)),
      plant_autodiff_(MaybeMatch<const MultibodyPlant<AutoDiffXd>>(plant)),
      context_autodiff_(
          MaybeMatch<systems::Context<AutoDiffXd>>(plant_context)) {
  if (plant_context == nullptr) {
    throw std::invalid_argument(
        "OrientationVectorConstraint(): plant_context is nullptr.");
  }
  ThrowIfFrameNotInPlant(*plant, frameAbar,
                         "OrientationVectorConstraint(): frameAbar");
  ThrowIfFrameNotInPlant(*plant, frameBbar,
                         "OrientationVectorConstraint(): frameBbar");
}

void OrientationVectorConstraint::DoEval(
    const Eigen::Ref<const Eigen::VectorXd>& x, Eigen::VectorXd* y) const {
  if (use_autodiff()) {
    AutoDiffVecXd y_t;
    Eval(x.cast<AutoDiffXd>(), &y_t);
    *y = math::ExtractValue(y_t);
  } else {
    DoEvalGeneric(*plant_double_, context_double_, frameAbar_index_,
                  frameBbar_index_, R_AAbar_, R_BbarB_, x, y);
  }
}

void OrientationVectorConstraint::DoEval(
    const Eigen::Ref<const AutoDiffVecXd>& x, AutoDiffVecXd* y) const {
  if (use_autodiff()) {
    DoEvalGeneric(*plant_autodiff_, context_autodiff_, frameAbar_index_,
                  frameBbar_index_, R_AAbar_, R_BbarB_, x, y);
  } else {
    DoEvalGeneric(*plant_double_, context_double_, frameAbar_index_,
                  frameBbar_index_, R_AAbar_, R_BbarB_, x, y);
  }
}

}  // namespace multibody
}  // namespace drake
