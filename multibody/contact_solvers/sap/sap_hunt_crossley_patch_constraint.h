#pragma once

#include <memory>
#include <vector>

#include "drake/multibody/contact_solvers/sap/sap_constraint.h"
#include "drake/multibody/contact_solvers/sap/sap_constraint_jacobian.h"
#include "drake/multibody/contact_solvers/sap/sap_hunt_crossley_constraint.h"

namespace drake {
namespace multibody {
namespace contact_solvers {
namespace internal {

/* A contact patch between two rigid bodies A and B. Its six constraint
 velocities u = J⋅v are the relative spatial velocity of B in A at O,
 expressed in W, with angular velocity first. We choose the first sample
 as O. The corresponding impulse is the spatial impulse on B at O in W.

 At sample i, the contact velocity in frame Cᵢ is Bᵢ⋅u + v_bᵢ, where
 Bᵢ⋅u = R_CᵢW⋅(v_ABc₀_W + ω_AB_W × p_OCᵢ_W). Thus Jᵢ = Bᵢ⋅J is exactly
 the Jacobian of the corresponding point constraint. Summing the point
 costs preserves convexity and gives the patch impulse and Hessian
   γ = ∑ᵢ Bᵢᵀ⋅γᵢ,  G = ∑ᵢ Bᵢᵀ⋅Gᵢ⋅Bᵢ.
 This holds even for varying normals or a rank-deficient J.

 @tparam_nonsymbolic_scalar */
template <typename T>
class SapHuntCrossleyPatchConstraint final : public SapConstraint<T> {
 public:
  struct Sample {
    SapHuntCrossleyLaw<T> law;

    // RMS of the original three-row Delassus block for this sample.
    // Assumes the driver has already excluded all locked columns. The
    // six-row aggregate estimate would change the friction regularization.
    T delassus{};
  };

  /* J maps generalized velocities to u, with angular rows first.
   @pre All samples refer to the same ordered pair of rigid bodies.
   @pre samples is non-empty and J has six rows.
   @pre Each estimate corresponds to the dynamics and locked velocities
   of the problem to be solved. MakeReduced() preserves these values.
   Rebuild the constraint if the dynamics or locked velocities change. */
  SapHuntCrossleyPatchConstraint(std::vector<Sample> samples,
                                 SapConstraintJacobian<T> J);

  int num_samples() const { return samples_.size(); }

  /* Re-evaluate a local law at the solved twist. A net wrench alone cannot
   recover self-equilibrating contact loads. Both outputs use the original
   contact frame and the velocity includes the prescribed surface bias.
   @pre 0 ≤ i < num_samples(), velocity and impulse are non-null. */
  void CalcSampleResult(int i, const T& time_step,
                        const Eigen::Ref<const Vector6<T>>& u,
                        Vector3<T>* velocity, Vector3<T>* impulse) const;

 private:
  SapHuntCrossleyPatchConstraint(const SapHuntCrossleyPatchConstraint&) =
      default;
  SapHuntCrossleyPatchConstraint& operator=(
      const SapHuntCrossleyPatchConstraint&) = delete;

  using Data = std::vector<SapHuntCrossleyConstraintData<T>>;
  using VelocityMap = Eigen::Matrix<T, 3, 6>;

  // The six-row Delassus estimate cannot determine the individual point
  // estimates. Use the per-sample values supplied at construction.
  std::unique_ptr<AbstractValue> DoMakeData(
      const T& time_step,
      const Eigen::Ref<const VectorX<T>>& delassus_estimation) const final;
  void DoCalcData(const Eigen::Ref<const VectorX<T>>& vc,
                  AbstractValue* data) const final;
  T DoCalcCost(const AbstractValue& data) const final;
  void DoCalcImpulse(const AbstractValue& data,
                     EigenPtr<VectorX<T>> gamma) const final;
  void DoCalcCostHessian(const AbstractValue& data, MatrixX<T>* G) const final;
  void DoAccumulateGeneralizedImpulses(int, const Eigen::Ref<const VectorX<T>>&,
                                       EigenPtr<VectorX<T>>) const final {}
  void DoAccumulateSpatialImpulses(int i,
                                   const Eigen::Ref<const VectorX<T>>& gamma,
                                   SpatialForce<T>* F) const final;
  std::unique_ptr<SapConstraint<T>> DoClone() const final;
  std::unique_ptr<SapConstraint<double>> DoToDouble() const final;

  std::vector<Sample> samples_;
  std::vector<VelocityMap> B_;  // B_[i] maps u to sample i, excluding bias.
};

}  // namespace internal
}  // namespace contact_solvers
}  // namespace multibody
}  // namespace drake
