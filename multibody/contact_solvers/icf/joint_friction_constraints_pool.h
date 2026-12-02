#pragma once

#include <span>
#include <vector>

#include "drake/common/drake_assert.h"
#include "drake/common/drake_copyable.h"
#include "drake/common/eigen_types.h"
#include "drake/multibody/contact_solvers/icf/abstract_constraints_pool.h"
#include "drake/multibody/contact_solvers/icf/icf_data.h"
#include "drake/multibody/contact_solvers/icf/icf_hessian.h"
#include "drake/multibody/contact_solvers/icf/reduced_mapping.h"

namespace drake {
namespace multibody {
namespace contact_solvers {
namespace icf {
namespace internal {

// Forward declaration to break circular dependencies.
template <typename T>
class IcfModel;

/* Each joint dry friction constraint acts on one DoF in a single clique.
As in SapJointFrictionConstraint, the impulse opposes the velocity v and is
bounded by γₘₐₓ = δt⋅τ_c, where τ_c is the joint's dry friction bound.

  ℓ(v) = v²/(2R)                 if |v| ≤ R⋅γₘₐₓ  (stiction)
         γₘₐₓ⋅|v| − R⋅γₘₐₓ²/2    otherwise         (sliding)

The impulse is γ = −∂ℓ/∂v = clamp(−v/R, −γₘₐₓ, γₘₐₓ). We use R = σ/Aᵢᵢ,
where A = M + δt⋅D is the clique's linearized dynamics matrix. Both R and
γₘₐₓ depend on the time step, so CalcData() uses the current model even
when CENIC retries a step with a different δt.

@tparam_nonsymbolic_scalar */
template <typename T>
class JointFrictionConstraintsPool {
 public:
  DRAKE_NO_COPY_NO_MOVE_NO_ASSIGN(JointFrictionConstraintsPool);

  /* The dimensionless regularization parameter σ. This is the same value that
  SapDriver uses for its SapJointFrictionConstraint (kFrictionSigma in
  sap_driver.cc). */
  static constexpr double kSigma = 1.0e-3;

  /* Constructs an empty pool. */
  explicit JointFrictionConstraintsPool(const IcfModel<T>* parent_model);

  ~JointFrictionConstraintsPool();

  /* @see IsAbstractConstraintsPool. */
  const IcfModel<T>& model() const { return *model_; }
  int num_constraints() const { return ssize(constraints_); }
  void AccumulateGradient(const IcfData<T>& data,
                          std::span<const int> constraints,
                          VectorX<T>* gradient) const;
  void AccumulateHessian(const IcfData<T>& data,
                         std::span<const int> constraints,
                         std::span<const int> clique_to_block,
                         IcfHessian<T>* hessian) const;
  void ReduceInto(const ReducedMapping& mapping,
                  JointFrictionConstraintsPool<T>* reduced_pool) const;

  /* @see HasJointVelocityCalcData. */
  T CalcData(const VectorX<T>& v, std::span<const int> constraints,
             JointFrictionConstraintsDataPool<T>* friction_data) const;

  /* Removes all constraints, retaining storage for the next update. */
  void Clear() { constraints_.clear(); }

  /* Adds a constraint on clique-local DoF `dof` with force bound τ_c > 0. */
  void Add(int clique, int dof, const T& friction);

  /* Evaluates the first two derivatives of ℓ(v + α⋅w) with respect to α,
  given friction_data at v + α⋅w. */
  void CalcCostAlongLine(
      const JointFrictionConstraintsDataPool<T>& friction_data,
      const VectorX<T>& w, std::span<const int> constraints, T* dcost,
      T* d2cost) const;

  /* Returns the clique of constraint k for island partitioning. */
  int clique(int k) const { return constraints_[k].clique; }

 private:
  struct Constraint {
    int clique;
    int dof;     // Clique-local velocity index.
    T friction;  // Force bound τ_c.
  };

  const IcfModel<T>* const model_;
  std::vector<Constraint> constraints_;
};
static_assert(IsAbstractConstraintsPool<JointFrictionConstraintsPool>);
static_assert(HasJointVelocityCalcData<JointFrictionConstraintsPool,
                                       JointFrictionConstraintsDataPool>);

}  // namespace internal
}  // namespace icf
}  // namespace contact_solvers
}  // namespace multibody
}  // namespace drake

DRAKE_DECLARE_CLASS_TEMPLATE_INSTANTIATIONS_ON_DEFAULT_NONSYMBOLIC_SCALARS(
    class ::drake::multibody::contact_solvers::icf::internal::
        JointFrictionConstraintsPool);
