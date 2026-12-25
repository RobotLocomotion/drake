#include "drake/multibody/contact_solvers/icf/joint_friction_constraints_pool.h"

#include <cmath>

#include "drake/multibody/contact_solvers/icf/icf_model.h"

namespace drake {
namespace multibody {
namespace contact_solvers {
namespace icf {
namespace internal {

template <typename T>
JointFrictionConstraintsPool<T>::JointFrictionConstraintsPool(
    const IcfModel<T>* parent_model)
    : model_(parent_model) {
  DRAKE_DEMAND(parent_model != nullptr);
}

template <typename T>
JointFrictionConstraintsPool<T>::~JointFrictionConstraintsPool() = default;

template <typename T>
void JointFrictionConstraintsPool<T>::Add(int clique, int dof,
                                          const T& friction) {
  DRAKE_ASSERT(0 <= clique && clique < model().num_cliques());
  DRAKE_ASSERT(0 <= dof && dof < model().clique_size(clique));
  DRAKE_ASSERT(friction > 0.0);

  constraints_.push_back({clique, dof, friction});
}

template <typename T>
T JointFrictionConstraintsPool<T>::CalcData(
    const VectorX<T>& v, std::span<const int> constraints,
    JointFrictionConstraintsDataPool<T>* friction_data) const {
  DRAKE_ASSERT(friction_data != nullptr);
  using std::abs;

  const T& dt = model().time_step();
  T total_cost = 0;
  for (int k : constraints) {
    const auto& [clique, dof, friction] = constraints_[k];
    const T& vk = model().clique_segment(clique, v)(dof);
    const T R = kSigma / model().A(clique)(dof, dof);
    const T gamma_max = dt * friction;
    const T y = -vk / R;

    auto& [gamma, G] = (*friction_data)[k];
    // Use the stiction Hessian at the transition, as in SAP.
    if (abs(y) <= gamma_max) {
      gamma = y;
      G = 1.0 / R;
      total_cost += 0.5 * R * y * y;  // Equals v²/(2R).
    } else {
      gamma = y > 0 ? gamma_max : T(-gamma_max);
      G = 0.0;
      total_cost += gamma_max * abs(vk) - 0.5 * R * gamma_max * gamma_max;
    }
  }
  return total_cost;
}

template <typename T>
void JointFrictionConstraintsPool<T>::AccumulateGradient(
    const IcfData<T>& data, std::span<const int> constraints,
    VectorX<T>* gradient) const {
  DRAKE_ASSERT(gradient != nullptr);

  const auto& friction_data = data.joint_friction_constraints_data();
  for (int k : constraints) {
    const Constraint& c = constraints_[k];
    model().mutable_clique_segment(c.clique, gradient)(c.dof) -=
        friction_data[k].gamma;
  }
}

template <typename T>
void JointFrictionConstraintsPool<T>::AccumulateHessian(
    const IcfData<T>& data, std::span<const int> constraints,
    std::span<const int> clique_to_block, IcfHessian<T>* hessian) const {
  DRAKE_ASSERT(hessian != nullptr);
  DRAKE_ASSERT(ssize(clique_to_block) == model().num_cliques());

  const auto& friction_data = data.joint_friction_constraints_data();
  // Each constraint adds G to the diagonal entry of its DoF.
  const Eigen::Matrix<T, 1, 1> one = Eigen::Matrix<T, 1, 1>::Ones();
  for (const int k : constraints) {
    const Constraint& c = constraints_[k];
    const int block = clique_to_block[c.clique];
    const std::span<const int> dof(&c.dof, 1);
    hessian->AddToBlock(block, block, dof, dof, friction_data[k].G, one);
  }
}

template <typename T>
void JointFrictionConstraintsPool<T>::CalcCostAlongLine(
    const JointFrictionConstraintsDataPool<T>& friction_data,
    const VectorX<T>& w, std::span<const int> constraints, T* dcost,
    T* d2cost) const {
  DRAKE_ASSERT(dcost != nullptr);
  DRAKE_ASSERT(d2cost != nullptr);

  *dcost = 0.0;
  *d2cost = 0.0;
  for (int k : constraints) {
    const Constraint& c = constraints_[k];
    const T& wk = model().clique_segment(c.clique, w)(c.dof);
    (*dcost) -= friction_data[k].gamma * wk;
    (*d2cost) += friction_data[k].G * wk * wk;
  }
}

template <typename T>
void JointFrictionConstraintsPool<T>::ReduceInto(
    const ReducedMapping& mapping,
    JointFrictionConstraintsPool<T>* reduced_pool) const {
  DRAKE_ASSERT(reduced_pool != nullptr);
  reduced_pool->Clear();
  for (const auto& [clique, dof, friction] : constraints_) {
    const auto& dofs = mapping.clique_dof_subsequences[clique];
    if (!dofs.participates(dof)) continue;
    reduced_pool->Add(mapping.clique_subsequence.permuted_index(clique),
                      dofs.permuted_index(dof), friction);
  }
}

}  // namespace internal
}  // namespace icf
}  // namespace contact_solvers
}  // namespace multibody
}  // namespace drake

DRAKE_DEFINE_CLASS_TEMPLATE_INSTANTIATIONS_ON_DEFAULT_NONSYMBOLIC_SCALARS(
    class ::drake::multibody::contact_solvers::icf::internal::
        JointFrictionConstraintsPool);
