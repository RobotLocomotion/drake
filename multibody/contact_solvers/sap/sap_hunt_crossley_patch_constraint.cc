#include "drake/multibody/contact_solvers/sap/sap_hunt_crossley_patch_constraint.h"

#include <utility>

#include "drake/common/default_scalars.h"
#include "drake/common/extract_double.h"
#include "drake/math/cross_product.h"

namespace drake {
namespace multibody {
namespace contact_solvers {
namespace internal {

template <typename T>
SapHuntCrossleyPatchConstraint<T>::SapHuntCrossleyPatchConstraint(
    std::vector<Sample> samples, SapConstraintJacobian<T> J)
    : SapConstraint<T>(std::move(J),
                       {samples.at(0).law.configuration().objectA,
                        samples.at(0).law.configuration().objectB}),
      samples_(std::move(samples)),
      B_(samples_.size()) {
  DRAKE_DEMAND(this->jacobian().rows() == 6);
  const auto& first = samples_[0].law.configuration();
  for (int i = 0; i < num_samples(); ++i) {
    const auto& sample = samples_[i];
    const auto& c = sample.law.configuration();
    DRAKE_DEMAND(sample.delassus >= 0.0);
    DRAKE_DEMAND(c.objectA == first.objectA && c.objectB == first.objectB);
    const Vector3<T> p_OC_W = c.p_ApC_W - first.p_ApC_W;
    const auto R_CW = c.R_WC.matrix().transpose();
    B_[i].template leftCols<3>() = -R_CW * math::VectorToSkewSymmetric(p_OC_W);
    B_[i].template rightCols<3>() = R_CW;
  }
}

template <typename T>
std::unique_ptr<AbstractValue> SapHuntCrossleyPatchConstraint<T>::DoMakeData(
    const T& time_step, const Eigen::Ref<const VectorX<T>>&) const {
  Data data(num_samples());
  for (int i = 0; i < num_samples(); ++i) {
    const auto& sample = samples_[i];
    sample.law.Initialize(time_step, Vector3<T>::Constant(sample.delassus),
                          &data[i]);
  }
  return this->MoveAndMakeAbstractValue(std::move(data));
}

template <typename T>
void SapHuntCrossleyPatchConstraint<T>::DoCalcData(
    const Eigen::Ref<const VectorX<T>>& vc, AbstractValue* abstract) const {
  auto& data = abstract->get_mutable_value<Data>();
  const auto u = vc.template head<6>();
  for (int i = 0; i < num_samples(); ++i) {
    samples_[i].law.CalcData(B_[i] * u, &data[i]);
  }
}

template <typename T>
T SapHuntCrossleyPatchConstraint<T>::DoCalcCost(
    const AbstractValue& abstract) const {
  const auto& data = abstract.get_value<Data>();
  T cost{0};
  for (int i = 0; i < num_samples(); ++i) {
    cost += samples_[i].law.CalcCost(data[i]);
  }
  return cost;
}

template <typename T>
void SapHuntCrossleyPatchConstraint<T>::DoCalcImpulse(
    const AbstractValue& abstract, EigenPtr<VectorX<T>> gamma) const {
  const auto& data = abstract.get_value<Data>();
  Vector6<T> result = Vector6<T>::Zero();
  for (int i = 0; i < num_samples(); ++i) {
    result.noalias() +=
        B_[i].transpose() * samples_[i].law.CalcImpulse(data[i]);
  }
  *gamma = result;
}

template <typename T>
void SapHuntCrossleyPatchConstraint<T>::DoCalcCostHessian(
    const AbstractValue& abstract, MatrixX<T>* G) const {
  const auto& data = abstract.get_value<Data>();
  Matrix6<T> result = Matrix6<T>::Zero();
  for (int i = 0; i < num_samples(); ++i) {
    const Matrix3<T> H = samples_[i].law.CalcCostHessian(data[i]);
    result.noalias() += B_[i].transpose() * H * B_[i];
  }
  *G = result.template selfadjointView<Eigen::Lower>();
}

template <typename T>
void SapHuntCrossleyPatchConstraint<T>::CalcSampleResult(
    int i, const T& time_step, const Eigen::Ref<const Vector6<T>>& u,
    Vector3<T>* velocity, Vector3<T>* impulse) const {
  DRAKE_DEMAND(velocity != nullptr && impulse != nullptr);
  const auto& s = samples_.at(i);
  SapHuntCrossleyConstraintData<T> data;
  s.law.Initialize(time_step, Vector3<T>::Constant(s.delassus), &data);
  s.law.CalcData(B_[i] * u, &data);
  *velocity = data.vc;
  *impulse = s.law.CalcImpulse(data);
}

template <typename T>
void SapHuntCrossleyPatchConstraint<T>::DoAccumulateSpatialImpulses(
    int i, const Eigen::Ref<const VectorX<T>>& gamma,
    SpatialForce<T>* F) const {
  const auto& origin = samples_[0].law.configuration();
  // Both shifts use O (the first sample) as the moment reference.
  const SpatialForce<T> F_Bc0_W(gamma.template head<3>(),
                                gamma.template tail<3>());
  if (i == 0) {
    *F -= F_Bc0_W.Shift(-origin.p_ApC_W);
  } else {
    *F += F_Bc0_W.Shift(-origin.p_BqC_W);
  }
}

template <typename T>
std::unique_ptr<SapConstraint<T>> SapHuntCrossleyPatchConstraint<T>::DoClone()
    const {
  return std::unique_ptr<SapConstraint<T>>(
      new SapHuntCrossleyPatchConstraint(*this));
}

template <typename T>
std::unique_ptr<SapConstraint<double>>
SapHuntCrossleyPatchConstraint<T>::DoToDouble() const {
  using Patch = SapHuntCrossleyPatchConstraint<double>;
  std::vector<Patch::Sample> samples;
  samples.reserve(num_samples());
  for (const auto& s : samples_) {
    samples.push_back({s.law.ToDouble(), ExtractDoubleOrThrow(s.delassus)});
  }
  return std::make_unique<Patch>(std::move(samples),
                                 this->jacobian().ToDouble());
}

}  // namespace internal
}  // namespace contact_solvers
}  // namespace multibody
}  // namespace drake

DRAKE_DEFINE_CLASS_TEMPLATE_INSTANTIATIONS_ON_DEFAULT_NONSYMBOLIC_SCALARS(
    class ::drake::multibody::contact_solvers::internal::
        SapHuntCrossleyPatchConstraint);
