#include "drake/multibody/contact_solvers/sap/sap_hunt_crossley_constraint.h"

#include <algorithm>
#include <utility>

#include "drake/common/default_scalars.h"
#include "drake/common/eigen_types.h"
#include "drake/common/extract_double.h"

namespace drake {
namespace multibody {
namespace contact_solvers {
namespace internal {

template <typename T>
SapHuntCrossleyLaw<T>::SapHuntCrossleyLaw(ContactConfiguration<T> configuration,
                                          Parameters parameters)
    : parameters_(std::move(parameters)),
      configuration_(std::move(configuration)) {
  DRAKE_DEMAND(parameters_.friction >= 0.0);
  DRAKE_DEMAND(parameters_.stiffness >= 0.0);
  DRAKE_DEMAND(parameters_.dissipation >= 0.0);
  DRAKE_DEMAND(parameters_.sigma >= 0.0);
  DRAKE_DEMAND(parameters_.stiction_tolerance > 0.0);
}

template <typename T>
void SapHuntCrossleyLaw<T>::Initialize(
    const T& time_step, const Eigen::Ref<const Vector3<T>>& delassus_estimation,
    Data* data) const {
  DRAKE_ASSERT(data != nullptr);
  using std::max;
  const T& mu = parameters_.friction;
  const T& d = parameters_.dissipation;
  const double stiction_tolerance = parameters_.stiction_tolerance;

  // Bound the tangential estimate from below by the RMS of all three entries.
  const T w_rms = delassus_estimation.norm() / std::sqrt(3.0);
  const T wt =
      max(0.5 * (delassus_estimation(0) + delassus_estimation(1)), w_rms);
  const T Rt = parameters_.sigma * wt;  // SAP's regularization.

  auto& p = data->invariant_data;
  p.dt = time_step;
  const T& fe0 = configuration_.fe;
  // Include the normal component even though most biases are tangential.
  const T vn0 = configuration_.vn + configuration_.v_b.z();
  const T damping = max(0.0, 1.0 - d * vn0);
  const T ne0 = max(0.0, time_step * fe0);
  p.n0 = ne0 * damping;
  const T sap_stiction_tolerance = mu * Rt * p.n0;
  p.epsilon_soft = max(stiction_tolerance, sap_stiction_tolerance);
}

template <typename T>
T SapHuntCrossleyLaw<T>::CalcDiscreteHuntCrossleyAntiderivative(
    const T& dt, const T& vn) const {
  using std::min;

  // The discrete impulse is modeled as:
  //   n(v; fₑ₀) = (fₑ₀ - δt⋅k⋅v)₊⋅(1 - d⋅v)₊.
  // We see that n(v; fe0) = 0 for v ≥ v̂, with v̂ = min(vx, vd) and:
  //  vx = x₀/δt
  //  vd = 1/d
  // Then for v < v̂, n(v; fₑ₀) is positive and we can verify that:
  //   N⁺(v; fe₀) = δt⋅[v⋅(fₑ₀ + 1/2⋅Δf)-d⋅v²/2⋅(fₑ₀ + 2/3⋅Δf)],
  // with Δf = -δt⋅k⋅v, is its antiderivative.
  // Since n(v; fₑ₀) = 0 for v ≥ v̂, then N(v; fₑ₀) must be constant for v ≥ v̂.
  // Therefore we define it as:
  //   N(v; fₑ₀) = N⁺(min(vn, v̂); fₑ₀)

  // Parameters:
  const T& k = parameters_.stiffness;
  const T& d = parameters_.dissipation;
  const T& fe0 = configuration_.fe;

  // We define the "dissipation" velocity vd at which the dissipation term
  // vanishes using a small tolerance so that vd goes to a very large number in
  // the limit to d = 0.
  const T vd = 1.0 / (d + 1.0e-20);

  // Similarly, we define vx as the velocity at which the elastic term goes
  // to zero. Using a small tolerance so that it goes to a very large
  // number in the limit to k = 0 (e.g. from discrete hydroelastic).
  const T vx = fe0 / dt / (k + 1.0e-20);

  // With the tolerances above in vd and vx, we can define a v̂ that goes to a
  // large number in the limit to either d = 0 or k = 0.
  const T v_hat = min(vx, vd);

  // Clamp vn to v̂.
  const T vn_clamped = min(vn, v_hat);

  // From the derivation above, N(v; fₑ₀) = N⁺(vn_clamped; fₑ₀).
  const T& v = vn_clamped;  // Alias to shorten notation.
  const T df = -dt * k * v;
  const T N = dt * (v * (fe0 + 1.0 / 2.0 * df) -
                    d * v * v / 2.0 * (fe0 + 2.0 / 3.0 * df));

  return N;
}

template <typename T>
T SapHuntCrossleyLaw<T>::CalcDiscreteHuntCrossleyImpulse(const T& dt,
                                                         const T& vn) const {
  // Parameters:
  const T& k = parameters_.stiffness;
  const T& d = parameters_.dissipation;
  const T& fe0 = configuration_.fe;

  // Penetration and rate:
  const T xdot = -vn;
  const T fe = fe0 + dt * k * xdot;
  if (fe <= 0.0) return 0.0;
  const T damping = 1.0 + d * xdot;
  if (damping <= 0.0) return 0.0;
  const T gamma = dt * fe * damping;

  return gamma;
}

template <typename T>
T SapHuntCrossleyLaw<T>::CalcDiscreteHuntCrossleyImpulseGradient(
    const T& dt, const T& vn) const {
  // Parameters:
  const T& k = parameters_.stiffness;
  const T& d = parameters_.dissipation;
  const T& fe0 = configuration_.fe;

  const T xdot = -vn;                // Penetration rate.
  const T fe = fe0 + dt * k * xdot;  // Elastic force.

  // Quick exits.
  if (fe <= 0.0) return 0.0;
  const T damping = 1.0 + d * xdot;
  if (damping <= 0.0) return 0.0;

  // dn/dv = -δt⋅[k⋅δt⋅(1+d⋅ẋ) + d⋅(fe₀+δt⋅k⋅ẋ)]
  const T dn_dvn = -dt * (k * dt * damping + d * fe);

  return dn_dvn;
}

template <typename T>
void SapHuntCrossleyLaw<T>::CalcData(const Eigen::Ref<const Vector3<T>>& vc,
                                     Data* data_out) const {
  DRAKE_ASSERT(data_out != nullptr);
  Data& data = *data_out;

  // Parameters:
  const T& mu = parameters_.friction;
  const T& dt = data.invariant_data.dt;
  const T& epsilon_soft = data.invariant_data.epsilon_soft;

  // Computations dependent on vc.
  data.vc = vc + configuration_.v_b;
  data.vn = data.vc.z();
  data.vt = data.vc.template head<2>();
  data.vt_soft = SoftNorm(data.vt, epsilon_soft);
  data.t_soft = data.vt / (data.vt_soft + epsilon_soft);
  switch (parameters_.model) {
    case SapHuntCrossleyApproximation::kSimilar:
      data.z = data.vn - mu * data.vt_soft;
      break;
    case SapHuntCrossleyApproximation::kLagged:
      // This effectively evaluates n and N at z = vn for the lagged model.
      data.z = data.vn;
      break;
  }
  data.nz = CalcDiscreteHuntCrossleyImpulse(dt, data.z);
  data.Nz = CalcDiscreteHuntCrossleyAntiderivative(dt, data.z);
}

template <typename T>
T SapHuntCrossleyLaw<T>::CalcCost(const Data& data) const {
  switch (parameters_.model) {
    case SapHuntCrossleyApproximation::kSimilar:
      return -data.Nz;
    case SapHuntCrossleyApproximation::kLagged:
      const T& mu = parameters_.friction;
      const T& n0 = data.invariant_data.n0;
      const T& N = data.Nz;
      const T& vt_soft = data.vt_soft;
      return -N + mu * vt_soft * n0;
  }
  DRAKE_UNREACHABLE();
}

template <typename T>
Vector3<T> SapHuntCrossleyLaw<T>::CalcImpulse(const Data& data) const {
  const T& mu = parameters_.friction;
  const T& n0 = data.invariant_data.n0;
  const T& n = data.nz;
  const Vector2<T>& t_soft = data.t_soft;
  // Value of n(vn) used in the friction model.
  const T n_friction =
      parameters_.model == SapHuntCrossleyApproximation::kSimilar ? n : n0;
  const Vector2<T> gt = -mu * n_friction * t_soft;
  return Vector3<T>(gt.x(), gt.y(), n);
}

template <typename T>
Matrix3<T> SapHuntCrossleyLaw<T>::CalcCostHessian(const Data& data) const {
  // Const data.
  const T& mu = parameters_.friction;
  const T& dt = data.invariant_data.dt;
  const T& epsilon_soft = data.invariant_data.epsilon_soft;
  const T& n0 = data.invariant_data.n0;

  // Tangential velocity and its soft norm.
  const T vt_soft = data.vt_soft;
  const Vector2<T>& t_soft = data.t_soft;

  // n(z) and its derivative n'(z).
  const T& n = data.nz;
  const T np = CalcDiscreteHuntCrossleyImpulseGradient(dt, data.z);

  // Projection matrices.
  const Matrix2<T> P = t_soft * t_soft.transpose();
  const Matrix2<T> Pperp = Matrix2<T>::Identity() - P;

  Matrix2<T> Gt;
  Vector2<T> Gtn;
  switch (parameters_.model) {
    case SapHuntCrossleyApproximation::kSimilar:
      Gt = -mu * mu * np * P + mu * n * Pperp / (vt_soft + epsilon_soft);
      Gtn = mu * np * t_soft;
      break;
    case SapHuntCrossleyApproximation::kLagged:
      Gt = mu * n0 * Pperp / (vt_soft + epsilon_soft);
      Gtn.setZero();
      break;
  }

  Matrix3<T> G;
  G.template topLeftCorner<2, 2>() = Gt;
  G.template topRightCorner<2, 1>() = Gtn;
  G.template bottomLeftCorner<1, 2>() = Gtn.transpose();
  G(2, 2) = -np;
  return G;
}

template <typename T>
SapHuntCrossleyLaw<double> SapHuntCrossleyLaw<T>::ToDouble() const {
  return {configuration_.ToDouble(),
          {parameters_.model, ExtractDoubleOrThrow(parameters_.friction),
           ExtractDoubleOrThrow(parameters_.stiffness),
           ExtractDoubleOrThrow(parameters_.dissipation),
           parameters_.stiction_tolerance, parameters_.sigma}};
}

template <typename T>
SapHuntCrossleyConstraint<T>::SapHuntCrossleyConstraint(
    ContactConfiguration<T> configuration, SapConstraintJacobian<T> J,
    Parameters parameters)
    : SapConstraint<T>(std::move(J),
                       {configuration.objectA, configuration.objectB}),
      law_(std::move(configuration), std::move(parameters)) {
  DRAKE_DEMAND(this->jacobian().rows() == 3);
}

template <typename T>
std::unique_ptr<AbstractValue> SapHuntCrossleyConstraint<T>::DoMakeData(
    const T& time_step,
    const Eigen::Ref<const VectorX<T>>& delassus_estimation) const {
  auto storage = std::make_unique<Value<Data>>();
  law_.Initialize(time_step, delassus_estimation,
                  &storage->get_mutable_value());
  return storage;
}

template <typename T>
void SapHuntCrossleyConstraint<T>::DoCalcData(
    const Eigen::Ref<const VectorX<T>>& vc,
    AbstractValue* abstract_data) const {
  law_.CalcData(vc, &abstract_data->get_mutable_value<Data>());
}

template <typename T>
T SapHuntCrossleyConstraint<T>::DoCalcCost(
    const AbstractValue& abstract_data) const {
  return law_.CalcCost(abstract_data.get_value<Data>());
}

template <typename T>
void SapHuntCrossleyConstraint<T>::DoCalcImpulse(
    const AbstractValue& abstract_data, EigenPtr<VectorX<T>> gamma) const {
  *gamma = law_.CalcImpulse(abstract_data.get_value<Data>());
}

template <typename T>
void SapHuntCrossleyConstraint<T>::DoCalcCostHessian(
    const AbstractValue& abstract_data, MatrixX<T>* G) const {
  *G = law_.CalcCostHessian(abstract_data.get_value<Data>());
}

template <typename T>
void SapHuntCrossleyConstraint<T>::DoAccumulateSpatialImpulses(
    int i, const Eigen::Ref<const VectorX<T>>& gamma,
    SpatialForce<T>* F) const {
  const math::RotationMatrix<T>& R_WC = configuration().R_WC;
  const Vector3<T> f_Bc_W = R_WC * gamma;
  const SpatialForce<T> F_Bc_W(Vector3<T>::Zero(), f_Bc_W);

  if (i == 0) {
    // Object A.
    const Vector3<T> p_CAp_W = -configuration().p_ApC_W;
    // N.B. F_Ap = F_Ac.Shift(p_CAp) = -F_Bc.Shift(p_CAp)
    *F -= F_Bc_W.Shift(p_CAp_W);
  } else {
    // Object B.
    const Vector3<T> p_CBq_W = -configuration().p_BqC_W;
    // N.B. F_Bq = F_Bc.Shift(p_CBq)
    *F += F_Bc_W.Shift(p_CBq_W);
    return;
  }
}

template <typename T>
std::unique_ptr<SapConstraint<double>>
SapHuntCrossleyConstraint<T>::DoToDouble() const {
  const auto law = law_.ToDouble();
  return std::make_unique<SapHuntCrossleyConstraint<double>>(
      law.configuration(), this->jacobian().ToDouble(), law.parameters());
}

}  // namespace internal
}  // namespace contact_solvers
}  // namespace multibody
}  // namespace drake

DRAKE_DEFINE_CLASS_TEMPLATE_INSTANTIATIONS_ON_DEFAULT_NONSYMBOLIC_SCALARS(
    class ::drake::multibody::contact_solvers::internal::SapHuntCrossleyLaw);

DRAKE_DEFINE_CLASS_TEMPLATE_INSTANTIATIONS_ON_DEFAULT_NONSYMBOLIC_SCALARS(
    class ::drake::multibody::contact_solvers::internal::
        SapHuntCrossleyConstraint);
