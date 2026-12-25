#include "drake/multibody/contact_solvers/sap/sap_hunt_crossley_patch_constraint.h"

#include <array>
#include <memory>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "drake/common/autodiff.h"
#include "drake/common/pointer_cast.h"
#include "drake/common/test_utilities/eigen_matrix_compare.h"
#include "drake/math/autodiff_gradient.h"
#include "drake/math/rotation_matrix.h"
#include "drake/multibody/contact_solvers/sap/expect_equal.h"
#include "drake/multibody/contact_solvers/sap/sap_contact_problem.h"
#include "drake/multibody/contact_solvers/sap/sap_hunt_crossley_constraint.h"
#include "drake/multibody/contact_solvers/sap/sap_solver.h"
#include "drake/multibody/contact_solvers/sap/sap_solver_results.h"
#include "drake/multibody/contact_solvers/sap/validate_constraint_gradients.h"
#include "drake/multibody/math/spatial_algebra.h"

namespace drake {
namespace multibody {
namespace contact_solvers {
namespace internal {
namespace {

using Eigen::MatrixXd;
using Eigen::Vector3d;
using Eigen::VectorXd;
using math::RotationMatrix;

using Approximation = SapHuntCrossleyApproximation;
template <typename T>
using Patch = SapHuntCrossleyPatchConstraint<T>;

constexpr double kTimeStep = 0.005;
constexpr int kNumSamples = 4;

// Choose the relative spatial velocity at the first sample O as the six
// generalized velocities. Each point Jacobian can then be computed by shifting
// the six unit spatial velocities to C and expressing the result in C.
template <typename T>
MatrixX<T> CalcPointJacobian(const Vector3<T>& p_OC_W,
                             const RotationMatrix<T>& R_WC) {
  MatrixX<T> B(3, 6);
  for (int j = 0; j < 6; ++j) {
    const SpatialVelocity<T> V_W(Vector6<T>::Unit(j));
    B.col(j) = R_WC.inverse() * V_W.Shift(p_OC_W).translational();
  }
  return B;
}

template <typename T>
SapConstraintJacobian<T> MakePatchJacobian() {
  return SapConstraintJacobian<T>(0, MatrixX<T>::Identity(6, 6));
}

template <typename T>
ContactConfiguration<T> MakeConfiguration(const Vector3<T>& p_OC_W,
                                          const RotationMatrix<T>& R_WC,
                                          const T& fe) {
  return {.objectA = 0,
          .p_ApC_W = Vector3<T>(1, 2, 3) + p_OC_W,
          .objectB = 1,
          .p_BqC_W = Vector3<T>(4, 5, 6) + p_OC_W,
          .phi = 0.0,
          .vn = -0.1,
          .fe = fe,
          .R_WC = R_WC};
}

class SapHuntCrossleyPatchConstraintTest
    : public testing::TestWithParam<Approximation> {
 protected:
  // Use varying normals, surface velocities and stiffnesses. At sample 1,
  // SAP regularization dominates the stiction tolerance. The last sample
  // has no compressive load.
  template <typename T>
  std::vector<typename Patch<T>::Sample> MakeSamples() const {
    std::vector<typename Patch<T>::Sample> samples;
    for (int i = 0; i < kNumSamples; ++i) {
      const Vector3<T> p_OC_W(0.03 * i, 0.01 * i * i, -0.05 * i);
      const auto R_WC = RotationMatrix<T>::MakeYRotation(0.32 * i);
      const T fe = i == kNumSamples - 1 ? -3.0 : 1.0 + i;
      auto c = MakeConfiguration(p_OC_W, R_WC, fe);
      c.v_b = Vector3<T>(0.017 * i, -0.04, 0.001 * i);
      const typename SapHuntCrossleyConstraint<T>::Parameters parameters{
          GetParam(), 0.4, 900.0 + 42 * i, 5.0, 1.e-4, 1.e-3};
      samples.push_back({{c, parameters}, i == 1 ? 8.e4 : 5.0});
    }
    return samples;
  }

  const Vector6d u_{0.3, -0.4, 0.1, 0.015, -0.2, -0.07};
};

TEST_P(SapHuntCrossleyPatchConstraintTest, EquivalentToPointConstraints) {
  constexpr double kTol = 2.e-12;
  const auto samples = MakeSamples<double>();
  const Patch<double> patch(samples, MakePatchJacobian<double>());
  ASSERT_EQ(patch.num_samples(), kNumSamples);
  EXPECT_EQ(patch.num_constraint_equations(), 6);
  EXPECT_EQ(patch.object(0), 0);
  EXPECT_EQ(patch.object(1), 1);
  EXPECT_EQ(patch.GetBiasVelocity(), Vector6d::Zero());

  // Supply an unrelated six-row estimate to verify that only the individual
  // three-row estimates affect the friction law.
  auto data = patch.MakeData(kTimeStep, Vector6d::Constant(99.0));
  patch.CalcData(u_, data.get());
  VectorXd gamma(6);
  MatrixXd G;
  patch.CalcImpulse(*data, &gamma);
  patch.CalcCostHessian(*data, &G);

  double expected_cost = 0.0;
  Vector6d expected_gamma = Vector6d::Zero();
  Matrix6<double> expected_G = Matrix6<double>::Zero();
  std::array<SpatialForce<double>, 2> expected_impulses{
      SpatialForce<double>::Zero(), SpatialForce<double>::Zero()};
  const Vector3d& p_ApO_W = samples.front().law.configuration().p_ApC_W;
  for (int i = 0; i < kNumSamples; ++i) {
    SCOPED_TRACE(i);
    const auto& sample = samples[i];
    const auto& c = sample.law.configuration();
    const Vector3d p_OC_W = c.p_ApC_W - p_ApO_W;
    const MatrixXd B = CalcPointJacobian(p_OC_W, c.R_WC);
    const SapHuntCrossleyConstraint<double> point(
        c, SapConstraintJacobian<double>(0, B), sample.law.parameters());
    auto point_data =
        point.MakeData(kTimeStep, Vector3d::Constant(sample.delassus));
    point.CalcData(B * u_, point_data.get());
    VectorXd gamma_i(3);
    MatrixXd G_i;
    point.CalcImpulse(*point_data, &gamma_i);
    point.CalcCostHessian(*point_data, &G_i);
    expected_cost += point.CalcCost(*point_data);
    expected_gamma += B.transpose() * gamma_i;
    expected_G += B.transpose() * G_i * B;
    for (int j = 0; j < 2; ++j) {
      point.AccumulateSpatialImpulses(j, gamma_i, &expected_impulses[j]);
    }

    Vector3d velocity, impulse;
    patch.CalcSampleResult(i, kTimeStep, u_, &velocity, &impulse);
    EXPECT_TRUE(CompareMatrices(velocity, B * u_ + c.v_b, kTol));
    EXPECT_TRUE(CompareMatrices(impulse, gamma_i, kTol));
  }

  EXPECT_NEAR(patch.CalcCost(*data), expected_cost, kTol);
  EXPECT_TRUE(CompareMatrices(gamma, expected_gamma, kTol));
  EXPECT_TRUE(CompareMatrices(G, expected_G, kTol));
  for (int j = 0; j < 2; ++j) {
    auto impulse = SpatialForce<double>::Zero();
    patch.AccumulateSpatialImpulses(j, gamma, &impulse);
    EXPECT_TRUE(CompareMatrices(impulse.get_coeffs(),
                                expected_impulses[j].get_coeffs(), kTol));
  }
}

TEST_P(SapHuntCrossleyPatchConstraintTest, Gradients) {
  const Patch<AutoDiffXd> patch(MakeSamples<AutoDiffXd>(),
                                MakePatchJacobian<AutoDiffXd>());
  ValidateConstraintGradients(patch, u_);
}

TEST_P(SapHuntCrossleyPatchConstraintTest, CloneAndToDouble) {
  const Patch<double> patch(MakeSamples<double>(), MakePatchJacobian<double>());
  const Patch<AutoDiffXd> patch_ad(MakeSamples<AutoDiffXd>(),
                                   MakePatchJacobian<AutoDiffXd>());
  const auto clone = dynamic_pointer_cast<Patch<double>>(patch.Clone());
  const auto converted =
      dynamic_pointer_cast<Patch<double>>(patch_ad.ToDouble());
  for (const auto* copy : {clone.get(), converted.get()}) {
    ASSERT_NE(copy, nullptr);
    ExpectBaseIsEqual(patch, *copy);
    ASSERT_EQ(copy->num_samples(), patch.num_samples());
    for (int i = 0; i < patch.num_samples(); ++i) {
      Vector3d v, g, v_copy, g_copy;
      patch.CalcSampleResult(i, kTimeStep, u_, &v, &g);
      copy->CalcSampleResult(i, kTimeStep, u_, &v_copy, &g_copy);
      EXPECT_TRUE(CompareMatrices(v_copy, v, 1.e-14));
      EXPECT_TRUE(CompareMatrices(g_copy, g, 1.e-14));
    }
  }
}

// Exercise implicit differentiation through a full SAP solve. Differentiate
// with respect to the geometry, mass, elastic force, friction and surface
// velocity. SAP computes the Delassus estimates for the reference points.
TEST_P(SapHuntCrossleyPatchConstraintTest, SolveWithAutoDiff) {
  using T = AutoDiffXd;
  using Point = SapHuntCrossleyConstraint<T>;
  VectorXd values(5);
  values << 0.17, 2.1, 13.0, 0.5, 0.02;
  const VectorX<T> q = math::InitializeAutoDiff(values);
  const MatrixX<T> A = q[1] * Matrix6<T>::Identity();
  VectorX<T> v_star(6);
  v_star << 0.3, -0.1, 0.4, 0.01, 0.05, -0.12;
  SapContactProblem<T> points(kTimeStep, {A}, v_star);
  SapContactProblem<T> grouped(kTimeStep, {A}, v_star);
  points.set_num_objects(2);
  grouped.set_num_objects(2);

  std::vector<Patch<T>::Sample> samples;
  for (int i = 0; i < kNumSamples; ++i) {
    const Vector3<T> p_OC_W(0.08 * i, q[0] * i, -0.04 * i);
    const auto R_WC = RotationMatrix<T>::MakeXRotation(q[0] * i);
    auto c = MakeConfiguration<T>(p_OC_W, R_WC, q[2] + i);
    c.v_b.x() = i * q[4];
    const Point::Parameters parameters{GetParam(), q[3],  1150.0,
                                       3.0,        1.e-7, 1.e-3};
    const MatrixX<T> B = CalcPointJacobian(p_OC_W, c.R_WC);
    points.AddConstraint(
        std::make_unique<Point>(c, SapConstraintJacobian<T>(0, B), parameters));
    const Matrix3<T> W =
        B * A.diagonal().cwiseInverse().asDiagonal() * B.transpose();
    samples.push_back({{c, parameters}, W.norm() / 3});
  }
  auto patch =
      std::make_unique<Patch<T>>(std::move(samples), MakePatchJacobian<T>());
  const auto* patch_ptr = patch.get();
  grouped.AddConstraint(std::move(patch));

  SapSolver<T> solver;
  SapSolverResults<T> expected, actual;
  ASSERT_EQ(solver.SolveWithGuess(points, v_star, &expected),
            SapSolverStatus::kSuccess);
  ASSERT_EQ(solver.SolveWithGuess(grouped, v_star, &actual),
            SapSolverStatus::kSuccess);
  auto compare = [](const VectorX<T>& a, const VectorX<T>& b) {
    constexpr double kTol = 2.e-11;
    EXPECT_TRUE(CompareMatrices(math::DiscardGradient(a),
                                math::DiscardGradient(b), kTol));
    EXPECT_TRUE(CompareMatrices(math::ExtractGradient(a),
                                math::ExtractGradient(b), kTol));
  };
  compare(actual.v, expected.v);
  compare(actual.j, expected.j);
  for (int i = 0; i < kNumSamples; ++i) {
    SCOPED_TRACE(i);
    Vector3<T> vc, gamma;
    patch_ptr->CalcSampleResult(i, kTimeStep, actual.vc, &vc, &gamma);
    compare(vc, expected.vc.segment<3>(3 * i));
    compare(gamma, expected.gamma.segment<3>(3 * i));
  }
}

INSTANTIATE_TEST_SUITE_P(HuntCrossley, SapHuntCrossleyPatchConstraintTest,
                         testing::Values(Approximation::kSimilar,
                                         Approximation::kLagged));

}  // namespace
}  // namespace internal
}  // namespace contact_solvers
}  // namespace multibody
}  // namespace drake
