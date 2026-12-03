#include "drake/multibody/inverse_kinematics/weld_constraint.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <random>
#include <vector>

#include <gtest/gtest.h>

#include "drake/common/random.h"
#include "drake/common/test_utilities/eigen_matrix_compare.h"
#include "drake/common/test_utilities/expect_throws_message.h"
#include "drake/math/random_rotation.h"
#include "drake/math/rigid_transform.h"
#include "drake/math/roll_pitch_yaw.h"
#include "drake/multibody/inverse_kinematics/test/inverse_kinematics_test_utilities.h"
#include "drake/multibody/tree/rpy_floating_joint.h"

namespace drake {
namespace multibody {
namespace {

using Eigen::Vector3d;
using math::RigidTransform;
using math::RigidTransformd;
using math::RollPitchYawd;
using math::RotationMatrixd;
using systems::Context;

// Calculates g = [a_PQ; p_PoQo_P] by differentiating through ToAngleAxis()
// with autodiff. That gives the right gradient only away from θ = 0, where
// Eigen's angle and axis are smooth functions of R_PQ.
AutoDiffVecXd CalcWeldByAutoDiff(const MultibodyPlant<AutoDiffXd>& plant,
                                 const Context<AutoDiffXd>& context,
                                 const Frame<AutoDiffXd>& frameA,
                                 const RigidTransformd& X_AP,
                                 const Frame<AutoDiffXd>& frameB,
                                 const RigidTransformd& X_BQ) {
  const RigidTransform<AutoDiffXd> X_PQ =
      X_AP.inverse().cast<AutoDiffXd>() *
      plant.CalcRelativeTransform(context, frameA, frameB) *
      X_BQ.cast<AutoDiffXd>();
  const Eigen::AngleAxis<AutoDiffXd> theta_k = X_PQ.rotation().ToAngleAxis();
  AutoDiffVecXd g(6);
  g << theta_k.angle() * theta_k.axis(), X_PQ.translation();
  return g;
}

TEST_F(IiwaKinematicConstraintTest, WeldConstraint) {
  const FrameIndex frameA_index = plant_->GetFrameByName("iiwa_link_7").index();
  const FrameIndex frameB_index = plant_->GetFrameByName("iiwa_link_3").index();
  const RigidTransformd X_AP(
      RotationMatrixd(
          Eigen::AngleAxisd(0.2 * M_PI, Vector3d(0.2, 0.4, -0.5).normalized())),
      Vector3d(0.1, -0.2, 0.3));
  const RigidTransformd X_BQ(
      RotationMatrixd(Eigen::AngleAxisd(-0.4 * M_PI,
                                        Vector3d(0.1, 1.2, -0.7).normalized())),
      Vector3d(-0.3, 0.05, 0.2));
  std::unique_ptr<WeldConstraint> constraint;
  {
    // Construct using local copies of X_AP and X_BQ to ensure that the
    // constraint doesn't rely on the lifetimes of those arguments.
    const RigidTransformd X_AP_local{X_AP};
    const RigidTransformd X_BQ_local{X_BQ};
    constraint = std::make_unique<WeldConstraint>(
        plant_, plant_->get_frame(frameA_index), X_AP_local,
        plant_->get_frame(frameB_index), X_BQ_local, plant_context_);
  }

  EXPECT_EQ(constraint->num_constraints(), 6);
  EXPECT_EQ(constraint->num_vars(), plant_->num_positions());
  EXPECT_TRUE(CompareMatrices(constraint->lower_bound(), Vector6d::Zero()));
  EXPECT_TRUE(CompareMatrices(constraint->upper_bound(), Vector6d::Zero()));

  Eigen::VectorXd q(plant_->num_positions());
  // Arbitrary joint angles.
  q << 0.1, 0.2, 0.3, 0.4, 0.5, -0.3, -0.2;

  // Compare with autodiff through ToAngleAxis(), which is valid here because
  // θ is far from 0, with an identity gradient for q and then a general one.
  for (const Eigen::MatrixXd& dq :
       {Eigen::MatrixXd(Eigen::MatrixXd::Identity(7, 7)),
        Eigen::MatrixXd(Eigen::MatrixXd::Ones(7, 2))}) {
    const AutoDiffVecXd q_autodiff = math::InitializeAutoDiff(q, dq);
    AutoDiffVecXd y_autodiff;
    constraint->Eval(q_autodiff, &y_autodiff);
    plant_autodiff_->SetPositions(plant_context_autodiff_.get(), q_autodiff);
    const AutoDiffVecXd y_expected =
        CalcWeldByAutoDiff(*plant_autodiff_, *plant_context_autodiff_,
                           plant_autodiff_->get_frame(frameA_index), X_AP,
                           plant_autodiff_->get_frame(frameB_index), X_BQ);
    CompareAutoDiffVectors(y_autodiff, y_expected, 1E-12);
  }

  // Checks that the constraint constructed from MBP<AutoDiffXd> gives the same
  // result as the one from MBP<double>, and that both agree with a numerical
  // gradient.
  const WeldConstraint constraint_from_autodiff(
      plant_autodiff_.get(), plant_autodiff_->get_frame(frameA_index), X_AP,
      plant_autodiff_->get_frame(frameB_index), X_BQ,
      plant_context_autodiff_.get());
  Eigen::Matrix<double, 7, 2> dq;
  for (int i = 0; i < 7; ++i) {
    dq(i, 0) = i * 2 + 1;
    dq(i, 1) = std::sin(i + 0.2);
  }
  TestKinematicConstraintEval(*constraint, constraint_from_autodiff, q, dq,
                              2E-6);
}

TEST_F(IiwaKinematicConstraintTest, WeldConstraintConstructionError) {
  const Frame<double>& frameA = plant_->GetFrameByName("iiwa_link_7");
  const Frame<double>& frameB = plant_->GetFrameByName("iiwa_link_3");
  const RigidTransformd I;
  DRAKE_EXPECT_THROWS_MESSAGE(
      WeldConstraint(nullptr, frameA, I, frameB, I, plant_context_),
      "plant is nullptr.");
  DRAKE_EXPECT_THROWS_MESSAGE(
      WeldConstraint(plant_, frameA, I, frameB, I, nullptr),
      ".*plant_context is nullptr.");
  DRAKE_EXPECT_THROWS_MESSAGE(
      WeldConstraint(plant_, frameA, I, frameB, I, plant_context_, -0.01),
      ".*position_tolerance >= 0.*");
  DRAKE_EXPECT_THROWS_MESSAGE(
      WeldConstraint(plant_, frameA, I, frameB, I, plant_context_, 0, -0.01),
      ".*angle_tolerance >= 0.*");
  DRAKE_EXPECT_THROWS_MESSAGE(
      WeldConstraint(plant_, frameA, I, frameB, I, plant_context_,
                     std::numeric_limits<double>::quiet_NaN()),
      ".*position_tolerance >= 0.*");
}

// A single link L on an RpyFloatingJoint, so that q = [roll, pitch, yaw, x, y,
// z] and q = 0 puts L exactly at the world origin with R_WL = I exactly.
class RpyLinkTest : public ::testing::Test {
 protected:
  RpyLinkTest() {
    plant_ = std::make_unique<MultibodyPlant<double>>(0.0);
    const Link<double>& link = plant_->AddRigidBody(
        "link", SpatialInertia<double>::SolidCubeWithMass(1.0, 0.1));
    plant_->AddJoint<RpyFloatingJoint>("joint", plant_->world_body(), {}, link,
                                       {});
    plant_->Finalize();
    context_ = plant_->CreateDefaultContext();
    link_frame_index_ = link.body_frame().index();
    plant_autodiff_ = systems::System<double>::ToAutoDiffXd(*plant_);
    context_autodiff_ = plant_autodiff_->CreateDefaultContext();
  }

  // Makes a weld of frame P on World to frame Q on L, from a double or an
  // autodiff plant.
  WeldConstraint MakeWeld(
      const RigidTransformd& X_WP, const RigidTransformd& X_LQ,
      bool from_autodiff = false, double position_tolerance = 0,
      std::optional<double> angle_tolerance = std::nullopt) {
    if (from_autodiff) {
      return WeldConstraint(
          plant_autodiff_.get(), plant_autodiff_->world_frame(), X_WP,
          plant_autodiff_->get_frame(link_frame_index_), X_LQ,
          context_autodiff_.get(), position_tolerance, angle_tolerance);
    }
    return WeldConstraint(plant_.get(), plant_->world_frame(), X_WP,
                          plant_->get_frame(link_frame_index_), X_LQ,
                          context_.get(), position_tolerance, angle_tolerance);
  }

  std::unique_ptr<MultibodyPlant<double>> plant_;
  std::unique_ptr<Context<double>> context_;
  FrameIndex link_frame_index_;
  std::unique_ptr<MultibodyPlant<AutoDiffXd>> plant_autodiff_;
  std::unique_ptr<Context<AutoDiffXd>> context_autodiff_;
};

// Returns the 6×6 gradient of a weld constraint at q.
Eigen::MatrixXd CalcGradient(const WeldConstraint& constraint,
                             const Eigen::VectorXd& q) {
  AutoDiffVecXd y;
  constraint.Eval(math::InitializeAutoDiff(q), &y);
  return math::ExtractGradient(y);
}

// At the solution, θ = 0 exactly. There the gradient must be well defined (no
// 0/0) and nonzero. With P and Q at L's origin and q = 0, ∂g/∂q is the
// identity, since the rpy rates are the angular velocity components at q = 0.
TEST_F(RpyLinkTest, ExactlyAssembled) {
  const Eigen::VectorXd q = Eigen::VectorXd::Zero(6);
  for (bool from_autodiff : {false, true}) {
    const WeldConstraint constraint =
        MakeWeld(RigidTransformd(), RigidTransformd(), from_autodiff);
    Eigen::VectorXd y;
    constraint.Eval(q, &y);
    EXPECT_EQ(y, Vector6d::Zero());
    EXPECT_TRUE(CompareMatrices(CalcGradient(constraint, q),
                                Eigen::MatrixXd::Identity(6, 6), 1e-15));
  }
  // Differentiating through ToAngleAxis() instead gives a zero gradient for
  // a_PQ here, which is why WeldConstraint doesn't do that.
  plant_autodiff_->SetPositions(context_autodiff_.get(),
                                math::InitializeAutoDiff(q));
  const AutoDiffVecXd y_by_autodiff = CalcWeldByAutoDiff(
      *plant_autodiff_, *context_autodiff_, plant_autodiff_->world_frame(),
      RigidTransformd(), plant_autodiff_->get_frame(link_frame_index_),
      RigidTransformd());
  EXPECT_TRUE(math::ExtractGradient(y_by_autodiff, 6).topRows<3>().isZero());

  // The same, with P and Q offset from L's origin so that the position rows
  // depend on the rotation.
  const RigidTransformd X_LQ(RotationMatrixd(RollPitchYawd(0.3, -0.2, 0.5)),
                             Vector3d(0.1, 0.2, 0.3));
  const WeldConstraint constraint = MakeWeld(X_LQ, X_LQ);
  const WeldConstraint constraint_from_autodiff = MakeWeld(X_LQ, X_LQ, true);
  Eigen::VectorXd y;
  constraint.Eval(q, &y);
  EXPECT_TRUE(CompareMatrices(y, Vector6d::Zero(), 1e-15));
  TestKinematicConstraintEval(constraint, constraint_from_autodiff, q,
                              Eigen::MatrixXd::Identity(6, 6), 1e-7);
}

// For a subnormal θ, cot(θ/2) overflows. The gradient must still be the
// θ = 0 one, to within roundoff.
TEST_F(RpyLinkTest, SubnormalAngle) {
  Eigen::VectorXd q = Eigen::VectorXd::Zero(6);
  q[0] = 1e-310;
  ASSERT_EQ(std::fpclassify(q[0]), FP_SUBNORMAL);
  for (bool from_autodiff : {false, true}) {
    const WeldConstraint constraint =
        MakeWeld(RigidTransformd(), RigidTransformd(), from_autodiff);
    Eigen::VectorXd y;
    constraint.Eval(q, &y);
    // A subnormal has fewer significant bits, so allow a few of its ulps.
    EXPECT_NEAR(y[0], q[0], 1e-12 * q[0]);
    EXPECT_TRUE(CompareMatrices(CalcGradient(constraint, q),
                                Eigen::MatrixXd::Identity(6, 6), 1e-15));
  }
}

// Compares the gradient with a numerical one at several angles, including θ
// near π, where N(a) is farthest from the identity.
TEST_F(RpyLinkTest, GradientAtManyAngles) {
  const Eigen::VectorXd q =
      (Eigen::VectorXd(6) << 0.4, -0.3, 1.1, 0.2, -0.5, 0.7).finished();
  plant_->SetPositions(context_.get(), q);
  const RigidTransformd X_WL =
      plant_->get_frame(link_frame_index_).CalcPoseInWorld(*context_);
  const RigidTransformd X_LQ(RotationMatrixd(RollPitchYawd(0.3, -0.2, 0.5)),
                             Vector3d(0.1, 0.2, 0.3));
  const Vector3d k = Vector3d(0.3, -0.8, 0.5).normalized();
  for (double theta : {1e-8, 1e-3, 0.5, 2.0, M_PI - 1e-3}) {
    // Choose P so that R_PQ is a rotation by θ about k.
    const RigidTransformd X_PQ(RotationMatrixd(Eigen::AngleAxisd(theta, k)),
                               Vector3d(0.01, -0.02, 0.03));
    const RigidTransformd X_WP = X_WL * X_LQ * X_PQ.inverse();
    const WeldConstraint constraint = MakeWeld(X_WP, X_LQ);
    const WeldConstraint constraint_from_autodiff = MakeWeld(X_WP, X_LQ, true);
    Eigen::VectorXd y;
    constraint.Eval(q, &y);
    EXPECT_TRUE(CompareMatrices(y.head<3>(), theta * k, 1e-12)) << theta;
    EXPECT_TRUE(CompareMatrices(y.tail<3>(), X_PQ.translation(), 1e-12))
        << theta;
    const Eigen::MatrixXd dq = (Eigen::MatrixXd(6, 2) << 1, 0.3, -2, 0.1, 3,
                                -0.4, -1, 0.5, 2, 0.2, -3, 0.7)
                                   .finished();
    TestKinematicConstraintEval(constraint, constraint_from_autodiff, q, dq,
                                1e-6);
  }
}

TEST_F(RpyLinkTest, Tolerances) {
  const double position_tolerance = 0.01;
  const double angle_tolerance = 0.02;
  const WeldConstraint constraint =
      MakeWeld(RigidTransformd(), RigidTransformd(), false, position_tolerance,
               angle_tolerance);
  Vector6d upper;
  upper << Vector3d::Constant(angle_tolerance),
      Vector3d::Constant(position_tolerance);
  EXPECT_TRUE(CompareMatrices(constraint.upper_bound(), upper));
  EXPECT_TRUE(CompareMatrices(constraint.lower_bound(), -upper));

  // Each component of a_PQ and p_PoQo_P is bounded separately.
  Eigen::VectorXd q(6);
  q << 0.019, -0.019, 0.019, -0.009, 0.009, -0.009;
  EXPECT_TRUE(constraint.CheckSatisfied(q));
  for (int i = 0; i < 6; ++i) {
    Eigen::VectorXd q_bad = Eigen::VectorXd::Zero(6);
    q_bad[i] = i < 3 ? 0.021 : -0.011;
    EXPECT_FALSE(constraint.CheckSatisfied(q_bad)) << i;
  }
}

// The angle tolerance defaults to the position tolerance, but can still be
// set to zero explicitly.
TEST_F(RpyLinkTest, AngleToleranceDefault) {
  const double position_tolerance = 0.01;
  const Vector6d all = Vector6d::Constant(position_tolerance);
  EXPECT_TRUE(CompareMatrices(
      MakeWeld(RigidTransformd(), RigidTransformd(), false, position_tolerance)
          .upper_bound(),
      all));
  EXPECT_TRUE(CompareMatrices(
      MakeWeld(RigidTransformd(), RigidTransformd(), true, position_tolerance)
          .upper_bound(),
      all));
  Vector6d position_only = all;
  position_only.head<3>().setZero();
  EXPECT_TRUE(CompareMatrices(MakeWeld(RigidTransformd(), RigidTransformd(),
                                       false, position_tolerance, 0.0)
                                  .upper_bound(),
                              position_only));
}

// Newton's method on g(q) = 0, using the constraint's gradient, assembles a
// weld from far away in a few iterations. This is a regression test for the
// choice of equations; see issue #25319 for how OrientationConstraint's single
// equation tr(R_PQ) = 3 does at the same job. The bounds leave room for the
// random cases to differ between standard libraries.
TEST_F(RpyLinkTest, NewtonAssemblesFromFarAway) {
  RandomGenerator generator(1234);
  std::uniform_real_distribution<double> uniform(-1.0, 1.0);
  const RigidTransformd X_LQ(RotationMatrixd(RollPitchYawd(0.3, -0.2, 0.5)),
                             Vector3d(0.1, 0.2, 0.3));
  constexpr int kNumCases = 150;
  constexpr int kMaxIterations = 300;
  std::vector<int> iterations;
  for (int n = 0; n < kNumCases; ++n) {
    const RigidTransformd X_WP(
        math::UniformlyRandomRotationMatrix(&generator),
        Vector3d(uniform(generator), uniform(generator), uniform(generator)));
    const WeldConstraint constraint = MakeWeld(X_WP, X_LQ);
    // Start with Q rotated from P by up to 90° about a random axis, and offset
    // by up to 1 m in each direction.
    const Vector3d axis =
        Vector3d(uniform(generator), uniform(generator), uniform(generator))
            .normalized();
    const double angle = M_PI / 2 * std::abs(uniform(generator));
    const RigidTransformd X_PQ0(
        RotationMatrixd(Eigen::AngleAxisd(angle, axis)),
        Vector3d(uniform(generator), uniform(generator), uniform(generator)));
    const RigidTransformd X_WL0 = X_WP * X_PQ0 * X_LQ.inverse();
    Eigen::VectorXd q(6);
    q << RollPitchYawd(X_WL0.rotation()).vector(), X_WL0.translation();
    int i = 0;
    for (; i < kMaxIterations; ++i) {
      AutoDiffVecXd y;
      constraint.Eval(math::InitializeAutoDiff(q), &y);
      const Eigen::VectorXd g = math::ExtractValue(y);
      if (g.lpNorm<Eigen::Infinity>() < 1e-12) break;
      q -= math::ExtractGradient(y).completeOrthogonalDecomposition().solve(g);
    }
    iterations.push_back(i);
  }
  // When this was written, the median was 5, the 90th percentile 7, and the
  // maximum 11.
  std::sort(iterations.begin(), iterations.end());
  EXPECT_LE(iterations[kNumCases / 2], 7);
  EXPECT_LE(iterations.back(), 20);
}

}  // namespace
}  // namespace multibody
}  // namespace drake
