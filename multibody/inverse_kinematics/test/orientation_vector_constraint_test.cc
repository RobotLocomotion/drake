#include "drake/multibody/inverse_kinematics/orientation_vector_constraint.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "drake/common/test_utilities/eigen_matrix_compare.h"
#include "drake/common/test_utilities/expect_throws_message.h"
#include "drake/math/cross_product.h"
#include "drake/math/rigid_transform.h"
#include "drake/math/roll_pitch_yaw.h"
#include "drake/multibody/inverse_kinematics/position_constraint.h"
#include "drake/multibody/inverse_kinematics/test/inverse_kinematics_test_utilities.h"
#include "drake/multibody/tree/rpy_floating_joint.h"

namespace drake {
namespace multibody {
namespace {

using Eigen::Vector3d;
using math::RigidTransformd;
using math::RollPitchYawd;
using math::RotationMatrix;
using math::RotationMatrixd;
using systems::Context;

// Calculates a_AB by differentiating through ToAngleAxis() with autodiff. That
// gives the right gradient only away from θ = 0, where Eigen's angle and axis
// are smooth functions of R_AB.
AutoDiffVecXd CalcEulerVectorByAutoDiff(const MultibodyPlant<AutoDiffXd>& plant,
                                        const Context<AutoDiffXd>& context,
                                        const Frame<AutoDiffXd>& frameAbar,
                                        const RotationMatrixd& R_AbarA,
                                        const Frame<AutoDiffXd>& frameBbar,
                                        const RotationMatrixd& R_BbarB) {
  const RotationMatrix<AutoDiffXd> R_AB =
      R_AbarA.inverse().cast<AutoDiffXd>() *
      plant.CalcRelativeRotationMatrix(context, frameAbar, frameBbar) *
      R_BbarB.cast<AutoDiffXd>();
  const Eigen::AngleAxis<AutoDiffXd> theta_k = R_AB.ToAngleAxis();
  return theta_k.angle() * theta_k.axis();
}

TEST_F(IiwaKinematicConstraintTest, OrientationVectorConstraint) {
  const FrameIndex frameAbar_index =
      plant_->GetFrameByName("iiwa_link_7").index();
  const FrameIndex frameBbar_index =
      plant_->GetFrameByName("iiwa_link_3").index();
  const RotationMatrixd R_AbarA(
      Eigen::AngleAxisd(0.2 * M_PI, Vector3d(0.2, 0.4, -0.5).normalized()));
  const RotationMatrixd R_BbarB(
      Eigen::AngleAxisd(-0.4 * M_PI, Vector3d(0.1, 1.2, -0.7).normalized()));
  const auto constraint = std::make_unique<OrientationVectorConstraint>(
      plant_, plant_->get_frame(frameAbar_index), R_AbarA,
      plant_->get_frame(frameBbar_index), R_BbarB, 0.0, plant_context_);

  ASSERT_EQ(plant_->num_positions(), 7);
  EXPECT_EQ(constraint->num_constraints(), 3);
  EXPECT_EQ(constraint->num_vars(), plant_->num_positions());
  EXPECT_TRUE(CompareMatrices(constraint->lower_bound(), Vector3d::Zero()));
  EXPECT_TRUE(CompareMatrices(constraint->upper_bound(), Vector3d::Zero()));

  Eigen::VectorXd q(7);
  q << 0.1, 0.2, 0.3, 0.4, 0.5, -0.3, -0.2;  // Arbitrary joint angles.

  // A general gradient for q: its two columns differ, and it has fewer columns
  // than q has entries.
  Eigen::Matrix<double, 7, 2> dq;
  for (int i = 0; i < 7; ++i) {
    dq(i, 0) = i * 2 + 1;
    dq(i, 1) = std::sin(i + 0.2);
  }

  // Compare with autodiff through ToAngleAxis(), which is valid here because
  // θ is far from 0. The identity gradient for q checks ∂a/∂q itself, and dq
  // checks that ∂a/∂q is applied to q's gradient.
  for (const Eigen::MatrixXd& dq_case :
       {Eigen::MatrixXd(Eigen::MatrixXd::Identity(7, 7)),
        Eigen::MatrixXd(dq)}) {
    const AutoDiffVecXd q_autodiff = math::InitializeAutoDiff(q, dq_case);
    AutoDiffVecXd y_autodiff;
    constraint->Eval(q_autodiff, &y_autodiff);
    plant_autodiff_->SetPositions(plant_context_autodiff_.get(), q_autodiff);
    const AutoDiffVecXd y_expected = CalcEulerVectorByAutoDiff(
        *plant_autodiff_, *plant_context_autodiff_,
        plant_autodiff_->get_frame(frameAbar_index), R_AbarA,
        plant_autodiff_->get_frame(frameBbar_index), R_BbarB);
    CompareAutoDiffVectors(y_autodiff, y_expected, 1E-12);
  }

  // Checks that the constraint constructed from MBP<AutoDiffXd> gives the same
  // result as the one from MBP<double>, and that both agree with a numerical
  // gradient.
  const OrientationVectorConstraint constraint_from_autodiff(
      plant_autodiff_.get(), plant_autodiff_->get_frame(frameAbar_index),
      R_AbarA, plant_autodiff_->get_frame(frameBbar_index), R_BbarB, 0.0,
      plant_context_autodiff_.get());
  TestKinematicConstraintEval(*constraint, constraint_from_autodiff, q, dq,
                              2E-6);
}

TEST_F(IiwaKinematicConstraintTest,
       OrientationVectorConstraintConstructionError) {
  const Frame<double>& frameAbar = plant_->GetFrameByName("iiwa_link_7");
  const Frame<double>& frameBbar = plant_->GetFrameByName("iiwa_link_3");
  const RotationMatrixd I;
  DRAKE_EXPECT_THROWS_MESSAGE(
      OrientationVectorConstraint(nullptr, frameAbar, I, frameBbar, I, 0.0,
                                  plant_context_),
      "plant is nullptr.");
  DRAKE_EXPECT_THROWS_MESSAGE(
      OrientationVectorConstraint(plant_, frameAbar, I, frameBbar, I, 0.0,
                                  nullptr),
      ".*plant_context is nullptr.");
  DRAKE_EXPECT_THROWS_MESSAGE(
      OrientationVectorConstraint(plant_, frameAbar, I, frameBbar, I, -0.01,
                                  plant_context_),
      ".*angle_tolerance >= 0.*");
  DRAKE_EXPECT_THROWS_MESSAGE(
      OrientationVectorConstraint(plant_, frameAbar, I, frameBbar, I,
                                  std::numeric_limits<double>::quiet_NaN(),
                                  plant_context_),
      ".*angle_tolerance >= 0.*");

  // A frame from another plant. Its index is valid in plant_ too, so without a
  // check the constraint would silently use the wrong frame.
  MultibodyPlant<double> other_plant(0.0);
  other_plant.Finalize();
  DRAKE_EXPECT_THROWS_MESSAGE(
      OrientationVectorConstraint(plant_, other_plant.world_frame(), I,
                                  frameBbar, I, 0.0, plant_context_),
      ".*&frameAbar.GetParentPlant\\(\\) == plant.*");
  DRAKE_EXPECT_THROWS_MESSAGE(
      OrientationVectorConstraint(plant_, frameAbar, I,
                                  other_plant.world_frame(), I, 0.0,
                                  plant_context_),
      ".*&frameBbar.GetParentPlant\\(\\) == plant.*");
  const auto other_plant_autodiff =
      systems::System<double>::ToAutoDiffXd(other_plant);
  const Frame<AutoDiffXd>& frameAbar_autodiff =
      plant_autodiff_->GetFrameByName("iiwa_link_7");
  const Frame<AutoDiffXd>& frameBbar_autodiff =
      plant_autodiff_->GetFrameByName("iiwa_link_3");
  DRAKE_EXPECT_THROWS_MESSAGE(
      OrientationVectorConstraint(
          plant_autodiff_.get(), other_plant_autodiff->world_frame(), I,
          frameBbar_autodiff, I, 0.0, plant_context_autodiff_.get()),
      ".*&frameAbar.GetParentPlant\\(\\) == plant.*");
  DRAKE_EXPECT_THROWS_MESSAGE(
      OrientationVectorConstraint(plant_autodiff_.get(), frameAbar_autodiff, I,
                                  other_plant_autodiff->world_frame(), I, 0.0,
                                  plant_context_autodiff_.get()),
      ".*&frameBbar.GetParentPlant\\(\\) == plant.*");
}

// The other fixtures' joints are revolute (q̇ = v) or roll-pitch-yaw (nq = nv).
// Free bodies have quaternion joints, with nq ≠ nv. For a double plant, the
// gradient uses the Jacobian with respect to q̇, and so the joints' N⁺(q), which
// must account for |q| ≠ 1 because an optimizer's q is usually not on the unit
// sphere. Check the value and gradient with unit and non-unit quaternions.
TEST_F(TwoFreeBodiesConstraintTest, OrientationVectorConstraint) {
  ASSERT_EQ(plant_->num_positions(), 14);
  ASSERT_EQ(plant_->num_velocities(), 12);
  const RotationMatrixd R_WAbar(
      Eigen::AngleAxisd(0.3 * M_PI, Vector3d(0.1, 0.3, 0.2).normalized()));
  const RotationMatrixd R_WBbar(
      Eigen::AngleAxisd(-0.2 * M_PI, Vector3d(0.4, 1.5, -0.2).normalized()));
  const RotationMatrixd R_AbarA(
      Eigen::AngleAxisd(0.2 * M_PI, Vector3d(0.2, 0.4, -0.5).normalized()));
  const RotationMatrixd R_BbarB(
      Eigen::AngleAxisd(-0.4 * M_PI, Vector3d(0.1, 1.2, -0.7).normalized()));
  const OrientationVectorConstraint constraint(
      plant_, plant_->get_frame(body1_index_), R_AbarA,
      plant_->get_frame(body2_index_), R_BbarB, 0.0, plant_context_);
  const OrientationVectorConstraint constraint_from_autodiff(
      plant_autodiff_.get(), plant_autodiff_->get_frame(body1_index_), R_AbarA,
      plant_autodiff_->get_frame(body2_index_), R_BbarB, 0.0,
      plant_context_autodiff_.get());
  const Eigen::AngleAxisd theta_k =
      (R_AbarA.inverse() * R_WAbar.inverse() * R_WBbar * R_BbarB).ToAngleAxis();
  // Scale the two quaternions by s and 1/s.
  for (double s : {1.0, 1.7}) {
    SCOPED_TRACE("s = " + std::to_string(s));
    Eigen::VectorXd q(14);
    q << s * QuaternionToVectorWxyz(R_WAbar.ToQuaternion()), 0.4, -0.02, 3.5,
        QuaternionToVectorWxyz(R_WBbar.ToQuaternion()) / s, -0.1, -2.3, 0.05;
    Eigen::VectorXd y;
    constraint.Eval(q, &y);
    EXPECT_TRUE(CompareMatrices(y, theta_k.angle() * theta_k.axis(), 1e-12));
    TestKinematicConstraintEval(constraint, constraint_from_autodiff, q,
                                Eigen::MatrixXd::Identity(14, 14), 1e-6);
  }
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

  // Makes a constraint on the orientation of frame B, fixed to L, relative to
  // frame A, fixed to World, from a double or an autodiff plant.
  OrientationVectorConstraint MakeConstraint(const RotationMatrixd& R_WA,
                                             const RotationMatrixd& R_LB,
                                             bool from_autodiff = false,
                                             double angle_tolerance = 0) {
    if (from_autodiff) {
      return OrientationVectorConstraint(
          plant_autodiff_.get(), plant_autodiff_->world_frame(), R_WA,
          plant_autodiff_->get_frame(link_frame_index_), R_LB, angle_tolerance,
          context_autodiff_.get());
    }
    return OrientationVectorConstraint(plant_.get(), plant_->world_frame(),
                                       R_WA,
                                       plant_->get_frame(link_frame_index_),
                                       R_LB, angle_tolerance, context_.get());
  }

  std::unique_ptr<MultibodyPlant<double>> plant_;
  std::unique_ptr<Context<double>> context_;
  FrameIndex link_frame_index_;
  std::unique_ptr<MultibodyPlant<AutoDiffXd>> plant_autodiff_;
  std::unique_ptr<Context<AutoDiffXd>> context_autodiff_;
};

// Returns the gradient of a constraint at q.
Eigen::MatrixXd CalcGradient(const solvers::Constraint& constraint,
                             const Eigen::VectorXd& q) {
  AutoDiffVecXd y;
  constraint.Eval(math::InitializeAutoDiff(q), &y);
  return math::ExtractGradient(y);
}

// ∂a/∂q at q = 0 with R_WA = R_LB = I. The rpy rates are the angular velocity
// components at q = 0, and the positions don't affect the orientation.
Eigen::MatrixXd IdentityGradient() {
  Eigen::MatrixXd dadq = Eigen::MatrixXd::Zero(3, 6);
  dadq.leftCols<3>().setIdentity();
  return dadq;
}

// At the solution, θ = 0 exactly. There the gradient must be well defined (no
// 0/0) and nonzero.
TEST_F(RpyLinkTest, ExactlyAligned) {
  const Eigen::VectorXd q = Eigen::VectorXd::Zero(6);
  for (bool from_autodiff : {false, true}) {
    const OrientationVectorConstraint constraint =
        MakeConstraint(RotationMatrixd(), RotationMatrixd(), from_autodiff);
    Eigen::VectorXd y;
    constraint.Eval(q, &y);
    EXPECT_EQ(y, Vector3d::Zero());
    EXPECT_TRUE(CompareMatrices(CalcGradient(constraint, q), IdentityGradient(),
                                1e-15));
  }

  // The same, with A and B rotated from World and L.
  const RotationMatrixd R_LB(RollPitchYawd(0.3, -0.2, 0.5));
  const OrientationVectorConstraint constraint = MakeConstraint(R_LB, R_LB);
  const OrientationVectorConstraint constraint_from_autodiff =
      MakeConstraint(R_LB, R_LB, true);
  Eigen::VectorXd y;
  constraint.Eval(q, &y);
  EXPECT_TRUE(CompareMatrices(y, Vector3d::Zero(), 1e-15));
  TestKinematicConstraintEval(constraint, constraint_from_autodiff, q,
                              Eigen::MatrixXd::Identity(6, 6), 1e-7);

  // In the implementation of OrientationVectorConstraint, we make the claim
  // that at θ = 0 we can't get ȧ by differentiating through Eigen's
  // ToAngleAxis() with AutoDiff, so go to great trouble to avoid it. We claim
  // Eigen gives an incorrect zero gradient. Show here that we aren't just
  // casting unwarranted aspersions at Eigen.
  plant_autodiff_->SetPositions(context_autodiff_.get(),
                                math::InitializeAutoDiff(q));
  const AutoDiffVecXd y_by_autodiff = CalcEulerVectorByAutoDiff(
      *plant_autodiff_, *context_autodiff_, plant_autodiff_->world_frame(),
      RotationMatrixd(), plant_autodiff_->get_frame(link_frame_index_),
      RotationMatrixd());
  EXPECT_TRUE(math::ExtractGradient(y_by_autodiff, 6).isZero());  // Wrong!
}

// For a subnormal θ, cot(θ/2) overflows. The gradient must still be the
// θ = 0 one, to within roundoff.
TEST_F(RpyLinkTest, SubnormalAngle) {
  Eigen::VectorXd q = Eigen::VectorXd::Zero(6);
  q[0] = 1e-310;
  ASSERT_EQ(std::fpclassify(q[0]), FP_SUBNORMAL);
  for (bool from_autodiff : {false, true}) {
    const OrientationVectorConstraint constraint =
        MakeConstraint(RotationMatrixd(), RotationMatrixd(), from_autodiff);
    Eigen::VectorXd y;
    constraint.Eval(q, &y);
    // A subnormal has fewer significant bits, so allow a few of its ulps.
    EXPECT_NEAR(y[0], q[0], 1e-12 * q[0]);
    EXPECT_TRUE(CompareMatrices(CalcGradient(constraint, q), IdentityGradient(),
                                1e-15));
  }
}

// Near θ = 0, computing 1 − (θ/2)cot(θ/2) ≈ θ²/12 loses its relative accuracy
// to cancellation, and k̂ is accurate only to about ε/θ. Neither affects a or
// G(a) beyond roundoff. The first term multiplies [k̂]×², whose norm is at most
// 1. Apart from that term, k̂ enters G(a) only as (θ/2)[k̂]× = [a]×/2, and
// a = θk̂ is accurate to roundoff. So the gradient must match one computed from
// the series
//
//   G(a) = I − [a]×/2 + (1/12 + θ²/720)[a]×² + O(θ⁴)[a]×²
//
// to within roundoff, even for θ so small that θ² underflows. With R_WA = R_LB
// = I, small roll, pitch, and yaw angles give R_AB = R_WL to full precision,
// with θ about equal to the angles' norm.
TEST_F(RpyLinkTest, SmallAnglesMatchSeries) {
  const Vector3d k = Vector3d(0.3, -0.8, 0.5).normalized();
  // Each θ tests something the others don't:
  //   1e-2    The θ²/720 term of the series matters.
  //   1e-6    c ≈ θ²/12 has only about three good digits, but G(a) matches.
  //   1e-12   c is 0, but [a]×/2 still matters, so a G = I shortcut fails.
  //   1e-200  θ² underflows.
  for (double theta : {1e-2, 1e-6, 1e-12, 1e-200}) {
    Eigen::VectorXd q(6);
    q << theta * k, 0.2, -0.5, 0.7;
    plant_->SetPositions(context_.get(), q);
    const Frame<double>& link_frame = plant_->get_frame(link_frame_index_);
    Eigen::MatrixXd Jq_w_WL(3, 6);
    plant_->CalcJacobianAngularVelocity(*context_, JacobianWrtVariable::kQDot,
                                        link_frame, plant_->world_frame(),
                                        plant_->world_frame(), &Jq_w_WL);
    for (bool from_autodiff : {false, true}) {
      const OrientationVectorConstraint constraint =
          MakeConstraint(RotationMatrixd(), RotationMatrixd(), from_autodiff);
      Eigen::VectorXd y;
      constraint.Eval(q, &y);
      const Vector3d a = y;
      // The roll, pitch, and yaw angles equal a to first order in θ.
      EXPECT_TRUE(CompareMatrices(a, theta * k, theta * (theta + 1e-15)))
          << "θ = " << theta;
      const Eigen::Matrix3d A = math::VectorToSkewSymmetric(a);
      const double theta_squared = a.squaredNorm();
      const Eigen::Matrix3d G_series = Eigen::Matrix3d::Identity() - A / 2 +
                                       (1.0 / 12 + theta_squared / 720) * A * A;
      const Eigen::MatrixXd dadq = CalcGradient(constraint, q);
      EXPECT_TRUE(CompareMatrices(dadq, G_series * Jq_w_WL, 1e-15))
          << "θ = " << theta << ", from_autodiff = " << from_autodiff;
    }
  }
}

// Compares the gradient with a numerical one at several angles, including θ
// near π, where G(a) is farthest from the identity.
TEST_F(RpyLinkTest, GradientAtManyAngles) {
  const Eigen::VectorXd q =
      (Eigen::VectorXd(6) << 0.4, -0.3, 1.1, 0.2, -0.5, 0.7).finished();
  plant_->SetPositions(context_.get(), q);
  const RotationMatrixd R_WL =
      plant_->get_frame(link_frame_index_).CalcRotationMatrixInWorld(*context_);
  const RotationMatrixd R_LB(RollPitchYawd(0.3, -0.2, 0.5));
  const Vector3d k = Vector3d(0.3, -0.8, 0.5).normalized();
  for (double theta : {1e-8, 1e-3, 0.5, 2.0, M_PI - 1e-3}) {
    // Choose A so that R_AB is a rotation by θ about k.
    const RotationMatrixd R_AB(Eigen::AngleAxisd(theta, k));
    const RotationMatrixd R_WA = R_WL * R_LB * R_AB.inverse();
    const OrientationVectorConstraint constraint = MakeConstraint(R_WA, R_LB);
    const OrientationVectorConstraint constraint_from_autodiff =
        MakeConstraint(R_WA, R_LB, true);
    Eigen::VectorXd y;
    constraint.Eval(q, &y);
    EXPECT_TRUE(CompareMatrices(y, theta * k, 1e-12)) << theta;
    const Eigen::MatrixXd dq = (Eigen::MatrixXd(6, 2) << 1, 0.3, -2, 0.1, 3,
                                -0.4, -1, 0.5, 2, 0.2, -3, 0.7)
                                   .finished();
    TestKinematicConstraintEval(constraint, constraint_from_autodiff, q, dq,
                                1e-6);
  }
}

TEST_F(RpyLinkTest, Tolerance) {
  const double angle_tolerance = 0.02;
  const OrientationVectorConstraint constraint = MakeConstraint(
      RotationMatrixd(), RotationMatrixd(), false, angle_tolerance);
  const Vector3d upper = Vector3d::Constant(angle_tolerance);
  EXPECT_TRUE(CompareMatrices(constraint.upper_bound(), upper));
  EXPECT_TRUE(CompareMatrices(constraint.lower_bound(), -upper));

  // Each component of a_AB is bounded separately. Here every |aᵢ| is just
  // under the tolerance, though θ = |a| ≈ 0.033 is well over it. The negative
  // component checks the lower bound.
  Eigen::VectorXd q = Eigen::VectorXd::Zero(6);
  q.head<3>() << 0.019, -0.019, 0.019;
  EXPECT_TRUE(constraint.CheckSatisfied(q));
  for (int i = 0; i < 3; ++i) {
    Eigen::VectorXd q_bad = Eigen::VectorXd::Zero(6);
    q_bad[i] = 0.021;
    EXPECT_FALSE(constraint.CheckSatisfied(q_bad)) << i;
  }
}

// Newton's method on a weld, imposed as a PositionConstraint plus an
// OrientationVectorConstraint, assembles it from far away in a few iterations.
// This is a regression test for the choice of equations; see issue #25319 for
// how OrientationConstraint's single equation tr(R_AB) = 3 does at the same
// job. Each case starts frame Q rotated from frame P by 45° or 90° about one of
// the 26 directions whose components are −1, 0, or 1, and offset from P by up
// to 1 m in each direction.
TEST_F(RpyLinkTest, NewtonAssemblesWeldFromFarAway) {
  // The weld puts frame Q, fixed to L, on frame P, fixed to World. These are
  // the names AddWeldConstraint() uses. They aren't A and B, as in the other
  // tests, because PositionConstraint calls the frame its point Q is fixed to
  // B, which here is L. In MakeConstraint(), A is P and B is Q.
  const RigidTransformd X_LQ(RotationMatrixd(RollPitchYawd(0.3, -0.2, 0.5)),
                             Vector3d(0.1, 0.2, 0.3));
  const std::vector<RigidTransformd> X_WP_cases{
      RigidTransformd(RotationMatrixd(RollPitchYawd(0.4, 0.9, -1.3)),
                      Vector3d(0.5, -0.3, 0.8)),
      RigidTransformd(RotationMatrixd(RollPitchYawd(-2.1, 0.2, 2.6)),
                      Vector3d(-0.7, 0.6, -0.2))};
  // Returns the number of Newton iterations that take q to a solution.
  auto count_iterations = [](const PositionConstraint& position,
                             const OrientationVectorConstraint& orientation,
                             Eigen::VectorXd q) {
    constexpr int kMaxIterations = 300;
    int n = 0;
    for (; n < kMaxIterations; ++n) {
      const AutoDiffVecXd q_autodiff = math::InitializeAutoDiff(q);
      AutoDiffVecXd y_orientation, y_position;
      orientation.Eval(q_autodiff, &y_orientation);
      position.Eval(q_autodiff, &y_position);
      AutoDiffVecXd y(6);
      y << y_orientation, y_position;
      const Eigen::VectorXd g = math::ExtractValue(y);
      if (g.lpNorm<Eigen::Infinity>() < 1e-12) break;
      q -= math::ExtractGradient(y).completeOrthogonalDecomposition().solve(g);
    }
    return n;
  };
  std::vector<int> iterations;
  for (const RigidTransformd& X_WP : X_WP_cases) {
    const PositionConstraint position(plant_.get(), plant_->world_frame(), X_WP,
                                      Vector3d::Zero(), Vector3d::Zero(),
                                      plant_->get_frame(link_frame_index_),
                                      X_LQ.translation(), context_.get());
    const OrientationVectorConstraint orientation =
        MakeConstraint(X_WP.rotation(), X_LQ.rotation());
    for (int i = -1; i <= 1; ++i) {
      for (int j = -1; j <= 1; ++j) {
        for (int k = -1; k <= 1; ++k) {
          const Vector3d direction(i, j, k);
          if (direction.isZero()) continue;
          for (const double angle : {M_PI / 4, M_PI / 2}) {
            const RigidTransformd X_PQ0(RotationMatrixd(Eigen::AngleAxisd(
                                            angle, direction.normalized())),
                                        Vector3d(j, -k, i));
            const RigidTransformd X_WL0 = X_WP * X_PQ0 * X_LQ.inverse();
            Eigen::VectorXd q0(6);
            q0 << RollPitchYawd(X_WL0.rotation()).vector(), X_WL0.translation();
            iterations.push_back(count_iterations(position, orientation, q0));
          }
        }
      }
    }
  }
  ASSERT_EQ(std::ssize(iterations), ssize(X_WP_cases) * (27 - 1) * 2);
  // When this was written, the median was 5, the 90th percentile 7, and the
  // maximum 11. The bounds leave a little room for floating-point differences
  // between platforms.
  std::sort(iterations.begin(), iterations.end());
  EXPECT_LE(iterations[std::ssize(iterations) / 2], 6);
  EXPECT_LE(iterations.back(), 15);
}

}  // namespace
}  // namespace multibody
}  // namespace drake
