#include "drake/multibody/inverse_kinematics/add_multibody_plant_constraints.h"

#include <limits>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "drake/common/test_utilities/eigen_matrix_compare.h"
#include "drake/multibody/inverse_kinematics/orientation_vector_constraint.h"
#include "drake/multibody/inverse_kinematics/point_to_point_distance_constraint.h"
#include "drake/multibody/inverse_kinematics/position_constraint.h"
#include "drake/multibody/inverse_kinematics/unit_quaternion_constraint.h"
#include "drake/multibody/tree/prismatic_joint.h"
#include "drake/multibody/tree/quaternion_floating_joint.h"
#include "drake/multibody/tree/revolute_joint.h"
#include "drake/solvers/ipopt_solver.h"
#include "drake/solvers/solve.h"

namespace drake {
namespace multibody {
namespace {

using Eigen::MatrixXd;
using Eigen::Vector3d;
using Eigen::VectorXd;
using math::RigidTransformd;
using math::RotationMatrixd;
using systems::Context;

const double kInf = std::numeric_limits<double>::infinity();

class AddMultibodyPlantConstraintsTest : public ::testing::Test {
 public:
  void SetUp() override {
    plant_->set_discrete_contact_approximation(
        DiscreteContactApproximation::kSap);
    plant_->SetUseSampledOutputPorts(false);

    body_A_ = &plant_->AddRigidBody(
        "body_A", SpatialInertia<double>::SolidBoxWithMass(1, 1, 1, 1));
    body_B_ = &plant_->AddRigidBody(
        "body_B", SpatialInertia<double>::SolidBoxWithMass(1, 1, 1, 1));
    world_A_ = &plant_->AddJoint<RevoluteJoint>(
        "world_A", plant_->world_body(), RigidTransformd(Vector3d(-1, 0, 0)),
        *body_A_, RigidTransformd(), Vector3d::UnitZ());
    // Add and then immediately remove a joint so that the joint indices do not
    // correspond to the position indices.
    plant_->RemoveJoint(plant_->AddJoint<RevoluteJoint>(
        "temp", *body_A_, RigidTransformd(Vector3d(1, 0, 0)), *body_B_,
        RigidTransformd(), Vector3d::UnitZ()));
    A_B_ = &plant_->AddJoint<RevoluteJoint>(
        "A_B", *body_A_, RigidTransformd(Vector3d(1, 0, 0)), *body_B_,
        RigidTransformd(), Vector3d::UnitZ());
  }

  void CheckConstraints(int expected_num_constraints = 2, double tol = 1e-6) {
    if (!plant_->is_finalized()) {
      plant_->Finalize();
    }
    plant_context_ = plant_->CreateDefaultContext();

    // First demonstrate that these constraints work with MathematicalProgram,
    // and use them to find a valid initial condition.
    solvers::MathematicalProgram prog;
    auto q = prog.NewContinuousVariables(plant_->num_positions());
    VectorXd q0 = VectorXd::LinSpaced(plant_->num_positions(), 0, 1);
    prog.AddQuadraticErrorCost(
        MatrixXd::Identity(plant_->num_positions(), plant_->num_positions()),
        q0, q);

    auto constraints =
        AddMultibodyPlantConstraints(plant_, q, &prog, plant_context_.get());
    EXPECT_EQ(constraints.size(), expected_num_constraints);
    auto result = solvers::Solve(prog);
    EXPECT_TRUE(result.is_success());

    // Now step the dynamics forward and verify that the constraint stays
    // satisfied.
    plant_->SetPositions(plant_context_.get(), result.GetSolution(q));
    VectorXd qn = plant_->EvalUniquePeriodicDiscreteUpdate(*plant_context_)
                      .value()
                      .head(plant_->num_positions());

    prog.SetInitialGuessForAllVariables(qn);
    EXPECT_TRUE(prog.CheckSatisfiedAtInitialGuess(constraints, tol));

    // Except for coupler and tendon constraints (and unit quaterion
    // constraints), AddMultibodyPlantConstraints requires a non-null
    // plant_context. Verify that a null plant_context throws if and only if the
    // plant has constraints that require a context.
    const int num_context_required_constraints =
        plant_->num_constraints() - plant_->num_coupler_constraints() -
        plant_->num_tendon_constraints();
    solvers::MathematicalProgram no_context_prog;
    auto no_context_q =
        no_context_prog.NewContinuousVariables(plant_->num_positions());
    auto add_constraints_no_context = [&]() {
      return AddMultibodyPlantConstraints(plant_, no_context_q,
                                          &no_context_prog,
                                          /* plant_context = */ nullptr);
    };
    if (num_context_required_constraints > 0) {
      EXPECT_THROW(add_constraints_no_context(), std::exception);
    } else {
      auto no_context_constraints = add_constraints_no_context();
      EXPECT_EQ(no_context_constraints.size(), expected_num_constraints);
    }
  }

 protected:
  std::shared_ptr<MultibodyPlant<double>> plant_{
      std::make_shared<MultibodyPlant<double>>(0.1)};
  std::unique_ptr<Context<double>> plant_context_{};
  const RigidBody<double>* body_A_{nullptr};
  const RigidBody<double>* body_B_{nullptr};
  const RevoluteJoint<double>* world_A_{nullptr};
  const RevoluteJoint<double>* A_B_{nullptr};
};

TEST_F(AddMultibodyPlantConstraintsTest, CouplerConstraint) {
  plant_->AddCouplerConstraint(*world_A_, *A_B_, 2.3);
  CheckConstraints();

  // Confirm that I also could have called the method with plant_context ==
  // nullptr.
  solvers::MathematicalProgram prog;
  auto q = prog.NewContinuousVariables(plant_->num_positions());
  EXPECT_NO_THROW(AddMultibodyPlantConstraints(plant_, q, &prog));
}

TEST_F(AddMultibodyPlantConstraintsTest, DistanceConstraintInfiniteStiffness) {
  plant_->AddDistanceConstraint(*body_A_, Vector3d(0.0, 1.0, 0.0), *body_B_,
                                Vector3d(0.0, 1.0, 0.0), 1.5);
  CheckConstraints();
}

TEST_F(AddMultibodyPlantConstraintsTest, DistanceConstraintFiniteStiffness) {
  const Eigen::Vector3d p_AP(0.0, 1.0, 0.0);
  const Eigen::Vector3d p_BQ(0.0, 1.0, 0.0);
  const double distance = 1.5;

  plant_->AddDistanceConstraint(*body_A_, p_AP, *body_B_, p_BQ, distance,
                                /*stiffness = */ 100);
  plant_->Finalize();
  plant_context_ = plant_->CreateDefaultContext();
  solvers::MathematicalProgram prog;
  auto q = prog.NewContinuousVariables(plant_->num_positions());
  auto constraints =
      AddMultibodyPlantConstraints(plant_, q, &prog, plant_context_.get());
  // Add a constraint that the distance between A and B is not `distance`. The
  // IK should be feasible.
  prog.AddConstraint(
      std::make_shared<PointToPointDistanceConstraint>(
          plant_.get(), body_A_->body_frame(), p_AP, body_B_->body_frame(),
          p_BQ, distance + 0.1, kInf, plant_context_.get()),
      q);
  auto result = solvers::Solve(prog);
  EXPECT_TRUE(result.is_success());
}

TEST_F(AddMultibodyPlantConstraintsTest, BallConstraint) {
  plant_->AddBallConstraint(*body_A_, Vector3d(0.0, 2.0, 0.0), *body_B_);
  CheckConstraints();
}

TEST_F(AddMultibodyPlantConstraintsTest, WeldConstraint) {
  const RigidBody<double>& body_C = plant_->AddRigidBody(
      "body_C", SpatialInertia<double>::SolidBoxWithMass(1, 1, 1, 1));
  plant_->AddWeldConstraint(*body_A_, RigidTransformd(Vector3d(1, 2, 3)),
                            body_C, RigidTransformd(Vector3d(4, 5, 6)));
  const int expected_num_constraints =
      4;  // 1 joint limits, 1 unit quaternion, 2 for weld.
  CheckConstraints(expected_num_constraints, /* tol = */ 1e-2);
}

TEST_F(AddMultibodyPlantConstraintsTest, TendonConstraint) {
  // 0.5 ≤ q₀ + 2⋅q₁ + 0.25 ≤ 1.0, which the cost's target q = (0, 1) violates.
  plant_->AddTendonConstraint({world_A_->index(), A_B_->index()}, {1.0, 2.0},
                              /* offset = */ 0.25, /* lower_limit = */ 0.5,
                              /* upper_limit = */ 1.0);
  CheckConstraints(/* expected_num_constraints = */ 2, /* tol = */ 1e-3);

  // Check the linear constraint itself.
  plant_context_ = plant_->CreateDefaultContext();
  solvers::MathematicalProgram prog;
  auto q = prog.NewContinuousVariables(plant_->num_positions());
  auto constraints = AddMultibodyPlantConstraints(plant_, q, &prog);
  ASSERT_EQ(prog.linear_constraints().size(), 1);
  const auto& tendon = prog.linear_constraints().front();
  const VectorXd a = tendon.evaluator()->GetDenseA().row(0);
  ASSERT_EQ(tendon.variables().size(), 2);
  for (int i = 0; i < 2; ++i) {
    const symbolic::Variable& var = tendon.variables()[i];
    const double expected_a =
        var.equal_to(q[world_A_->position_start()]) ? 1.0 : 2.0;
    EXPECT_EQ(a[i], expected_a);
  }
  EXPECT_EQ(tendon.evaluator()->lower_bound()[0], 0.25);
  EXPECT_EQ(tendon.evaluator()->upper_bound()[0], 0.75);
}

// Equal limits fix the tendon's length, which is imposed as an equality.
TEST_F(AddMultibodyPlantConstraintsTest, TendonConstraintFixedLength) {
  // q₀ + 2⋅q₁ + 0.25 = 1.0.
  plant_->AddTendonConstraint({world_A_->index(), A_B_->index()}, {1.0, 2.0},
                              /* offset = */ 0.25, /* lower_limit = */ 1.0,
                              /* upper_limit = */ 1.0);
  CheckConstraints(/* expected_num_constraints = */ 2, /* tol = */ 1e-3);

  solvers::MathematicalProgram prog;
  auto q = prog.NewContinuousVariables(plant_->num_positions());
  AddMultibodyPlantConstraints(plant_, q, &prog);
  EXPECT_EQ(prog.linear_constraints().size(), 0);
  ASSERT_EQ(prog.linear_equality_constraints().size(), 1);
  const auto& tendon = prog.linear_equality_constraints().front();
  EXPECT_EQ(tendon.evaluator()->lower_bound()[0], 0.75);
  EXPECT_EQ(tendon.evaluator()->upper_bound()[0], 0.75);
}

TEST_F(AddMultibodyPlantConstraintsTest, TendonConstraintFiniteStiffness) {
  plant_->AddTendonConstraint({world_A_->index(), A_B_->index()}, {1.0, 2.0},
                              /* offset = */ std::nullopt,
                              /* lower_limit = */ 0.5,
                              /* upper_limit = */ std::nullopt,
                              /* stiffness = */ 100);
  plant_->Finalize();
  solvers::MathematicalProgram prog;
  auto q = prog.NewContinuousVariables(plant_->num_positions());
  auto constraints = AddMultibodyPlantConstraints(plant_, q, &prog);
  // Only the joint limits.
  EXPECT_EQ(constraints.size(), 1);
  EXPECT_EQ(prog.linear_constraints().size(), 0);
}

TEST_F(AddMultibodyPlantConstraintsTest, Tolerances) {
  const Vector3d p_AP(0.1, 0.2, 0.3);
  const Vector3d p_BQ(0.4, 0.5, 0.6);
  const double distance = 1.5;
  plant_->AddDistanceConstraint(*body_A_, p_AP, *body_B_, p_BQ, distance);
  plant_->AddBallConstraint(*body_A_, p_AP, *body_B_, p_BQ);
  const RotationMatrixd R_AP = RotationMatrixd::MakeXRotation(0.7);
  plant_->AddWeldConstraint(*body_A_, RigidTransformd(R_AP, p_AP), *body_B_,
                            RigidTransformd(p_BQ));
  plant_->Finalize();
  plant_context_ = plant_->CreateDefaultContext();

  const double position_tolerance = 0.01;
  const double angle_tolerance = 0.02;
  solvers::MathematicalProgram prog;
  auto q = prog.NewContinuousVariables(plant_->num_positions());
  auto constraints =
      AddMultibodyPlantConstraints(plant_, q, &prog, plant_context_.get(),
                                   position_tolerance, angle_tolerance);
  // Joint limits, distance, ball, and two for the weld.
  ASSERT_EQ(constraints.size(), 5);
  auto expect_bounds = [](const solvers::Binding<solvers::Constraint>& binding,
                          const VectorXd& lower, const VectorXd& upper) {
    EXPECT_TRUE(
        CompareMatrices(binding.evaluator()->lower_bound(), lower, 1e-15))
        << binding.evaluator()->get_description();
    EXPECT_TRUE(
        CompareMatrices(binding.evaluator()->upper_bound(), upper, 1e-15))
        << binding.evaluator()->get_description();
  };
  // The distance constraint is exact. (PointToPointDistanceConstraint bounds
  // the squared distance.)
  expect_bounds(constraints[1], Vector1d(distance * distance),
                Vector1d(distance * distance));
  // The ball's and weld's position constraints bound Q's position relative to
  // P, so their bounds don't depend on p_AP. The ball's is expressed in A, and
  // the weld's in P.
  const Vector3d position_slack = Vector3d::Constant(position_tolerance);
  expect_bounds(constraints[2], -position_slack, position_slack);
  expect_bounds(constraints[3], -position_slack, position_slack);
  expect_bounds(constraints[4], Vector3d::Constant(-angle_tolerance),
                Vector3d::Constant(angle_tolerance));
  const VectorXd q_value = plant_->GetPositions(*plant_context_);
  Vector3d p_AQ;
  plant_->CalcPointsPositions(*plant_context_, body_B_->body_frame(), p_BQ,
                              body_A_->body_frame(), &p_AQ);
  EXPECT_TRUE(CompareMatrices(prog.EvalBinding(constraints[2], q_value),
                              p_AQ - p_AP, 1e-14));
  EXPECT_TRUE(CompareMatrices(prog.EvalBinding(constraints[3], q_value),
                              R_AP.inverse() * (p_AQ - p_AP), 1e-14));

  // Without an angle tolerance, it is the same as the position tolerance.
  solvers::MathematicalProgram prog1;
  auto q1 = prog1.NewContinuousVariables(plant_->num_positions());
  constraints = AddMultibodyPlantConstraints(plant_, q1, &prog1,
                                             plant_context_.get(), 0.03);
  expect_bounds(constraints[4], Vector3d::Constant(-0.03),
                Vector3d::Constant(0.03));

  // Negative or NaN tolerances are rejected.
  for (const double bad : {-1.0, std::numeric_limits<double>::quiet_NaN()}) {
    EXPECT_THROW(AddMultibodyPlantConstraints(plant_, q, &prog,
                                              plant_context_.get(), bad, 0.0),
                 std::exception);
    EXPECT_THROW(AddMultibodyPlantConstraints(plant_, q, &prog,
                                              plant_context_.get(), 0.0, bad),
                 std::exception);
  }
}

// Constraints that are inactive in the context are not imposed.
TEST_F(AddMultibodyPlantConstraintsTest, InactiveConstraints) {
  const Vector3d p(0, 1, 0);
  const std::vector<MultibodyConstraintId> ids{
      plant_->AddCouplerConstraint(*world_A_, *A_B_, 2.3),
      plant_->AddDistanceConstraint(*body_A_, p, *body_B_, p, 1.5),
      plant_->AddBallConstraint(*body_A_, p, *body_B_),
      plant_->AddWeldConstraint(*body_A_, RigidTransformd(p), *body_B_,
                                RigidTransformd()),
      plant_->AddTendonConstraint({world_A_->index(), A_B_->index()},
                                  {1.0, 2.0}, std::nullopt, 0.5, 1.0)};
  plant_->Finalize();
  plant_context_ = plant_->CreateDefaultContext();

  auto num_constraints_added = [&]() {
    solvers::MathematicalProgram prog;
    auto q = prog.NewContinuousVariables(plant_->num_positions());
    return std::ssize(
        AddMultibodyPlantConstraints(plant_, q, &prog, plant_context_.get()));
  };
  // Joint limits, plus one for each constraint but two for the weld.
  EXPECT_EQ(num_constraints_added(), 7);
  // Deactivate each in turn.
  const int expected_decrease[] = {1, 1, 1, 2, 1};
  for (int i = 0; i < std::ssize(ids); ++i) {
    plant_->SetConstraintActiveStatus(plant_context_.get(), ids[i], false);
    EXPECT_EQ(num_constraints_added(), 7 - expected_decrease[i]);
    plant_->SetConstraintActiveStatus(plant_context_.get(), ids[i], true);
  }
}

// This test checks that the weld constraint is correctly handled when
//   - it generates redundant constraints due to the planar loop, and
//   - it is far from the world origin.
GTEST_TEST(AdditionalTests, WeldClosingPlanarLoop) {
  // A planar chain of three unit links, its base 1 km from the world origin.
  const double kOffset = 1000;
  auto plant = std::make_shared<MultibodyPlant<double>>(0.0);
  const auto M = SpatialInertia<double>::SolidBoxWithMass(1, 1, 1, 1);
  const RigidBody<double>* parent = &plant->world_body();
  for (const char* name : {"link0", "link1", "link2"}) {
    const RigidBody<double>& link = plant->AddRigidBody(name, M);
    const double x = (parent == &plant->world_body()) ? kOffset : 1.0;
    plant->AddJoint<RevoluteJoint>(name, *parent,
                                   RigidTransformd(Vector3d(x, 0, 0)), link,
                                   RigidTransformd(), Vector3d::UnitZ());
    parent = &link;
  }
  // Weld the last link to the world where it is when q = q_star. Its origin is
  // at the far end of link1: starting from (kOffset, 0, 0), link0 points along
  // the angle q0 and link1 along q0 + q1. Its orientation is a rotation about
  // z by q0 + q1 + q2.
  const Vector3d q_star(0.3, -0.6, 0.8);
  const double q01 = q_star[0] + q_star[1];
  const double c0 = std::cos(q_star[0]);
  const double s0 = std::sin(q_star[0]);
  const double c01 = std::cos(q01);
  const double s01 = std::sin(q01);
  const RigidTransformd X_WL(RotationMatrixd::MakeZRotation(q_star.sum()),
                             Vector3d(kOffset + c0 + c01, s0 + s01, 0));
  plant->AddWeldConstraint(plant->world_body(), X_WL, *parent,
                           RigidTransformd());
  plant->Finalize();
  auto context = plant->CreateDefaultContext();

  // Solves with the given tolerance, or with the default tolerances if none is
  // given.
  auto solve = [&](std::optional<double> tolerance) {
    solvers::MathematicalProgram prog;
    auto q = prog.NewContinuousVariables(plant->num_positions());
    auto constraints =
        tolerance.has_value()
            ? AddMultibodyPlantConstraints(plant, q, &prog, context.get(),
                                           *tolerance, *tolerance)
            : AddMultibodyPlantConstraints(plant, q, &prog, context.get());
    // Joint limits, plus position and orientation for the weld.
    EXPECT_EQ(constraints.size(), 3);
    EXPECT_NE(dynamic_cast<const PositionConstraint*>(
                  constraints[1].evaluator().get()),
              nullptr);
    EXPECT_NE(dynamic_cast<const OrientationVectorConstraint*>(
                  constraints[2].evaluator().get()),
              nullptr);
    // Start from, and pull toward, a pose that isn't singular.
    const Vector3d q0(0.9, -1.2, 1.4);
    prog.AddQuadraticErrorCost(Eigen::Matrix3d::Identity(), q0, q);
    const solvers::MathematicalProgramResult result =
        solvers::IpoptSolver().Solve(prog, q0);
    return std::make_pair(result.is_success(), result.GetSolution(q));
  };

  if (!solvers::IpoptSolver::is_available()) {
    return;
  }
  // With the default tolerances.
  const auto [success, q] = solve(std::nullopt);
  ASSERT_TRUE(success);
  EXPECT_TRUE(CompareMatrices(q, q_star, 1e-7));
  // Exactly.
  EXPECT_FALSE(solve(0.0).first);
}

// Finalize() closes a kinematic loop by splitting a link into a primary and a
// shadow, held together by a weld constraint that Finalize() adds. That weld is
// imposed like any other.
GTEST_TEST(AdditionalTests, LoopClosingWeld) {
  auto plant = std::make_shared<MultibodyPlant<double>>(0.01);
  plant->set_discrete_contact_approximation(DiscreteContactApproximation::kSap);
  // A planar four-bar linkage, built unassembled. Each link's frame is at one
  // end, with the link along its x axis. The ground pivots are 2 m apart, and
  // the crank, coupler, and rocker are 1, 2.2, and 1.5 m long.
  const auto M = SpatialInertia<double>::SolidBoxWithMass(1, 1, 1, 1);
  const RigidBody<double>& crank = plant->AddRigidBody("crank", M);
  const RigidBody<double>& coupler = plant->AddRigidBody("coupler", M);
  const RigidBody<double>& rocker = plant->AddRigidBody("rocker", M);
  auto pin = [&](const char* name, const RigidBody<double>& parent,
                 double x_on_parent, const RigidBody<double>& child,
                 double x_on_child) -> const RevoluteJoint<double>& {
    return plant->AddJoint<RevoluteJoint>(
        name, parent, RigidTransformd(Vector3d(x_on_parent, 0, 0)), child,
        RigidTransformd(Vector3d(x_on_child, 0, 0)), Vector3d::UnitY());
  };
  const RevoluteJoint<double>& world_crank =
      pin("world_crank", plant->world_body(), 0, crank, 0);
  pin("crank_coupler", crank, 1, coupler, 0);
  pin("coupler_rocker", coupler, 2.2, rocker, 1.5);
  pin("world_rocker", plant->world_body(), 2, rocker, 0);
  plant->Finalize();
  ASSERT_EQ(plant->num_loop_constraints(), 1);
  const RigidBody<double>& shadow =
      plant->get_body(BodyIndex(plant->num_user_bodies()));
  ASSERT_TRUE(shadow.is_ephemeral());
  const RigidBody<double>& primary = shadow.primary_link();

  // With the crank turned, the shadow is both displaced and rotated relative
  // to its primary.
  auto context = plant->CreateDefaultContext();
  world_crank.set_angle(context.get(), 0.5);
  const RigidTransformd X_PS = plant->CalcRelativeTransform(
      *context, primary.body_frame(), shadow.body_frame());
  ASSERT_GT(X_PS.translation().norm(), 0.1);
  const Eigen::AngleAxisd angle_axis_PS = X_PS.rotation().ToAngleAxis();
  ASSERT_GT(angle_axis_PS.angle(), 0.1);

  solvers::MathematicalProgram prog;
  auto q = prog.NewContinuousVariables(plant->num_positions());
  auto constraints =
      AddMultibodyPlantConstraints(plant, q, &prog, context.get());
  // Joint limits, plus position and orientation for the weld.
  ASSERT_EQ(constraints.size(), 3);
  EXPECT_NE(
      dynamic_cast<const PositionConstraint*>(constraints[1].evaluator().get()),
      nullptr);
  EXPECT_NE(dynamic_cast<const OrientationVectorConstraint*>(
                constraints[2].evaluator().get()),
            nullptr);
  // They measure the shadow's position and orientation relative to its
  // primary.
  const VectorXd q_value = plant->GetPositions(*context);
  EXPECT_TRUE(CompareMatrices(prog.EvalBinding(constraints[1], q_value),
                              X_PS.translation(), 1e-14));
  EXPECT_TRUE(CompareMatrices(prog.EvalBinding(constraints[2], q_value),
                              angle_axis_PS.angle() * angle_axis_PS.axis(),
                              1e-14));
}

// Tests the interaction between joint locking and constraints, in the simple
// case where floating joints are parented on the world.
GTEST_TEST(AdditionalTests, QuaternionsAndJointLimitsAndLocks1) {
  auto plant = std::make_shared<MultibodyPlant<double>>(0);

  // Create a plant with four bodies.
  const auto& world = plant->world_body();
  const auto M = SpatialInertia<double>::SolidCubeWithMass(1.0, 0.1);
  const auto& body1 = plant->AddRigidBody("body1", M);
  const auto& body2 = plant->AddRigidBody("body2", M);
  const auto& body3 = plant->AddRigidBody("body3", M);
  const auto& body4 = plant->AddRigidBody("body4", M);

  // Attach a specific joint to each body:
  // (1) A quaternion floating joint that will not be locked.
  // (2) A quaternion floating joint that we'll lock to its initial position.
  // (3) A revolute joint that will not be locked.
  // (4) A revolute joint that we'll lock to its initial position.
  math::RigidTransform<double> I;
  Eigen::Vector3d X = Eigen::Vector3d::UnitX();
  const auto& joint1 =
      plant->AddJoint<QuaternionFloatingJoint>("joint1", world, I, body1, I);
  const auto& joint2 =
      plant->AddJoint<QuaternionFloatingJoint>("joint2", world, I, body2, I);
  const auto& joint3 =
      plant->AddJoint<RevoluteJoint>("joint3", world, I, body3, I, X);
  const auto& joint4 =
      plant->AddJoint<RevoluteJoint>("joint4", world, I, body4, I, X);
  plant->Finalize();
  auto context = plant->CreateDefaultContext();

  // Leave joint1 unlocked, but give it an un-normalized orientation.
  joint1.SetQuaternion(&*context, Eigen::Quaternion<double>(0, 0, 2.0, 0));

  // Lock body2's floating joint to an un-normalized initial value.
  joint2.SetQuaternion(&*context, Eigen::Quaternion<double>(0, 3.0, 0, 0));
  joint2.Lock(&*context);

  // Set limits on joint3, but do not lock it.
  dynamic_cast<RevoluteJoint<double>&>(plant->get_mutable_joint(joint3.index()))
      .set_position_limits(Vector1d{-0.5}, Vector1d{0.5});

  // Lock body4's revolute joint beyond its limit.
  dynamic_cast<RevoluteJoint<double>&>(plant->get_mutable_joint(joint4.index()))
      .set_position_limits(Vector1d{-1}, Vector1d{1});
  joint4.set_angle(&*context, 1.1);
  joint4.Lock(&*context);

  solvers::MathematicalProgram prog;
  auto q = prog.NewContinuousVariables(plant->num_positions());
  AddMultibodyPlantConstraints(plant, q, &prog, context.get());

  // The initial guess is set for the two quaternion floating joints, from the
  // normalized quaternions in the context.
  EXPECT_TRUE(CompareMatrices(
      prog.GetInitialGuess(q.segment(joint1.position_start(), 4)),
      Eigen::Vector4d(0, 0, 1, 0)));
  const Eigen::Vector4d joint2_position(0, 1, 0, 0);
  EXPECT_TRUE(CompareMatrices(
      prog.GetInitialGuess(q.segment(joint2.position_start(), 4)),
      joint2_position));

  // We only expect one bounding box constraint, which is the joint limits.
  ASSERT_EQ(prog.bounding_box_constraints().size(), 1);
  const solvers::Binding<solvers::BoundingBoxConstraint>& limits =
      prog.bounding_box_constraints().front();

  // joint 1 is unlocked, we expect a unit quaternion constraint and limits of
  // [-1, 1].
  ASSERT_EQ(prog.generic_constraints().size(), 1);
  const solvers::Binding<solvers::Constraint>& unit_quat =
      prog.generic_constraints().front();
  ASSERT_EQ(unit_quat.variables().size(), 4);
  const int j1_start = joint1.position_start();
  EXPECT_EQ(symbolic::Variables(unit_quat.variables()),
            symbolic::Variables(q.segment(j1_start, 4)));
  EXPECT_TRUE(
      CompareMatrices(limits.evaluator()->lower_bound().segment<4>(j1_start),
                      Eigen::Vector4d(-1, -1, -1, -1)));
  EXPECT_TRUE(
      CompareMatrices(limits.evaluator()->upper_bound().segment<4>(j1_start),
                      Eigen::Vector4d(1, 1, 1, 1)));

  // joint2 is locked, so we expect a limits == joint2_position.
  const int j2_start = joint2.position_start();
  EXPECT_TRUE(CompareMatrices(
      limits.evaluator()->lower_bound().segment<4>(j2_start), joint2_position));
  EXPECT_TRUE(CompareMatrices(
      limits.evaluator()->upper_bound().segment<4>(j2_start), joint2_position));

  // joint3 is unlocked, so we expect the joint limits to be enforced.
  const int j3_start = joint3.position_start();
  EXPECT_EQ(limits.evaluator()->lower_bound()[j3_start], -0.5);
  EXPECT_EQ(limits.evaluator()->upper_bound()[j3_start], +0.5);

  // joint4 is locked. Locked revolute joints obey their initial position,
  // ignoring limits.
  const int j4_start = joint4.position_start();
  EXPECT_EQ(limits.evaluator()->lower_bound()[j4_start], 1.1);
  EXPECT_EQ(limits.evaluator()->upper_bound()[j4_start], 1.1);

  // If we don't pass in the context, then we will not get the locked joints,
  // and an unlocked quaternion's initial guess is the identity.
  solvers::MathematicalProgram prog2;
  auto q2 = prog2.NewContinuousVariables(plant->num_positions());
  AddMultibodyPlantConstraints(plant, q2, &prog2);
  EXPECT_EQ(prog2.linear_equality_constraints().size(), 0);
  EXPECT_TRUE(CompareMatrices(
      prog2.GetInitialGuess(q2.segment(joint1.position_start(), 4)),
      Eigen::Vector4d(1, 0, 0, 0)));  // Drake ordering, not Eigen's.

  // Returns the initial guess for `joint`, given its quaternion in the
  // context. If `joint` is locked, also checks that it is held there.
  auto initial_guess = [&](const QuaternionFloatingJoint<double>& joint,
                           const Eigen::Vector4d& wxyz) {
    joint.SetQuaternion(&*context, Eigen::Quaternion<double>(wxyz[0], wxyz[1],
                                                             wxyz[2], wxyz[3]));
    solvers::MathematicalProgram prog3;
    auto q3 = prog3.NewContinuousVariables(plant->num_positions());
    AddMultibodyPlantConstraints(plant, q3, &prog3, context.get());
    const int start = joint.position_start();
    const Eigen::Vector4d guess = prog3.GetInitialGuess(q3.segment<4>(start));
    if (joint.is_locked(*context)) {
      const auto& bounds = prog3.bounding_box_constraints().front().evaluator();
      EXPECT_TRUE(
          CompareMatrices(bounds->lower_bound().segment<4>(start), guess));
      EXPECT_TRUE(
          CompareMatrices(bounds->upper_bound().segment<4>(start), guess));
    }
    return guess;
  };
  // joint1 is unlocked and joint2 is locked; both are treated alike.
  for (const QuaternionFloatingJoint<double>* joint : {&joint1, &joint2}) {
    SCOPED_TRACE(joint->name());
    // Quaternions whose squared norm, or even norm, would overflow or
    // underflow still keep their orientation.
    EXPECT_TRUE(
        CompareMatrices(initial_guess(*joint, Eigen::Vector4d(0, 1e200, 0, 0)),
                        Eigen::Vector4d(0, 1, 0, 0)));
    EXPECT_TRUE(
        CompareMatrices(initial_guess(*joint, Eigen::Vector4d(0, 1e-200, 0, 0)),
                        Eigen::Vector4d(0, 1, 0, 0)));
    EXPECT_TRUE(
        CompareMatrices(initial_guess(*joint, Eigen::Vector4d::Constant(1e308)),
                        Eigen::Vector4d::Constant(0.5)));
    // A zero quaternion can't be normalized, so it is replaced by the identity.
    EXPECT_TRUE(CompareMatrices(initial_guess(*joint, Eigen::Vector4d::Zero()),
                                Eigen::Vector4d(1, 0, 0, 0)));
  }
}

// Tests the interaction between joint locking and constraints, in the unusual
// case where floating joints are parented onto the robot instead of the world.
GTEST_TEST(AdditionalTests, QuaternionsAndJointLimitsAndLocks2) {
  auto plant = std::make_shared<MultibodyPlant<double>>(0);

  // Create a plant with two bodies.
  const auto& world = plant->world_body();
  const auto M = SpatialInertia<double>::SolidCubeWithMass(1.0, 0.1);
  const auto& robot = plant->AddRigidBody("robot", M);
  const auto& object = plant->AddRigidBody("object", M);

  // Attach the robot to the world with a revolute joint (with limits).
  // Attach the object to the robot with a floating joint.
  Eigen::Vector3d X = Eigen::Vector3d::UnitX();
  const auto& world_robot =
      plant->AddJoint<RevoluteJoint>("world_robot", world, {}, robot, {}, X);
  dynamic_cast<RevoluteJoint<double>&>(
      plant->get_mutable_joint(world_robot.index()))
      .set_position_limits(Vector1d{-0.5}, Vector1d{0.5});
  const auto& robot_object = plant->AddJoint<QuaternionFloatingJoint>(
      "robot_object", robot, {}, object, {});
  plant->Finalize();
  ASSERT_EQ(plant->num_positions(), 1 + 7);

  // Helper function (lambda) that calls AddMultibodyPlantConstraints and
  // extracts the details of what got added to the MathematicalProgram.
  //
  // Note that for convenience the output is a local variable named "detail"
  // which is overwritten by this lambda.
  struct ProgramDetail {
    VectorXd initial_guess;
    VectorXd lower_bound;
    VectorXd upper_bound;
    bool has_unit_quat_constraint{};
  };
  ProgramDetail detail;
  auto inspect_constraints = [&plant, &detail](Context<double>* context) {
    detail = {};
    solvers::MathematicalProgram prog;
    auto q = prog.NewContinuousVariables(plant->num_positions());
    prog.SetInitialGuessForAllVariables(VectorXd::Zero(q.size()));
    AddMultibodyPlantConstraints(plant, q, &prog, context);
    detail.initial_guess = prog.GetInitialGuess(q);
    // We expect exactly one bounding box constraint, which is the joint limits.
    ASSERT_EQ(prog.bounding_box_constraints().size(), 1);
    const solvers::Binding<solvers::BoundingBoxConstraint>& bounding_box =
        prog.bounding_box_constraints().front();
    ASSERT_TRUE(CheckStructuralEquality(bounding_box.variables(), q));
    detail.lower_bound = bounding_box.evaluator()->lower_bound();
    detail.upper_bound = bounding_box.evaluator()->upper_bound();
    // We expect at most one generic constraint, which is the unit quaternion.
    if (!prog.generic_constraints().empty()) {
      ASSERT_EQ(prog.generic_constraints().size(), 1);
      const solvers::Binding<solvers::Constraint>& generic =
          prog.generic_constraints().front();
      ASSERT_NO_THROW(unused(
          dynamic_cast<const UnitQuaternionConstraint&>(*generic.evaluator())));
      ASSERT_TRUE(CheckStructuralEquality(
          generic.variables(),
          q.segment<4>(plant->GetJointByName("robot_object").position_start())
              .eval()));
      detail.has_unit_quat_constraint = true;
    }
  };

  // In all of the below, our positions vector has 8 positions in this order:
  // - 1 position: revolute joint
  // - 4 positions: floating joint quaternion
  // - 3 positions: floating joint translation
  using Vector8d = Eigen::Vector<double, 8>;

  // With no context, nothing is locked.
  const double inf = std::numeric_limits<double>::infinity();
  inspect_constraints(nullptr);
  EXPECT_EQ(detail.initial_guess, Vector8d(0, 1, 0, 0, 0, 0, 0, 0));
  EXPECT_EQ(detail.lower_bound,
            Vector8d(-0.5, -1, -1, -1, -1, -inf, -inf, -inf));
  EXPECT_EQ(detail.upper_bound,
            Vector8d(+0.5, +1, +1, +1, +1, +inf, +inf, +inf));
  EXPECT_TRUE(detail.has_unit_quat_constraint);

  // With a default a context, nothing is locked.
  auto context = plant->CreateDefaultContext();
  inspect_constraints(context.get());
  EXPECT_EQ(detail.initial_guess, Vector8d(0, 1, 0, 0, 0, 0, 0, 0));
  EXPECT_EQ(detail.lower_bound,
            Vector8d(-0.5, -1, -1, -1, -1, -inf, -inf, -inf));
  EXPECT_EQ(detail.upper_bound,
            Vector8d(+0.5, +1, +1, +1, +1, +inf, +inf, +inf));
  EXPECT_TRUE(detail.has_unit_quat_constraint);

  // Lock the revolute joint.
  context = plant->CreateDefaultContext();
  world_robot.set_angle(context.get(), 1.1);
  world_robot.Lock(context.get());
  inspect_constraints(context.get());
  EXPECT_EQ(detail.initial_guess, Vector8d(1.1, 1, 0, 0, 0, 0, 0, 0));
  EXPECT_EQ(detail.lower_bound,
            Vector8d(1.1, -1, -1, -1, -1, -inf, -inf, -inf));
  EXPECT_EQ(detail.upper_bound,
            Vector8d(1.1, +1, +1, +1, +1, +inf, +inf, +inf));
  EXPECT_TRUE(detail.has_unit_quat_constraint);

  // Lock the floating joint to an un-normalized initial value.
  context = plant->CreateDefaultContext();
  robot_object.SetQuaternion(context.get(),
                             Eigen::Quaternion<double>(0, 3.0, 0, 0));
  robot_object.SetTranslation(context.get(), Vector3d(0.5, 0.25, 0.125));
  robot_object.Lock(context.get());
  inspect_constraints(context.get());
  EXPECT_EQ(detail.initial_guess, Vector8d(0, 0, 1, 0, 0, 0.5, 0.25, 0.125));
  EXPECT_EQ(detail.lower_bound, Vector8d(-0.5, 0, 1, 0, 0, 0.5, 0.25, 0.125));
  EXPECT_EQ(detail.upper_bound, Vector8d(+0.5, 0, 1, 0, 0, 0.5, 0.25, 0.125));
  EXPECT_FALSE(detail.has_unit_quat_constraint);

  // Lock both joints.
  context = plant->CreateDefaultContext();
  world_robot.set_angle(context.get(), 1.1);
  world_robot.Lock(context.get());
  robot_object.SetQuaternion(context.get(),
                             Eigen::Quaternion<double>(0, 3.0, 0, 0));
  robot_object.SetTranslation(context.get(), Vector3d(0.5, 0.25, 0.125));
  robot_object.Lock(context.get());
  inspect_constraints(context.get());
  EXPECT_EQ(detail.initial_guess, Vector8d(1.1, 0, 1, 0, 0, 0.5, 0.25, 0.125));
  EXPECT_EQ(detail.lower_bound, Vector8d(1.1, 0, 1, 0, 0, 0.5, 0.25, 0.125));
  EXPECT_EQ(detail.upper_bound, Vector8d(1.1, 0, 1, 0, 0, 0.5, 0.25, 0.125));
  EXPECT_FALSE(detail.has_unit_quat_constraint);
}

}  // namespace
}  // namespace multibody
}  // namespace drake
