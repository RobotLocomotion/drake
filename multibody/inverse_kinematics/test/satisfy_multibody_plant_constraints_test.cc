#include "drake/multibody/inverse_kinematics/satisfy_multibody_plant_constraints.h"

#include <cmath>
#include <limits>
#include <memory>

#include <gtest/gtest.h>

#include "drake/common/test_utilities/eigen_matrix_compare.h"
#include "drake/common/test_utilities/expect_throws_message.h"
#include "drake/multibody/tree/prismatic_joint.h"
#include "drake/solvers/clarabel_solver.h"
#include "drake/solvers/ipopt_solver.h"
#include "drake/solvers/osqp_solver.h"
#include "drake/solvers/solver_base.h"

namespace drake {
namespace multibody {
namespace {

using Eigen::Vector2d;
using Eigen::Vector3d;
using Eigen::Vector4d;
using Eigen::VectorXd;
using solvers::MathematicalProgramResult;
using systems::Context;

const double kInf = std::numeric_limits<double>::infinity();

// Solvers meet their constraints only to within their own feasibility
// tolerances, which apply to each row of a constraint (SNOPT's is 1e-6 by
// default), so a distance can be off by a little more than that. The wrong
// answers these tests rule out are all off by more than 0.05.
constexpr double kTolerance = 1e-5;

// A discrete plant using SAP, which supports every kind of constraint.
std::unique_ptr<MultibodyPlant<double>> MakePlant() {
  auto plant = std::make_unique<MultibodyPlant<double>>(0.01);
  plant->set_discrete_contact_approximation(DiscreteContactApproximation::kSap);
  return plant;
}

/* A particle that slides in the x-z plane, on a prismatic joint x carrying a
carriage along the world's x axis and a prismatic joint z carrying the particle
along the carriage's z axis. A distance constraint holds the particle 1 m from
the world origin, so that it can be anywhere on the unit circle, and the place
on the circle nearest any other point (x, z) is (x, z)/|(x, z)|. */
class SlidingParticleTest : public ::testing::Test {
 protected:
  void SetUp() override {
    const SpatialInertia<double> M =
        SpatialInertia<double>::PointMass(1.0, Vector3d::Zero());
    const RigidBody<double>& carriage = plant_->AddRigidBody("carriage", M);
    const RigidBody<double>& particle = plant_->AddRigidBody("particle", M);
    x_ = &plant_->AddJoint<PrismaticJoint>("x", plant_->world_body(), {},
                                           carriage, {}, Vector3d::UnitX());
    z_ = &plant_->AddJoint<PrismaticJoint>("z", carriage, {}, particle, {},
                                           Vector3d::UnitZ());
    plant_->AddDistanceConstraint(plant_->world_body(), Vector3d::Zero(),
                                  particle, Vector3d::Zero(), 1.0);
  }

  void LimitX(double lower, double upper) {
    plant_->GetMutableJointByName<PrismaticJoint>("x").set_position_limits(
        Vector1d(lower), Vector1d(upper));
  }

  void Finalize() {
    plant_->Finalize();
    context_ = plant_->CreateDefaultContext();
  }

  // Sets the particle at (x, z).
  void SetPosition(const Vector2d& p) {
    x_->set_translation(context_.get(), p.x());
    z_->set_translation(context_.get(), p.y());
  }

  // Returns where the particle is, as (x, z).
  Vector2d GetPosition() const {
    return Vector2d(x_->get_translation(*context_),
                    z_->get_translation(*context_));
  }

  std::unique_ptr<MultibodyPlant<double>> plant_{MakePlant()};
  const PrismaticJoint<double>* x_{};
  const PrismaticJoint<double>* z_{};
  std::unique_ptr<Context<double>> context_;
};

TEST_F(SlidingParticleTest, FindsTheNearestConfiguration) {
  Finalize();
  SetPosition(Vector2d(3, 4));
  const MathematicalProgramResult result =
      SatisfyMultibodyPlantConstraints(*plant_, context_.get());
  ASSERT_TRUE(result.is_success());
  EXPECT_TRUE(CompareMatrices(GetPosition(), Vector2d(0.6, 0.8), kTolerance));
}

/* A joint that starts outside its limits counts as starting at the limit it
violates. Here x starts at -3, outside its limit x ≥ -0.5, so the particle
counts as starting at (-0.5, 1), and the expected answer is the place on the
circle nearest that: (-0.5, 1)/|(-0.5, 1)| = (-0.447, 0.894). Measured from the
start (-3, 1) itself instead, the nearest place on the circle within the limit
would be on the limit, at (-0.5, √0.75) = (-0.5, 0.866), which this test
rules out. */
TEST_F(SlidingParticleTest, MeasuresFromWithinJointLimits) {
  LimitX(-0.5, kInf);
  Finalize();
  SetPosition(Vector2d(-3, 1));
  const MathematicalProgramResult result =
      SatisfyMultibodyPlantConstraints(*plant_, context_.get());
  ASSERT_TRUE(result.is_success());
  EXPECT_TRUE(CompareMatrices(GetPosition(), Vector2d(-0.5, 1).normalized(),
                              kTolerance));
}

/* The constraints can't be satisfied with x confined to [2, 3]. The solver
fails, and the particle is left where it stopped, pressed against the limit
x ≥ 2 as near to the circle as that limit lets it get. */
TEST_F(SlidingParticleTest, LeavesTheSolversLastPositionsOnFailure) {
  LimitX(2, 3);
  Finalize();
  SetPosition(Vector2d(2.5, 0.5));
  const MathematicalProgramResult result =
      SatisfyMultibodyPlantConstraints(*plant_, context_.get());
  EXPECT_FALSE(result.is_success());
  EXPECT_TRUE(
      CompareMatrices(plant_->GetPositions(*context_), result.GetSolution()));
  EXPECT_TRUE(CompareMatrices(GetPosition(), Vector2d(2, 0), kTolerance));
}

/* A solver that tries some positions and then gives up without reporting any,
as NLopt does when it rejects its arguments. */
class GivesUpSolver final : public solvers::SolverBase {
 public:
  GivesUpSolver()
      : SolverBase(
            solvers::SolverId("gives_up"),
            [] {
              return true;
            },
            [] {
              return true;
            },
            [](const solvers::MathematicalProgram&) {
              return true;
            }) {}

  void DoSolve(const solvers::MathematicalProgram& prog, const VectorXd& x_init,
               const solvers::SolverOptions&,
               MathematicalProgramResult* result) const final {
    // Evaluating the plant's constraints sets the positions in its context.
    const VectorXd x_tried = x_init + VectorXd::Ones(x_init.size());
    for (const auto& binding : prog.GetAllConstraints()) {
      prog.EvalBinding(binding, x_tried);
    }
    result->set_solution_result(solvers::kSolverSpecificError);
  }
};

/* When the solver reports no positions, the starting positions are restored. */
TEST_F(SlidingParticleTest, RestoresTheStartIfTheSolverReportsNoPositions) {
  Finalize();
  SetPosition(Vector2d(3, 4));
  const GivesUpSolver gives_up;
  const MathematicalProgramResult result =
      SatisfyMultibodyPlantConstraints(*plant_, context_.get(), &gives_up);
  EXPECT_FALSE(result.is_success());
  EXPECT_TRUE(result.GetSolution().array().isNaN().all());
  EXPECT_EQ(GetPosition(), Vector2d(3, 4));
}

/* Two sliders, coupled to move together, but locked apart. Every constraint is
linear, so the program is convex. Solvers for convex programs report no
positions where they stopped (OSQP reports a large finite placeholder, Clarabel
a certificate of infeasibility), so the starting positions are restored. */
GTEST_TEST(SatisfyMultibodyPlantConstraintsTest,
           RestoresTheStartForAnInfeasibleConvexProgram) {
  auto plant = MakePlant();
  const SpatialInertia<double> M =
      SpatialInertia<double>::PointMass(1.0, Vector3d::Zero());
  const RigidBody<double>& body0 = plant->AddRigidBody("body0", M);
  const RigidBody<double>& body1 = plant->AddRigidBody("body1", M);
  const PrismaticJoint<double>& x0 = plant->AddJoint<PrismaticJoint>(
      "x0", plant->world_body(), {}, body0, {}, Vector3d::UnitX());
  const PrismaticJoint<double>& x1 = plant->AddJoint<PrismaticJoint>(
      "x1", plant->world_body(), {}, body1, {}, Vector3d::UnitX());
  plant->AddCouplerConstraint(x0, x1, 1.0);
  plant->Finalize();
  auto context = plant->CreateDefaultContext();
  x0.Lock(context.get());
  x1.Lock(context.get());

  const solvers::ClarabelSolver clarabel;
  const solvers::OsqpSolver osqp;
  for (const solvers::SolverInterface* solver :
       {static_cast<const solvers::SolverInterface*>(&clarabel),
        static_cast<const solvers::SolverInterface*>(&osqp)}) {
    if (!solver->available()) {
      continue;
    }
    x0.set_translation(context.get(), 2);
    x1.set_translation(context.get(), 3);
    const MathematicalProgramResult result =
        SatisfyMultibodyPlantConstraints(*plant, context.get(), solver);
    EXPECT_EQ(result.get_solver_id(), solver->solver_id());
    EXPECT_FALSE(result.is_success());
    EXPECT_EQ(plant->GetPositions(*context), Vector2d(2, 3));
  }
}

TEST_F(SlidingParticleTest, UsesTheGivenSolverAndOptions) {
  Finalize();
  const solvers::IpoptSolver ipopt;
  if (!ipopt.available()) {
    return;
  }
  SetPosition(Vector2d(3, 4));
  const MathematicalProgramResult result =
      SatisfyMultibodyPlantConstraints(*plant_, context_.get(), &ipopt);
  EXPECT_EQ(result.get_solver_id(), solvers::IpoptSolver::id());
  ASSERT_TRUE(result.is_success());
  EXPECT_TRUE(CompareMatrices(GetPosition(), Vector2d(0.6, 0.8), kTolerance));

  // With just one iteration allowed, IPOPT can't get there. The particle is
  // left where IPOPT stopped.
  SetPosition(Vector2d(3, 4));
  solvers::SolverOptions options;
  options.SetOption(solvers::IpoptSolver::id(), "max_iter", 1);
  const MathematicalProgramResult limited = SatisfyMultibodyPlantConstraints(
      *plant_, context_.get(), &ipopt, &options);
  EXPECT_EQ(limited.get_solver_id(), solvers::IpoptSolver::id());
  EXPECT_FALSE(limited.is_success());
  EXPECT_TRUE(
      CompareMatrices(plant_->GetPositions(*context_), limited.GetSolution()));
}

TEST_F(SlidingParticleTest, RejectsABadContext) {
  Finalize();
  DRAKE_EXPECT_THROWS_MESSAGE(
      SatisfyMultibodyPlantConstraints(*plant_, nullptr),
      ".*plant_context != nullptr.*");
  auto other_plant = MakePlant();
  other_plant->Finalize();
  auto other_context = other_plant->CreateDefaultContext();
  EXPECT_THROW(SatisfyMultibodyPlantConstraints(*plant_, other_context.get()),
               std::exception);
}

GTEST_TEST(SatisfyMultibodyPlantConstraintsTest, RequiresAFinalizedPlant) {
  auto plant = MakePlant();
  // The function's signature requires a context, and only a finalized plant
  // can create one, so we borrow a context from a second, finalized plant.
  auto finalized_plant = MakePlant();
  finalized_plant->Finalize();
  auto context = finalized_plant->CreateDefaultContext();
  DRAKE_EXPECT_THROWS_MESSAGE(
      SatisfyMultibodyPlantConstraints(*plant, context.get()),
      ".*is_finalized.*");
}

/* A free body with a ball constraint that puts a point Q, 1 m along the body's
x axis, at the world point (0, 0, 1). Starting from the identity pose, the body
can get Q there by rotating, by translating, or by some of each; the assembler
picks the mix that changes q the least. The quaternion's part of that change is
measured from the starting quaternion. If that quaternion weren't normalized
first, scaling it would scale the cost of rotating: a quaternion with norm
greater than 1 would make the body rotate less and translate more, and one with
norm less than 1 the reverse. */
GTEST_TEST(SatisfyMultibodyPlantConstraintsTest, NormalizesQuaternions) {
  auto plant = MakePlant();
  const RigidBody<double>& body = plant->AddRigidBody(
      "body", SpatialInertia<double>::SolidCubeWithMass(1.0, 0.1));
  plant->AddBallConstraint(plant->world_body(), Vector3d(0, 0, 1), body,
                           Vector3d(1, 0, 0));
  plant->Finalize();
  ASSERT_EQ(plant->num_positions(), 7);  // A quaternion, then a translation.
  auto context = plant->CreateDefaultContext();

  auto assemble_from = [&](const Vector4d& quaternion) -> VectorXd {
    VectorXd q(7);
    q << quaternion, Vector3d::Zero();
    plant->SetPositions(context.get(), q);
    const MathematicalProgramResult result =
        SatisfyMultibodyPlantConstraints(*plant, context.get());
    EXPECT_TRUE(result.is_success());
    return plant->GetPositions(*context);
  };
  const VectorXd q_unit = assemble_from(Vector4d(1, 0, 0, 0));
  EXPECT_NEAR(q_unit.head<4>().norm(), 1.0, kTolerance);
  // Q is where it belongs, and the body has rotated more than 60 degrees.
  const Vector3d p_WQ =
      plant->GetFreeBodyPose(*context, body) * Vector3d(1, 0, 0);
  EXPECT_TRUE(CompareMatrices(p_WQ, Vector3d(0, 0, 1), kTolerance));
  EXPECT_GT(std::abs(q_unit[2]), 0.5);  // The y component; sin(θ/2) > 0.5.

  // A quaternion with norm 100, or a zero one (taken as the identity), gives
  // the same answer.
  EXPECT_TRUE(CompareMatrices(assemble_from(Vector4d(100, 0, 0, 0)), q_unit,
                              kTolerance));
  EXPECT_TRUE(
      CompareMatrices(assemble_from(Vector4d::Zero()), q_unit, kTolerance));
}

}  // namespace
}  // namespace multibody
}  // namespace drake
