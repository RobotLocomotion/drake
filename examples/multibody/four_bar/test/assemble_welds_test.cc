#include "drake/examples/multibody/four_bar/assemble_welds.h"

#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <fmt/format.h>
#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <spdlog/sinks/ostream_sink.h>

#include "drake/common/test_utilities/eigen_matrix_compare.h"
#include "drake/common/test_utilities/expect_throws_message.h"
#include "drake/common/text_logging_spdlog.h"
#include "drake/math/rigid_transform.h"
#include "drake/multibody/parsing/parser.h"
#include "drake/multibody/plant/multibody_plant.h"
#include "drake/multibody/tree/quaternion_floating_joint.h"
#include "drake/multibody/tree/revolute_joint.h"
#include "drake/solvers/ipopt_solver.h"

namespace drake {
namespace examples {
namespace multibody {
namespace four_bar {
namespace {

using drake::multibody::BodyIndex;
using drake::multibody::default_model_instance;
using drake::multibody::Link;
using drake::multibody::MultibodyConstraintId;
using drake::multibody::MultibodyPlant;
using drake::multibody::Parser;
using drake::multibody::QuaternionFloatingJoint;
using drake::multibody::RevoluteJoint;
using drake::multibody::SpatialInertia;
using Eigen::Vector3d;
using Eigen::Vector4d;
using Eigen::VectorXd;
using math::RigidTransformd;
using solvers::MathematicalProgramResult;
using systems::Context;

constexpr double kDriverLimit = 0.3;  // radians

/* Assembles the unassembled four-bar linkage of four_bar_unassembled.sdf, with
two additions: the driver is limited to ±kDriverLimit, and a ball constraint
that can never be satisfied pins the driver's origin, which is on its axle, to
a point 10 m away. AssembleWelds() must ignore the ball. */
class AssembleWeldsTest : public ::testing::Test {
 protected:
  void SetUp() override {
    Parser(&plant_).AddModelsFromUrl(
        "package://drake/examples/multibody/four_bar/four_bar_unassembled.sdf");
    plant_.GetMutableJointByName<RevoluteJoint>("world_driver")
        .set_position_limits(Vector1d(-kDriverLimit), Vector1d(kDriverLimit));
    ball_id_ = plant_.AddBallConstraint(plant_.world_body(), Vector3d(10, 0, 0),
                                        plant_.GetBodyByName("driver"),
                                        Vector3d::Zero());
    plant_.Finalize();
    ASSERT_EQ(plant_.num_loop_constraints(), 1);
    ASSERT_EQ(plant_.num_ball_constraints(), 1);
    context_ = plant_.CreateDefaultContext();
  }

  const RevoluteJoint<double>& joint(const char* name) const {
    return plant_.GetJointByName<RevoluteJoint>(name);
  }

  /* Returns true if the shadow link that closes the loop coincides with the
  coupler it was split from. */
  bool LoopIsClosed() const {
    const Link<double>& shadow =
        plant_.get_body(BodyIndex(plant_.num_user_bodies()));
    EXPECT_TRUE(shadow.is_ephemeral());
    const RigidTransformd X_CS = plant_.CalcRelativeTransform(
        *context_, shadow.primary_link().body_frame(), shadow.body_frame());
    return X_CS.IsNearlyEqualTo(RigidTransformd::Identity(), 1e-5);
  }

  MultibodyPlant<double> plant_{1.0e-3};
  MultibodyConstraintId ball_id_;
  std::unique_ptr<Context<double>> context_;
};

/* The ball constraint is ignored with a warning while it is active, and
silently once it isn't. */
TEST_F(AssembleWeldsTest, WarnsAboutIgnoredConstraints) {
  spdlog::sinks::dist_sink_mt* const dist_sink = logging::get_dist_sink();
  const std::vector<spdlog::sink_ptr> original_sinks = dist_sink->sinks();
  std::ostringstream log;
  dist_sink->set_sinks({std::make_shared<spdlog::sinks::ostream_sink_st>(
      log, true /* flush */)});

  AssembleWelds(plant_, context_.get());
  const std::string warned = log.str();
  log.str("");
  plant_.SetConstraintActiveStatus(context_.get(), ball_id_, false);
  AssembleWelds(plant_, context_.get());
  const std::string not_warned = log.str();
  dist_sink->set_sinks(original_sinks);

  EXPECT_THAT(warned, testing::HasSubstr("ignored 1 active constraint"));
  EXPECT_EQ(not_warned, "");
}

/* The solver is always IPOPT, even in a build that has SNOPT too, so that every
build finds the same assembly. */
TEST_F(AssembleWeldsTest, AlwaysSolvesWithIpopt) {
  const MathematicalProgramResult result =
      AssembleWelds(plant_, context_.get());
  ASSERT_TRUE(result.is_success());
  EXPECT_EQ(result.get_solver_id(), solvers::IpoptSolver::id());
}

/* A locked joint stays where it is when that is within its limits, and is
moved to the limit it violates when it isn't. */
TEST_F(AssembleWeldsTest, HoldsLockedJointWithinItsLimits) {
  ASSERT_FALSE(LoopIsClosed());
  const VectorXd q_unassembled = plant_.GetPositions(*context_);
  struct Case {
    double locked_at;
    double held_at;
  };
  for (const Case& c :
       {Case{0.2, 0.2}, Case{0.5, kDriverLimit}, Case{-0.5, -kDriverLimit}}) {
    SCOPED_TRACE(fmt::format("Driver locked at {}", c.locked_at));
    plant_.SetPositions(context_.get(), q_unassembled);
    joint("world_driver").set_angle(context_.get(), c.locked_at);
    joint("world_driver").Lock(context_.get());

    const MathematicalProgramResult result =
        AssembleWelds(plant_, context_.get());
    ASSERT_TRUE(result.is_success());
    EXPECT_TRUE(LoopIsClosed());
    EXPECT_NEAR(joint("world_driver").get_angle(*context_), c.held_at, 1e-12);
  }
}

/* A joint that is free to move but starts outside its limits is first moved to
the limit it violates, and the nearest assembled configuration is found from
there. So it doesn't matter how far out of range it starts. */
TEST_F(AssembleWeldsTest, StartsFreeJointsWithinTheirLimits) {
  const VectorXd q_unassembled = plant_.GetPositions(*context_);
  auto assemble_from = [&](double driver_angle) -> VectorXd {
    plant_.SetPositions(context_.get(), q_unassembled);
    joint("world_driver").set_angle(context_.get(), driver_angle);
    const MathematicalProgramResult result =
        AssembleWelds(plant_, context_.get());
    EXPECT_TRUE(result.is_success());
    EXPECT_TRUE(LoopIsClosed());
    return plant_.GetPositions(*context_);
  };
  for (double limit : {kDriverLimit, -kDriverLimit}) {
    SCOPED_TRACE(fmt::format("Driver limit {}", limit));
    EXPECT_TRUE(
        CompareMatrices(assemble_from(2 * limit), assemble_from(limit), 1e-8));
  }
}

/* With the loop's weld inactive there is nothing to satisfy, so the nearest
configuration is the starting one. */
TEST_F(AssembleWeldsTest, IgnoresInactiveWelds) {
  for (MultibodyConstraintId id : plant_.GetConstraintIds()) {
    plant_.SetConstraintActiveStatus(context_.get(), id, false);
  }
  const VectorXd q_unassembled = plant_.GetPositions(*context_);
  const MathematicalProgramResult result =
      AssembleWelds(plant_, context_.get());
  ASSERT_TRUE(result.is_success());
  EXPECT_TRUE(
      CompareMatrices(plant_.GetPositions(*context_), q_unassembled, 1e-12));
}

/* With the driver, the rocker, and the coupler all locked, only the shadow can
move, and it cannot reach the coupler. The solve fails and the positions are
left as they were. */
TEST_F(AssembleWeldsTest, LeavesPositionsAloneOnFailure) {
  joint("world_driver").Lock(context_.get());
  joint("world_rocker").Lock(context_.get());
  joint("driver_coupler").Lock(context_.get());
  const VectorXd q_unassembled = plant_.GetPositions(*context_);
  const MathematicalProgramResult result =
      AssembleWelds(plant_, context_.get());
  EXPECT_FALSE(result.is_success());
  EXPECT_EQ(plant_.GetPositions(*context_), q_unassembled);
}

TEST_F(AssembleWeldsTest, RejectsNonpositiveTolerance) {
  for (double tolerance :
       {0.0, -1.0e-6, std::numeric_limits<double>::quiet_NaN()}) {
    DRAKE_EXPECT_THROWS_MESSAGE(
        AssembleWelds(plant_, context_.get(), tolerance), ".*tolerance > 0.*");
  }
}

/* A quaternion needn't start out unit length; it is normalized first, and
then held there if its body is locked. That is so for a body given its own
QuaternionFloatingJoint, and for one given no joint at all, which Finalize()
mobilizes with a floating joint of its own. */
GTEST_TEST(AssembleWeldsQuaternionTest, NormalizesQuaternions) {
  MultibodyPlant<double> plant(1.0e-3);
  Parser(&plant).AddModelsFromUrl(
      "package://drake/examples/multibody/four_bar/four_bar_unassembled.sdf");
  const auto M = SpatialInertia<double>::SolidCubeWithMass(1.0, 0.1);
  const Link<double>& jointed =
      plant.AddRigidBody("jointed", default_model_instance(), M);
  const QuaternionFloatingJoint<double>& joint =
      plant.AddJoint<QuaternionFloatingJoint>("world_jointed",
                                              plant.world_body(), std::nullopt,
                                              jointed, std::nullopt);
  const Link<double>& jointless =
      plant.AddRigidBody("jointless", default_model_instance(), M);
  plant.Finalize();
  const int jointed_start = joint.position_start();
  const int jointless_start = jointless.floating_positions_start();

  for (bool locked : {false, true}) {
    SCOPED_TRACE(locked ? "Locked" : "Free");
    std::unique_ptr<Context<double>> context = plant.CreateDefaultContext();
    VectorXd q = plant.GetPositions(*context);
    q.segment<4>(jointed_start) = Vector4d(0, 3, 0, 0);
    q.segment<4>(jointless_start) = Vector4d(0, 0, 3, 0);
    plant.SetPositions(context.get(), q);
    if (locked) {
      joint.Lock(context.get());
      jointless.Lock(context.get());
    }
    const MathematicalProgramResult result =
        AssembleWelds(plant, context.get());
    ASSERT_TRUE(result.is_success());
    q = plant.GetPositions(*context);
    EXPECT_TRUE(CompareMatrices(q.segment<4>(jointed_start),
                                Vector4d(0, 1, 0, 0), 1e-6));
    EXPECT_TRUE(CompareMatrices(q.segment<4>(jointless_start),
                                Vector4d(0, 0, 1, 0), 1e-6));
  }
}

}  // namespace
}  // namespace four_bar
}  // namespace multibody
}  // namespace examples
}  // namespace drake
