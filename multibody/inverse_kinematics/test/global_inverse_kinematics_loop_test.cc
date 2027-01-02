#include <gtest/gtest.h>

#include "drake/common/test_utilities/expect_throws_message.h"
#include "drake/math/roll_pitch_yaw.h"
#include "drake/math/rotation_matrix.h"
#include "drake/multibody/inverse_kinematics/global_inverse_kinematics.h"
#include "drake/multibody/tree/revolute_joint.h"
#include "drake/multibody/tree/rigid_body.h"
#include "drake/solvers/solution_result.h"

namespace drake {
namespace multibody {
namespace {

using Eigen::Vector3d;
using math::RigidTransformd;
using math::RollPitchYawd;
using math::RotationMatrixd;

void CheckFloatingBaseReconstruction(BaseBodyJointType joint_type) {
  MultibodyPlant<double> plant(0.1);
  const RigidBody<double>& body =
      plant.AddRigidBody("body", SpatialInertia<double>::MakeUnitary());
  plant.SetBaseBodyJointType(joint_type);
  plant.Finalize();
  ASSERT_TRUE(body.is_floating_base_body());
  const bool has_quaternion_dofs =
      joint_type == BaseBodyJointType::kQuaternionFloatingJoint;
  ASSERT_EQ(body.has_quaternion_dofs(), has_quaternion_dofs);

  const RotationMatrixd R_WB(RollPitchYawd(0.4, -0.3, 0.7));
  const Vector3d p_WB(1.25, -0.5, 0.75);

  GlobalInverseKinematics global_ik(plant);
  solvers::MathematicalProgramResult result;
  result.set_solution_result(solvers::SolutionResult::kSolutionFound);
  result.set_decision_variable_index(
      global_ik.prog().decision_variable_index());
  const auto& R_WB_vars = global_ik.body_rotation_matrix(body.index());
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      result.SetSolution(R_WB_vars(i, j), R_WB.matrix()(i, j));
    }
  }
  const auto& p_WB_vars = global_ik.body_position(body.index());
  for (int i = 0; i < 3; ++i) {
    result.SetSolution(p_WB_vars(i), p_WB(i));
  }

  const Eigen::VectorXd q =
      global_ik.ReconstructGeneralizedPositionSolution(result);
  Eigen::VectorXd q_expected(plant.num_positions());
  if (has_quaternion_dofs) {
    q_expected << R_WB.ToQuaternionAsVector4(), p_WB;
  } else {
    q_expected << RollPitchYawd(R_WB).vector(), p_WB;
  }
  EXPECT_NEAR((q - q_expected).norm(), 0.0, 1e-12);

  auto context = plant.CreateDefaultContext();
  plant.SetPositions(context.get(), q);
  const RigidTransformd X_WB = plant.CalcRelativeTransform(
      *context, plant.world_frame(), body.body_frame());
  EXPECT_NEAR((X_WB.translation() - p_WB).norm(), 0.0, 1e-12);
  EXPECT_NEAR((X_WB.rotation().matrix() - R_WB.matrix()).norm(), 0.0, 1e-12);
}

GTEST_TEST(GlobalInverseKinematicsTest, RejectsKinematicLoops) {
  MultibodyPlant<double> plant(0.0);
  const auto inertia = SpatialInertia<double>::MakeUnitary();
  const auto& ground = plant.AddRigidBody("ground", inertia);
  const auto& body_a = plant.AddRigidBody("a", inertia);
  const auto& body_b = plant.AddRigidBody("b", inertia);
  plant.WeldFrames(plant.world_frame(), ground.body_frame());

  // Three revolute joints form a triangle assembled at the default positions.
  plant.AddJoint<RevoluteJoint>("ground_a", ground,
                                RigidTransformd(Vector3d(-1, 0, 0)), body_a,
                                RigidTransformd(), Vector3d::UnitZ());
  plant.AddJoint<RevoluteJoint>("ground_b", ground,
                                RigidTransformd(Vector3d(1, 0, 0)), body_b,
                                RigidTransformd(), Vector3d::UnitZ());
  plant.AddJoint<RevoluteJoint>(
      "a_b", body_a, RigidTransformd(Vector3d(1, 1, 0)), body_b,
      RigidTransformd(Vector3d(-1, 1, 0)), Vector3d::UnitZ());
  plant.Finalize();
  ASSERT_EQ(plant.num_loop_constraints(), 1);

  DRAKE_EXPECT_THROWS_MESSAGE(
      GlobalInverseKinematics(plant),
      "GlobalInverseKinematics does not support kinematic loops\\.");
}

GTEST_TEST(GlobalInverseKinematicsTest, FloatingBaseQuaternionReconstruction) {
  CheckFloatingBaseReconstruction(BaseBodyJointType::kQuaternionFloatingJoint);
}

GTEST_TEST(GlobalInverseKinematicsTest, FloatingBaseRpyReconstruction) {
  CheckFloatingBaseReconstruction(BaseBodyJointType::kRpyFloatingJoint);
}

}  // namespace
}  // namespace multibody
}  // namespace drake
