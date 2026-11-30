#include "drake/multibody/inverse_kinematics/unit_quaternion_constraint.h"

#include <gtest/gtest.h>

#include "drake/common/test_utilities/eigen_matrix_compare.h"
#include "drake/common/test_utilities/symbolic_test_util.h"
#include "drake/math/autodiff_gradient.h"
#include "drake/multibody/inverse_kinematics/test/inverse_kinematics_test_utilities.h"
#include "drake/multibody/tree/quaternion_floating_joint.h"
#include "drake/multibody/tree/revolute_joint.h"
#include "drake/solvers/solve.h"

namespace drake {
namespace multibody {
GTEST_TEST(UnitQuaternionConstraintTest, Test) {
  UnitQuaternionConstraint dut{};
  EXPECT_EQ(dut.num_constraints(), 1);
  EXPECT_EQ(dut.num_vars(), 4);
  EXPECT_TRUE(CompareMatrices(dut.lower_bound(), Vector1d(1)));
  EXPECT_TRUE(CompareMatrices(dut.upper_bound(), Vector1d(1)));
  Eigen::VectorXd y_double;
  Eigen::Vector4d x_val(1, 2, 3, 4);
  dut.Eval(x_val, &y_double);
  EXPECT_TRUE(CompareMatrices(y_double, Vector1d(30)));

  Eigen::Matrix<double, 4, Eigen::Dynamic> x_grad(4, 2);
  x_grad << 1, 2, 3, 4, 5, 6, 7, 8;
  const AutoDiffVecXd x_autodiff = math::InitializeAutoDiff(x_val, x_grad);
  AutoDiffVecXd y_autodiff;
  dut.Eval(x_autodiff, &y_autodiff);
  EXPECT_TRUE(CompareMatrices(math::ExtractValue(y_autodiff), Vector1d(30)));
  EXPECT_TRUE(CompareMatrices(math::ExtractGradient(y_autodiff),
                              2 * x_val.transpose() * x_grad));

  const symbolic::Variable z0("z0");
  const symbolic::Variable z1("z1");
  const symbolic::Variable z2("z2");
  const symbolic::Variable z3("z3");
  Vector4<symbolic::Variable> z(z0, z1, z2, z3);
  VectorX<symbolic::Expression> y_symbolic;
  dut.Eval(z, &y_symbolic);
  EXPECT_PRED2(symbolic::test::ExprEqual, y_symbolic(0),
               z0 * z0 + z1 * z1 + z2 * z2 + z3 * z3);
}

TEST_F(TwoFreeBodiesConstraintTest, AddUnitQuaternionConstraintOnPlant) {
  solvers::MathematicalProgram prog;
  auto q = prog.NewContinuousVariables(plant_->num_positions());
  Eigen::Vector4d body1_guess{0, 0, 0, 1};
  // Set an initial guess for one body (to confirm that it is not overwritten).
  prog.SetInitialGuess(
      q.segment<4>(plant_->GetBodyByName("body1").floating_positions_start()),
      body1_guess);
  auto bindings = AddUnitQuaternionConstraintOnPlant(*plant_, q, &prog);
  EXPECT_EQ(bindings.size(), 4);
  EXPECT_EQ(prog.generic_constraints().size(), 2);
  EXPECT_EQ(prog.bounding_box_constraints().size(), 2);
  // Confirm that body 1's non-default initial guess was not overwritten.
  EXPECT_TRUE(CompareMatrices(
      prog.GetInitialGuess(q.segment<4>(
          plant_->GetBodyByName("body1").floating_positions_start())),
      body1_guess));
  // Confirm that body 2's default (singular) initial guess _was_ overwritten.
  EXPECT_TRUE(CompareMatrices(
      prog.GetInitialGuess(q.segment<4>(
          plant_->GetBodyByName("body2").floating_positions_start())),
      Eigen::Vector4d(1, 0, 0, 0)));
  Eigen::VectorXd q_val = Eigen::VectorXd::Zero(14);
  q_val.head<4>() << 0.5, -0.5, 0.5, -1.;
  q_val.segment<4>(7) << 1.0 / 3, 2.0 / 3, 2.0 / 3, 0.5;
  EXPECT_EQ(prog.generic_constraints()[0].variables().rows(), 4);
  EXPECT_EQ(prog.generic_constraints()[1].variables().rows(), 4);
  const auto result = solvers::Solve(prog, q_val);
  EXPECT_TRUE(result.is_success());
  EXPECT_NEAR(result.GetSolution(q.head<4>()).norm(), 1, 1E-5);
  EXPECT_NEAR(result.GetSolution(q.segment<4>(7)).norm(), 1, 1E-5);
}

GTEST_TEST(UnitQuaternionConstraintTest, UserAddedFloatingJoints) {
  MultibodyPlant<double> plant(0.0);
  const auto M = SpatialInertia<double>::SolidCubeWithMass(1.0, 0.1);
  const auto& body1 = plant.AddRigidBody("body1", M);
  const auto& body2 = plant.AddRigidBody("body2", M);
  const auto& body3 = plant.AddRigidBody("body3", M);
  const auto& world_body1 = plant.AddJoint<QuaternionFloatingJoint>(
      "world_body1", plant.world_body(), std::nullopt, body1, std::nullopt);
  const auto& body1_body3 =
      plant.AddJoint<RevoluteJoint>("body1_body3", body1, std::nullopt, body3,
                                    std::nullopt, Eigen::Vector3d::UnitZ());
  const auto& body3_body2 = plant.AddJoint<QuaternionFloatingJoint>(
      "body3_body2", body3, std::nullopt, body2, std::nullopt);
  plant.Finalize();
  EXPECT_FALSE(body1.is_floating_base_body());
  EXPECT_FALSE(body2.is_floating_base_body());

  solvers::MathematicalProgram prog;
  const auto q = prog.NewContinuousVariables(plant.num_positions());
  const auto bindings = AddUnitQuaternionConstraintOnPlant(plant, q, &prog);
  ASSERT_EQ(bindings.size(), 4);
  ASSERT_EQ(prog.generic_constraints().size(), 2);
  ASSERT_EQ(prog.bounding_box_constraints().size(), 2);
  for (const auto& binding : bindings) {
    EXPECT_FALSE(binding.ContainsVariable(q(body1_body3.position_start())));
  }
  const int starts[] = {world_body1.position_start(),
                        body3_body2.position_start()};
  for (int i = 0; i < 2; ++i) {
    const Vector4<symbolic::Variable> quat_vars = q.segment<4>(starts[i]);
    const auto& unit_constraint = prog.generic_constraints()[i];
    const auto& bounds = prog.bounding_box_constraints()[i];
    EXPECT_EQ(unit_constraint.variables(), quat_vars);
    EXPECT_EQ(bounds.variables(), quat_vars);
    EXPECT_EQ(bindings[2 * i].evaluator(), unit_constraint.evaluator());
    EXPECT_EQ(bindings[2 * i + 1].evaluator(), bounds.evaluator());
    EXPECT_TRUE(CompareMatrices(bounds.evaluator()->lower_bound(),
                                -Eigen::Vector4d::Ones()));
    EXPECT_TRUE(CompareMatrices(bounds.evaluator()->upper_bound(),
                                Eigen::Vector4d::Ones()));
    EXPECT_TRUE(CompareMatrices(prog.GetInitialGuess(quat_vars),
                                Eigen::Vector4d(1, 0, 0, 0)));
  }
}
}  // namespace multibody
}  // namespace drake
