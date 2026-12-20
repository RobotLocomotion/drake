#include <algorithm>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include "drake/common/test_utilities/symbolic_test_util.h"
#include "drake/multibody/benchmarks/pendulum/make_pendulum_plant.h"
#include "drake/multibody/plant/multibody_plant.h"
#include "drake/multibody/tree/revolute_joint.h"
#include "drake/systems/framework/test_utilities/scalar_conversion.h"

using drake::multibody::benchmarks::pendulum::MakePendulumPlant;
using drake::multibody::benchmarks::pendulum::PendulumParameters;

namespace drake {
namespace multibody {
namespace {

GTEST_TEST(MultibodyPlantSymbolicTest, Pendulum) {
  // Make the double-valued system.
  PendulumParameters params;
  const double m = params.m();
  const double g = params.g();
  const double l = params.l();
  const double damping = params.damping();
  auto pendulum_double = MakePendulumPlant(params);
  ASSERT_TRUE(is_symbolic_convertible(*pendulum_double));

  // Make the symbolic system.
  auto dut = MultibodyPlant<double>::ToSymbolic(*pendulum_double);
  auto context = dut->CreateDefaultContext();

  // Set the input and state to variables.
  using T = symbolic::Expression;
  const symbolic::Variable tau("tau");
  const symbolic::Variable theta("theta");
  const symbolic::Variable thetadot("thetadot");
  dut->get_actuation_input_port().FixValue(context.get(), T(tau));
  dut->SetPositionsAndVelocities(context.get(), Vector2<T>(theta, thetadot));

  // Check the symbolic derivatives. We compare the expanded results because we
  // only care about their mathematical equivalence, not their operational form.
  // (The plant's order of operations may change as its implementation evolves,
  // which changes the operational form of the Expression.)
  const auto& derivatives = dut->EvalTimeDerivatives(*context);
  ASSERT_EQ(derivatives.size(), 2);
  EXPECT_PRED2(symbolic::test::ExprEqual, derivatives[0], thetadot);
  const T expected_thetaddot =
      (tau - m * g * l * sin(theta) - damping * thetadot) / (l * l);
  EXPECT_PRED2(symbolic::test::ExprEqual, derivatives[1].Expand(),
               expected_thetaddot.Expand());
}

// The desired state of a PD-controlled actuator may contain free variables.
// (Regression test for #25450, where the NaN check on the desired state threw.)
GTEST_TEST(MultibodyPlantSymbolicTest, PdControlWithSymbolicDesiredState) {
  using T = symbolic::Expression;
  const double Kp = 10.0;
  const double Kd = 1.0;
  const double e = 3.0;  // Effort limit.

  MultibodyPlant<T> plant(0.0);
  const RigidBody<T>& body = plant.AddRigidBody(
      "body", SpatialInertia<double>::SolidCubeWithMass(1.0, 0.1));
  const RevoluteJoint<T>& joint = plant.AddJoint<RevoluteJoint>(
      "joint", plant.world_body(), {}, body, {}, Vector3<double>::UnitZ());
  const JointActuatorIndex actuator_index =
      plant.AddJointActuator("actuator", joint, e).index();
  plant.get_mutable_joint_actuator(actuator_index)
      .set_controller_gains({.p = Kp, .d = Kd});
  plant.Finalize();
  auto context = plant.CreateDefaultContext();

  const symbolic::Variable q("q");
  const symbolic::Variable v("v");
  const symbolic::Variable qd("qd");
  const symbolic::Variable vd("vd");
  const symbolic::Variable u_ff("u_ff");
  plant.SetPositionsAndVelocities(context.get(), Vector2<T>(q, v));
  plant.get_actuation_input_port().FixValue(context.get(), T(u_ff));
  plant.get_desired_state_input_port(default_model_instance())
      .FixValue(context.get(), Vector2<T>(qd, vd));

  const VectorX<T>& u = plant.get_net_actuation_output_port().Eval(*context);
  ASSERT_EQ(u.size(), 1);
  EXPECT_EQ(u[0].GetVariables(), symbolic::Variables({q, v, qd, vd, u_ff}));

  // Compare against u = max(−e, min(e, −Kp⋅(q − qd) − Kd⋅(v − vd) + u_ff)),
  // once within the effort limit and once saturated at each end.
  for (const double qd_value : {0.1, 1.0, -1.0}) {
    const symbolic::Environment env{
        {q, 0.02}, {v, 0.3}, {qd, qd_value}, {vd, -0.4}, {u_ff, 0.5}};
    const double u_tilde = -Kp * (0.02 - qd_value) - Kd * (0.3 + 0.4) + 0.5;
    EXPECT_NEAR(u[0].Evaluate(env), std::max(-e, std::min(e, u_tilde)), 1e-14);
  }
}

}  // namespace
}  // namespace multibody
}  // namespace drake
