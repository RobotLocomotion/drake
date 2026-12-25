// Tests joint dry friction in CENIC against analytic solutions.
#include <optional>
#include <vector>

#include <gtest/gtest.h>

#include "drake/multibody/cenic/cenic_integrator.h"
#include "drake/multibody/contact_solvers/icf/joint_friction_constraints_pool.h"
#include "drake/multibody/plant/multibody_plant.h"
#include "drake/multibody/tree/revolute_joint.h"
#include "drake/systems/analysis/simulator.h"

namespace drake {
namespace multibody {
namespace contact_solvers {
namespace icf {
namespace {

using systems::Simulator;

// A wheel on a vertical axle. Only the motor and joint friction exert torque
// about the axle.
class WheelTest : public ::testing::Test {
 protected:
  static constexpr double kInertia = 0.1;   // kg⋅m²
  static constexpr double kFriction = 0.5;  // N⋅m

  void SetUp() override {
    const auto& wheel = plant_.AddRigidBody(
        "wheel", SpatialInertia<double>(
                     1.0, Eigen::Vector3d::Zero(),
                     UnitInertia<double>::TriaxiallySymmetric(kInertia)));
    axle_ = &plant_.AddJoint<RevoluteJoint>("axle", plant_.world_body(),
                                            std::nullopt, wheel, std::nullopt,
                                            Eigen::Vector3d::UnitZ());
    plant_.get_mutable_joint(axle_->index())
        .set_default_dry_friction(kFriction);
    plant_.AddJointActuator("motor", *axle_);
    plant_.SetUseSampledOutputPorts(true);
    plant_.Finalize();
  }

  MultibodyPlant<double> plant_{0.0};
  const RevoluteJoint<double>* axle_{};
};

TEST_F(WheelTest, Stiction) {
  Simulator<double> simulator(plant_);
  auto& integrator = simulator.reset_integrator<CenicIntegrator<double>>();
  const double dt = 1e-3;
  integrator.set_maximum_step_size(dt);
  integrator.set_fixed_step_mode(true);
  auto& context = simulator.get_mutable_context();
  const double torque = 0.5 * kFriction;
  plant_.get_actuation_input_port().FixValue(&context, Vector1d(torque));
  simulator.AdvanceTo(dt);

  // From rest, the regularized friction impulse is -I⋅ω/σ in stiction.
  const double sigma = internal::JointFrictionConstraintsPool<double>::kSigma;
  const double free_rate = dt * torque / kInertia;
  EXPECT_NEAR(axle_->get_angular_rate(context), free_rate * sigma / (1 + sigma),
              1e-12);
  EXPECT_NEAR(plant_.get_net_actuation_output_port().Eval(context)[0], torque,
              1e-12);
}

TEST_F(WheelTest, SlidingToRestWithErrorControl) {
  Simulator<double> simulator(plant_);
  auto& integrator = simulator.reset_integrator<CenicIntegrator<double>>();
  integrator.set_maximum_step_size(0.1);
  integrator.set_fixed_step_mode(false);
  integrator.set_target_accuracy(1e-3);
  auto& context = simulator.get_mutable_context();
  const double initial_rate = 2.0;
  axle_->set_angular_rate(&context, initial_rate);

  // Dry friction gives constant deceleration until the wheel stops.
  const double stopping_time = kInertia * initial_rate / kFriction;
  simulator.AdvanceTo(0.5 * stopping_time);
  EXPECT_NEAR(axle_->get_angular_rate(context), 0.5 * initial_rate, 1e-8);
  const auto& reactions = plant_.get_reaction_forces_output_port()
                              .Eval<std::vector<SpatialForce<double>>>(context);
  EXPECT_NEAR(reactions[axle_->ordinal()].rotational().z(), -kFriction, 1e-10);

  simulator.AdvanceTo(2 * stopping_time);
  EXPECT_NEAR(axle_->get_angular_rate(context), 0.0, 1e-6);
}

}  // namespace
}  // namespace icf
}  // namespace contact_solvers
}  // namespace multibody
}  // namespace drake
