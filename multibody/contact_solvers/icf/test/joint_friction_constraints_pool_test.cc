#include "drake/multibody/contact_solvers/icf/joint_friction_constraints_pool.h"

#include <gtest/gtest.h>

#include "drake/common/test_utilities/limit_malloc.h"
#include "drake/multibody/contact_solvers/icf/icf_data.h"
#include "drake/multibody/contact_solvers/icf/icf_model.h"
#include "drake/multibody/contact_solvers/icf/test_utilities/icf_model_test_helpers.h"

namespace drake {
namespace multibody {
namespace contact_solvers {
namespace icf {
namespace internal {
namespace {

using Eigen::VectorXd;

// Start at the stiction boundary. Retrying with half the step halves the
// impulse bound and changes the regularization through the damping term.
GTEST_TEST(JointFrictionConstraintsPool, StictionAndSliding) {
  IcfModel<double> model;
  MakeUnconstrainedModel(&model, /* single_clique = */ true,
                         /* time_step = */ 0.125);
  auto& pool = model.joint_friction_constraints_pool();
  pool.Add(0, 0, 8.0);  // Initial impulse bound is exactly one.
  pool.Add(0, 1, 8.0);
  model.SetSparsityPattern();
  IcfData<double> data;
  model.ResizeData(&data);

  const double sigma = JointFrictionConstraintsPool<double>::kSigma;
  const double R = sigma / model.A(0)(0, 0);
  VectorXd v = VectorXd::Zero(model.num_velocities());
  v[0] = R;
  v[1] = -0.25 * R;
  model.CalcAllData(v, &data);
  const auto& friction = data.joint_friction_constraints_data();
  EXPECT_EQ(friction[0].gamma, -1.0);
  EXPECT_EQ(friction[0].G, 1.0 / R);

  const double dt = model.time_step() / 2;
  model.UpdateTimeStep(dt);
  {
    drake::test::LimitMalloc guard;
    model.CalcAllData(v, &data);
  }
  EXPECT_EQ(friction[0].gamma, -0.5);
  EXPECT_EQ(friction[0].G, 0.0);
  const double new_R = sigma / (model.M0()(1, 1) + dt * model.D0()(1));
  EXPECT_EQ(friction[1].gamma, -v[1] / new_R);
  EXPECT_EQ(friction[1].G, 1.0 / new_R);
}

// Lock the middle clique and the first DoF of the last clique. Check that
// friction on the remaining DoFs acts at the remapped velocity indices.
GTEST_TEST(JointFrictionConstraintsPool, Reduction) {
  IcfModel<double> model;
  MakeUnconstrainedModel(&model);
  auto& pool = model.joint_friction_constraints_pool();
  pool.Add(0, 1, 1.0);
  pool.Add(1, 0, 2.0);
  pool.Add(2, 0, 3.0);
  pool.Add(2, 2, 4.0);
  MakeModelReducible(&model, {6, 7, 8, 9, 10, 11, 12});
  IcfModel<double> reduced;
  ReducedMapping mapping;
  model.ReduceInto(&reduced, &mapping);
  reduced.SetSparsityPattern();
  EXPECT_EQ(reduced.num_joint_friction_constraints(), 2);

  IcfData<double> data;
  reduced.ResizeData(&data);
  reduced.CalcAllData(VectorXd::Ones(reduced.num_velocities()), &data);
  VectorXd expected = data.Av() - reduced.r();
  expected[1] += reduced.time_step();
  expected[7] += 4.0 * reduced.time_step();
  EXPECT_EQ(data.gradient(), expected);
}

}  // namespace
}  // namespace internal
}  // namespace icf
}  // namespace contact_solvers
}  // namespace multibody
}  // namespace drake
