#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "drake/common/eigen_types.h"
#include "drake/common/test_utilities/eigen_matrix_compare.h"
#include "drake/common/test_utilities/expect_throws_message.h"
#include "drake/multibody/tree/multibody_tree-inl.h"
#include "drake/multibody/tree/multibody_tree_system.h"
#include "drake/multibody/tree/prismatic_joint.h"
#include "drake/multibody/tree/weld_joint.h"

namespace drake {
namespace multibody {
namespace {

GTEST_TEST(ModelInstance, MissingName) {
  const std::string empty_name;
  DRAKE_EXPECT_THROWS_MESSAGE(
      internal::ModelInstance<double>(ModelInstanceIndex{1}, empty_name),
      ".*name.*empty.*");
}

GTEST_TEST(ModelInstance, ModelInstanceTest) {
  // Create a tree with enough bodies to make two models, one with a
  // welded base and one free.
  auto tree_pointer = std::make_unique<internal::MultibodyTree<double>>();
  internal::MultibodyTree<double>& tree = *tree_pointer;

  const ModelInstanceIndex instance1 = tree.AddModelInstance("instance1");

  const RigidBody<double>& body1 =
      tree.AddLink("Body1", instance1, SpatialInertia<double>::NaN());
  const RigidBody<double>& body2 =
      tree.AddLink("Body2", instance1, SpatialInertia<double>::NaN());
  const RigidBody<double>& body3 =
      tree.AddLink("Body3", instance1, SpatialInertia<double>::NaN());

  const auto& weld1 = tree.AddJoint<WeldJoint>(
      "weld1", tree.world_link(), math::RigidTransformd::Identity(), body1,
      math::RigidTransformd::Identity(), math::RigidTransformd::Identity());
  EXPECT_EQ(weld1.frame_on_parent().model_instance(), instance1);
  EXPECT_EQ(weld1.frame_on_child().model_instance(), instance1);
  // Test minimal `AddJoint` overload.
  const Joint<double>& body1_body2 =
      tree.AddJoint(std::make_unique<PrismaticJoint<double>>(
          "prism1", body1.body_frame(), body2.body_frame(),
          Eigen::Vector3d(0, 0, 1)));
  tree.AddJointActuator("act1", body1_body2);

  const Joint<double>& body2_body3 = tree.AddJoint<PrismaticJoint>(
      "prism2", body2, math::RigidTransformd::Identity(), body3,
      math::RigidTransformd::Identity(), Eigen::Vector3d(0, 0, 1));
  tree.AddJointActuator("act2", body2_body3);

  const ModelInstanceIndex instance2 = tree.AddModelInstance("instance2");

  const RigidBody<double>& body4 =
      tree.AddLink("Body4", instance2, SpatialInertia<double>::NaN());
  const RigidBody<double>& body5 =
      tree.AddLink("Body5", instance2, SpatialInertia<double>::NaN());

  const Joint<double>& body4_body5 = tree.AddJoint<PrismaticJoint>(
      "prism3", body4, math::RigidTransformd::Identity(), body5,
      math::RigidTransformd::Identity(), Eigen::Vector3d(0, 0, 1));
  tree.AddJointActuator("act3", body4_body5);

  tree.Finalize();

  EXPECT_EQ(tree.num_positions(instance1), 2);
  EXPECT_EQ(tree.num_velocities(instance1), 2);
  EXPECT_EQ(tree.num_actuated_dofs(instance1), 2);
  EXPECT_EQ(tree.num_positions(instance2), 8);
  EXPECT_EQ(tree.num_velocities(instance2), 7);
  EXPECT_EQ(tree.num_actuated_dofs(instance2), 1);

  Eigen::Vector3d act_vector(0, 0, 0);
  tree.SetActuationInArray(instance1, Eigen::Vector2d(1, 2), &act_vector);
  tree.SetActuationInArray(instance2, Vector1d(3), &act_vector);
  EXPECT_TRUE(CompareMatrices(tree.GetActuationFromArray(instance1, act_vector),
                              Eigen::Vector2d(1, 2)));
  EXPECT_TRUE(CompareMatrices(tree.GetActuationFromArray(instance2, act_vector),
                              Vector1d(3)));
  EXPECT_TRUE(CompareMatrices(act_vector, Eigen::Vector3d(1, 2, 3)));

  // N.B. These tests assume a specific ordering of the state. Each body in the
  // model has an associated mobility. Mobilities are numbered in the order
  // mobilizers are added. For this simple model MultibodyTree adds mobilizers
  // for each joint in the order joints were added. Free floating mobilizers are
  // added last at Finalize(). This implies that DOFs for the first tree are
  // first, followed by DOFs of the second tree, etc.

  Eigen::VectorXd pos_vector(10);
  pos_vector << 1, 2, 3, 4, 5, 6, 7, 8, 9, 10;

  // DOFs for instance1 correspond to those DOFs in the first tree.
  Eigen::VectorXd instance1_pos =
      tree.GetPositionsFromArray(instance1, pos_vector);
  EXPECT_TRUE(CompareMatrices(instance1_pos, Eigen::Vector2d(1, 2)));

  // Change the positions for this instance and check again.
  const Eigen::Vector2d new_pos(21, 23);
  tree.SetPositionsInArray(instance1, new_pos, &pos_vector);
  instance1_pos = tree.GetPositionsFromArray(instance1, pos_vector);
  EXPECT_TRUE(CompareMatrices(instance1_pos, new_pos));

  Eigen::VectorXd instance2_pos =
      tree.GetPositionsFromArray(instance2, pos_vector);

  Eigen::VectorXd instance2_pos_expected(8);
  instance2_pos_expected << 3, 4, 5, 6, 7, 8, 9, 10;
  EXPECT_TRUE(CompareMatrices(instance2_pos, instance2_pos_expected));

  Eigen::VectorXd vel_vector(9);
  vel_vector << 11, 12, 13, 14, 15, 16, 17, 18, 19;

  Eigen::VectorXd instance1_vel =
      tree.GetVelocitiesFromArray(instance1, vel_vector);
  EXPECT_TRUE(CompareMatrices(instance1_vel, Eigen::Vector2d(11, 12)));

  // Change the velocities for this instance and check again.
  const Eigen::Vector2d new_vel(29, 31);
  tree.SetVelocitiesInArray(instance1, new_vel, &vel_vector);
  instance1_vel = tree.GetVelocitiesFromArray(instance1, vel_vector);
  EXPECT_TRUE(CompareMatrices(instance1_vel, new_vel));

  Eigen::VectorXd instance2_vel =
      tree.GetVelocitiesFromArray(instance2, vel_vector);
  Eigen::VectorXd instance2_vel_expected(7);
  instance2_vel_expected << 13, 14, 15, 16, 17, 18, 19;
  EXPECT_TRUE(CompareMatrices(instance2_vel, instance2_vel_expected));

  // Create a MultibodyTreeSystem so that we can get a context.
  internal::MultibodyTreeSystem<double> mb_system(std::move(tree_pointer));
  std::unique_ptr<systems::Context<double>> context =
      mb_system.CreateDefaultContext();

  // Clear the entire multibody state vector so that we can check the effect
  // of setting one instance at a time.
  tree.GetMutablePositionsAndVelocities(context.get()).setZero();
  EXPECT_EQ(tree.get_positions_and_velocities(*context).norm(), 0);

  // Validate setting the position and velocity through the multibody state
  // vector for an instance.
  Eigen::VectorXd instance1_x(tree.num_positions(instance1) +
                              tree.num_velocities(instance1));
  instance1_x << instance1_pos, instance1_vel;
  tree.SetPositionsAndVelocities(instance1, instance1_x, context.get());
  EXPECT_EQ(tree.GetPositionsAndVelocities(*context, instance2).norm(), 0);
  const Eigen::VectorXd instance1_pos_from_array =
      tree.GetPositionsFromArray(instance1, pos_vector);
  const Eigen::VectorXd instance1_vel_from_array =
      tree.GetVelocitiesFromArray(instance1, vel_vector);
  EXPECT_TRUE(CompareMatrices(instance1_pos, instance1_pos_from_array));
  EXPECT_TRUE(CompareMatrices(instance1_vel, instance1_vel_from_array));

  // Test that scalar conversion produces properly shaped results.
  std::unique_ptr<internal::MultibodyTree<AutoDiffXd>> tree_ad =
      tree.CloneToScalar<AutoDiffXd>();

  EXPECT_EQ(tree_ad->num_positions(instance1), 2);
  EXPECT_EQ(tree_ad->num_velocities(instance1), 2);
  EXPECT_EQ(tree_ad->num_actuated_dofs(instance1), 2);
  EXPECT_EQ(tree_ad->num_positions(instance2), 8);
  EXPECT_EQ(tree_ad->num_velocities(instance2), 7);
  EXPECT_EQ(tree_ad->num_actuated_dofs(instance2), 1);
}

// A model instance's coordinates need not be contiguous in the full q and v.
// The index maps must account for that and agree with the order used by
// GetPositionsFromArray() and GetVelocitiesFromArray().
GTEST_TEST(ModelInstance, IndexMapsForNoncontiguousCoordinates) {
  internal::MultibodyTree<double> tree;
  const ModelInstanceIndex instance_a = tree.AddModelInstance("a");
  const ModelInstanceIndex instance_b = tree.AddModelInstance("b");

  // Two sliders jointed to World, in instances a then b, then a free body in
  // instance a. The sliders get the first coordinates and the free body
  // (whose floating joint is added at Finalize()) gets the rest, so b's slider
  // sits between a's coordinates.
  const Link<double>& a1 =
      tree.AddLink("a1", instance_a, SpatialInertia<double>::NaN());
  const Link<double>& b1 =
      tree.AddLink("b1", instance_b, SpatialInertia<double>::NaN());
  tree.AddLink("a2", instance_a, SpatialInertia<double>::NaN());
  tree.AddJoint<PrismaticJoint>("a1_slider", tree.world_link(), {}, a1, {},
                                Eigen::Vector3d(0, 0, 1));
  tree.AddJoint<PrismaticJoint>("b1_slider", tree.world_link(), {}, b1, {},
                                Eigen::Vector3d(0, 0, 1));
  tree.Finalize();

  // q = [a1_slider, b1_slider, a2 (7 positions)]
  // v = [a1_slider, b1_slider, a2 (6 velocities)]
  EXPECT_EQ(tree.MakePositionIndexMap(instance_a),
            std::vector<int>({0, -1, 1, 2, 3, 4, 5, 6, 7}));
  EXPECT_EQ(tree.MakePositionIndexMap(instance_b),
            std::vector<int>({-1, 0, -1, -1, -1, -1, -1, -1, -1}));
  EXPECT_EQ(tree.MakeVelocityIndexMap(instance_a),
            std::vector<int>({0, -1, 1, 2, 3, 4, 5, 6}));
  EXPECT_EQ(tree.MakeVelocityIndexMap(instance_b),
            std::vector<int>({-1, 0, -1, -1, -1, -1, -1, -1}));

  // Each map inverts the corresponding gather. Gathering the full vector's
  // own indices yields, for each instance coordinate, its index in the full
  // vector.
  const Eigen::VectorXd q_indices = Eigen::VectorXd::LinSpaced(
      tree.num_positions(), 0, tree.num_positions() - 1);
  const Eigen::VectorXd v_indices = Eigen::VectorXd::LinSpaced(
      tree.num_velocities(), 0, tree.num_velocities() - 1);
  for (ModelInstanceIndex instance : {instance_a, instance_b}) {
    const std::vector<int> q_map = tree.MakePositionIndexMap(instance);
    const Eigen::VectorXd q_instance =
        tree.GetPositionsFromArray(instance, q_indices);
    for (int k = 0; k < q_instance.size(); ++k) {
      EXPECT_EQ(q_map[static_cast<int>(q_instance[k])], k);
    }
    const std::vector<int> v_map = tree.MakeVelocityIndexMap(instance);
    const Eigen::VectorXd v_instance =
        tree.GetVelocitiesFromArray(instance, v_indices);
    for (int k = 0; k < v_instance.size(); ++k) {
      EXPECT_EQ(v_map[static_cast<int>(v_instance[k])], k);
    }
  }
}

GTEST_TEST(ModelInstance, ModelInstanceRenameTest) {
  auto tree_pointer = std::make_unique<internal::MultibodyTree<double>>();
  internal::MultibodyTree<double>& tree = *tree_pointer;

  DRAKE_EXPECT_THROWS_MESSAGE(
      tree.RenameModelInstance(ModelInstanceIndex(99), "invalid"),
      ".*no model instance id 99.*");

  const ModelInstanceIndex model0 = tree.AddModelInstance("before");
  EXPECT_EQ(tree.GetModelInstanceName(model0), "before");
  EXPECT_EQ(tree.GetModelInstanceByName("before"), model0);

  tree.RenameModelInstance(model0, "after");
  EXPECT_FALSE(tree.HasModelInstanceNamed("before"));
  EXPECT_EQ(tree.GetModelInstanceName(model0), "after");
  EXPECT_EQ(tree.GetModelInstanceByName("after"), model0);
  tree.RenameModelInstance(model0, "after");  // to same name is not an error.

  const ModelInstanceIndex model1 = tree.AddModelInstance("another");
  DRAKE_EXPECT_THROWS_MESSAGE(tree.RenameModelInstance(model1, "after"),
                              ".*names must be unique.*");

  tree.Finalize();

  DRAKE_EXPECT_THROWS_MESSAGE(tree.RenameModelInstance(model0, "too_late"),
                              ".*is finalized already.*");
}

}  // namespace
}  // namespace multibody
}  // namespace drake
