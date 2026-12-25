#include "drake/multibody/contact_solvers/icf/icf_builder.h"

#include <algorithm>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <fmt/format.h>
#include <gtest/gtest.h>

#include "drake/common/test_utilities/eigen_matrix_compare.h"
#include "drake/common/test_utilities/expect_throws_message.h"
#include "drake/common/value.h"
#include "drake/geometry/proximity_properties.h"
#include "drake/geometry/shape_specification.h"
#include "drake/math/roll_pitch_yaw.h"
#include "drake/multibody/parsing/parser.h"
#include "drake/multibody/plant/multibody_plant.h"
#include "drake/multibody/plant/multibody_plant_config_functions.h"
#include "drake/multibody/tree/revolute_joint.h"
#include "drake/systems/framework/bus_value.h"
#include "drake/systems/framework/diagram_builder.h"

namespace drake {
namespace multibody {
namespace contact_solvers {
namespace icf {
namespace internal {
namespace {

using drake::math::RigidTransformd;
using Eigen::Vector2d;
using Eigen::Vector3d;

constexpr double kInf = std::numeric_limits<double>::infinity();

constexpr char kRobotXml[] = R"""(
  <?xml version="1.0"?>
  <mujoco model="robot">
    <worldbody>
      <body>
        <inertial mass="0.1" diaginertia="0.1 0.1 0.1"/>
        <joint name="joint1" type="hinge" axis="0 1 0" pos="0 0 0.1"/>
        <body>
          <inertial mass="0.1" diaginertia="0.1 0.1 0.1"/>
          <joint name="joint2" type="hinge" axis="0 1 0" pos="0 0 -0.1" range="-45.0 45.0"/>
        </body>
      </body>
    </worldbody>
  </mujoco>
  )""";

class IcfBuilderSurfaceVelocityTest
    : public testing::TestWithParam<ContactModel> {};

/* Verifies that IcfBuilder supplies each point or hydroelastic contact pair
with the combined surface-velocity bias from both bodies. The bodies and their
surface-velocity axes are rotated relative to world so that this also checks
the frame transformations and normal sign conventions. */
TEST_P(IcfBuilderSurfaceVelocityTest, BuildsSurfaceVelocityBias) {
  constexpr double kHalfSize = 0.1;
  constexpr double kPenetration = 1e-3;
  constexpr double kStiffness = 1e5;
  constexpr double kHydroModulus = 1e6;
  constexpr double kSpeed = 1.0;

  systems::DiagramBuilder<double> diagram_builder;
  auto [plant, scene_graph] =
      AddMultibodyPlantSceneGraph(&diagram_builder, 0.0);
  plant.set_contact_model(GetParam());

  geometry::ProximityProperties material;
  geometry::AddContactMaterial(0.0, kStiffness,
                               CoulombFriction<double>(1.0, 1.0), &material);
  geometry::ProximityProperties rigid(material);
  geometry::AddRigidHydroelasticProperties(&rigid);
  geometry::ProximityProperties compliant(material);
  geometry::AddCompliantHydroelasticProperties(kHalfSize, kHydroModulus,
                                               &compliant);

  const math::RollPitchYawd Rz_90(0.0, 0.0, M_PI_2);

  const RigidBody<double>& ground =
      plant.AddRigidBody("ground", SpatialInertia<double>::MakeUnitary());
  plant.WeldFrames(plant.world_frame(), ground.body_frame(),
                   RigidTransformd(Rz_90, Vector3d::Zero()));
  // Making the ground rigid guarantees the contact normal will always be Wz.
  plant.RegisterCollisionGeometry(ground, RigidTransformd(Vector3d(0, 0, -0.5)),
                                  geometry::Box(10.0, 10.0, 1.0), "ground",
                                  rigid);
  plant.SetSurfaceVelocityAxis(ground, Vector3d(1, 0, 0));

  const RigidBody<double>& box = plant.AddRigidBody(
      "box", SpatialInertia<double>::SolidBoxWithMass(
                 1.0, 2 * kHalfSize, 2 * kHalfSize, 2 * kHalfSize));
  plant.RegisterCollisionGeometry(
      box, RigidTransformd::Identity(),
      geometry::Box(2 * kHalfSize, 2 * kHalfSize, 2 * kHalfSize), "box",
      compliant);
  plant.SetSurfaceVelocityAxis(box, Vector3d(0, -1, 0));

  plant.Finalize();
  auto diagram = diagram_builder.Build();
  auto diagram_context = diagram->CreateDefaultContext();
  auto& plant_context =
      plant.GetMyMutableContextFromRoot(diagram_context.get());
  plant.SetFloatingBaseBodyPoseInWorldFrame(
      &plant_context, box,
      RigidTransformd(Rz_90, Vector3d(0, 0, kHalfSize - kPenetration)));

  systems::BusValue bus;
  bus.Set(ground.scoped_name().to_string(), Value<double>(kSpeed));
  bus.Set(box.scoped_name().to_string(), Value<double>(kSpeed));
  plant.get_surface_speeds_input_port().FixValue(&plant_context, bus);

  IcfBuilder<double> builder(&plant);
  IcfModel<double> model;
  builder.UpdateModel(plant_context, 0.01, nullptr, nullptr, &model);

  const PatchConstraintsPool<double>& pool = model.patch_constraints_pool();
  ASSERT_EQ(pool.num_patches(), 1);
  if (GetParam() == ContactModel::kPoint) {
    ASSERT_EQ(pool.total_num_pairs(), 1);
  } else {
    ASSERT_GT(pool.total_num_pairs(), 1);
  }

  // The box surface moves in +Wy and the ground surface moves in +Wx, so the
  // physical velocity of the box surface relative to the ground surface is
  // v_b_W = v_box_ss_W - v_ground_ss_W = (-1, 1, 0).
  const Vector3d expected_v_b_W(-kSpeed, kSpeed, 0.0);
  for (int pair = 0; pair < pool.total_num_pairs(); ++pair) {
    SCOPED_TRACE(fmt::format("pair {}", pair));
    EXPECT_TRUE(CompareMatrices(pool.v_b_W()[pair], expected_v_b_W, 1e-13));
  }
}

INSTANTIATE_TEST_SUITE_P(
    PointAndHydroelastic, IcfBuilderSurfaceVelocityTest,
    testing::Values(ContactModel::kPoint, ContactModel::kHydroelastic),
    [](const testing::TestParamInfo<ContactModel>& stuff) {
      return multibody::internal::GetStringFromContactModel(stuff.param);
    });

GTEST_TEST(IcfBuilder, Limits) {
  systems::DiagramBuilder<double> diagram_builder;
  multibody::MultibodyPlantConfig plant_config{.time_step = 0.0};

  MultibodyPlant<double>& plant =
      multibody::AddMultibodyPlant(plant_config, &diagram_builder);

  Parser(&plant, "Pendulum1").AddModelsFromString(kRobotXml, "xml");
  Parser(&plant, "Pendulum2").AddModelsFromString(kRobotXml, "xml");
  plant.Finalize();
  EXPECT_EQ(plant.num_model_instances(), 4);  // Default, world, pendulums 1&2.
  EXPECT_EQ(plant.num_velocities(), 4);

  auto diagram = diagram_builder.Build();
  auto diagram_context = diagram->CreateDefaultContext();
  const auto& plant_context = plant.GetMyContextFromRoot(*diagram_context);

  const double time_step = 0.01;
  IcfBuilder<double> builder(&plant);
  IcfModel<double> model;
  builder.UpdateModel(plant_context, time_step, nullptr, nullptr, &model);
  EXPECT_EQ(model.num_cliques(), 2);
  EXPECT_EQ(model.num_velocities(), plant.num_velocities());
  EXPECT_EQ(model.num_limit_constraints(), 2);

  // Check the limit constraints produced.
  const auto& pool = model.limit_constraints_pool();
  for (int k = 0; k < model.num_limit_constraints(); ++k) {
    SCOPED_TRACE(fmt::format("index {}", k));
    EXPECT_EQ(pool.clique()[k], k);
    EXPECT_EQ(pool.constraint_size()[k], 2);
    ASSERT_EQ(ssize(pool.ql()[k]), 2);
    ASSERT_EQ(ssize(pool.qu()[k]), 2);
    ASSERT_EQ(ssize(pool.q0()[k]), 2);
    for (int dof = 0; dof < 2; ++dof) {
      SCOPED_TRACE(fmt::format("dof {}", dof));
      EXPECT_EQ(pool.q0()[k](dof), 0);
    }
    EXPECT_EQ(pool.ql()[k](0), -kInf);
    EXPECT_EQ(pool.qu()[k](0), kInf);
    EXPECT_EQ(pool.ql()[k](1), -M_PI / 4);
    EXPECT_EQ(pool.qu()[k](1), M_PI / 4);
  }
}

GTEST_TEST(IcfBuilder, Coupler) {
  systems::DiagramBuilder<double> diagram_builder;
  multibody::MultibodyPlantConfig plant_config{.time_step = 0.0};

  MultibodyPlant<double>& plant =
      multibody::AddMultibodyPlant(plant_config, &diagram_builder);

  Parser(&plant, "Pendulum1").AddModelsFromString(kRobotXml, "xml");
  Parser(&plant, "Pendulum2").AddModelsFromString(kRobotXml, "xml");
  plant.AddCouplerConstraint(plant.get_joint(JointIndex(0)),
                             plant.get_joint(JointIndex(1)), 0.8);
  plant.Finalize();

  auto diagram = diagram_builder.Build();
  auto diagram_context = diagram->CreateDefaultContext();
  const auto& plant_context = plant.GetMyContextFromRoot(*diagram_context);

  const double time_step = 0.01;
  IcfBuilder<double> builder(&plant);
  IcfModel<double> model;
  builder.UpdateModel(plant_context, time_step, nullptr, nullptr, &model);
  EXPECT_EQ(model.num_cliques(), 2);
  EXPECT_EQ(model.num_velocities(), plant.num_velocities());
  ASSERT_EQ(model.num_coupler_constraints(), 1);

  // Check the coupler constraint produced.
  const auto& pool = model.coupler_constraints_pool();
  EXPECT_EQ(pool.constraint_to_clique()[0], 0);
  EXPECT_EQ(pool.dofs()[0].first, 0);
  EXPECT_EQ(pool.dofs()[0].second, 1);
  EXPECT_EQ(pool.gear_ratio()[0], 0.8);
}

GTEST_TEST(IcfBuilder, WeldConstraint) {
  systems::DiagramBuilder<double> diagram_builder;
  multibody::MultibodyPlantConfig plant_config{.time_step = 0.0};

  MultibodyPlant<double>& plant =
      multibody::AddMultibodyPlant(plant_config, &diagram_builder);

  Parser(&plant, "Pendulum1").AddModelsFromString(kRobotXml, "xml");
  Parser(&plant, "Pendulum2").AddModelsFromString(kRobotXml, "xml");
  plant.AddWeldConstraint(plant.get_body(BodyIndex(1)), RigidTransformd(),
                          plant.get_body(BodyIndex(2)), RigidTransformd());
  plant.Finalize();

  auto diagram = diagram_builder.Build();
  auto diagram_context = diagram->CreateDefaultContext();
  const auto& plant_context = plant.GetMyContextFromRoot(*diagram_context);

  const double time_step = 0.01;
  IcfBuilder<double> builder(&plant);
  IcfModel<double> model;
  builder.UpdateModel(plant_context, time_step, nullptr, nullptr, &model);
  EXPECT_EQ(model.num_cliques(), 2);
  EXPECT_EQ(model.num_velocities(), plant.num_velocities());
  ASSERT_EQ(model.num_weld_constraints(), 1);

  // Check the weld constraint produced.
  const auto& pool = model.weld_constraints_pool();
  EXPECT_EQ(pool.num_constraints(), 1);
  EXPECT_EQ(pool.body_pairs()[0].first, 1);
  EXPECT_EQ(pool.body_pairs()[0].second, 2);
}

// To model a kinematic loop, Finalize() splits one of the loop's links into a
// primary link and a shadow link, welded together. When simulating, the
// primary and shadow share the mass properties evenly, and those are the
// properties ICF must use.
GTEST_TEST(IcfBuilder, LoopTopologyBodyMasses) {
  systems::DiagramBuilder<double> diagram_builder;
  multibody::MultibodyPlantConfig plant_config{.time_step = 0.0};
  MultibodyPlant<double>& plant =
      multibody::AddMultibodyPlant(plant_config, &diagram_builder);

  // A triangle of revolute joints: World to A, World to B, and A to B.
  const RigidBody<double>& body_A = plant.AddRigidBody(
      "A", SpatialInertia<double>::SolidCubeWithMass(2.0, 0.1));
  const RigidBody<double>& body_B = plant.AddRigidBody(
      "B", SpatialInertia<double>::SolidCubeWithMass(4.0, 0.1));
  const RigidTransformd X_offset(Vector3d(1.0, 0.0, 0.0));
  plant.AddJoint<RevoluteJoint>("world_A", plant.world_body(), {}, body_A, {},
                                Vector3d::UnitZ());
  plant.AddJoint<RevoluteJoint>("world_B", plant.world_body(), X_offset, body_B,
                                {}, Vector3d::UnitZ());
  plant.AddJoint<RevoluteJoint>("A_B", body_A, X_offset, body_B, {},
                                Vector3d::UnitZ());
  plant.Finalize();
  ASSERT_EQ(plant.num_loop_constraints(), 1);
  ASSERT_EQ(plant.num_bodies(), 4);  // World, A, B, and a shadow.
  const RigidBody<double>& shadow = plant.get_body(BodyIndex(3));
  ASSERT_TRUE(shadow.is_ephemeral());
  const RigidBody<double>& primary =
      plant.get_body(GetInternalTree(plant)
                         .graph()
                         .link_by_index(shadow.index())
                         .primary_link());
  const RigidBody<double>& unsplit = (&primary == &body_A) ? body_B : body_A;

  auto diagram = diagram_builder.Build();
  auto diagram_context = diagram->CreateDefaultContext();
  const auto& plant_context = plant.GetMyContextFromRoot(*diagram_context);
  IcfBuilder<double> builder(&plant);
  IcfModel<double> model;
  builder.UpdateModel(plant_context, 0.01, nullptr, nullptr, &model);
  EXPECT_EQ(model.num_weld_constraints(), 1);  // The loop's weld.

  const double split_mass = primary.get_mass(plant_context);
  EXPECT_EQ(model.body_mass(primary.index()), split_mass / 2);
  EXPECT_EQ(model.body_mass(shadow.index()), split_mass / 2);
  EXPECT_EQ(model.body_mass(unsplit.index()), unsplit.get_mass(plant_context));
}

// A single SpanningForest tree can hold several dynamically independent
// sub-mechanisms when they branch off bodies that are welded to the world: with
// weld joints modeled explicitly (the default), a body welded to World seeds a
// tree, and everything mobilized off it joins that same tree. Such branches are
// inertially decoupled (they share only anchored, zero-velocity ancestors), so
// ICF must split the tree into one clique per branch -- otherwise the whole
// mechanism collapses into a single clique/island. This mirrors the hero_demo
// scenario where two robots and several free bodies all mount on a table welded
// to the world.
GTEST_TEST(IcfBuilder, MultipleCliquesPerTree) {
  systems::DiagramBuilder<double> diagram_builder;
  multibody::MultibodyPlantConfig plant_config{.time_step = 0.0};

  MultibodyPlant<double>& plant =
      multibody::AddMultibodyPlant(plant_config, &diagram_builder);
  const auto M_B = SpatialInertia<double>::MakeUnitary();

  // A table welded to the world via an explicit weld joint (so it is anchored,
  // but not merged into the World mobod), with two independent pendulums
  // hanging off it. The result is a single tree with two decoupled branches.
  const RigidBody<double>& table = plant.AddRigidBody("table", M_B);
  const RigidBody<double>& p1 = plant.AddRigidBody("p1", M_B);
  const RigidBody<double>& p2 = plant.AddRigidBody("p2", M_B);
  plant.AddJoint<WeldJoint>("weld_table", plant.world_body(), RigidTransformd(),
                            table, RigidTransformd(), RigidTransformd());
  plant.AddJoint<RevoluteJoint>("j1", table, RigidTransformd(), p1,
                                RigidTransformd(), Vector3d::UnitY());
  plant.AddJoint<RevoluteJoint>("j2", table, RigidTransformd(), p2,
                                RigidTransformd(), Vector3d::UnitY());
  plant.Finalize();
  EXPECT_EQ(plant.num_velocities(), 2);

  auto diagram = diagram_builder.Build();
  auto diagram_context = diagram->CreateDefaultContext();
  const auto& plant_context = plant.GetMyContextFromRoot(*diagram_context);

  const double time_step = 0.01;
  IcfBuilder<double> builder(&plant);
  IcfModel<double> model;
  builder.UpdateModel(plant_context, time_step, nullptr, nullptr, &model);

  // The two pendulums are inertially decoupled, so they land in separate
  // cliques even though Drake models them as a single spanning tree.
  EXPECT_EQ(model.num_cliques(), 2);
  EXPECT_EQ(model.num_velocities(), plant.num_velocities());
  EXPECT_EQ(model.clique_size(0), 1);
  EXPECT_EQ(model.clique_size(1), 1);

  // The two cliques are uncoupled (no constraints), so the partition reports
  // two independent islands.
  EXPECT_EQ(model.partition().num_islands(),
            model.params().use_islands ? 2 : 1);

  // The anchored table maps to no clique; each pendulum body maps to its own.
  EXPECT_EQ(model.body_to_clique(plant.GetBodyByName("table").index()), -1);
  const int c1 = model.body_to_clique(plant.GetBodyByName("p1").index());
  const int c2 = model.body_to_clique(plant.GetBodyByName("p2").index());
  EXPECT_GE(c1, 0);
  EXPECT_GE(c2, 0);
  EXPECT_NE(c1, c2);
}

// A table welded to the world, with three decoupled branches of two dofs each
// hanging off it, so that one SpanningForest tree is split into three cliques:
//  - a: a double pendulum, a1 -> a2.
//  - b: a pendulum b1, welded to another *movable* body b2, with a pendulum b3
//    hanging off b2. The weld is a rigid coupling, so b1, b2, and b3 must all
//    land in one clique.
//  - c: a double pendulum, c1 -> c2.
// The joints are offset so that the Jacobians depend on the configuration.
class IcfBuilderSplitTreeTest : public testing::Test {
 protected:
  void SetUp() override {
    systems::DiagramBuilder<double> diagram_builder;
    multibody::MultibodyPlantConfig plant_config{.time_step = 0.0};
    MultibodyPlant<double>& plant =
        multibody::AddMultibodyPlant(plant_config, &diagram_builder);
    plant_ = &plant;
    const auto M_B = SpatialInertia<double>::MakeUnitary();
    const RigidTransformd X_PF(Vector3d(0.1, 0.0, -0.5));

    auto add_body = [&](const std::string& name) -> const RigidBody<double>& {
      return plant_->AddRigidBody(name, M_B);
    };
    auto add_pendulum = [&](const std::string& name,
                            const RigidBody<double>& parent,
                            const RigidBody<double>& child) {
      plant_->AddJoint<RevoluteJoint>(name, parent, X_PF, child,
                                      RigidTransformd(), Vector3d::UnitY());
    };

    const RigidBody<double>& table = add_body("table");
    plant_->AddJoint<WeldJoint>("weld_table", plant_->world_body(),
                                RigidTransformd(), table, RigidTransformd(),
                                RigidTransformd());
    const RigidBody<double>& a1 = add_body("a1");
    const RigidBody<double>& a2 = add_body("a2");
    add_pendulum("ja1", table, a1);
    add_pendulum("ja2", a1, a2);

    const RigidBody<double>& b1 = add_body("b1");
    const RigidBody<double>& b2 = add_body("b2");
    const RigidBody<double>& b3 = add_body("b3");
    add_pendulum("jb1", table, b1);
    plant_->AddJoint<WeldJoint>("weld_b", b1, RigidTransformd(), b2,
                                RigidTransformd(), RigidTransformd());
    add_pendulum("jb3", b2, b3);

    const RigidBody<double>& c1 = add_body("c1");
    const RigidBody<double>& c2 = add_body("c2");
    add_pendulum("jc1", table, c1);
    add_pendulum("jc2", c1, c2);
    plant_->Finalize();
    ASSERT_EQ(plant_->num_velocities(), 6);

    diagram_ = diagram_builder.Build();
    context_ = diagram_->CreateDefaultContext();
    plant_context_ = &plant_->GetMyMutableContextFromRoot(context_.get());
  }

  void UpdateModel(IcfModel<double>* model) {
    IcfBuilder<double> builder(plant_);
    builder.UpdateModel(*plant_context_, 0.01, nullptr, nullptr, model);
  }

  int clique_of(const IcfModel<double>& model, const std::string& body) const {
    return model.body_to_clique(plant_->GetBodyByName(body).index());
  }

  MultibodyPlant<double>* plant_{};
  std::unique_ptr<systems::Diagram<double>> diagram_;
  std::unique_ptr<systems::Context<double>> context_;
  systems::Context<double>* plant_context_{};
};

// Each movable body inherits the clique of its inboard body, including across
// a weld to another movable body, and each branch off the anchored table starts
// a clique of its own.
TEST_F(IcfBuilderSplitTreeTest, CliquesInheritInboardClique) {
  IcfModel<double> model;
  UpdateModel(&model);
  ASSERT_EQ(model.num_cliques(), 3);
  EXPECT_EQ(model.num_velocities(), 6);
  EXPECT_EQ(model.clique_starts(), (std::vector<int>{0, 2, 4, 6}));

  EXPECT_EQ(clique_of(model, "table"), -1);
  const int a = clique_of(model, "a1");
  const int b = clique_of(model, "b1");
  const int c = clique_of(model, "c1");
  EXPECT_EQ(clique_of(model, "a2"), a);
  EXPECT_EQ(clique_of(model, "b2"), b);
  EXPECT_EQ(clique_of(model, "b3"), b);
  EXPECT_EQ(clique_of(model, "c2"), c);
  EXPECT_NE(a, b);
  EXPECT_NE(a, c);
  EXPECT_NE(b, c);
  for (const int clique : {a, b, c}) {
    EXPECT_EQ(model.clique_size(clique), 2);
  }
  EXPECT_EQ(model.partition().num_islands(),
            model.params().use_islands ? 3 : 1);
}

// The Jacobian of a body in any clique (in particular, one that doesn't start
// at velocity 0) is the slice of the plant's full Jacobian for the clique's
// velocities. All of the other columns of the full Jacobian are zero, since the
// branches are decoupled.
TEST_F(IcfBuilderSplitTreeTest, JacobianIsCliqueSlice) {
  plant_->SetPositions(
      plant_context_,
      (Eigen::VectorXd(6) << 0.3, -0.5, 0.7, 1.1, -0.9, 0.2).finished());
  IcfModel<double> model;
  UpdateModel(&model);
  ASSERT_EQ(model.num_cliques(), 3);

  bool tested_nonzero_start = false;
  for (const std::string name : {"a1", "a2", "b1", "b2", "b3", "c1", "c2"}) {
    SCOPED_TRACE(name);
    const RigidBody<double>& body = plant_->GetBodyByName(name);
    const int clique = clique_of(model, name);
    ASSERT_GE(clique, 0);
    const int start = model.clique_starts()[clique];
    const int nv = model.clique_size(clique);

    Eigen::Matrix<double, 6, Eigen::Dynamic> J_full(6,
                                                    plant_->num_velocities());
    plant_->CalcJacobianSpatialVelocity(
        *plant_context_, JacobianWrtVariable::kV, body.body_frame(),
        Vector3d::Zero(), plant_->world_frame(), plant_->world_frame(),
        &J_full);

    const Eigen::MatrixXd J_model = model.J_WB(body.index());
    EXPECT_TRUE(CompareMatrices(J_model, J_full.middleCols(start, nv), 1e-14));
    EXPECT_GT(J_model.norm(), 0.0);
    EXPECT_NEAR(J_full.leftCols(start).norm(), 0.0, 1e-14);
    EXPECT_NEAR(J_full.rightCols(J_full.cols() - start - nv).norm(), 0.0,
                1e-14);
    tested_nonzero_start |= start > 0;
  }
  EXPECT_TRUE(tested_nonzero_start);
}

// A fused link shares its parent's Jacobian at the mobilized body origin,
// but its own origin has an additional translational velocity.
GTEST_TEST(IcfBuilder, FusedLinkJacobian) {
  MultibodyPlant<double> plant(0.0);
  plant.SetFuseWeldedLinks(true);
  const auto M = SpatialInertia<double>::MakeUnitary();
  // Put the fused pair in the second tree to exercise tree-local indexing.
  const auto& other = plant.AddRigidBody("other", M);
  plant.AddJoint<RevoluteJoint>("first", plant.world_body(), {}, other, {},
                                Vector3d::UnitX());
  const auto& arm = plant.AddRigidBody("arm", M);
  const auto& joint = plant.AddJoint<RevoluteJoint>(
      "second", plant.world_body(), {}, arm, {}, Vector3d::UnitZ());
  const auto& tip = plant.AddRigidBody("tip", M);
  plant.WeldFrames(arm.body_frame(), tip.body_frame(),
                   RigidTransformd(Vector3d::UnitX()));
  plant.Finalize();
  ASSERT_EQ(arm.mobod_index(), tip.mobod_index());

  auto context = plant.CreateDefaultContext();
  joint.set_angle(context.get(), 0.7);
  IcfBuilder<double> builder(&plant);
  IcfModel<double> model;
  builder.UpdateModel(*context, 0.01, nullptr, nullptr, &model);

  Matrix6X<double> J(6, plant.num_velocities());
  plant.CalcJacobianSpatialVelocity(
      *context, JacobianWrtVariable::kV, tip.body_frame(), Vector3d::Zero(),
      plant.world_frame(), plant.world_frame(), &J);
  EXPECT_TRUE(CompareMatrices(model.J_WB(tip.index()),
                              J.col(joint.velocity_start()), 1e-14));
}

// A joint locked inside a split tree is recorded by its clique-local index, not
// its global velocity index, and ReduceInto() slices the Jacobians accordingly.
TEST_F(IcfBuilderSplitTreeTest, LockedJointInSplitTree) {
  // jb3 is the second dof of clique b, and jc1 is the first dof of clique c.
  const Joint<double>& jb3 = plant_->GetJointByName("jb3");
  const Joint<double>& jc1 = plant_->GetJointByName("jc1");
  jb3.Lock(plant_context_);
  jc1.Lock(plant_context_);
  IcfModel<double> model;
  UpdateModel(&model);
  ASSERT_EQ(model.num_cliques(), 3);

  const int a = clique_of(model, "a1");
  const int b = clique_of(model, "b1");
  const int c = clique_of(model, "c1");
  // Locking is only interesting if the locked dofs' global indices differ from
  // their clique-local ones.
  ASSERT_GT(model.clique_starts()[b], 0);
  ASSERT_GT(model.clique_starts()[c], 0);
  EXPECT_EQ(jb3.velocity_start(), model.clique_starts()[b] + 1);
  EXPECT_EQ(jc1.velocity_start(), model.clique_starts()[c]);

  const auto& reduction = model.params().reduction;
  EXPECT_EQ(reduction.per_clique_unlocked_dofs[a], (std::vector<int>{0, 1}));
  EXPECT_EQ(reduction.per_clique_unlocked_dofs[b], (std::vector<int>{0}));
  EXPECT_EQ(reduction.per_clique_unlocked_dofs[c], (std::vector<int>{1}));
  std::vector<int> expected_unlocked;
  for (int v = 0; v < plant_->num_velocities(); ++v) {
    if (v != jb3.velocity_start() && v != jc1.velocity_start()) {
      expected_unlocked.push_back(v);
    }
  }
  EXPECT_EQ(reduction.unlocked_dofs, expected_unlocked);

  // The reduced model keeps the unlocked columns of each Jacobian.
  ASSERT_TRUE(model.is_reducible());
  IcfModel<double> reduced;
  ReducedMapping mapping;
  model.ReduceInto(&reduced, &mapping);
  EXPECT_EQ(reduced.num_velocities(), 4);
  EXPECT_EQ(reduced.num_cliques(), 3);
  const auto J_b3 = model.J_WB(plant_->GetBodyByName("b3").index());
  const auto J_c2 = model.J_WB(plant_->GetBodyByName("c2").index());
  const Eigen::MatrixXd J_b3_reduced =
      reduced.J_WB(plant_->GetBodyByName("b3").index());
  const Eigen::MatrixXd J_c2_reduced =
      reduced.J_WB(plant_->GetBodyByName("c2").index());
  EXPECT_TRUE(CompareMatrices(J_b3_reduced, J_b3.col(0), 0.0));
  EXPECT_TRUE(CompareMatrices(J_c2_reduced, J_c2.col(1), 0.0));
}

// A coupler between two branches of the same tree (which would otherwise be
// split into separate cliques, see MultipleCliquesPerTree) is supported: the
// coupled branches share a clique, while an uncoupled branch keeps its own.
GTEST_TEST(IcfBuilder, CouplerAcrossBranchesOfOneTree) {
  systems::DiagramBuilder<double> diagram_builder;
  multibody::MultibodyPlantConfig plant_config{.time_step = 0.0};

  MultibodyPlant<double>& plant =
      multibody::AddMultibodyPlant(plant_config, &diagram_builder);
  const auto M_B = SpatialInertia<double>::MakeUnitary();

  const RigidBody<double>& table = plant.AddRigidBody("table", M_B);
  const RigidBody<double>& p1 = plant.AddRigidBody("p1", M_B);
  const RigidBody<double>& p2 = plant.AddRigidBody("p2", M_B);
  const RigidBody<double>& p3 = plant.AddRigidBody("p3", M_B);
  plant.AddJoint<WeldJoint>("weld_table", plant.world_body(), RigidTransformd(),
                            table, RigidTransformd(), RigidTransformd());
  const auto& j1 = plant.AddJoint<RevoluteJoint>(
      "j1", table, RigidTransformd(), p1, RigidTransformd(), Vector3d::UnitY());
  const auto& j2 = plant.AddJoint<RevoluteJoint>(
      "j2", table, RigidTransformd(), p2, RigidTransformd(), Vector3d::UnitY());
  plant.AddJoint<RevoluteJoint>("j3", table, RigidTransformd(), p3,
                                RigidTransformd(), Vector3d::UnitY());
  plant.AddCouplerConstraint(j1, j2, 0.8);
  plant.Finalize();

  auto diagram = diagram_builder.Build();
  auto diagram_context = diagram->CreateDefaultContext();
  const auto& plant_context = plant.GetMyContextFromRoot(*diagram_context);

  IcfBuilder<double> builder(&plant);
  IcfSolverParameters solver_params;
  IcfModel<double> model;
  for (bool use_islands : {false, true}) {
    SCOPED_TRACE(fmt::format("use_islands = {}", use_islands));
    solver_params.use_islands = use_islands;
    builder.SetSolverParameters(solver_params);
    builder.UpdateModel(plant_context, 0.01, nullptr, nullptr, &model);

    EXPECT_EQ(model.num_cliques(), 2);
    EXPECT_EQ(model.num_velocities(), plant.num_velocities());
    const int c1 = model.body_to_clique(p1.index());
    const int c2 = model.body_to_clique(p2.index());
    const int c3 = model.body_to_clique(p3.index());
    EXPECT_EQ(c1, c2);
    EXPECT_NE(c1, c3);
    EXPECT_EQ(model.clique_size(c1), 2);
    EXPECT_EQ(model.clique_size(c3), 1);
    EXPECT_EQ(model.partition().num_islands(), use_islands ? 2 : 1);

    // The coupler's DOFs are local to the merged clique.
    ASSERT_EQ(model.num_coupler_constraints(), 1);
    const auto& pool = model.coupler_constraints_pool();
    EXPECT_EQ(pool.constraint_to_clique()[0], c1);
    const int dof0 = pool.dofs()[0].first;
    const int dof1 = pool.dofs()[0].second;
    EXPECT_NE(dof0, dof1);
    EXPECT_GE(std::min(dof0, dof1), 0);
    EXPECT_LT(std::max(dof0, dof1), 2);
  }
}

GTEST_TEST(IcfBuilder, NoWeldBetweenAnchoredBodies) {
  systems::DiagramBuilder<double> diagram_builder;
  multibody::MultibodyPlantConfig plant_config{.time_step = 0.0};

  MultibodyPlant<double>& plant =
      multibody::AddMultibodyPlant(plant_config, &diagram_builder);
  const auto M_B = SpatialInertia<double>::MakeUnitary();

  plant.AddRigidBody("free_body", M_B);  // Need something that can move.
  const RigidBody<double>& body1 = plant.AddRigidBody("body1", M_B);
  const RigidBody<double>& body2 = plant.AddRigidBody("body2", M_B);
  plant.AddJoint<WeldJoint>("weld1", plant.world_body(), RigidTransformd(),
                            body1, RigidTransformd(), RigidTransformd());
  plant.AddJoint<WeldJoint>("weld2", plant.world_body(), RigidTransformd(),
                            body2, RigidTransformd(), RigidTransformd());
  plant.AddWeldConstraint(body1, RigidTransformd(), body2, RigidTransformd());
  plant.Finalize();

  auto diagram = diagram_builder.Build();
  auto diagram_context = diagram->CreateDefaultContext();
  const auto& plant_context = plant.GetMyContextFromRoot(*diagram_context);

  const double time_step = 0.01;
  IcfBuilder<double> icf_builder(&plant);
  IcfModel<double> model;
  DRAKE_EXPECT_THROWS_MESSAGE(icf_builder.UpdateModel(plant_context, time_step,
                                                      nullptr, nullptr, &model),
                              ".*weld constraint.*body1.*body2.*both are "
                              "welded to the world.*not allowed.*");
}

// TODO(#23992): the limitation checked in this test is a regression from SAP
// coupler constraints.
GTEST_TEST(IcfBuilder, CouplerBad) {
  systems::DiagramBuilder<double> diagram_builder;
  multibody::MultibodyPlantConfig plant_config{.time_step = 0.0};

  MultibodyPlant<double>& plant =
      multibody::AddMultibodyPlant(plant_config, &diagram_builder);

  Parser(&plant, "Pendulum1").AddModelsFromString(kRobotXml, "xml");
  Parser(&plant, "Pendulum2").AddModelsFromString(kRobotXml, "xml");
  // The bad coupler selects joints from different cliques.
  plant.AddCouplerConstraint(plant.get_joint(JointIndex(0)),
                             plant.get_joint(JointIndex(3)), 0.8);
  plant.Finalize();

  auto diagram = diagram_builder.Build();
  auto diagram_context = diagram->CreateDefaultContext();
  const auto& plant_context = plant.GetMyContextFromRoot(*diagram_context);

  const double time_step = 0.01;
  IcfBuilder<double> builder(&plant);
  IcfModel<double> model;
  DRAKE_EXPECT_THROWS_MESSAGE(
      builder.UpdateModel(plant_context, time_step, nullptr, nullptr, &model),
      ".*only.*same tree.*");
}

GTEST_TEST(IcfBuilder, RetryStep) {
  systems::DiagramBuilder<double> diagram_builder;
  multibody::MultibodyPlantConfig plant_config{.time_step = 0.0};

  MultibodyPlant<double>& plant =
      multibody::AddMultibodyPlant(plant_config, &diagram_builder);

  Parser(&plant, "Pendulum").AddModelsFromString(kRobotXml, "xml");
  plant.AddJointActuator("elbow", plant.GetJointByName("joint2"));
  // The second pendulum is unactuated, to test fewer actuators than cliques.
  Parser(&plant, "Pendulum2").AddModelsFromString(kRobotXml, "xml");
  plant.Finalize();
  EXPECT_EQ(plant.num_velocities(), 4);

  auto diagram = diagram_builder.Build();
  auto diagram_context = diagram->CreateDefaultContext();
  const auto& plant_context = plant.GetMyContextFromRoot(*diagram_context);

  IcfLinearFeedbackGains<double> feedback;
  feedback.K.resize(plant.num_velocities());
  feedback.K << 0.01, 0.0101, 0.0102, 0.0103;
  feedback.b.resize(plant.num_velocities());
  feedback.b << 0.02, 0.0201, 0.0202, 0.0203;
  const double time_step = 0.01;
  IcfBuilder<double> builder(&plant);
  IcfModel<double> model;
  VectorX<double> v;
  v.setConstant(plant.num_velocities(), 0.03);
  const auto& pool = model.gain_constraints_pool();

  auto check_gain_constraints = [&](IcfLinearFeedbackGains<double>*
                                        actuation_feedback,
                                    IcfLinearFeedbackGains<double>*
                                        external_feedback) {
    // This test model has two pendulums, and so two cliques.  External
    // forces generate one constraint per clique. For actuation, there is
    // only one, since the second pendulum is unactuated.
    ASSERT_EQ(model.num_cliques(), 2);
    EXPECT_EQ(pool.num_constraints(), 2 * (external_feedback != nullptr) +
                                          (actuation_feedback != nullptr));
    // Make a vector of flags predicting which constraints are actuation.
    std::vector<int> is_actuation(pool.num_constraints(), 0);
    if (actuation_feedback != nullptr) {
      is_actuation[pool.num_constraints() - 1] = 1;
      // The (only) actuation constraint is where the builder says it starts.
      EXPECT_EQ(IcfBuilder<double>::ActuationGainConstraintsStart(
                    model, external_feedback != nullptr),
                pool.num_constraints() - 1);
    }
    for (int k = 0; k < pool.num_constraints(); ++k) {
      SCOPED_TRACE(fmt::format("index {}", k));
      if (is_actuation[k]) {
        EXPECT_EQ(pool.clique()[k], 0);
        EXPECT_TRUE(CompareMatrices(pool.K()[k], feedback.K.head(2)));
        EXPECT_TRUE(CompareMatrices(pool.b()[k], feedback.b.head(2)));
        EXPECT_TRUE(CompareMatrices(pool.le()[k], Vector2d::Constant(-kInf)));
        EXPECT_TRUE(CompareMatrices(pool.ue()[k], Vector2d::Constant(kInf)));
      } else {
        EXPECT_EQ(pool.clique()[k], k);
        EXPECT_TRUE(CompareMatrices(pool.K()[k], feedback.K.segment(2 * k, 2)));
        EXPECT_TRUE(CompareMatrices(pool.b()[k], feedback.b.segment(2 * k, 2)));
        EXPECT_TRUE(CompareMatrices(pool.le()[k], Vector2d::Constant(-kInf)));
        EXPECT_TRUE(CompareMatrices(pool.ue()[k], Vector2d::Constant(kInf)));
      }
      EXPECT_EQ(pool.constraint_size()[k], 2);
    }
  };

  // Run a long step (pretending it failed error bounds) and then a "retry
  // step", for all combinations of feedback parameters. The retry step should
  // be equivalent to having done a full step of the same duration.
  for (int k = 0; k < 4; ++k) {
    const bool has_actuation = (k & 1) != 0;
    const bool has_external = (k & 2) != 0;
    SCOPED_TRACE(
        fmt::format("actuation {}, external {}", has_actuation, has_external));
    IcfLinearFeedbackGains<double>* actuation_feedback =
        has_actuation ? &feedback : nullptr;
    IcfLinearFeedbackGains<double>* external_feedback =
        has_external ? &feedback : nullptr;

    // Do a long step to populate all internals.
    builder.UpdateModel(plant_context, 2 * time_step, actuation_feedback,
                        external_feedback, &model);
    check_gain_constraints(actuation_feedback, external_feedback);
    // Do the "Retry step."
    model.UpdateTimeStep(time_step);
    builder.UpdateFeedbackGains(actuation_feedback, external_feedback, &model);
    check_gain_constraints(actuation_feedback, external_feedback);
    IcfData<double> data1;
    model.ResizeData(&data1);
    model.CalcAllData(v, &data1);

    // Do an equivalent step to produce the expected values.
    builder.UpdateModel(plant_context, time_step, actuation_feedback,
                        external_feedback, &model);
    check_gain_constraints(actuation_feedback, external_feedback);
    IcfData<double> data2;
    model.ResizeData(&data2);
    model.CalcAllData(v, &data2);

    // Resulting data should match.
    EXPECT_EQ(data1.v(), data2.v());
    EXPECT_EQ(data1.Av(), data2.Av());
    EXPECT_EQ(data1.ComputeMomentumCost(), data2.ComputeMomentumCost());
    EXPECT_EQ(data1.ComputeCost(), data2.ComputeCost());
    EXPECT_EQ(data1.gradient(), data2.gradient());
    ASSERT_EQ(data1.V_WB().size(), data2.V_WB().size());
    for (int m = 0; m < data1.V_WB().size(); ++m) {
      EXPECT_TRUE(CompareMatrices(data1.V_WB()[m], data2.V_WB()[m]));
    }
  }
}

GTEST_TEST(IcfBuilder, BallConstraint) {
  systems::DiagramBuilder<double> diagram_builder;
  multibody::MultibodyPlantConfig plant_config{.time_step = 0.0};

  MultibodyPlant<double>& plant =
      multibody::AddMultibodyPlant(plant_config, &diagram_builder);

  Parser(&plant, "Pendulum1").AddModelsFromString(kRobotXml, "xml");
  Parser(&plant, "Pendulum2").AddModelsFromString(kRobotXml, "xml");
  plant.AddBallConstraint(plant.get_body(BodyIndex(1)), Vector3d::Zero(),
                          plant.get_body(BodyIndex(2)), Vector3d::Zero());
  plant.Finalize();

  auto diagram = diagram_builder.Build();
  auto diagram_context = diagram->CreateDefaultContext();
  const auto& plant_context = plant.GetMyContextFromRoot(*diagram_context);

  const double time_step = 0.01;
  IcfBuilder<double> builder(&plant);
  IcfModel<double> model;
  builder.UpdateModel(plant_context, time_step, nullptr, nullptr, &model);
  EXPECT_EQ(model.num_cliques(), 2);
  EXPECT_EQ(model.num_velocities(), plant.num_velocities());
  ASSERT_EQ(model.num_ball_constraints(), 1);

  // Check the ball constraint produced.
  const auto& pool = model.ball_constraints_pool();
  EXPECT_EQ(pool.num_constraints(), 1);
  EXPECT_EQ(pool.body_pairs()[0].first, 1);
  EXPECT_EQ(pool.body_pairs()[0].second, 2);
}

GTEST_TEST(IcfBuilder, NoBallBetweenAnchoredBodies) {
  systems::DiagramBuilder<double> diagram_builder;
  multibody::MultibodyPlantConfig plant_config{.time_step = 0.0};

  MultibodyPlant<double>& plant =
      multibody::AddMultibodyPlant(plant_config, &diagram_builder);
  const auto M_B = SpatialInertia<double>::MakeUnitary();

  plant.AddRigidBody("free_body", M_B);  // Need something that can move.
  const RigidBody<double>& body1 = plant.AddRigidBody("body1", M_B);
  const RigidBody<double>& body2 = plant.AddRigidBody("body2", M_B);
  plant.AddJoint<WeldJoint>("weld1", plant.world_body(), RigidTransformd(),
                            body1, RigidTransformd(), RigidTransformd());
  plant.AddJoint<WeldJoint>("weld2", plant.world_body(), RigidTransformd(),
                            body2, RigidTransformd(), RigidTransformd());
  plant.AddBallConstraint(body1, Vector3d::Zero(), body2, Vector3d::Zero());
  plant.Finalize();

  auto diagram = diagram_builder.Build();
  auto diagram_context = diagram->CreateDefaultContext();
  const auto& plant_context = plant.GetMyContextFromRoot(*diagram_context);

  const double time_step = 0.01;
  IcfBuilder<double> icf_builder(&plant);
  IcfModel<double> model;
  DRAKE_EXPECT_THROWS_MESSAGE(icf_builder.UpdateModel(plant_context, time_step,
                                                      nullptr, nullptr, &model),
                              ".*ball constraint.*body1.*body2.*both are "
                              "welded to the world.*not allowed.*");
}

GTEST_TEST(IcfBuilder, DistanceConstraint) {
  systems::DiagramBuilder<double> diagram_builder;
  multibody::MultibodyPlantConfig plant_config{.time_step = 0.0};

  MultibodyPlant<double>& plant =
      multibody::AddMultibodyPlant(plant_config, &diagram_builder);

  Parser(&plant, "Pendulum1").AddModelsFromString(kRobotXml, "xml");
  Parser(&plant, "Pendulum2").AddModelsFromString(kRobotXml, "xml");
  // A rigid (default, infinite-stiffness) distance constraint and a compliant
  // (finite stiffness/damping) one, between body 1 and body 2. The attachment
  // points are offset so the two constrained points are not coincident.
  plant.AddDistanceConstraint(plant.get_body(BodyIndex(1)),
                              Vector3d(0.5, 0.0, 0.0),
                              plant.get_body(BodyIndex(2)), Vector3d::Zero(),
                              /*distance=*/0.1);
  plant.AddDistanceConstraint(
      plant.get_body(BodyIndex(1)), Vector3d(0.0, 0.5, 0.0),
      plant.get_body(BodyIndex(2)), Vector3d::Zero(), /*distance=*/0.1,
      /*stiffness=*/1000.0, /*damping=*/5.0);
  plant.Finalize();

  auto diagram = diagram_builder.Build();
  auto diagram_context = diagram->CreateDefaultContext();
  const auto& plant_context = plant.GetMyContextFromRoot(*diagram_context);

  const double time_step = 0.01;
  IcfBuilder<double> builder(&plant);
  IcfModel<double> model;
  builder.UpdateModel(plant_context, time_step, nullptr, nullptr, &model);
  EXPECT_EQ(model.num_cliques(), 2);
  EXPECT_EQ(model.num_velocities(), plant.num_velocities());
  ASSERT_EQ(model.num_distance_constraints(), 2);

  // Check the distance constraints produced. Both connect body 1 to body 2.
  const auto& pool = model.distance_constraints_pool();
  EXPECT_EQ(pool.num_constraints(), 2);
  for (int k = 0; k < 2; ++k) {
    EXPECT_EQ(pool.body_pairs()[k].first, 1);
    EXPECT_EQ(pool.body_pairs()[k].second, 2);
  }
}

// A distance constraint whose two attachment points start coincident (d₀ = 0)
// must still assemble: the constraint direction p̂ is undefined there, so
// IcfBuilder seeds it with an arbitrary unit vector for the first step (after
// which d₀ > 0 makes p̂ well defined). Bodies 1 and 2 share an origin in the
// default configuration, so points at each body's origin map to the same world
// location, giving d₀ = 0.
GTEST_TEST(IcfBuilder, DistanceConstraintCoincidentPoints) {
  systems::DiagramBuilder<double> diagram_builder;
  multibody::MultibodyPlantConfig plant_config{.time_step = 0.0};

  MultibodyPlant<double>& plant =
      multibody::AddMultibodyPlant(plant_config, &diagram_builder);

  Parser(&plant, "Pendulum1").AddModelsFromString(kRobotXml, "xml");
  Parser(&plant, "Pendulum2").AddModelsFromString(kRobotXml, "xml");
  const double kFreeLength = 0.1;
  plant.AddDistanceConstraint(plant.get_body(BodyIndex(1)), Vector3d::Zero(),
                              plant.get_body(BodyIndex(2)), Vector3d::Zero(),
                              kFreeLength);
  plant.Finalize();

  auto diagram = diagram_builder.Build();
  auto diagram_context = diagram->CreateDefaultContext();
  const auto& plant_context = plant.GetMyContextFromRoot(*diagram_context);

  const double time_step = 0.01;
  IcfBuilder<double> builder(&plant);
  IcfModel<double> model;
  // Assembly must not throw despite the coincident (singular) configuration.
  EXPECT_NO_THROW(
      builder.UpdateModel(plant_context, time_step, nullptr, nullptr, &model));
  ASSERT_EQ(model.num_distance_constraints(), 1);

  // The seeded direction is a valid unit vector, and g₀ = d₀ − ℓ = −ℓ (d₀ = 0).
  const auto& pool = model.distance_constraints_pool();
  EXPECT_NEAR(pool.p_hat_W()[0].norm(), 1.0, 1e-14);
  EXPECT_NEAR(pool.g0()[0](0), -kFreeLength, 1e-14);
}

// The pool requires body B to be dynamic. When a constraint's body B is
// anchored (but A is not), the builder swaps the roles and the attachment
// points so the pool's body B is the dynamic body.
GTEST_TEST(IcfBuilder, DistanceConstraintAnchoredBodyB) {
  systems::DiagramBuilder<double> diagram_builder;
  multibody::MultibodyPlantConfig plant_config{.time_step = 0.0};

  MultibodyPlant<double>& plant =
      multibody::AddMultibodyPlant(plant_config, &diagram_builder);

  const auto M = SpatialInertia<double>::MakeUnitary();
  const RigidBody<double>& dynamic_body = plant.AddRigidBody("dynamic", M);
  const RigidBody<double>& anchored_body = plant.AddRigidBody("anchored", M);
  plant.AddJoint<WeldJoint>("weld", plant.world_body(), RigidTransformd(),
                            anchored_body, RigidTransformd(),
                            RigidTransformd());
  // Pass the anchored body as B (second). The points are distinct so we can
  // confirm they get swapped along with the bodies. Both bodies are at the
  // world origin (identity pose), so the world-frame points are unrotated.
  const Vector3d p_AP(0.1, 0.0, 0.0);
  const Vector3d p_BQ(0.2, 0.0, 0.0);
  plant.AddDistanceConstraint(dynamic_body, p_AP, anchored_body, p_BQ,
                              /* distance= */ 0.1);
  plant.Finalize();

  auto diagram = diagram_builder.Build();
  auto diagram_context = diagram->CreateDefaultContext();
  const auto& plant_context = plant.GetMyContextFromRoot(*diagram_context);

  const double time_step = 0.01;
  IcfBuilder<double> builder(&plant);
  IcfModel<double> model;
  builder.UpdateModel(plant_context, time_step, nullptr, nullptr, &model);
  ASSERT_EQ(model.num_distance_constraints(), 1);

  // Roles are swapped: the pool's body B is the dynamic body and body A is the
  // anchored one, with the attachment points swapped to match.
  const auto& pool = model.distance_constraints_pool();
  EXPECT_EQ(pool.body_pairs()[0].first, anchored_body.index());
  EXPECT_EQ(pool.body_pairs()[0].second, dynamic_body.index());
  EXPECT_TRUE(CompareMatrices(pool.p_AP_W()[0], p_BQ));
  EXPECT_TRUE(CompareMatrices(pool.p_BQ_W()[0], p_AP));
}

// Unit test that the builder checks the active status of each constraint and
// produces an IcfModel with only the active constraints.
GTEST_TEST(IcfBuilder, ConstraintActiveStatus) {
  MultibodyPlant<double> plant(0.0);

  // Add two bodies and two joints in order to cover all constraint types.
  // We aren't doing any physics in this test, just checking that constraint
  // active status is forwarded through to the model. So bodies, joints, and
  // constraints have arbitrary non-physical parameters for ease of setup.
  const RigidBody<double>& body_A =
      plant.AddRigidBody("body_A", SpatialInertia<double>::MakeUnitary());
  const RigidBody<double>& body_B =
      plant.AddRigidBody("body_B", SpatialInertia<double>::MakeUnitary());
  const RevoluteJoint<double>& world_A = plant.AddJoint<RevoluteJoint>(
      "world_A", plant.world_body(), RigidTransformd::Identity(), body_A,
      RigidTransformd::Identity(), Vector3d::UnitZ());
  const RevoluteJoint<double>& A_B = plant.AddJoint<RevoluteJoint>(
      "A_B", body_A, RigidTransformd::Identity(), body_B,
      RigidTransformd::Identity(), Vector3d::UnitZ());

  // Add one ball constraint, one coupler constraint, one distance constraint
  // and one weld constraint.
  MultibodyConstraintId ball_constraint_id = plant.AddBallConstraint(
      body_A, Vector3d::Zero(), body_B, Vector3d::Zero());
  MultibodyConstraintId coupler_constraint_id =
      plant.AddCouplerConstraint(world_A, A_B, 1.2);
  MultibodyConstraintId distance_constraint_id = plant.AddDistanceConstraint(
      body_A, Vector3d::Zero(), body_B, Vector3d(1.0, 2.0, 3.0), 1.0);
  MultibodyConstraintId weld_constraint_id = plant.AddWeldConstraint(
      body_A, RigidTransformd(), body_B, RigidTransformd());

  plant.Finalize();

  auto context = plant.CreateDefaultContext();

  const double time_step = 0.01;
  IcfBuilder<double> builder(&plant);
  IcfModel<double> model;

  // All constraints active.
  {
    builder.UpdateModel(*context, time_step, nullptr, nullptr, &model);

    // Verify number of constraints when all are active. There is no contact
    // so we expect one coupler constraint, one distance constraint one
    // ball constraint and one weld constraint.
    EXPECT_EQ(model.num_constraints(), 4);
    EXPECT_EQ(model.ball_constraints_pool().num_constraints(), 1);
    EXPECT_EQ(model.coupler_constraints_pool().num_constraints(), 1);
    EXPECT_EQ(model.distance_constraints_pool().num_constraints(), 1);
    EXPECT_EQ(model.weld_constraints_pool().num_constraints(), 1);
  }

  // Set the distance and ball constraints to inactive and verify that only the
  // coupler and weld constraints show up in the model.
  {
    plant.SetConstraintActiveStatus(context.get(), distance_constraint_id,
                                    false);
    plant.SetConstraintActiveStatus(context.get(), ball_constraint_id, false);

    builder.UpdateModel(*context, time_step, nullptr, nullptr, &model);

    // Verify number of constraints when only the coupler and weld constraints
    // are active.
    EXPECT_EQ(model.num_constraints(), 2);
    EXPECT_EQ(model.ball_constraints_pool().num_constraints(), 0);
    EXPECT_EQ(model.coupler_constraints_pool().num_constraints(), 1);
    EXPECT_EQ(model.distance_constraints_pool().num_constraints(), 0);
    EXPECT_EQ(model.weld_constraints_pool().num_constraints(), 1);
  }

  // Now disable the coupler and weld constraints and verify that the model
  // has 0 constraints.
  {
    plant.SetConstraintActiveStatus(context.get(), coupler_constraint_id,
                                    false);
    plant.SetConstraintActiveStatus(context.get(), weld_constraint_id, false);

    builder.UpdateModel(*context, time_step, nullptr, nullptr, &model);

    // Verify number of constraints when all are inactive.
    EXPECT_EQ(model.num_constraints(), 0);
    EXPECT_EQ(model.ball_constraints_pool().num_constraints(), 0);
    EXPECT_EQ(model.coupler_constraints_pool().num_constraints(), 0);
    EXPECT_EQ(model.distance_constraints_pool().num_constraints(), 0);
    EXPECT_EQ(model.weld_constraints_pool().num_constraints(), 0);
  }

  // Reactivate all constraints and verify they show up in the model.
  {
    plant.SetConstraintActiveStatus(context.get(), distance_constraint_id,
                                    true);
    plant.SetConstraintActiveStatus(context.get(), ball_constraint_id, true);
    plant.SetConstraintActiveStatus(context.get(), coupler_constraint_id, true);
    plant.SetConstraintActiveStatus(context.get(), weld_constraint_id, true);

    builder.UpdateModel(*context, time_step, nullptr, nullptr, &model);

    // Verify number of constraints when all are active. There is no contact
    // so we expect one coupler constraint, one distance constraint, one
    // ball constraint and one weld constraint.
    EXPECT_EQ(model.num_constraints(), 4);
    EXPECT_EQ(model.ball_constraints_pool().num_constraints(), 1);
    EXPECT_EQ(model.coupler_constraints_pool().num_constraints(), 1);
    EXPECT_EQ(model.distance_constraints_pool().num_constraints(), 1);
    EXPECT_EQ(model.weld_constraints_pool().num_constraints(), 1);
  }
}

GTEST_TEST(IcfBuilder, TendonConstraintUnsupported) {
  systems::DiagramBuilder<double> diagram_builder;
  multibody::MultibodyPlantConfig plant_config{.time_step = 0.0};
  MultibodyPlant<double>& plant =
      multibody::AddMultibodyPlant(plant_config, &diagram_builder);

  Parser(&plant, "Pendulum").AddModelsFromString(kRobotXml, "xml");

  plant.AddTendonConstraint({JointIndex{0}}, {0.01}, {}, {{-1.0}}, {}, {}, {});

  plant.Finalize();

  DRAKE_EXPECT_THROWS_MESSAGE(IcfBuilder<double>(&plant),
                              ".*not.*support.*1 tendon constraint\\(s\\).*");
}

GTEST_TEST(IcfBuilder, SharedJointActuatorsUnsupported) {
  systems::DiagramBuilder<double> diagram_builder;
  multibody::MultibodyPlantConfig plant_config{.time_step = 0.0};
  MultibodyPlant<double>& plant =
      multibody::AddMultibodyPlant(plant_config, &diagram_builder);

  Parser(&plant, "Pendulum").AddModelsFromString(kRobotXml, "xml");

  // The shoulder's lone actuator is fine; the elbow's pair is not.
  plant.AddJointActuator("shoulder", plant.GetJointByName("joint1"));
  plant.AddJointActuator("elbow", plant.GetJointByName("joint2"));
  plant.AddJointActuator("elbow_assist", plant.GetJointByName("joint2"));

  // Shared actuators are only a problem when reporting sampled outputs.
  plant.SetUseSampledOutputPorts(true);
  plant.Finalize();

  DRAKE_EXPECT_THROWS_MESSAGE(
      IcfBuilder<double>(&plant),
      ".*not support more than one actuator on a joint.*'joint2'.*'elbow'.*"
      "'elbow_assist'.*AddCouplerConstraint.*");
}

GTEST_TEST(IcfBuilder, SharedJointActuatorsAllowedWithoutSampledPorts) {
  systems::DiagramBuilder<double> diagram_builder;
  multibody::MultibodyPlantConfig plant_config{.time_step = 0.0};
  MultibodyPlant<double>& plant =
      multibody::AddMultibodyPlant(plant_config, &diagram_builder);

  Parser(&plant, "Pendulum").AddModelsFromString(kRobotXml, "xml");
  plant.AddJointActuator("elbow", plant.GetJointByName("joint2"));
  plant.AddJointActuator("elbow_assist", plant.GetJointByName("joint2"));
  plant.Finalize();

  EXPECT_NO_THROW(IcfBuilder<double> builder(&plant));
}

GTEST_TEST(IcfBuilder, JointDryFrictionUnsupported) {
  systems::DiagramBuilder<double> diagram_builder;
  multibody::MultibodyPlantConfig plant_config{.time_step = 0.0};
  MultibodyPlant<double>& plant =
      multibody::AddMultibodyPlant(plant_config, &diagram_builder);
  Parser(&plant, "Pendulum").AddModelsFromString(kRobotXml, "xml");
  plant.Finalize();

  auto diagram = diagram_builder.Build();
  auto diagram_context = diagram->CreateDefaultContext();
  systems::Context<double>& plant_context =
      plant.GetMyMutableContextFromRoot(diagram_context.get());
  plant.GetJointByName("joint2").SetDryFriction(&plant_context, 0.5);

  IcfBuilder<double> builder(&plant);
  IcfModel<double> model;
  DRAKE_EXPECT_THROWS_MESSAGE(
      builder.UpdateModel(plant_context, 0.01, nullptr, nullptr, &model),
      ".*not.*support joint dry friction.*for joint 'joint2' in.*");
}

GTEST_TEST(IcfBuilder, DeformableUnsupported) {
  systems::DiagramBuilder<double> diagram_builder;
  // TODO(#23768): MultibodyPlant (specifically, DeformableModel) does not yet
  // support deformable bodies on continuous plants. Internally, ICF doesn't
  // much care about the plant's discrete/continuous configuration.
  multibody::MultibodyPlantConfig plant_config{.time_step = 0.1};
  MultibodyPlant<double>& plant =
      multibody::AddMultibodyPlant(plant_config, &diagram_builder);

  plant.mutable_deformable_model().RegisterDeformableBody(
      std::make_unique<geometry::GeometryInstance>(
          RigidTransformd(), geometry::Sphere(1.0), "ball"),
      fem::DeformableBodyConfig<double>(), 1.0);
  plant.Finalize();

  DRAKE_EXPECT_THROWS_MESSAGE(IcfBuilder<double>(&plant),
                              ".*deformable.*bodies.* == 0.*fail.*");
}

GTEST_TEST(IcfBuilder, JointLockingSupport) {
  systems::DiagramBuilder<double> diagram_builder;
  multibody::MultibodyPlantConfig plant_config{.time_step = 0.0};
  MultibodyPlant<double>& plant =
      multibody::AddMultibodyPlant(plant_config, &diagram_builder);

  Parser(&plant, "Pendulum").AddModelsFromString(kRobotXml, "xml");

  plant.Finalize();
  IcfBuilder<double> dut(&plant);

  auto diagram = diagram_builder.Build();
  auto diagram_context = diagram->CreateDefaultContext();
  auto& plant_context =
      plant.GetMyMutableContextFromRoot(diagram_context.get());

  IcfModel<double> model;

  const double time_step = 0.01;  // For UpdateModel().
  {
    // Update a model and check for *no* joint locking effects. The only
    // results of interest are the ReductionParameters at params().reduction.
    dut.UpdateModel(plant_context, time_step, nullptr, nullptr, &model);
    const auto& r = model.params().reduction;
    const std::vector<int> expected_unlocked_dofs = {0, 1};
    EXPECT_EQ(r.unlocked_dofs, expected_unlocked_dofs);

    EXPECT_EQ(ssize(r.per_clique_unlocked_dofs), model.num_cliques());

    ASSERT_EQ(model.num_cliques(), 1);
    EXPECT_EQ(r.per_clique_unlocked_dofs[0], expected_unlocked_dofs);
  }

  plant.get_joint(JointIndex(1)).Lock(&plant_context);

  {
    // Update a model and check for joint locking effects. The only results of
    // interest are the ReductionParameters at params().reduction.
    dut.UpdateModel(plant_context, time_step, nullptr, nullptr, &model);
    const auto& r = model.params().reduction;
    const std::vector<int> expected_unlocked_dofs = {0};
    EXPECT_EQ(r.unlocked_dofs, expected_unlocked_dofs);

    EXPECT_EQ(ssize(r.per_clique_unlocked_dofs), model.num_cliques());

    ASSERT_EQ(model.num_cliques(), 1);
    EXPECT_EQ(r.per_clique_unlocked_dofs[0], expected_unlocked_dofs);
  }
}

/* Verifies that IcfBuilder gets its contact set from MultibodyPlant's cached
geometry contact data, rather than making its own SceneGraph query: it must (1)
reuse the cached data rather than recompute it when nothing has changed, and (2)
see the same contacts as the plant, including the plant's filtering of contacts
that involve only locked bodies. Two spheres rest on, and overlap each other
above, an anchored ground. */
GTEST_TEST(IcfBuilder, GeometryContactDataComesFromPlantCache) {
  constexpr double kRadius = 0.1;
  systems::DiagramBuilder<double> diagram_builder;
  auto [plant, scene_graph] =
      AddMultibodyPlantSceneGraph(&diagram_builder, 0.0);
  plant.set_contact_model(ContactModel::kPoint);

  geometry::ProximityProperties material;
  geometry::AddContactMaterial(0.0, 1e5, CoulombFriction<double>(1.0, 1.0),
                               &material);

  const RigidBody<double>& ground =
      plant.AddRigidBody("ground", SpatialInertia<double>::MakeUnitary());
  plant.WeldFrames(plant.world_frame(), ground.body_frame());
  plant.RegisterCollisionGeometry(ground, RigidTransformd(Vector3d(0, 0, -0.5)),
                                  geometry::Box(10.0, 10.0, 1.0), "ground",
                                  material);
  const RigidBody<double>& ball_a = plant.AddRigidBody(
      "ball_a", SpatialInertia<double>::SolidSphereWithMass(1.0, kRadius));
  const RigidBody<double>& ball_b = plant.AddRigidBody(
      "ball_b", SpatialInertia<double>::SolidSphereWithMass(1.0, kRadius));
  for (const RigidBody<double>* ball : {&ball_a, &ball_b}) {
    plant.RegisterCollisionGeometry(*ball, RigidTransformd::Identity(),
                                    geometry::Sphere(kRadius), ball->name(),
                                    material);
  }
  plant.Finalize();
  auto diagram = diagram_builder.Build();
  auto diagram_context = diagram->CreateDefaultContext();
  auto& plant_context =
      plant.GetMyMutableContextFromRoot(diagram_context.get());
  plant.SetFloatingBaseBodyPoseInWorldFrame(
      &plant_context, ball_a,
      RigidTransformd(Vector3d(0.0, 0.0, kRadius - 1e-3)));
  plant.SetFloatingBaseBodyPoseInWorldFrame(
      &plant_context, ball_b,
      RigidTransformd(Vector3d(1.9 * kRadius, 0.0, kRadius - 1e-3)));

  IcfBuilder<double> dut(&plant);
  IcfModel<double> model;
  const double time_step = 0.01;  // For UpdateModel().

  // Contacts: a-ground, b-ground, and a-b.
  dut.UpdateModel(plant_context, time_step, nullptr, nullptr, &model);
  EXPECT_EQ(dut.geometry_contact_data().get().point_pairs.size(), 3);
  EXPECT_EQ(model.patch_constraints_pool().num_patches(), 3);

  // A second update at the same configuration reuses the plant's cached data
  // (the very same storage) instead of querying SceneGraph again.
  const auto first = dut.geometry_contact_data().Share();
  dut.UpdateModel(plant_context, time_step, nullptr, nullptr, &model);
  EXPECT_EQ(dut.geometry_contact_data().Share(), first);

  // Changing the configuration invalidates the cache, so the data is new.
  plant.SetFloatingBaseBodyPoseInWorldFrame(
      &plant_context, ball_b,
      RigidTransformd(Vector3d(1.8 * kRadius, 0.0, kRadius - 1e-3)));
  dut.UpdateModel(plant_context, time_step, nullptr, nullptr, &model);
  EXPECT_NE(dut.geometry_contact_data().Share(), first);
  EXPECT_EQ(dut.geometry_contact_data().get().point_pairs.size(), 3);

  // Locking ball a leaves it with no dofs, so the plant drops its contact with
  // the (anchored) ground. IcfBuilder must see the same filtered contact set.
  plant.GetJointByName(ball_a.name()).Lock(&plant_context);
  dut.UpdateModel(plant_context, time_step, nullptr, nullptr, &model);
  EXPECT_EQ(dut.geometry_contact_data().get().point_pairs.size(), 2);
  EXPECT_EQ(model.patch_constraints_pool().num_patches(), 2);
  const auto& contact_results =
      plant.get_contact_results_output_port().Eval<ContactResults<double>>(
          plant_context);
  EXPECT_EQ(contact_results.num_point_pair_contacts(),
            ssize(dut.geometry_contact_data().get().point_pairs));
}

GTEST_TEST(IcfBuilder, IslandConfig) {
  systems::DiagramBuilder<double> diagram_builder;
  multibody::MultibodyPlantConfig plant_config{.time_step = 0.0};
  MultibodyPlant<double>& plant =
      multibody::AddMultibodyPlant(plant_config, &diagram_builder);
  plant.Finalize();

  auto diagram = diagram_builder.Build();
  auto diagram_context = diagram->CreateDefaultContext();
  auto& plant_context =
      plant.GetMyMutableContextFromRoot(diagram_context.get());

  IcfBuilder<double> dut(&plant);
  IcfSolverParameters solver_params;
  IcfModel<double> model;

  for (bool use_islands : {false, true}) {
    solver_params.use_islands = use_islands;
    dut.SetSolverParameters(solver_params);
    dut.UpdateModel(plant_context, 0.01, nullptr, nullptr, &model);
    EXPECT_EQ(model.params().use_islands, use_islands);
  }
}

}  // namespace
}  // namespace internal
}  // namespace icf
}  // namespace contact_solvers
}  // namespace multibody
}  // namespace drake
