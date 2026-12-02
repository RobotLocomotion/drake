#include "drake/multibody/meshcat/meshcat_mouse_spring.h"

#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "drake/common/test_utilities/eigen_matrix_compare.h"
#include "drake/common/test_utilities/expect_throws_message.h"
#include "drake/geometry/scene_graph.h"
#include "drake/geometry/test_utilities/meshcat_environment.h"
#include "drake/math/rigid_transform.h"
#include "drake/math/roll_pitch_yaw.h"
#include "drake/multibody/plant/multibody_plant.h"
#include "drake/multibody/tree/revolute_joint.h"
#include "drake/multibody/tree/spatial_inertia.h"

namespace drake {
namespace multibody {
namespace meshcat {

// Grants the tests below access to the force computation for dummy drag
// scenarios.
class MeshcatMouseSpringTester {
 public:
  static std::vector<ExternallyAppliedSpatialForce<double>>
  CalcAppliedSpatialForce(
      const MeshcatMouseSpring& spring,
      const std::optional<geometry::Meshcat::VirtualSpringKinematics>& drag,
      const std::vector<math::RigidTransform<double>>& X_WB_all,
      const std::vector<SpatialVelocity<double>>& V_WB_all) {
    return spring.CalcAppliedSpatialForceFromDrag(drag, X_WB_all, V_WB_all);
  }
};

namespace {

using Eigen::Vector3d;
using geometry::Meshcat;
using geometry::SceneGraph;
using math::RigidTransformd;
using math::RollPitchYawd;

class MeshcatMouseSpringTest : public ::testing::Test {
 protected:
  // Build a plant with a free "ball" body in the default model instance plus a
  // free "link" and a second "ball" inside a named "robot" model instance. The
  // bodies have distinct (non-unit) masses so that the mass-scaling of the
  // spring force is exercised, and the two "ball" bodies (scoped "ball" and
  // "robot/ball") let us verify longest-match body identification.
  MeshcatMouseSpringTest()
      : meshcat_(geometry::GetTestEnvironmentMeshcat()),
        plant_(0.0),
        robot_(plant_.AddModelInstance("robot")),
        ball_(&plant_.AddRigidBody(
            "ball", default_model_instance(),
            SpatialInertia<double>::SolidSphereWithMass(kBallMass, 0.1))),
        link_(&plant_.AddRigidBody(
            "link", robot_,
            SpatialInertia<double>::SolidSphereWithMass(kLinkMass, 0.1))),
        robot_ball_(&plant_.AddRigidBody(
            "ball", robot_,
            SpatialInertia<double>::SolidSphereWithMass(kRobotBallMass, 0.1))) {
    // Registering the plant as a geometry source gives every body a SceneGraph
    // frame named by its scoped name; MeshcatMouseSpring reads those names to
    // map dragged Meshcat paths back to bodies.
    plant_.RegisterAsSourceForSceneGraph(&scene_graph_);
    plant_.Finalize();
  }

  // Returns the forces computed by a freshly built spring, given the drag state
  // and the provided body poses/velocities. The default `max_displacement` is
  // high enough that tests which don't care about the cap never reach it.
  std::vector<ExternallyAppliedSpatialForce<double>> CalcForces(
      const std::optional<Meshcat::VirtualSpringKinematics>& drag,
      const std::vector<RigidTransformd>& X_WBs,
      const std::vector<SpatialVelocity<double>>& V_WBs,
      double max_displacement = kMaxDisplacement) {
    MeshcatMouseSpring spring(meshcat_, &plant_, scene_graph_, kStiffness,
                              max_displacement);
    return MeshcatMouseSpringTester::CalcAppliedSpatialForce(spring, drag,
                                                             X_WBs, V_WBs);
  }

  std::vector<RigidTransformd> DefaultPoses() const {
    return std::vector<RigidTransformd>(plant_.num_bodies(),
                                        RigidTransformd::Identity());
  }
  std::vector<SpatialVelocity<double>> ZeroVelocities() const {
    return std::vector<SpatialVelocity<double>>(
        plant_.num_bodies(), SpatialVelocity<double>::Zero());
  }

  static constexpr double kStiffness = 100.0;  // 1/s².
  // Deliberately huge, so that only MaxDisplacementCapsForce (which passes an
  // explicit value) ever reaches the cap.
  static constexpr double kMaxDisplacement = 1e12;  // m.
  static constexpr double kBallMass = 2.0;          // kg.
  static constexpr double kLinkMass = 3.0;          // kg.
  static constexpr double kRobotBallMass = 5.0;     // kg.

  std::shared_ptr<Meshcat> meshcat_;
  SceneGraph<double> scene_graph_;
  MultibodyPlant<double> plant_;
  ModelInstanceIndex robot_;
  const RigidBody<double>* const ball_;
  const RigidBody<double>* const link_;
  const RigidBody<double>* const robot_ball_;
};

// With no active drag, the output force vector is empty.
TEST_F(MeshcatMouseSpringTest, NoDrag) {
  EXPECT_TRUE(
      CalcForces(std::nullopt, DefaultPoses(), ZeroVelocities()).empty());
}

// A drag on the default-instance "ball" body produces a spring force at the
// expected body point, with the expected magnitude.
TEST_F(MeshcatMouseSpringTest, DragBall) {
  // Place the ball at a non-identity pose so the inverse transform matters.
  const RigidTransformd X_WB(RollPitchYawd(0.1, 0.2, 0.3), Vector3d(1, 2, 3));
  auto poses = DefaultPoses();
  poses[ball_->index()] = X_WB;

  const Vector3d anchor(1.2, 2.0, 3.1);  // A point near the ball, in world.
  const Vector3d target(1.5, 2.0, 3.1);  // The cursor target, in world.
  const Meshcat::VirtualSpringKinematics drag{.path = "/drake/visualizer/ball",
                                              .body_point_in_world = anchor,
                                              .target_point_in_world = target};

  const auto forces = CalcForces(drag, poses, ZeroVelocities());
  ASSERT_EQ(forces.size(), 1);
  EXPECT_EQ(forces[0].body_index, ball_->index());
  // The application point, in the body frame.
  EXPECT_TRUE(
      CompareMatrices(forces[0].p_BoBq_B, X_WB.inverse() * anchor, 1e-12));
  // Zero velocity => pure mass-scaled spring force mass*k*(target - anchor),
  // no torque.
  EXPECT_TRUE(CompareMatrices(forces[0].F_Bq_W.translational(),
                              kBallMass * kStiffness * (target - anchor),
                              1e-12));
  EXPECT_TRUE(
      CompareMatrices(forces[0].F_Bq_W.rotational(), Vector3d::Zero(), 1e-12));
}

// Body identification: a dragged Meshcat path resolves to the plant body whose
// scoped scene-tree node names appear, as whole node names, in the path. This
// exercises the full pipeline (SceneGraph frame names -> path map -> matching)
// via CalcForces, covering prefix independence, the longest-match preference,
// a trailing slash, and a variety of non-matches.
TEST_F(MeshcatMouseSpringTest, DragScopedBodyAnyPrefix) {
  struct Case {
    std::string path;
    // The body the drag should resolve to, or nullopt for "no match".
    std::optional<BodyIndex> expected;
  };
  const std::vector<Case> cases = {
      // "robot/link" matches regardless of the visualization-layer prefix and
      // any trailing geometry path -- mirroring the real paths the browser
      // sends for the different MeshcatVisualizer layers: illustration...
      {"/drake/illustration/robot/link/some_geometry", link_->index()},
      // ...proximity (whose geometry name repeats the model scope)...
      {"/drake/proximity/robot/link/robot/Mesh", link_->index()},
      // ...and inertia (which inserts an extra "InertiaVisualizer" node).
      {"/drake/inertia/InertiaVisualizer/robot/link/$inertia", link_->index()},
      // The prefix is irrelevant, even one that no Drake code would produce.
      {"/some/external/viewer/robot/link", link_->index()},

      // A trailing '/' is ignored (not a path we expect to receive, but the
      // match should succeed).
      {"/drake/foo/ball/", ball_->index()},

      // Longest-match preference: "/robot/ball" contains both "ball" and the
      // more-specific "robot/ball"; the match with more node names wins.
      {"/drake/foo/robot/ball", robot_ball_->index()},
      // A different model instance ("robot2") doesn't match "robot/ball", so
      // only the default-instance "ball" matches.
      {"/drake/foo/robot2/ball", ball_->index()},

      // No substring matching: node names must match in their entirety.
      {"/drake/foo/robot/link2", std::nullopt},      // "link2" != "link".
      {"/drake/foo/some_robot/link", std::nullopt},  // "some_robot" != "robot".
      {"/drake/foo/not_a_body", std::nullopt},
  };

  for (const Case& c : cases) {
    SCOPED_TRACE(c.path);
    const Meshcat::VirtualSpringKinematics drag{
        .path = c.path,
        .body_point_in_world = Vector3d::Zero(),
        .target_point_in_world = Vector3d::UnitZ()};
    const auto forces = CalcForces(drag, DefaultPoses(), ZeroVelocities());
    if (c.expected.has_value()) {
      ASSERT_EQ(forces.size(), 1);
      EXPECT_EQ(forces[0].body_index, *c.expected);
    } else {
      EXPECT_TRUE(forces.empty());
    }
  }
}

// Damping opposes the velocity of the attachment point, scaled by mass and
// sqrt(stiffness).
TEST_F(MeshcatMouseSpringTest, Damping) {
  // With the ball at identity and the anchor at Bo, the anchor's velocity
  // equals the body's translational velocity.
  const Meshcat::VirtualSpringKinematics drag{
      .path = "/drake/visualizer/ball",
      .body_point_in_world = Vector3d::Zero(),
      .target_point_in_world = Vector3d::Zero()};
  auto vels = ZeroVelocities();
  const Vector3d v_WB(0.5, 0.0, 0.0);
  vels[ball_->index()] = SpatialVelocity<double>(Vector3d::Zero(), v_WB);

  const auto forces = CalcForces(drag, DefaultPoses(), vels);
  ASSERT_EQ(forces.size(), 1);
  const double expected_damping = kBallMass * std::sqrt(kStiffness);
  EXPECT_TRUE(CompareMatrices(forces[0].F_Bq_W.translational(),
                              -expected_damping * v_WB, 1e-12));
}

// The spring's displacement, and therefore the force, is capped at
// max_displacement.
TEST_F(MeshcatMouseSpringTest, MaxDisplacementCapsForce) {
  // Pick an arbitrary maximum displacement that is unlikely to be a default
  // value.
  constexpr double max_displacement = 0.175;  // m.
  const Vector3d anchor = Vector3d::Zero();
  // Uncapped, this displacement would be 1000 m.
  const Vector3d target(1000.0, 0.0, 0.0);
  const Meshcat::VirtualSpringKinematics drag{.path = "/drake/visualizer/ball",
                                              .body_point_in_world = anchor,
                                              .target_point_in_world = target};

  const auto forces =
      CalcForces(drag, DefaultPoses(), ZeroVelocities(), max_displacement);
  ASSERT_EQ(forces.size(), 1);
  // The displacement is capped to max_displacement along the (unchanged) pull
  // direction, so the force is mass * stiffness * max_displacement.
  EXPECT_TRUE(CompareMatrices(forces[0].F_Bq_W.translational(),
                              kBallMass * kStiffness * max_displacement *
                                  (target - anchor).normalized(),
                              1e-12));
}

// The output port reports no force when Meshcat reports no drag. (The rest of
// the port's calculation is the force computation tested above.)
TEST_F(MeshcatMouseSpringTest, OutputPort) {
  ASSERT_FALSE(meshcat_->GetVirtualSpringKinematics().has_value());
  MeshcatMouseSpring spring(meshcat_, &plant_, scene_graph_, kStiffness);
  auto context = spring.CreateDefaultContext();
  spring.get_body_poses_input_port().FixValue(context.get(), DefaultPoses());
  spring.get_body_spatial_velocities_input_port().FixValue(context.get(),
                                                           ZeroVelocities());
  EXPECT_TRUE(
      spring.get_applied_spatial_force_output_port()
          .Eval<std::vector<ExternallyAppliedSpatialForce<double>>>(*context)
          .empty());
}

// Construction precondition checks.
TEST_F(MeshcatMouseSpringTest, ConstructorErrors) {
  DRAKE_EXPECT_THROWS_MESSAGE(
      MeshcatMouseSpring(meshcat_, &plant_, scene_graph_, -1.0 /* stiffness */),
      ".*stiffness.*");
  DRAKE_EXPECT_THROWS_MESSAGE(
      MeshcatMouseSpring(meshcat_, &plant_, scene_graph_, kStiffness,
                         0.0 /* max_displacement */),
      ".*max_displacement.*");
  DRAKE_EXPECT_THROWS_MESSAGE(
      MeshcatMouseSpring(meshcat_, &plant_, scene_graph_, kStiffness,
                         -1.0 /* max_displacement */),
      ".*max_displacement.*");
  DRAKE_EXPECT_THROWS_MESSAGE(
      MeshcatMouseSpring(meshcat_, &plant_, scene_graph_, kStiffness,
                         std::numeric_limits<double>::infinity()),
      ".*max_displacement.*");
  MultibodyPlant<double> unfinalized(0.0);
  DRAKE_EXPECT_THROWS_MESSAGE(
      MeshcatMouseSpring(meshcat_, &unfinalized, scene_graph_),
      ".*is_finalized.*");
  // A finalized plant that was never registered with a SceneGraph has no body
  // frames to read.
  MultibodyPlant<double> no_scene_graph(0.0);
  no_scene_graph.Finalize();
  DRAKE_EXPECT_THROWS_MESSAGE(
      MeshcatMouseSpring(meshcat_, &no_scene_graph, scene_graph_),
      ".*geometry_source_is_registered.*");
}

// A shadow body, which Finalize() adds to break a kinematic loop, shares mass
// properties with its primary link. Normally shadows aren't visible in the
// visualizer so can't be dragged. However, if geometry has been added to a
// shadow then it can be dragged. In that case it should use the _full_
// user-specified mass of the original, unsplit link as its weighting.
GTEST_TEST(MeshcatMouseSpringLoopTest, DragShadowBody) {
  SceneGraph<double> scene_graph;
  MultibodyPlant<double> plant(0.0);
  plant.RegisterAsSourceForSceneGraph(&scene_graph);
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
  ASSERT_EQ(plant.num_bodies(), 4);  // World, A, B, and a shadow.
  const RigidBody<double>& shadow = plant.get_body(BodyIndex(3));
  ASSERT_TRUE(shadow.is_ephemeral());
  const RigidBody<double>& primary = shadow.primary_link();
  ASSERT_NE(&primary, &shadow);

  constexpr double kStiffness = 100.0;  // 1/s².
  MeshcatMouseSpring spring(geometry::GetTestEnvironmentMeshcat(), &plant,
                            scene_graph, kStiffness);
  // The shadow's frame in SceneGraph carries its name, as for any other body.
  const Vector3d anchor(0.1, 0.2, 0.0);
  const Vector3d target(0.4, 0.2, 0.0);
  const Meshcat::VirtualSpringKinematics drag{
      .path = "/drake/visualizer/" + shadow.name(),
      .body_point_in_world = anchor,
      .target_point_in_world = target};
  const std::vector<RigidTransformd> poses(plant.num_bodies(),
                                           RigidTransformd::Identity());
  const std::vector<SpatialVelocity<double>> velocities(
      plant.num_bodies(), SpatialVelocity<double>::Zero());

  const auto forces = MeshcatMouseSpringTester::CalcAppliedSpatialForce(
      spring, drag, poses, velocities);
  ASSERT_EQ(forces.size(), 1);
  EXPECT_EQ(forces[0].body_index, shadow.index());
  EXPECT_TRUE(CompareMatrices(forces[0].p_BoBq_B, anchor, 1e-12));
  EXPECT_TRUE(CompareMatrices(
      forces[0].F_Bq_W.translational(),
      primary.default_mass() * kStiffness * (target - anchor), 1e-12));
}

// A "/" in a body name is replaced by "⌿" (U+233F) in its Meshcat path (as
// MeshcatVisualizer does), so body "a/b" is identified by the single node name
// "a⌿b", and is not confused with body "a".
GTEST_TEST(MeshcatMouseSpringLoopTest, DragBodyWithSlashInName) {
  SceneGraph<double> scene_graph;
  MultibodyPlant<double> plant(0.0);
  plant.RegisterAsSourceForSceneGraph(&scene_graph);
  const RigidBody<double>& body_a = plant.AddRigidBody(
      "a", SpatialInertia<double>::SolidCubeWithMass(1.0, 0.1));
  const RigidBody<double>& body_ab = plant.AddRigidBody(
      "a/b", SpatialInertia<double>::SolidCubeWithMass(1.0, 0.1));
  plant.Finalize();

  MeshcatMouseSpring spring(geometry::GetTestEnvironmentMeshcat(), &plant,
                            scene_graph);
  const std::vector<RigidTransformd> poses(plant.num_bodies(),
                                           RigidTransformd::Identity());
  const std::vector<SpatialVelocity<double>> velocities(
      plant.num_bodies(), SpatialVelocity<double>::Zero());

  struct Case {
    std::string path;
    std::optional<BodyIndex> expected;
  };
  const std::vector<Case> cases = {
      {"/drake/illustration/a\u233Fb/box", body_ab.index()},
      {"/drake/illustration/a/box\u233F1", body_a.index()},
      // The path with a literal "/" doesn't refer to "a/b"; it is a geometry
      // "b" of body "a".
      {"/drake/illustration/a/b", body_a.index()},
      // A replaced "/" never separates node names, so "x⌿a" is not "a".
      {"/drake/illustration/x\u233Fa/box", std::nullopt},
  };
  for (const Case& c : cases) {
    SCOPED_TRACE(c.path);
    const Meshcat::VirtualSpringKinematics drag{
        .path = c.path,
        .body_point_in_world = Vector3d::Zero(),
        .target_point_in_world = Vector3d::UnitZ()};
    const auto forces = MeshcatMouseSpringTester::CalcAppliedSpatialForce(
        spring, drag, poses, velocities);
    if (c.expected.has_value()) {
      ASSERT_EQ(forces.size(), 1);
      EXPECT_EQ(forces[0].body_index, *c.expected);
    } else {
      EXPECT_TRUE(forces.empty());
    }
  }
}

// Bodies "a/b" and "a⌿b" both map to the Meshcat path "a⌿b". A drag on that
// path can't identify a body, so neither body is dragged (and a warning is
// logged); other bodies are unaffected.
GTEST_TEST(MeshcatMouseSpringLoopTest, CollidingBodyPaths) {
  SceneGraph<double> scene_graph;
  MultibodyPlant<double> plant(0.0);
  plant.RegisterAsSourceForSceneGraph(&scene_graph);
  plant.AddRigidBody("a/b",
                     SpatialInertia<double>::SolidCubeWithMass(1.0, 0.1));
  plant.AddRigidBody("a\u233Fb",
                     SpatialInertia<double>::SolidCubeWithMass(1.0, 0.1));
  // A third colliding body ("a/b::" also maps to "a⌿b", because empty path
  // segments are discarded) doesn't reinstate the path.
  plant.AddRigidBody("a/b::",
                     SpatialInertia<double>::SolidCubeWithMass(1.0, 0.1));
  const RigidBody<double>& body_c = plant.AddRigidBody(
      "c", SpatialInertia<double>::SolidCubeWithMass(1.0, 0.1));
  plant.Finalize();

  MeshcatMouseSpring spring(geometry::GetTestEnvironmentMeshcat(), &plant,
                            scene_graph);
  const std::vector<RigidTransformd> poses(plant.num_bodies(),
                                           RigidTransformd::Identity());
  const std::vector<SpatialVelocity<double>> velocities(
      plant.num_bodies(), SpatialVelocity<double>::Zero());
  auto drag_on = [](std::string path) {
    return Meshcat::VirtualSpringKinematics{
        .path = std::move(path),
        .body_point_in_world = Vector3d::Zero(),
        .target_point_in_world = Vector3d::UnitZ()};
  };

  EXPECT_TRUE(MeshcatMouseSpringTester::CalcAppliedSpatialForce(
                  spring, drag_on("/drake/illustration/a\u233Fb/box"), poses,
                  velocities)
                  .empty());
  const auto forces = MeshcatMouseSpringTester::CalcAppliedSpatialForce(
      spring, drag_on("/drake/illustration/c/box"), poses, velocities);
  ASSERT_EQ(forces.size(), 1);
  EXPECT_EQ(forces[0].body_index, body_c.index());
}

// When a body with fewer node names ("body") and a more-specific one with more
// node names ("m1/body") both match a path, the one with more node names wins.
GTEST_TEST(FindBodyForPathTest, PrefersMostNodeNames) {
  const BodyIndex unscoped(1);
  const BodyIndex scoped(2);
  const std::map<std::vector<std::string>, BodyIndex> path_to_body = {
      {{"body"}, unscoped},
      {{"m1", "body"}, scoped},
  };

  // Both "body" and "m1/body" match here; the longer one is chosen.
  EXPECT_EQ(internal::FindBodyForPath(path_to_body, "/drake/foo/m1/body"),
            scoped);
  // Only "body" is present here.
  EXPECT_EQ(internal::FindBodyForPath(path_to_body, "/drake/foo/body"),
            unscoped);
  // Neither body matches here.
  EXPECT_EQ(internal::FindBodyForPath(path_to_body, "/drake/foo/m1"),
            std::nullopt);
}

}  // namespace
}  // namespace meshcat
}  // namespace multibody
}  // namespace drake
