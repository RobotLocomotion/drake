/* Tests that mass properties, link kinematics (poses, spatial velocities, and
spatial accelerations), kinetic energy, and the effects of forces applied to
links are identical whether links that are welded together are modeled with
explicit weld joints (unfused) or are fused into a single mobilized body (fused
Mobod). The tests build two identical models that differ only in whether
SetFuseWeldedLinks() is enabled. The last tests check that a weld whose reaction
force is required is never fused. */

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <fmt/format.h>
#include <gtest/gtest.h>

#include "drake/common/eigen_types.h"
#include "drake/common/test_utilities/eigen_matrix_compare.h"
#include "drake/common/test_utilities/expect_throws_message.h"
#include "drake/geometry/proximity_properties.h"
#include "drake/geometry/scene_graph.h"
#include "drake/geometry/shape_specification.h"
#include "drake/math/rigid_transform.h"
#include "drake/math/roll_pitch_yaw.h"
#include "drake/multibody/cenic/cenic_integrator.h"
#include "drake/multibody/plant/externally_applied_spatial_force.h"
#include "drake/multibody/plant/multibody_plant.h"
#include "drake/multibody/tree/acceleration_kinematics_cache.h"
#include "drake/multibody/tree/fixed_offset_frame.h"
#include "drake/multibody/tree/linear_bushing_roll_pitch_yaw.h"
#include "drake/multibody/tree/linear_spring_damper.h"
#include "drake/multibody/tree/multibody_forces.h"
#include "drake/multibody/tree/revolute_joint.h"
#include "drake/multibody/tree/rigid_body.h"
#include "drake/multibody/tree/rotational_inertia.h"
#include "drake/multibody/tree/spatial_inertia.h"
#include "drake/multibody/tree/weld_joint.h"
#include "drake/systems/analysis/simulator.h"
#include "drake/systems/framework/context.h"
#include "drake/systems/framework/diagram.h"
#include "drake/systems/framework/diagram_builder.h"

namespace drake {
namespace multibody {

class MultibodyPlantTester {
 public:
  MultibodyPlantTester() = delete;

  // Provides access to the function CENIC uses to compute acceleration
  // kinematics.
  static void CalcAccelerationKinematicsAndReactionForces(
      const MultibodyPlant<double>& plant,
      const systems::Context<double>& context,
      const MultibodyForces<double>& applied_forces,
      const VectorX<double>& vdot,
      internal::AccelerationKinematicsCache<double>* ac,
      std::vector<SpatialForce<double>>* reaction_forces) {
    plant.CalcAccelerationKinematicsAndReactionForces(
        context, applied_forces, vdot, ac, reaction_forces);
  }
};

namespace {

using Eigen::Vector3d;
using geometry::FramePoseVector;
using math::RigidTransformd;
using math::RollPitchYawd;
using math::RotationMatrixd;
using systems::Context;

// Tolerance for numerical comparisons.
constexpr double kTolerance = 32 * std::numeric_limits<double>::epsilon();

// The fixed orientation of Link3 in Link2 in the test model below.
const RotationMatrixd kR_23 = RotationMatrixd::MakeXRotation(M_PI / 3);

// The fixed pose of Frame3 in Link3 in the test model below.
const RigidTransformd kX_3F(RotationMatrixd::MakeYRotation(M_PI / 5),
                            Vector3d(0.1, 0.2, 0.3));

// Holds one version of the test model, either a model with unfused welds
// or a model with welded links fused onto a mobilized body (fused mobod)
// along with its context, ready for kinematics queries. The plant is connected
// to a SceneGraph in a Diagram so that its geometry ports work.
struct TestModel {
  std::unique_ptr<systems::Diagram<double>> diagram;  // Owns plant, SceneGraph.
  std::unique_ptr<Context<double>> diagram_context;
  MultibodyPlant<double>* plant{};
  Context<double>* context{};  // The plant's context, within diagram_context.
  const RevoluteJoint<double>* revolute{};
  const Link<double>* link1{};
  const Link<double>* link2{};
  const Link<double>* link3{};
  const Link<double>* link4{};
  const Frame<double>* frame3{};  // Fixed to Link3 at pose kX_3F.
};

/* Builds a test model with the topology:

                          Link3
                            ^
                            |             y
                          [weld]          ^
                            |             |
         Link1 --[weld]--> Link2          +----> x
          /                              /
    [revolute z] (angle θ)              z
        /
      World --[weld]--> Link4

Link2 is offset +1 m in x from Link1's frame.
Link3 is offset +1 m in y from Link2's frame and rotated 60° about Link2's x
axis (R₂₃), so that Link3's orientation differs from that of its fused mobod.
Link4 is offset +4 m in x from World frame.
Frame3 is a fixed offset frame on Link3, with a rotation of its own.

The orientations of the links in World are:
  Link1, Link2: Rz(θ)
  Link3:        Rz(θ) R₂₃
  Link4:        identity

The positions of the link origins from World origin Wo, expressed in World are:
  Link1: (0, 0, 0)
  Link2: (cos θ, sin θ, 0)
  Link3: (cos θ − sin θ, sin θ + cos θ, 0)
  Link4: (4, 0, 0)

With fuse_welded_links = false, five mobilized bodies are created,
(World, Link1 via revolute, Link2 via weld, Link3 via weld, Link 4 via weld).
With fuse_welded_links = true two mobilized bodies are created,
(World with link4 and one fused mobilized body with Link1, Link2, Link3).
The plant is continuous unless a nonzero time_step is given. If given,
add_elements is called just before the plant is finalized, to add more elements
(such as force elements, constraints, or geometry) to the model. */
TestModel MakeModel(
    bool fuse_welded_links, double time_step = 0.0,
    const std::function<void(const TestModel&)>& add_elements = nullptr) {
  TestModel m;
  systems::DiagramBuilder<double> builder;
  m.plant = &AddMultibodyPlantSceneGraph(&builder, time_step).plant;
  m.plant->SetFuseWeldedLinks(fuse_welded_links);

  // To facilitate an analytical solution, each link has a trivial inertia,
  // namely a 1 kg solid cube, 0.1 m per side.
  const SpatialInertia<double> M =
      SpatialInertia<double>::SolidCubeWithMass(1.0, 0.1);

  // Add the four links, each in its own model instance so that
  // link->model_instance() uniquely identifies a single link.
  const ModelInstanceIndex inst1 = m.plant->AddModelInstance("Link1");
  const ModelInstanceIndex inst2 = m.plant->AddModelInstance("Link2");
  const ModelInstanceIndex inst3 = m.plant->AddModelInstance("Link3");
  const ModelInstanceIndex inst4 = m.plant->AddModelInstance("Link4");
  m.link1 = &m.plant->AddRigidBody("Link1", inst1, M);
  m.link2 = &m.plant->AddRigidBody("Link2", inst2, M);
  m.link3 = &m.plant->AddRigidBody("Link3", inst3, M);
  m.link4 = &m.plant->AddRigidBody("Link4", inst4, M);

  // Revolute joint (z-axis): World to Link1, with Link1 frame at world frame.
  m.revolute = &m.plant->AddJoint<RevoluteJoint>(
      "revolute", m.plant->world_body(), RigidTransformd{}, *m.link1,
      RigidTransformd{}, Vector3d::UnitZ());

  // Weld Link2 to Link1, with Link2's joint frame offset +1 m in x from Link1.
  const RigidTransformd X_1to2(Vector3d(1.0, 0.0, 0.0));
  m.plant->AddJoint<WeldJoint>("weld12", *m.link1, X_1to2, *m.link2,
                               RigidTransformd{}, RigidTransformd{});

  // Weld Link3 to Link2, with Link3's joint frame offset +1 m in y from Link2.
  // Using y (not x) avoids a linear layout that could mask transform bugs.
  // Link3 is also rotated (about an axis other than the revolute's z axis) so
  // that code using a fused mobod's orientation in place of a follower link's
  // orientation gives wrong answers.
  const RigidTransformd X_2to3(kR_23, Vector3d(0.0, 1.0, 0.0));
  m.plant->AddJoint<WeldJoint>("weld23", *m.link2, X_2to3, *m.link3,
                               RigidTransformd{}, RigidTransformd{});

  // Weld Link4 to World, with Link4's joint frame offset +4 m in x from World.
  const RigidTransformd X_Wto4(Vector3d(4.0, 0.0, 0.0));
  m.plant->AddJoint<WeldJoint>("weldW4", m.plant->world_body(), X_Wto4,
                               *m.link4, RigidTransformd{}, RigidTransformd{});
  m.frame3 = &m.plant->AddFrame(std::make_unique<FixedOffsetFrame<double>>(
      "Frame3", m.link3->body_frame(), kX_3F));
  if (add_elements != nullptr) add_elements(m);
  m.plant->Finalize();
  m.diagram = builder.Build();
  m.diagram_context = m.diagram->CreateDefaultContext();
  m.context = &m.plant->GetMyMutableContextFromRoot(m.diagram_context.get());

  // Sanity check: Both models should have the same number of bodies (links),
  // joints, and number of states (albeit different number of mobilized bodies).
  EXPECT_EQ(m.plant->num_bodies(), 5);      // World + 4 links.
  EXPECT_EQ(m.plant->num_joints(), 4);      // 1 revolute + 3 welds.
  EXPECT_EQ(m.plant->num_positions(), 1);   // 1 revolute angle.
  EXPECT_EQ(m.plant->num_velocities(), 1);  // 1 revolute angular rate.
  const internal::MultibodyTree<double>& tree = GetInternalTree(*m.plant);
  EXPECT_EQ(tree.num_mobods(), fuse_welded_links ? 2 : 5);
  EXPECT_EQ(tree.num_mobilizers(), fuse_welded_links ? 2 : 5);
  // Note: num_mobilizers() == num_mobods() because the World body gets a dummy
  // weld mobilizer at index 0 to keep mobilizer/body-node indexing identical.

  // Sanity check: Some information in the SpanningForest should be the same,
  // whether or not the welded links are fused.
  const internal::SpanningForest& forest = tree.forest();
  const internal::SpanningForest::Mobod& mobod_0 =
      forest.mobods(internal::MobodIndex(0));
  const internal::SpanningForest::Mobod& mobod_1 =
      forest.mobods(internal::MobodIndex(1));
  EXPECT_TRUE(mobod_0.is_world());      // World is mobod(0) and LinkOrdinal(0).
  EXPECT_TRUE(mobod_1.is_base_body());  // Connects to World via revolute joint.
  EXPECT_EQ(mobod_0.active_link_ordinal(), LinkOrdinal(0));
  EXPECT_EQ(mobod_1.active_link_ordinal(), LinkOrdinal(1));

  // Ensure Mobods (mobilized bodies) have the proper follower link ordinals.
  // Each Mobod should have an active link ordinal. If welded links have
  // been fused, then there are additional follower link ordinals.
  if (fuse_welded_links) {
    EXPECT_EQ(mobod_0.follower_link_ordinals(),
              (std::vector{LinkOrdinal(0), LinkOrdinal(4)}));
    EXPECT_EQ(mobod_1.follower_link_ordinals(),
              (std::vector{LinkOrdinal(1), LinkOrdinal(2), LinkOrdinal(3)}));
  } else {
    EXPECT_EQ(mobod_0.follower_link_ordinals(), (std::vector{LinkOrdinal(0)}));
    EXPECT_EQ(mobod_1.follower_link_ordinals(), (std::vector{LinkOrdinal(1)}));
  }
  return m;
}

/* Verifies the user-facing Joint coordinate accessors for a WeldJoint that is
modeled by a zero-dof mobilizer without fusion, but is unmodeled when its links
are fused into a single Mobod. */
GTEST_TEST(FusedTest, UnmodeledWeldJointCoordinateStarts) {
  const TestModel unfused_model = MakeModel(false);
  const TestModel fused_model = MakeModel(true);

  auto verify_weld_starts = [](const TestModel& model, bool is_fused,
                               int expected_start) {
    const auto& graph = GetInternalTree(*model.plant).graph();
    for (const char* name : {"weld12", "weld23", "weldW4"}) {
      SCOPED_TRACE(fmt::format("{} model, joint {}",
                               is_fused ? "fused" : "unfused", name));
      const auto& weld = model.plant->GetJointByName<WeldJoint>(name);
      const auto& graph_joint = graph.joint_by_index(weld.index());

      // Confirm that the fixtures exercise both the modeled and unmodeled
      // paths. All three welds have the same q and v start within each model.
      EXPECT_EQ(graph_joint.mobod_index().is_valid(), !is_fused);
      EXPECT_EQ(weld.position_start(), expected_start);
      EXPECT_EQ(weld.velocity_start(), expected_start);
    }
  };

  // Without fusion, every modeled zero-dof weld follows the model's single
  // revolute coordinate. With fusion, every unmodeled weld inherits the start
  // of its fused Mobod; both fused Mobods start at zero. This includes weldW4,
  // whose links are fused into the World Mobod.
  verify_weld_starts(unfused_model, false, 1);
  verify_weld_starts(fused_model, true, 0);
}

// Sets the revolute joint angle (q) and angular velocity (v) in the model.
void SetState(const TestModel& m, double angle_rad, double angular_vel) {
  m.revolute->set_angle(m.context, angle_rad);
  m.revolute->set_angular_rate(m.context, angular_vel);
}

/* Tests that link poses and spatial velocities are identical whether welds are
modeled explicitly (unfused) or combined into a fused mobilized body. This
doesn't check that the values are right, just that they match. Other tests
below will check some numerical results. */
GTEST_TEST(FusedTest, LinkKinematicsMatchExplicitWelds) {
  const TestModel unfused_model = MakeModel(false);
  const TestModel fused_model = MakeModel(true);

  // Test at several non-trivial (q, v) configurations.
  const std::vector<std::pair<double, double>> configs = {
      {0.0, 0.0},      {M_PI / 6, 0.5},  {M_PI / 4, -1.2},
      {M_PI / 2, 2.0}, {-M_PI / 3, 0.7},
  };

  for (const auto& [angle, omega] : configs) {
    SetState(unfused_model, angle, omega);
    SetState(fused_model, angle, omega);

    for (const auto& [link_name, unfused_link, fused_link] : std::vector<
             std::tuple<const char*, const Link<double>*, const Link<double>*>>{
             {"Link1", unfused_model.link1, fused_model.link1},
             {"Link2", unfused_model.link2, fused_model.link2},
             {"Link3", unfused_model.link3, fused_model.link3},
             {"Link4", unfused_model.link4, fused_model.link4},
         }) {
      // Compare world poses.
      const RigidTransformd& X_WL_unfused =
          unfused_link->EvalPoseInWorld(*unfused_model.context);
      const RigidTransformd& X_WL_fused =
          fused_link->EvalPoseInWorld(*fused_model.context);

      EXPECT_TRUE(X_WL_unfused.IsNearlyEqualTo(X_WL_fused, kTolerance));

      // Compare world spatial velocities.
      const SpatialVelocity<double>& V_WL_unfused =
          unfused_link->EvalSpatialVelocityInWorld(*unfused_model.context);
      const SpatialVelocity<double>& V_WL_fused =
          fused_link->EvalSpatialVelocityInWorld(*fused_model.context);

      EXPECT_TRUE(CompareMatrices(V_WL_unfused.get_coeffs(),
                                  V_WL_fused.get_coeffs(), kTolerance,
                                  MatrixCompareType::relative));
    }
  }
}

/* Test the pose of each link at the zero configuration. */
GTEST_TEST(FusedTest, ZeroConfigurationPoses) {
  for (bool fuse : {false, true}) {
    SCOPED_TRACE(fuse ? "fused" : "unfused");
    const TestModel m = MakeModel(fuse);
    SetState(m, 0.0, 0.0);

    // Verify Link1 is at World origin, no rotation.
    const RigidTransformd& X_WL1 = m.link1->EvalPoseInWorld(*m.context);
    EXPECT_TRUE(X_WL1.IsNearlyEqualTo(RigidTransformd::Identity(), kTolerance));

    // Verify Link2's position in World is (1, 0, 0), no rotation.
    const RigidTransformd& X_WL2 = m.link2->EvalPoseInWorld(*m.context);
    EXPECT_TRUE(X_WL2.IsNearlyEqualTo(RigidTransformd(Vector3d(1.0, 0.0, 0.0)),
                                      kTolerance));

    // Verify Link3's position in World is (1, 1, 0), rotated by R₂₃.
    const RigidTransformd& X_WL3 = m.link3->EvalPoseInWorld(*m.context);
    EXPECT_TRUE(X_WL3.IsNearlyEqualTo(
        RigidTransformd(kR_23, Vector3d(1.0, 1.0, 0.0)), kTolerance));

    // Verify Link4's position in World is (4, 0, 0), no rotation.
    const RigidTransformd& X_WL4 = m.link4->EvalPoseInWorld(*m.context);
    EXPECT_TRUE(X_WL4.IsNearlyEqualTo(RigidTransformd(Vector3d(4.0, 0.0, 0.0)),
                                      kTolerance));
  }
}

/* Test the pose of each link when Link1 is rotated 90°. */
GTEST_TEST(FusedTest, NinetyDegreePoses) {
  for (bool fuse : {false, true}) {
    SCOPED_TRACE(fuse ? "fused" : "unfused");
    const TestModel m = MakeModel(fuse);
    SetState(m, M_PI / 2, 0.0);

    // Link2 shares Link1's 90° z-rotation; Link3 is further rotated by R₂₃.
    const math::RotationMatrixd R_W90z =
        math::RotationMatrixd::MakeZRotation(M_PI / 2);

    // Verify Link1 has a 90° z-rotation relative to World
    // and Link1's origin is at World origin.
    const RigidTransformd& X_WL1 = m.link1->EvalPoseInWorld(*m.context);
    EXPECT_TRUE(X_WL1.IsNearlyEqualTo(RigidTransformd(R_W90z, Vector3d::Zero()),
                                      kTolerance));

    // Link2's origin is (1, 0, 0) along Link1's +x direction. Link1's +x
    // direction points in World's +y direction due to the 90° z-rotation, so
    // verify Link2's origin in World is (0, 1, 0).
    const RigidTransformd& X_WL2 = m.link2->EvalPoseInWorld(*m.context);
    EXPECT_TRUE(X_WL2.IsNearlyEqualTo(
        RigidTransformd(R_W90z, Vector3d(0.0, 1.0, 0.0)), kTolerance));

    // Link3's origin is 1 m along Link2's y-axis. After 90° rotation, Link2's
    // y-axis points in World -x, so Link3 is at (0,1,0) + (-1,0,0) = (-1,1,0).
    const RigidTransformd& X_WL3 = m.link3->EvalPoseInWorld(*m.context);
    EXPECT_TRUE(X_WL3.IsNearlyEqualTo(
        RigidTransformd(R_W90z * kR_23, Vector3d(-1.0, 1.0, 0.0)), kTolerance));

    // Verify Link4's position in World is (4, 0, 0), no rotation.
    const RigidTransformd& X_WL4 = m.link4->EvalPoseInWorld(*m.context);
    EXPECT_TRUE(X_WL4.IsNearlyEqualTo(RigidTransformd(Vector3d(4.0, 0.0, 0.0)),
                                      kTolerance));
  }
}

/* Verify that the geometry pose output port reports each link's own pose
X_WL, regardless of whether welded links are fused. With fusion, Link2 and
Link3 are followers on Link1's Mobod and Link4 is a follower on the World
Mobod, so their poses differ from their Mobods' poses. (The link poses
themselves are verified in the NinetyDegreePoses test above.) */
GTEST_TEST(FusedTest, GeometryPoseOutput) {
  for (bool fuse : {false, true}) {
    SCOPED_TRACE(fuse ? "fused" : "unfused");
    const TestModel m = MakeModel(fuse);
    SetState(m, M_PI / 2, 0.0);

    const auto& X_WG_all =
        m.plant->get_geometry_pose_output_port().Eval<FramePoseVector<double>>(
            *m.context);
    EXPECT_EQ(X_WG_all.size(), 4);  // World isn't reported.

    for (const Link<double>* link : {m.link1, m.link2, m.link3, m.link4}) {
      SCOPED_TRACE(link->name());
      const RigidTransformd& X_WG =
          X_WG_all.value(m.plant->GetBodyFrameIdOrThrow(link->index()));
      EXPECT_TRUE(
          X_WG.IsNearlyEqualTo(link->EvalPoseInWorld(*m.context), kTolerance));
    }
  }
}

/* Verify relative orientations of frames, regardless of whether welded links
are fused. With fusion, Link3 is a follower link whose orientation differs from
that of its mobod, so a frame on Link3 must be located via the mobod, not via
Link3 itself. */
GTEST_TEST(FusedTest, RelativeRotationMatrix) {
  const TestModel unfused_model = MakeModel(false);
  const TestModel fused_model = MakeModel(true);

  // The frames of interest in each model: World, Link1 (a fused mobod's active
  // link), Link3 and Frame3 (follower link and a frame on it), and Link4 (a
  // link fused onto World).
  auto frames_of = [](const TestModel& m) {
    return std::vector<const Frame<double>*>{
        &m.plant->world_frame(), &m.link1->body_frame(), &m.link3->body_frame(),
        m.frame3, &m.link4->body_frame()};
  };
  const std::vector<const Frame<double>*> unfused_frames =
      frames_of(unfused_model);
  const std::vector<const Frame<double>*> fused_frames = frames_of(fused_model);

  for (const double angle : {0.0, M_PI / 6, -M_PI / 3}) {
    SCOPED_TRACE(fmt::format("angle = {}", angle));
    SetState(unfused_model, angle, 0.0);
    SetState(fused_model, angle, 0.0);

    // Check some analytic orientations in World.
    const RotationMatrixd R_WL3_expected =
        RotationMatrixd::MakeZRotation(angle) * kR_23;
    const RotationMatrixd R_WF3_expected = R_WL3_expected * kX_3F.rotation();
    for (const TestModel* m : {&unfused_model, &fused_model}) {
      EXPECT_TRUE(m->link3->body_frame()
                      .CalcRotationMatrixInWorld(*m->context)
                      .IsNearlyEqualTo(R_WL3_expected, kTolerance));
      EXPECT_TRUE(m->frame3->CalcRotationMatrixInWorld(*m->context)
                      .IsNearlyEqualTo(R_WF3_expected, kTolerance));
    }

    // Every pair of frames gives the same relative orientation in the two
    // models, and it agrees with the rotational part of the relative pose.
    for (int i = 0; i < ssize(fused_frames); ++i) {
      for (int j = 0; j < ssize(fused_frames); ++j) {
        const Frame<double>& frame_F = *fused_frames[i];
        const Frame<double>& frame_G = *fused_frames[j];
        SCOPED_TRACE(fmt::format("R_{}_{}", frame_F.name(), frame_G.name()));
        const RotationMatrixd R_FG_unfused =
            unfused_model.plant->CalcRelativeRotationMatrix(
                *unfused_model.context, *unfused_frames[i], *unfused_frames[j]);
        const RotationMatrixd R_FG_fused =
            fused_model.plant->CalcRelativeRotationMatrix(*fused_model.context,
                                                          frame_F, frame_G);
        EXPECT_TRUE(R_FG_fused.IsNearlyEqualTo(R_FG_unfused, kTolerance));
        EXPECT_TRUE(R_FG_fused.IsNearlyEqualTo(
            fused_model.plant
                ->CalcRelativeTransform(*fused_model.context, frame_F, frame_G)
                .rotation(),
            kTolerance));
      }
    }
  }
}

/* Verify spatial velocities for individual links, regardless of whether
welded links are fused. */
GTEST_TEST(FusedTest, SpatialVelocities) {
  const double angle = M_PI / 4;
  const double omega = 2.0;

  for (bool fuse : {false, true}) {
    SCOPED_TRACE(fuse ? "fused" : "unfused");
    const TestModel m = MakeModel(fuse);
    SetState(m, angle, omega);

    // Link2 and Link3 share Link1's angular velocity in world of ω * ẑ.
    const Vector3d w_expected = omega * Vector3d::UnitZ();
    for (const Link<double>* link : {m.link1, m.link2, m.link3}) {
      const SpatialVelocity<double>& V_WL =
          link->EvalSpatialVelocityInWorld(*m.context);
      EXPECT_TRUE(CompareMatrices(V_WL.rotational(), w_expected, kTolerance,
                                  MatrixCompareType::relative));
    }

    // Verify that the translational velocity of L1o (Link1's origin) in World
    // is zero (L1o is at World origin).
    const SpatialVelocity<double>& V_WL1o =
        m.link1->EvalSpatialVelocityInWorld(*m.context);
    EXPECT_TRUE(CompareMatrices(V_WL1o.translational(), Vector3d::Zero(),
                                kTolerance, MatrixCompareType::relative));

    // Verify that the translational velocity of L2o (Link2's origin) in World
    // is ω × p_WL2o.
    // p_WL2o = R_W_L1 * [1, 0, 0] = [cos θ, sin θ, 0].
    // v_WL2o = ω ẑ × [cos θ, sin θ, 0] = ω[-sin θ, cos θ, 0].
    const Vector3d v_WL2o_expected =
        omega * Vector3d(-std::sin(angle), std::cos(angle), 0.0);
    const SpatialVelocity<double>& V_WL2o =
        m.link2->EvalSpatialVelocityInWorld(*m.context);
    EXPECT_TRUE(CompareMatrices(V_WL2o.translational(), v_WL2o_expected,
                                kTolerance, MatrixCompareType::relative));

    // Verify that the translational velocity of L3o (Link3's origin) in World
    // is ω × p_WL3o.
    // p_WL3o = R_WL1 * [1,0,0] + R_WL1 * [0,1,0]
    //        = [cos θ - sin θ, sin θ + cos θ, 0].
    // v_WL3o = ω ẑ × p_WL3o
    //        = ω ẑ × [cos θ - sin θ, sin θ + cos θ, 0]
    //        = ω[-(sin θ + cos θ), cos θ - sin θ, 0].
    const Vector3d v_WL3o_expected =
        omega * Vector3d(-(std::sin(angle) + std::cos(angle)),
                         std::cos(angle) - std::sin(angle), 0.0);
    const SpatialVelocity<double>& V_WL3o =
        m.link3->EvalSpatialVelocityInWorld(*m.context);
    EXPECT_TRUE(CompareMatrices(V_WL3o.translational(), v_WL3o_expected,
                                kTolerance, MatrixCompareType::relative));

    // Verify Link4's is welded to World (zero spatial velocity).
    const SpatialVelocity<double>& V_WL4o =
        m.link4->EvalSpatialVelocityInWorld(*m.context);
    EXPECT_TRUE(CompareMatrices(V_WL4o.translational(), Vector3d::Zero(),
                                kTolerance, MatrixCompareType::relative));
  }
}

/* Verify that the spatial inertia for fused mobod Link123 (with links 1, 2, 3)
matches the sum of spatial inertias for unfused links 1, 2, 3. Next, ensure
spatial inertia for each of the follower links in a fused mobod are computed
correctly. Lastly, the 1x1 mass matrix for this 1-DOF model directly depends on
the spatial inertia of Link123, so we also verify:
  (a) The mass matrix is identical between the unfused and fused
      models at several configurations.
  (b) The mass matrix matches the analytically computed value.

Similarly, verify spatial momentum calculations.

Analytical derivation for spatial inertia.
---------------------
The model has 4 links, Linki (i=1,2,3,4), each a 1 kg solid cube of side 0.1 m.
Links 1,2,3 are welded together and are connected to World via a revolute joint
(z-axis at World origin). Link4 is welded directly to World. The link body-frame
origins are coincident with their associated centers of mass, located with:
 Link1 origin from World origin: p₁ = (0, 0, 0) expressed in World.
 Link2 origin from Link1 origin: p₂ = (1, 0, 0) expressed in Link1.
 Link3 origin from Link1 origin: p₃ = (1, 1, 0) expressed in Link1.
 Link4 origin from World origin: p₄ = (4, 0, 0) expressed in World.

For a solid cube of mass m and side a, its moment of inertia about any axis
through its COM is m*a²/6. The parallel axis theorem calculates each cube's
moment of inertia about the revolute's z-axis via: Iᵢ = m*a²/6 + m*(dᵢ)²,
where dᵢ (i=1,2,3) is the distance between each cube's COM and the revolute's
z-axis. Iᵢ is independent of joint angle because the links are welded together.
Link3's rotation R₂₃ doesn't change I₃ because a cube's central inertia is the
same about every axis.

 Link1: I₁ = 1*(0.1)²/6 + 1*0²    = 1/600 + 0   (d² = 0)
 Link2: I₂ = 1*(0.1)²/6 + 1*1²    = 1/600 + 1   (d² = 1)
 Link3: I₃ = 1*(0.1)²/6 + 1*√2²   = 1/600 + 2   (d² = 2)
 Total: Iₜ = 3/600 + 3 = 1/200 + 3 = 3.005 kg·m² */
GTEST_TEST(FusedTest, CompositeSpatialInertia) {
  const TestModel unfused_model = MakeModel(false);
  const TestModel fused_model = MakeModel(true);

  const double m = 1.0, a = 0.1;  // mass m and side-length a of solid cubes.
  // Each plant must be queried with a frame it owns (see #22636).
  const Frame<double>& world_frame = unfused_model.plant->world_frame();
  const Frame<double>& fused_world_frame = fused_model.plant->world_frame();
  const Link<double>* unfused_links[] = {
      unfused_model.link1, unfused_model.link2, unfused_model.link3,
      unfused_model.link4};
  const Link<double>* fused_links[] = {fused_model.link1, fused_model.link2,
                                       fused_model.link3, fused_model.link4};

  // Note: The mass matrix is configuration-independent for this model (see
  // above), but we check at several angles to guard against future changes.
  // Note: Use a non-zero angular velocity so spatial momentum is non-trivial.
  const std::vector<double> angles = {0.0, M_PI / 6, M_PI / 4, -M_PI / 3};
  for (double angle : angles) {
    SCOPED_TRACE(fmt::format("angle = {}", angle));
    SetState(unfused_model, angle, 2.0 /* rad/s */);
    SetState(fused_model, angle, 2.0 /* rad/s */);

    // Verify Link123's summed spatial inertia does not depend on fused links.
    SpatialInertia<double> M_UWo_W = unfused_model.plant->CalcSpatialInertia(
        *unfused_model.context, world_frame,
        {unfused_model.link1->index(), unfused_model.link2->index(),
         unfused_model.link3->index()});
    SpatialInertia<double> M_FWo_W = fused_model.plant->CalcSpatialInertia(
        *fused_model.context, fused_world_frame,
        {fused_model.link1->index(), fused_model.link2->index(),
         fused_model.link3->index()});
    EXPECT_TRUE(CompareMatrices(M_UWo_W.CopyToFullMatrix6(),
                                M_FWo_W.CopyToFullMatrix6(), kTolerance,
                                MatrixCompareType::relative));

    // Verify Link123's summed spatial momentum does not depend on fused links.
    const Vector3d p_WoP_W(1.1, -2.3, 4.2);
    SpatialMomentum<double> L_WUP_W =
        unfused_model.plant->CalcSpatialMomentumInWorldAboutPoint(
            *unfused_model.context,
            {unfused_model.link1->model_instance(),
             unfused_model.link2->model_instance(),
             unfused_model.link3->model_instance()},
            p_WoP_W);
    SpatialMomentum<double> L_WFP_W =
        fused_model.plant->CalcSpatialMomentumInWorldAboutPoint(
            *fused_model.context,
            {fused_model.link1->model_instance(),
             fused_model.link2->model_instance(),
             fused_model.link3->model_instance()},
            p_WoP_W);
    EXPECT_TRUE(CompareMatrices(L_WUP_W.get_coeffs(), L_WFP_W.get_coeffs(),
                                kTolerance, MatrixCompareType::relative));

    // Verify system's spatial momentum does not depend on fused links.
    L_WUP_W = unfused_model.plant->CalcSpatialMomentumInWorldAboutPoint(
        *unfused_model.context, p_WoP_W);
    L_WFP_W = fused_model.plant->CalcSpatialMomentumInWorldAboutPoint(
        *fused_model.context, p_WoP_W);
    EXPECT_TRUE(CompareMatrices(L_WUP_W.get_coeffs(), L_WFP_W.get_coeffs(),
                                kTolerance, MatrixCompareType::relative));

    // Ensure that individual link spatial inertias and spatial momentum are
    // accurately calculated, regardless of whether they were fused.
    for (int i = 0; i < 4; ++i) {
      const Link<double>* unfused_linki = unfused_links[i];
      const Link<double>* fused_linki = fused_links[i];
      M_UWo_W = unfused_model.plant->CalcSpatialInertia(
          *unfused_model.context, world_frame, {unfused_linki->index()});
      M_FWo_W = fused_model.plant->CalcSpatialInertia(
          *fused_model.context, fused_world_frame, {fused_linki->index()});
      EXPECT_TRUE(CompareMatrices(M_UWo_W.CopyToFullMatrix6(),
                                  M_FWo_W.CopyToFullMatrix6(), kTolerance,
                                  MatrixCompareType::relative));

      // Verify individual links' spatial momentum do not depend on fused links.
      L_WUP_W = unfused_model.plant->CalcSpatialMomentumInWorldAboutPoint(
          *unfused_model.context, {unfused_linki->model_instance()}, p_WoP_W);
      L_WFP_W = fused_model.plant->CalcSpatialMomentumInWorldAboutPoint(
          *fused_model.context, {fused_linki->model_instance()}, p_WoP_W);
      EXPECT_TRUE(CompareMatrices(L_WUP_W.get_coeffs(), L_WFP_W.get_coeffs(),
                                  kTolerance, MatrixCompareType::relative));

      // Since link4 is welded to world, special-case calculations are used. For
      // this special case, also compare link4 results to an analytical value.
      if (i == 3) {
        const Vector3d p_WoL4o_W(4.0, 0.0, 0.0);
        SpatialInertia<double> M_L4Wo_W_expected =
            SpatialInertia<double>::SolidCubeWithMass(m, a).Shift(-p_WoL4o_W);
        EXPECT_TRUE(CompareMatrices(M_L4Wo_W_expected.CopyToFullMatrix6(),
                                    M_FWo_W.CopyToFullMatrix6(), kTolerance,
                                    MatrixCompareType::relative));

        // Link4's spatial momentum should always be zero (welded to ground).
        EXPECT_TRUE(CompareMatrices(L_WFP_W.get_coeffs(),
                                    Vector6<double>::Zero(), kTolerance,
                                    MatrixCompareType::relative));
      }
    }

    // Ensure the mass matrix does not depend on welded links being combined.
    MatrixX<double> M_unfused(1, 1), M_fused(1, 1);
    unfused_model.plant->CalcMassMatrix(*unfused_model.context, &M_unfused);
    fused_model.plant->CalcMassMatrix(*fused_model.context, &M_fused);
    EXPECT_TRUE(CompareMatrices(M_unfused, M_fused, kTolerance,
                                MatrixCompareType::relative));

    // Ensure the mass matrix matches the analytical value.
    const double Izz = m * a * a / 6.0;  // Izz of one cube about its COM.
    const double M_expected = (Izz + m * 0.0) +  // Link1: d² = 0
                              (Izz + m * 1.0) +  // Link2: d² = 1² = 1
                              (Izz + m * 2.0);   // Link3: d² = √2² = 2
    EXPECT_NEAR(M_fused(0, 0), M_expected, kTolerance);

    // Ensure spatial momentum does not depend on fused welded links.
    // Also, use an "about-point" P which is not coincident with Wo.
    const SpatialMomentum<double> L_unfused =
        unfused_model.plant->CalcSpatialMomentumInWorldAboutPoint(
            *unfused_model.context, p_WoP_W);

    // Test the function for the entire system's spatial momentum in world.
    const SpatialMomentum<double> L_fused =
        fused_model.plant->CalcSpatialMomentumInWorldAboutPoint(
            *fused_model.context, p_WoP_W);
    EXPECT_TRUE(CompareMatrices(L_unfused.get_coeffs(), L_fused.get_coeffs(),
                                kTolerance, MatrixCompareType::relative));
  }
}

/* Tests that kinetic energy does not depend on whether welded links are fused.
When fused, Link1, Link2, and Link3 follow a single Mobod whose spatial inertia
includes all three links, and Link4 follows World. So that Mobod's kinetic
energy must be counted once (not once per link) and Link4 (which does not
move in World) contributes no kinetic energy. The links rotate together about
the revolute's z axis, so KE = ½ Iₜ θ̇², with Iₜ = 3.005 kg·m² as derived above
for the CompositeSpatialInertia test. */
GTEST_TEST(FusedTest, KineticEnergy) {
  const TestModel unfused_model = MakeModel(false);
  const TestModel fused_model = MakeModel(true);

  const double m = 1.0, a = 0.1;  // mass m and side-length a of solid cubes.
  const double Izz = m * a * a / 6.0;  // Izz of one cube about its COM.
  const double I_total = 3 * Izz + m * (0.0 + 1.0 + 2.0);  // dᵢ² = 0, 1, 2
  const double theta_dot = 2.0;                            // rad/s
  const double ke_expected = 0.5 * I_total * theta_dot * theta_dot;

  const std::vector<double> angles = {0.0, M_PI / 6, -M_PI / 3};
  for (double angle : angles) {
    SCOPED_TRACE(fmt::format("angle = {}", angle));
    SetState(unfused_model, angle, theta_dot);
    SetState(fused_model, angle, theta_dot);
    EXPECT_NEAR(unfused_model.plant->CalcKineticEnergy(*unfused_model.context),
                ke_expected, kTolerance * ke_expected);
    EXPECT_NEAR(fused_model.plant->CalcKineticEnergy(*fused_model.context),
                ke_expected, kTolerance * ke_expected);
  }
}

/* Tests the bias forces Fb_Bo_W that CalcDynamicBiasForces() computes for each
Mobod B (the Fb_Bo_W in F_BBo_W = M_Bo_W A_WB + Fb_Bo_W).

When not fused, each link is its own Mobod, with its center of mass at Bo and an
isotropic central inertia, so every Fb_Bo_W is zero.

When fused, Link1, Link2, and Link3 follow a single Mobod whose spatial inertia
includes all three links. B rotates about the revolute's z axis, so its bias
force is the centripetal force on the composite's center of mass Bcm, with no
moment about Bo (Bcm is in the plane of rotation):
  Fb_Bo_W = [0₃, m ω×(ω×p_BoBcm_W)] = [0₃, -m θ̇² p_BoBcm_W]
where m = 3 kg and p_BoBcm_W = Rz_WB(θ) (2/3, 1/3, 0).

World doesn't move, so it has no bias force. Its entry should be set to NaN. */
GTEST_TEST(FusedTest, DynamicBiasForces) {
  const TestModel unfused_model = MakeModel(false);
  const TestModel fused_model = MakeModel(true);
  const internal::MobodIndex world_mobod = internal::world_mobod_index();
  const internal::MobodIndex fused_mobod(1);

  const double m = 3.0;          // kg, three 1 kg cubes.
  const double theta_dot = 2.0;  // rad/s

  // Returns every Mobod's bias force, indexed by MobodIndex. The output starts
  // out filled with a recognizable value so we can see what gets written.
  const SpatialForce<double> kUnwritten(Vector3d::Constant(7.0),
                                        Vector3d::Constant(7.0));
  auto calc_bias_forces = [&kUnwritten](const TestModel& model) {
    const internal::MultibodyTree<double>& tree = GetInternalTree(*model.plant);
    std::vector<SpatialForce<double>> Fb_Bo_W_all(tree.num_mobods(),
                                                  kUnwritten);
    tree.CalcDynamicBiasForces(*model.context, &Fb_Bo_W_all);
    return Fb_Bo_W_all;
  };
  auto is_all_nan = [](const SpatialForce<double>& F) {
    return F.get_coeffs().array().isNaN().all();
  };

  const std::vector<double> angles = {0.0, M_PI / 6, -M_PI / 3};
  for (double angle : angles) {
    SCOPED_TRACE(fmt::format("angle = {}", angle));
    SetState(unfused_model, angle, theta_dot);
    SetState(fused_model, angle, theta_dot);

    const std::vector<SpatialForce<double>> Fb_unfused =
        calc_bias_forces(unfused_model);
    ASSERT_EQ(ssize(Fb_unfused), 5);  // World and the four links.
    EXPECT_TRUE(is_all_nan(Fb_unfused[world_mobod]));
    for (int b = 1; b < ssize(Fb_unfused); ++b) {
      EXPECT_TRUE(CompareMatrices(Fb_unfused[b].get_coeffs(),
                                  Vector6<double>::Zero(), kTolerance));
    }

    const std::vector<SpatialForce<double>> Fb_fused =
        calc_bias_forces(fused_model);
    ASSERT_EQ(ssize(Fb_fused), 2);  // World and the Link1-2-3 composite.
    EXPECT_TRUE(is_all_nan(Fb_fused[world_mobod]));
    const Vector3d p_BoBcm_W =
        RotationMatrixd::MakeZRotation(angle) * Vector3d(2.0, 1.0, 0.0) / 3.0;
    const SpatialForce<double> Fb_Bo_W_expected(
        Vector3d::Zero(), -m * theta_dot * theta_dot * p_BoBcm_W);
    EXPECT_TRUE(CompareMatrices(Fb_fused[fused_mobod].get_coeffs(),
                                Fb_Bo_W_expected.get_coeffs(),
                                16 * kTolerance));
  }
}

/* Tests that forward dynamics (the Articulated Body Algorithm) computes the
spatial acceleration A_WL of every link, whether or not welded links are fused.
When fused, Link2 and Link3 are followers on Link1's Mobod B, so their
accelerations must be shifted from A_WB, and Link4 is a follower on the World
Mobod so its acceleration is always zero.

A generalized force τ is applied at the revolute joint. Gravity (along -z) and
the centripetal forces both act through the revolute's z axis, so they have no
moment about it, and θ̈ = τ/Iₜ with Iₜ = 3.005 kg·m² as derived above for the
CompositeSpatialInertia test. The origin Lo of each moving link is at a fixed
distance from the z axis, at p_WoLo_W in the x-y plane, so
  A_WLo_W = [θ̈ ẑ, θ̈ ẑ × p_WoLo_W − θ̇² p_WoLo_W]
where the second term of the translational acceleration is the centripetal
acceleration. We use nonzero θ̇ so that it isn't zero. */
GTEST_TEST(FusedTest, ForwardDynamicsLinkAccelerations) {
  const TestModel unfused_model = MakeModel(false);
  const TestModel fused_model = MakeModel(true);

  const double m = 1.0, a = 0.1;  // mass m and side-length a of solid cubes.
  const double Izz = m * a * a / 6.0;  // Izz of one cube about its COM.
  const double I_total = 3 * Izz + m * (0.0 + 1.0 + 2.0);  // dᵢ² = 0, 1, 2
  const double tau = 1.5;                                  // N⋅m
  const double theta_ddot = tau / I_total;
  for (const TestModel* model : {&unfused_model, &fused_model}) {
    model->plant->get_applied_generalized_force_input_port().FixValue(
        model->context, Vector1d(tau));
  }

  const std::vector<std::pair<double, double>> configs = {
      {0.0, 0.0}, {M_PI / 6, 0.5}, {M_PI / 4, -1.2}, {-M_PI / 3, 2.0}};
  for (const auto& [angle, theta_dot] : configs) {
    SCOPED_TRACE(fmt::format("angle = {}, theta_dot = {}", angle, theta_dot));
    SetState(unfused_model, angle, theta_dot);
    SetState(fused_model, angle, theta_dot);

    // Returns A_WLo_W for a link whose origin is at p_WoLo_W.
    auto calc_A_WLo_W = [&](const Vector3d& p_WoLo_W) {
      const Vector3d z = Vector3d::UnitZ();
      return SpatialAcceleration<double>(
          theta_ddot * z,
          theta_ddot * z.cross(p_WoLo_W) - theta_dot * theta_dot * p_WoLo_W);
    };
    const double c = std::cos(angle), s = std::sin(angle);
    const SpatialAcceleration<double> A_WL_expected[] = {
        calc_A_WLo_W(Vector3d::Zero()),             // Link1
        calc_A_WLo_W(Vector3d(c, s, 0.0)),          // Link2
        calc_A_WLo_W(Vector3d(c - s, s + c, 0.0)),  // Link3
        SpatialAcceleration<double>::Zero()};       // Link4

    for (const TestModel* model : {&unfused_model, &fused_model}) {
      const bool is_fused = model == &fused_model;
      SCOPED_TRACE(is_fused ? "fused" : "unfused");
      const internal::AccelerationKinematicsCache<double>& ac =
          model->plant->EvalForwardDynamics(*model->context);
      EXPECT_NEAR(ac.get_vdot()[0], theta_ddot, kTolerance);

      const Link<double>* links[] = {model->link1, model->link2, model->link3,
                                     model->link4};
      for (int i = 0; i < 4; ++i) {
        const Link<double>& link = *links[i];
        SCOPED_TRACE(link.name());
        const SpatialAcceleration<double>& A_WL = ac.get_A_WL(link.ordinal());
        EXPECT_TRUE(CompareMatrices(A_WL.get_coeffs(),
                                    A_WL_expected[i].get_coeffs(), kTolerance,
                                    MatrixCompareType::relative));

        // When not fused, every link is the active link of its own Mobod. When
        // fused, only Link1 is.
        if (!is_fused || &link == model->link1) {
          EXPECT_EQ(A_WL.get_coeffs(),
                    ac.get_A_WB(link.mobod_index()).get_coeffs());
        }
      }
    }
  }
}

/* In a model with no fused links, every link is the active link of its own
Mobod, so its spatial acceleration A_WL must equal its Mobod's A_WB. */
void ExpectUnfusedLinkAccelerations(
    const TestModel& unfused_model,
    const internal::AccelerationKinematicsCache<double>& ac) {
  for (const Link<double>* link : {unfused_model.link1, unfused_model.link2,
                                   unfused_model.link3, unfused_model.link4}) {
    SCOPED_TRACE(link->name());
    // CompareMatrices() treats NaN as equal to NaN, so make sure the reference
    // value is a number.
    const SpatialAcceleration<double>& A_WB = ac.get_A_WB(link->mobod_index());
    ASSERT_FALSE(A_WB.get_coeffs().hasNaN());
    EXPECT_TRUE(CompareMatrices(ac.get_A_WL(link->ordinal()).get_coeffs(),
                                A_WB.get_coeffs()));
  }
}

/* Expects each link's spatial acceleration A_WL in the fused model's cache to
match that link's A_WL in the unfused model's cache. */
void ExpectSameLinkAccelerations(
    const TestModel& unfused_model,
    const internal::AccelerationKinematicsCache<double>& unfused_ac,
    const TestModel& fused_model,
    const internal::AccelerationKinematicsCache<double>& fused_ac) {
  ExpectUnfusedLinkAccelerations(unfused_model, unfused_ac);
  EXPECT_TRUE(CompareMatrices(fused_ac.get_vdot(), unfused_ac.get_vdot(),
                              kTolerance, MatrixCompareType::relative));
  const std::pair<const Link<double>*, const Link<double>*> links[] = {
      {unfused_model.link1, fused_model.link1},
      {unfused_model.link2, fused_model.link2},
      {unfused_model.link3, fused_model.link3},
      {unfused_model.link4, fused_model.link4}};
  for (const auto& [unfused_link, fused_link] : links) {
    SCOPED_TRACE(fused_link->name());
    EXPECT_TRUE(CompareMatrices(
        fused_ac.get_A_WL(fused_link->ordinal()).get_coeffs(),
        unfused_ac.get_A_WL(unfused_link->ordinal()).get_coeffs(), kTolerance,
        MatrixCompareType::relative));
  }
}

/* The test above covers the Articulated Body Algorithm. The next three tests
cover the other paths that compute acceleration kinematics, each of which must
also fill in A_WL for every link. They use a nonzero θ̇ so that the centripetal
terms aren't zero. */
constexpr double kAngle = M_PI / 6;
constexpr double kThetaDot = 1.5;

/* MultibodyTree::CalcAccelerationKinematicsCache() with a given vdot. */
GTEST_TEST(FusedTest, TreeLinkAccelerationsGivenVdot) {
  const TestModel unfused_model = MakeModel(false);
  const TestModel fused_model = MakeModel(true);
  auto calc_ac = [](const TestModel& model) {
    SetState(model, kAngle, kThetaDot);
    const internal::MultibodyTree<double>& tree = GetInternalTree(*model.plant);
    internal::AccelerationKinematicsCache<double> ac(tree.forest());
    tree.CalcAccelerationKinematicsCache(
        *model.context, model.plant->EvalPositionKinematics(*model.context),
        model.plant->EvalVelocityKinematics(*model.context), Vector1d(0.7),
        &ac);
    return ac;
  };
  ExpectSameLinkAccelerations(unfused_model, calc_ac(unfused_model),
                              fused_model, calc_ac(fused_model));
}

/* Discrete forward dynamics (SAP). */
GTEST_TEST(FusedTest, DiscreteLinkAccelerations) {
  const TestModel unfused_model = MakeModel(false, 0.01);
  const TestModel fused_model = MakeModel(true, 0.01);
  auto calc_ac = [](const TestModel& model) {
    SetState(model, kAngle, kThetaDot);
    return model.plant->EvalForwardDynamics(*model.context);
  };
  ExpectSameLinkAccelerations(unfused_model, calc_ac(unfused_model),
                              fused_model, calc_ac(fused_model));
}

/* Compares joint reaction forces from the unfused and fused models, indexed by
joint ordinal. The revolute joint's reaction force doesn't depend on fusing, but
a weld between fused links has no mobilizer so its reaction force is NaN. */
void ExpectSameReactionForces(
    const TestModel& unfused_model,
    const std::vector<SpatialForce<double>>& unfused_reactions,
    const TestModel& fused_model,
    const std::vector<SpatialForce<double>>& fused_reactions) {
  ASSERT_EQ(ssize(unfused_reactions), unfused_model.plant->num_joints());
  ASSERT_EQ(ssize(fused_reactions), fused_model.plant->num_joints());
  const SpatialForce<double>& F_unfused =
      unfused_reactions[unfused_model.revolute->ordinal()];
  ASSERT_FALSE(F_unfused.get_coeffs().hasNaN());
  // Roundoff error in each element scales with the largest element.
  const double scale =
      std::max(1.0, F_unfused.get_coeffs().lpNorm<Eigen::Infinity>());
  EXPECT_TRUE(CompareMatrices(
      fused_reactions[fused_model.revolute->ordinal()].get_coeffs(),
      F_unfused.get_coeffs(), kTolerance * scale));
  for (const char* name : {"weld12", "weld23", "weldW4"}) {
    SCOPED_TRACE(name);
    EXPECT_FALSE(
        unfused_reactions[unfused_model.plant->GetJointByName(name).ordinal()]
            .get_coeffs()
            .hasNaN());
    EXPECT_TRUE(
        fused_reactions[fused_model.plant->GetJointByName(name).ordinal()]
            .get_coeffs()
            .array()
            .isNaN()
            .all());
  }
}

/* The plant function CENIC uses, CalcAccelerationKinematicsAndReactionForces(),
with a given vdot. It also computes joint reaction forces. */
GTEST_TEST(FusedTest, CenicLinkAccelerationsGivenVdot) {
  const TestModel unfused_model = MakeModel(false);
  const TestModel fused_model = MakeModel(true);
  std::vector<SpatialForce<double>> unfused_reactions, fused_reactions;
  auto calc_ac = [](const TestModel& model,
                    std::vector<SpatialForce<double>>* reaction_forces) {
    SetState(model, kAngle, kThetaDot);
    internal::AccelerationKinematicsCache<double> ac(
        GetInternalTree(*model.plant).forest());
    MultibodyPlantTester::CalcAccelerationKinematicsAndReactionForces(
        *model.plant, *model.context, MultibodyForces<double>(*model.plant),
        Vector1d(0.7), &ac, reaction_forces);
    return ac;
  };
  ExpectSameLinkAccelerations(
      unfused_model, calc_ac(unfused_model, &unfused_reactions), fused_model,
      calc_ac(fused_model, &fused_reactions));
  ExpectSameReactionForces(unfused_model, unfused_reactions, fused_model,
                           fused_reactions);
}

/* The public APIs that report link and frame spatial accelerations must report
each link's own A_WL, not its Mobod's A_WB. Checked for continuous and discrete
plants. A continuous plant's output ports aren't sampled, so this also checks
the body spatial accelerations output port. */
GTEST_TEST(FusedTest, PublicSpatialAccelerationApis) {
  for (double time_step : {0.0, 0.01}) {
    SCOPED_TRACE(fmt::format("time_step = {}", time_step));
    const TestModel unfused_model = MakeModel(false, time_step);
    const TestModel fused_model = MakeModel(true, time_step);

    // Returns the spatial accelerations of Link1-4 and Frame3 as reported by
    // each public API.
    auto calc_accelerations = [](const TestModel& model) {
      const MultibodyPlant<double>& plant = *model.plant;
      const systems::Context<double>& context = *model.context;
      SetState(model, kAngle, kThetaDot);
      plant.get_applied_generalized_force_input_port().FixValue(model.context,
                                                                Vector1d(1.5));

      std::vector<SpatialAcceleration<double>> from_vdot(plant.num_bodies());
      plant.CalcSpatialAccelerationsFromVdot(context, Vector1d(0.7),
                                             &from_vdot);
      std::vector<SpatialAcceleration<double>> from_port;
      if (!plant.has_sampled_output_ports()) {
        from_port =
            plant.get_body_spatial_accelerations_output_port()
                .Eval<std::vector<SpatialAcceleration<double>>>(context);
      }

      std::vector<std::pair<std::string, SpatialAcceleration<double>>> result;
      for (const Link<double>* link :
           {model.link1, model.link2, model.link3, model.link4}) {
        const std::string& name = link->name();
        result.emplace_back(
            name + " plant",
            plant.EvalBodySpatialAccelerationInWorld(context, *link));
        result.emplace_back(name + " link",
                            link->EvalSpatialAccelerationInWorld(context));
        result.emplace_back(
            name + " frame",
            link->body_frame().CalcSpatialAccelerationInWorld(context));
        result.emplace_back(name + " cache",
                            link->get_spatial_acceleration_in_world(
                                plant.EvalForwardDynamics(context)));
        result.emplace_back(name + " vdot", from_vdot[link->index()]);
        if (!from_port.empty()) {
          result.emplace_back(name + " port", from_port[link->index()]);
        }
      }
      result.emplace_back(
          "Frame3", model.frame3->CalcSpatialAccelerationInWorld(context));
      return result;
    };

    const auto unfused = calc_accelerations(unfused_model);
    const auto fused = calc_accelerations(fused_model);
    ASSERT_EQ(fused.size(), unfused.size());
    EXPECT_EQ(ssize(fused), time_step == 0.0 ? 25 : 21);
    for (int i = 0; i < ssize(fused); ++i) {
      SCOPED_TRACE(fused[i].first);
      // CompareMatrices() treats NaN as equal to NaN, so make sure the
      // reference value is a number.
      ASSERT_FALSE(unfused[i].second.get_coeffs().hasNaN());
      EXPECT_TRUE(CompareMatrices(fused[i].second.get_coeffs(),
                                  unfused[i].second.get_coeffs(), kTolerance,
                                  MatrixCompareType::relative));
    }
  }
}

/* The body spatial accelerations and reaction forces output ports. A continuous
plant's ports are live. A discrete plant's ports are sampled: they report zeros
until the first step and then that step's values, so they are checked both
before and after a forced step. */
GTEST_TEST(FusedTest, AccelerationAndReactionForcePorts) {
  using SpatialAccelerations = std::vector<SpatialAcceleration<double>>;
  using SpatialForces = std::vector<SpatialForce<double>>;
  for (double time_step : {0.0, 0.01}) {
    SCOPED_TRACE(fmt::format("time_step = {}", time_step));
    const TestModel unfused_model = MakeModel(false, time_step);
    const TestModel fused_model = MakeModel(true, time_step);

    // Sets the state and input, takes a step if the ports are sampled, and
    // then evaluates both ports.
    auto eval_ports = [](const TestModel& model) {
      const MultibodyPlant<double>& plant = *model.plant;
      Context<double>* context = model.context;
      SetState(model, kAngle, kThetaDot);
      plant.get_applied_generalized_force_input_port().FixValue(context,
                                                                Vector1d(1.5));
      const systems::OutputPort<double>& accelerations_port =
          plant.get_body_spatial_accelerations_output_port();
      const systems::OutputPort<double>& reactions_port =
          plant.get_reaction_forces_output_port();
      if (plant.has_sampled_output_ports()) {
        SCOPED_TRACE("before the first step");
        const auto& A_WL_all =
            accelerations_port.Eval<SpatialAccelerations>(*context);
        EXPECT_EQ(ssize(A_WL_all), plant.num_bodies());
        for (const SpatialAcceleration<double>& A_WL : A_WL_all) {
          EXPECT_TRUE(
              CompareMatrices(A_WL.get_coeffs(), Vector6<double>::Zero()));
        }
        // Fused welds report zero here too, not NaN.
        const auto& F_all = reactions_port.Eval<SpatialForces>(*context);
        EXPECT_EQ(ssize(F_all), plant.num_joints());
        for (const SpatialForce<double>& F : F_all) {
          EXPECT_TRUE(CompareMatrices(F.get_coeffs(), Vector6<double>::Zero()));
        }
        plant.ExecuteForcedEvents(context, /* publish = */ false);
      }
      return std::pair(accelerations_port.Eval<SpatialAccelerations>(*context),
                       reactions_port.Eval<SpatialForces>(*context));
    };

    const auto [unfused_accelerations, unfused_reactions] =
        eval_ports(unfused_model);
    const auto [fused_accelerations, fused_reactions] = eval_ports(fused_model);

    const MultibodyPlant<double>& unfused_plant = *unfused_model.plant;
    ASSERT_EQ(ssize(unfused_accelerations), unfused_plant.num_bodies());
    ASSERT_EQ(fused_accelerations.size(), unfused_accelerations.size());
    // Make sure a sampled port reports the step's values, not the zeros it
    // reported before the step.
    EXPECT_FALSE(unfused_accelerations[unfused_model.link3->index()]
                     .get_coeffs()
                     .isZero());
    for (BodyIndex i(0); i < unfused_plant.num_bodies(); ++i) {
      SCOPED_TRACE(unfused_plant.get_body(i).name());
      // CompareMatrices() treats NaN as equal to NaN, so make sure the
      // reference value is a number.
      ASSERT_FALSE(unfused_accelerations[i].get_coeffs().hasNaN());
      EXPECT_TRUE(CompareMatrices(fused_accelerations[i].get_coeffs(),
                                  unfused_accelerations[i].get_coeffs(),
                                  kTolerance, MatrixCompareType::relative));
    }
    ExpectSameReactionForces(unfused_model, unfused_reactions, fused_model,
                             fused_reactions);
  }
}

/* The bias spatial acceleration of a point fixed to a follower link must be
computed from that link's own pose and bias acceleration, not its mobod's.
Compares every combination of point frame B, measured-in frame A, and
expressed-in frame E against the unfused model. The center-of-mass bias
accelerations sum each link's bias acceleration, so they are checked too. */
GTEST_TEST(FusedTest, BiasSpatialAccelerations) {
  const TestModel unfused_model = MakeModel(false);
  const TestModel fused_model = MakeModel(true);
  SetState(unfused_model, kAngle, kThetaDot);
  SetState(fused_model, kAngle, kThetaDot);
  const MultibodyPlant<double>& unfused_plant = *unfused_model.plant;
  const MultibodyPlant<double>& fused_plant = *fused_model.plant;
  const systems::Context<double>& unfused_context = *unfused_model.context;
  const systems::Context<double>& fused_context = *fused_model.context;
  const JacobianWrtVariable kV = JacobianWrtVariable::kV;

  // World, Link1 (a fused mobod's active link), Link3 and Frame3 (follower link
  // and a frame on it), and Link4 (anchored).
  auto frames_of = [](const TestModel& m) {
    return std::vector<const Frame<double>*>{
        &m.plant->world_frame(), &m.link1->body_frame(), &m.link3->body_frame(),
        m.frame3, &m.link4->body_frame()};
  };
  const std::vector<const Frame<double>*> unfused_frames =
      frames_of(unfused_model);
  const std::vector<const Frame<double>*> fused_frames = frames_of(fused_model);
  const int num_frames = ssize(fused_frames);

  // Point Bp of frame B is offset from Bo.
  const Vector3d p_BoBp_B(0.1, -0.2, 0.3);
  for (int b = 0; b < num_frames; ++b) {
    for (int a = 0; a < num_frames; ++a) {
      for (int e = 0; e < num_frames; ++e) {
        SCOPED_TRACE(
            fmt::format("B = {}, A = {}, E = {}", fused_frames[b]->name(),
                        fused_frames[a]->name(), fused_frames[e]->name()));
        const SpatialAcceleration<double> AsBias_ABp_E_unfused =
            unfused_plant.CalcBiasSpatialAcceleration(
                unfused_context, kV, *unfused_frames[b], p_BoBp_B,
                *unfused_frames[a], *unfused_frames[e]);
        // CompareMatrices() treats NaN as equal to NaN, so make sure the
        // reference value is a number.
        ASSERT_FALSE(AsBias_ABp_E_unfused.get_coeffs().hasNaN());
        EXPECT_TRUE(CompareMatrices(
            fused_plant
                .CalcBiasSpatialAcceleration(fused_context, kV,
                                             *fused_frames[b], p_BoBp_B,
                                             *fused_frames[a], *fused_frames[e])
                .get_coeffs(),
            AsBias_ABp_E_unfused.get_coeffs(), kTolerance,
            MatrixCompareType::relative));
      }
    }
  }

  // The center-of-mass bias translational accelerations, for all the links and
  // for just the follower links Link2 and Link3.
  const std::vector<ModelInstanceIndex> unfused_followers = {
      unfused_model.link2->model_instance(),
      unfused_model.link3->model_instance()};
  const std::vector<ModelInstanceIndex> fused_followers = {
      fused_model.link2->model_instance(), fused_model.link3->model_instance()};
  for (int a = 0; a < num_frames; ++a) {
    for (int e = 0; e < num_frames; ++e) {
      SCOPED_TRACE(fmt::format("A = {}, E = {}", fused_frames[a]->name(),
                               fused_frames[e]->name()));
      const Vector3d asBias_AScm_E_unfused =
          unfused_plant.CalcBiasCenterOfMassTranslationalAcceleration(
              unfused_context, kV, *unfused_frames[a], *unfused_frames[e]);
      ASSERT_FALSE(asBias_AScm_E_unfused.hasNaN());
      EXPECT_TRUE(CompareMatrices(
          fused_plant.CalcBiasCenterOfMassTranslationalAcceleration(
              fused_context, kV, *fused_frames[a], *fused_frames[e]),
          asBias_AScm_E_unfused, kTolerance, MatrixCompareType::relative));

      const Vector3d asBias_AFcm_E_unfused =
          unfused_plant.CalcBiasCenterOfMassTranslationalAcceleration(
              unfused_context, unfused_followers, kV, *unfused_frames[a],
              *unfused_frames[e]);
      ASSERT_FALSE(asBias_AFcm_E_unfused.hasNaN());
      EXPECT_TRUE(CompareMatrices(
          fused_plant.CalcBiasCenterOfMassTranslationalAcceleration(
              fused_context, fused_followers, kV, *fused_frames[a],
              *fused_frames[e]),
          asBias_AFcm_E_unfused, kTolerance, MatrixCompareType::relative));
    }
  }
}

/* Tests the AccelerationKinematicsCache's initial values: all NaN except for
the anchored Mobods and Links (World and everything welded to it), whose
accelerations are zero and never change. Link4 is welded to World so it is
anchored whether or not it is fused; Links 1-3 are not anchored. Then tests
that SetToZero() zeroes everything. */
GTEST_TEST(FusedTest, AccelerationKinematicsCacheInitialValues) {
  auto is_all_nan = [](const SpatialAcceleration<double>& A) {
    return A.get_coeffs().array().isNaN().all();
  };
  auto is_zero = [](const SpatialAcceleration<double>& A) {
    return A.get_coeffs() == Vector6<double>::Zero();
  };

  for (bool fuse : {false, true}) {
    SCOPED_TRACE(fuse ? "fused" : "unfused");
    const TestModel m = MakeModel(fuse);
    internal::AccelerationKinematicsCache<double> ac(
        GetInternalTree(*m.plant).forest());

    for (const Link<double>* link : {&m.plant->world_body(), m.link4}) {
      SCOPED_TRACE(link->name());
      EXPECT_TRUE(is_zero(ac.get_A_WB(link->mobod_index())));
      EXPECT_TRUE(is_zero(ac.get_A_WL(link->ordinal())));
    }
    for (const Link<double>* link : {m.link1, m.link2, m.link3}) {
      SCOPED_TRACE(link->name());
      EXPECT_TRUE(is_all_nan(ac.get_A_WB(link->mobod_index())));
      EXPECT_TRUE(is_all_nan(ac.get_A_WL(link->ordinal())));
    }
    ASSERT_EQ(ssize(ac.get_vdot()), 1);
    EXPECT_TRUE(std::isnan(ac.get_vdot()[0]));

    ac.SetToZero();
    for (const Link<double>* link :
         {&m.plant->world_body(), m.link1, m.link2, m.link3, m.link4}) {
      SCOPED_TRACE(link->name());
      EXPECT_TRUE(is_zero(ac.get_A_WB(link->mobod_index())));
      EXPECT_TRUE(is_zero(ac.get_A_WL(link->ordinal())));
    }
    EXPECT_EQ(ac.get_vdot()[0], 0.0);
  }
}

/* Tests that CalcFrameBodyPoses() computes the correct composite mass
properties by exercising every code path (including reverse welds):
- Pass 1: non-identity frame poses X_LF, where link frame L and frame F are
  both rigidly attached to the same mobod (so X_LF is constant). When a
  weld joint is NOT reversed, F is the inboard frame on the parent body, whereas
  for a reversed weld, F is the inboard frame on the child body.
- Pass 2: poses X_BL, where mobod (mobilized body) frame B and link frame L
  are both rigidly attached to the same mobod (so X_BL is constant). If L is the
  fused mobod's "active" link, frame B is frame L and X_BL is identity. In
  general, X_BL is non-identity for each "follower" link L welded onto the
  fused mobod B.
- Pass 3: mass property accumulation with both shifting and re-expressing.

The strategy is to build two versions of the same physical system -- one with
fusing enabled and one without -- then verify that the mass matrix and gravity
generalized forces agree. The mass matrix depends on M_BBo_B (the spatial
inertia computed in Pass 3 of CalcFrameBodyPoses()), while gravity forces also
depend on p_BoLcm_B (each follower link's center of mass offset from Bo).

Topology:
                             LinkC
                              ^
                              |  (reversed weld: child=LinkB, parent=LinkC)
                              |
    LinkA --[normal weld]--> LinkB
      /
  [revolute y]
     /
   World
*/
GTEST_TEST(FusedTest, CalcFrameBodyPosesAllPaths) {
  // Normal (not reversed) weld between parent=LinkA → child=LinkB.
  // Weld joint parent frame Jp is offset from LinkA's frame A by
  //      (+0.5, 0, +0.3) with a 30-degree rotation about x.
  // Weld joint child frame Jc is offset from LinkB's frame B by (0, +0.2, 0).
  // X_JpJc = identity (coincident joint parent Jp and joint child Jp frames).
  const RigidTransformd X_AJp(RotationMatrixd::MakeXRotation(M_PI / 6),
                              Vector3d(0.5, 0.0, 0.3));
  const RigidTransformd X_BJc(Vector3d(0.0, 0.2, 0.0));
  const RigidTransformd X_JpJc_AB;  // Identity transform.

  // Reversed weld between parent=LinkC → child=LinkB (but LinkB is inboard).
  // "Reversed" means linkB is the inboard link and LinkC is the outboard
  // link. Weld joint parent frame Jp is offset from LinkC's frame C by (0, 0,
  // +0.4). Weld joint child frame Jc is offset from LinkB's frame B by (0.6,
  // 0, 0). X_JpJc = translation(0.1, 0.2, 0.3) -- frames Jp and Jc are not
  // coincident.
  const RigidTransformd X_CJp(Vector3d(0.0, 0.0, 0.4));
  const RigidTransformd X_BJc2(Vector3d(0.6, 0.0, 0.0));
  const RigidTransformd X_JpJc_CB(Vector3d(0.1, 0.2, 0.3));

  // For robust testing, each link has a distinct spatial inertia with
  // non-zero products of inertia and non-zero center of mass offsets.
  const SpatialInertia<double> M_AAo_A =
      SpatialInertia<double>::MakeFromCentralInertia(
          2.0, Vector3d(0.1, -0.05, 0.02),
          RotationalInertia<double>(0.03, 0.05, 0.04, 0.001, -0.002, 0.0015));
  const SpatialInertia<double> M_BBo_B =
      SpatialInertia<double>::MakeFromCentralInertia(
          1.5, Vector3d(-0.08, 0.04, 0.06),
          RotationalInertia<double>(0.05, 0.06, 0.04, -0.001, 0.002, 0.001));
  const SpatialInertia<double> M_CCo_C =
      SpatialInertia<double>::MakeFromCentralInertia(
          3.0, Vector3d(0.0, 0.1, -0.07),
          RotationalInertia<double>(0.08, 0.04, 0.07, 0.002, 0.001, -0.003));

  // --- Helper lambda to build a model. ---
  auto make_model = [&](bool fuse) {
    auto plant = std::make_unique<MultibodyPlant<double>>(0.0);
    plant->SetFuseWeldedLinks(fuse);

    const auto& linkA = plant->AddRigidBody("LinkA", M_AAo_A);
    const auto& linkB = plant->AddRigidBody("LinkB", M_BBo_B);
    const auto& linkC = plant->AddRigidBody("LinkC", M_CCo_C);

    // Revolute: World → LinkA about y.
    plant->AddJoint<RevoluteJoint>("revolute", plant->world_body(),
                                   RigidTransformd{}, linkA, RigidTransformd{},
                                   Vector3d::UnitY());

    // Normal weld: LinkA(parent) → LinkB(child).
    plant->AddJoint<WeldJoint>("weld_AB", linkA, X_AJp, linkB, X_BJc,
                               X_JpJc_AB);

    // Reversed weld: LinkC(parent) → LinkB(child). Because LinkB is already
    // connected to the tree via LinkA, the spanning forest will traverse this
    // joint from LinkB (inboard) to LinkC (outboard), making it "reversed".
    plant->AddJoint<WeldJoint>("weld_CB", linkC, X_CJp, linkB, X_BJc2,
                               X_JpJc_CB);

    plant->Finalize();
    auto context = plant->CreateDefaultContext();

    return std::pair{std::move(plant), std::move(context)};
  };

  // --- Build both models. ---
  auto [plant_nf, context_nf] = make_model(false);  // no fusing
  auto [plant_f, context_f] = make_model(true);     // fusing

  const auto& tree_nf = GetInternalTree(*plant_nf);
  const auto& tree_f = GetInternalTree(*plant_f);

  // Sanity check: Both models should have the same number of bodies (World +
  // 3 links), number of joints (1 revolute + 2 welds), and number of states
  // (1 revolute angle and 1 revolute angular rate), but they should differ in
  // the number of mobilized bodies.
  EXPECT_EQ(plant_nf->num_bodies(), plant_f->num_bodies());
  EXPECT_EQ(plant_nf->num_joints(), plant_f->num_joints());
  EXPECT_EQ(plant_nf->num_positions(), plant_f->num_positions());
  EXPECT_EQ(plant_nf->num_velocities(), plant_f->num_velocities());
  ASSERT_EQ(tree_nf.num_mobods(), 4);  // World + LinkA + LinkB + LinkC.
  ASSERT_EQ(tree_f.num_mobods(),
            2);  // World + fused mobod (links A, B, C).

  const auto& rev_nf = plant_nf->GetJointByName<RevoluteJoint>("revolute");
  const auto& rev_f = plant_f->GetJointByName<RevoluteJoint>("revolute");

  for (const double angle : {M_PI / 5, -M_PI / 3}) {
    SCOPED_TRACE(fmt::format("angle = {}", angle));
    rev_nf.set_angle(context_nf.get(), angle);
    rev_f.set_angle(context_f.get(), angle);

    // The mass matrix (1×1) should agree between the two models. This directly
    // validates that CalcFrameBodyPoses() produced the correct mobod inertia
    // (M_BBo_B), since the mass matrix is computed from it.
    MatrixX<double> mass_nf(1, 1), mass_f(1, 1);
    plant_nf->CalcMassMatrix(*context_nf, &mass_nf);
    plant_f->CalcMassMatrix(*context_f, &mass_f);
    EXPECT_TRUE(CompareMatrices(mass_nf, mass_f, kTolerance,
                                MatrixCompareType::relative));

    // Gravity generalized forces should agree (exercises AccumulateGravity
    // which depends on p_BoLcm_B computed in CalcFrameBodyPoses).
    const VectorX<double> tau_g_nf =
        plant_nf->CalcGravityGeneralizedForces(*context_nf);
    const VectorX<double> tau_g_f =
        plant_f->CalcGravityGeneralizedForces(*context_f);
    EXPECT_TRUE(CompareMatrices(tau_g_nf, tau_g_f, kTolerance,
                                MatrixCompareType::relative));
  }
}

/* Verifies that the FreeBody APIs work only on the active link of a free
mobod. Link Base is a floating base body with link Arm welded to it. When
unfused, Arm has its own weld mobilizer and so isn't a free body. When fused,
Arm shares Base's 6-dof mobod, but it still isn't a free body since the
mobilizer's pose and spatial velocity are Base's, not Arm's. */
GTEST_TEST(FusedTest, FreeBodyMethodsRequireActiveLink) {
  const RigidTransformd X_BaseArm(RotationMatrixd::MakeZRotation(M_PI / 3),
                                  Vector3d(0.5, 0.0, 0.2));

  for (bool fuse : {false, true}) {
    SCOPED_TRACE(fuse ? "fused" : "unfused");
    MultibodyPlant<double> plant(0.0);
    plant.SetFuseWeldedLinks(fuse);
    const SpatialInertia<double> M =
        SpatialInertia<double>::SolidCubeWithMass(1.0, 0.1);
    const Link<double>& base = plant.AddRigidBody("Base", M);
    const Link<double>& arm = plant.AddRigidBody("Arm", M);
    plant.AddJoint<WeldJoint>("weld", base, X_BaseArm, arm, RigidTransformd{},
                              RigidTransformd{});
    plant.Finalize();
    auto context = plant.CreateDefaultContext();

    EXPECT_EQ(GetInternalTree(plant).num_mobods(), fuse ? 2 : 3);
    ASSERT_TRUE(base.is_floating_base_body());
    EXPECT_FALSE(arm.is_floating_base_body());

    // The FreeBody methods work on Base, and Arm follows along.
    const RigidTransformd X_WBase(RotationMatrixd::MakeXRotation(M_PI / 4),
                                  Vector3d(1.0, 2.0, 3.0));
    const SpatialVelocity<double> V_WBase(Vector3d(0.1, 0.2, 0.3),
                                          Vector3d(4.0, 5.0, 6.0));
    plant.SetFreeBodyPose(context.get(), base, X_WBase);
    plant.SetFreeBodySpatialVelocity(context.get(), base, V_WBase);
    EXPECT_TRUE(plant.GetFreeBodyPose(*context, base)
                    .IsNearlyEqualTo(X_WBase, kTolerance));
    EXPECT_TRUE(arm.EvalPoseInWorld(*context).IsNearlyEqualTo(
        X_WBase * X_BaseArm, kTolerance));
    EXPECT_NO_THROW(plant.SetFreeBodyRandomTranslationDistribution(
        base, Vector3<symbolic::Expression>::Zero()));
    EXPECT_NO_THROW(plant.SetFreeBodyRandomRotationDistribution(
        base, Eigen::Quaternion<symbolic::Expression>::Identity()));

    // But not on Arm.
    const std::string expected_message =
        fuse ? "Body 'Arm' is not a free body; it is welded to free body "
               "'Base'."
             : "Body 'Arm' is not a free body.";
    DRAKE_EXPECT_THROWS_MESSAGE(plant.GetFreeBodyPose(*context, arm),
                                expected_message);
    DRAKE_EXPECT_THROWS_MESSAGE(
        plant.SetFreeBodyPose(context.get(), arm, X_WBase), expected_message);
    DRAKE_EXPECT_THROWS_MESSAGE(
        plant.SetFreeBodySpatialVelocity(context.get(), arm, V_WBase),
        expected_message);
    DRAKE_EXPECT_THROWS_MESSAGE(plant.SetFreeBodyRandomTranslationDistribution(
                                    arm, Vector3<symbolic::Expression>::Zero()),
                                expected_message);
    DRAKE_EXPECT_THROWS_MESSAGE(
        plant.SetFreeBodyRandomRotationDistribution(
            arm, Eigen::Quaternion<symbolic::Expression>::Identity()),
        expected_message);
  }
}

/* The remaining tests check that a force applied to a follower link L is
shifted from L's origin Lo to the origin Bo of L's mobod B before it is applied
to B. Each test applies forces to Link3, whose origin is offset from its fused
mobod's origin, and compares the fused model with the unfused one. */

// Results that depend on the forces applied to the links.
struct Dynamics {
  VectorX<double> vdot;
  std::vector<SpatialForce<double>> reaction_forces;  // By joint ordinal.
};

/* Sets the model's state to (kAngle, kThetaDot) and returns its generalized
accelerations and joint reaction forces. A discrete plant's reaction forces
port is sampled, so this takes a step to sample it. */
Dynamics CalcDynamics(const TestModel& model) {
  SetState(model, kAngle, kThetaDot);
  Dynamics result;
  result.vdot = model.plant->EvalForwardDynamics(*model.context).get_vdot();
  if (model.plant->has_sampled_output_ports()) {
    model.plant->ExecuteForcedEvents(model.context, /* publish = */ false);
  }
  result.reaction_forces =
      model.plant->get_reaction_forces_output_port()
          .Eval<std::vector<SpatialForce<double>>>(*model.context);
  return result;
}

/* Expects the fused model's generalized accelerations and joint reaction forces
to match the unfused model's. */
void ExpectSameDynamics(const TestModel& unfused_model,
                        const TestModel& fused_model) {
  const Dynamics unfused = CalcDynamics(unfused_model);
  const Dynamics fused = CalcDynamics(fused_model);
  ASSERT_FALSE(unfused.vdot.hasNaN());
  EXPECT_TRUE(CompareMatrices(fused.vdot, unfused.vdot, kTolerance,
                              MatrixCompareType::relative));
  ExpectSameReactionForces(unfused_model, unfused.reaction_forces, fused_model,
                           fused.reaction_forces);
}

/* RigidBody::AddInForceInWorld() and AddInForce() add a force applied at the
link's origin Lo (or at some point of the link) into a MultibodyForces, which
holds a force for each mobod applied at the mobod's origin Bo. For follower
Link3, Lo ≠ Bo, so they must shift the force from Lo to Bo. The force on one
fused link can't be recovered from its mobod's total, so GetForceInWorld()
throws for fused links. This also checks that
MultibodyPlant::CalcGeneralizedForces() works for a fused model. */
GTEST_TEST(FusedTest, RigidBodyForceMethods) {
  const TestModel unfused_model = MakeModel(false);
  const TestModel fused_model = MakeModel(true);

  // A force on Link3 at its origin, expressed in World.
  const SpatialForce<double> F_L3o_W(Vector3d(0.1, -0.2, 0.3),
                                     Vector3d(1.0, 2.0, -3.0));
  // A force on Link3 at its point P, and P's position from Link3's origin,
  // both expressed in Frame3 (which is fixed to Link3 but rotated from it).
  const SpatialForce<double> F_L3P_F3(Vector3d(-0.3, 0.2, 0.1),
                                      Vector3d(2.0, -1.0, 0.5));
  const Vector3d p_L3oP_F3(0.4, -0.5, 0.6);

  // Returns the generalized forces due to F_L3o_W added with
  // AddInForceInWorld(), and due to F_L3P_F3 added with AddInForce().
  auto calc_generalized_forces = [&](const TestModel& m) {
    SetState(m, kAngle, kThetaDot);
    const MultibodyPlant<double>& plant = *m.plant;
    MultibodyForces<double> forces_at_origin(plant), forces_at_P(plant);
    m.link3->AddInForceInWorld(*m.context, F_L3o_W, &forces_at_origin);
    m.link3->AddInForce(*m.context, p_L3oP_F3, F_L3P_F3, *m.frame3,
                        &forces_at_P);
    VectorX<double> tau_at_origin, tau_at_P;
    plant.CalcGeneralizedForces(*m.context, forces_at_origin, &tau_at_origin);
    plant.CalcGeneralizedForces(*m.context, forces_at_P, &tau_at_P);
    return std::pair(tau_at_origin, tau_at_P);
  };
  const auto [unfused_tau_at_origin, unfused_tau_at_P] =
      calc_generalized_forces(unfused_model);
  const auto [fused_tau_at_origin, fused_tau_at_P] =
      calc_generalized_forces(fused_model);
  ASSERT_FALSE(unfused_tau_at_origin.hasNaN());
  ASSERT_FALSE(unfused_tau_at_P.hasNaN());
  EXPECT_TRUE(CompareMatrices(fused_tau_at_origin, unfused_tau_at_origin,
                              kTolerance, MatrixCompareType::relative));
  EXPECT_TRUE(CompareMatrices(fused_tau_at_P, unfused_tau_at_P, kTolerance,
                              MatrixCompareType::relative));

  // When fused, MultibodyForces holds only the total force on Link1, Link2,
  // and Link3, and the force on Link4 is lumped in with World's.
  const TestModel& m = fused_model;
  const MultibodyForces<double> forces(*m.plant);
  for (const Link<double>* link : {m.link1, m.link2, m.link3, m.link4}) {
    DRAKE_EXPECT_THROWS_MESSAGE(
        link->GetForceInWorld(*m.context, forces),
        fmt::format("GetForceInWorld.*Body '{}' is fused with other bodies.*",
                    link->name()));
  }
}

/* The applied spatial force input port takes forces applied at some point of a
link. Each must be shifted to the origin of the link's mobod, not just to the
link's origin. Checked for continuous and discrete plants. */
GTEST_TEST(FusedTest, AppliedSpatialForceInputPort) {
  for (double time_step : {0.0, 0.01}) {
    SCOPED_TRACE(fmt::format("time_step = {}", time_step));
    const TestModel unfused_model = MakeModel(false, time_step);
    const TestModel fused_model = MakeModel(true, time_step);
    for (const TestModel* m : {&unfused_model, &fused_model}) {
      ExternallyAppliedSpatialForce<double> force;
      force.body_index = m->link3->index();
      force.p_BoBq_B = Vector3d(0.4, -0.5, 0.6);
      force.F_Bq_W = SpatialForce<double>(Vector3d(0.1, -0.2, 0.3),
                                          Vector3d(1.0, 2.0, -3.0));
      m->plant->get_applied_spatial_force_input_port().FixValue(
          m->context,
          std::vector<ExternallyAppliedSpatialForce<double>>{force});
    }
    ExpectSameDynamics(unfused_model, fused_model);
  }
}

/* A LinearBushingRollPitchYaw applies its forces to each of its two links at
the link's origin. They must be shifted to the origins of the links' mobods.
Two bushings connect Frame3 (on Link3) and Link4, one in each direction, so that
Link3 is each of a bushing's two links in turn. */
GTEST_TEST(FusedTest, LinearBushingRollPitchYawForces) {
  auto add_bushings = [](const TestModel& m) {
    const Vector3d k_torque(10.0, 20.0, 30.0), d_torque(1.0, 2.0, 3.0);
    const Vector3d k_force(100.0, 200.0, 300.0), d_force(4.0, 5.0, 6.0);
    m.plant->AddForceElement<LinearBushingRollPitchYaw>(
        *m.frame3, m.link4->body_frame(), k_torque, d_torque, k_force, d_force);
    m.plant->AddForceElement<LinearBushingRollPitchYaw>(
        m.link4->body_frame(), *m.frame3, k_torque, d_torque, k_force, d_force);
  };
  ExpectSameDynamics(MakeModel(false, 0.0, add_bushings),
                     MakeModel(true, 0.0, add_bushings));
}

/* A LinearSpringDamper must locate its end points using its links' own poses
and velocities, not their mobods', and must shift its forces to the origins of
the links' mobods. Its potential energy and power depend on the end points too.
Two springs connect Link3 and Link4, one in each direction, so that Link3 is
each of a spring's two links in turn. */
GTEST_TEST(FusedTest, LinearSpringDamperForcesEnergyAndPower) {
  auto add_springs = [](const TestModel& m) {
    const Vector3d p_L3P(0.1, -0.2, 0.3), p_L4Q(-3.5, 1.0, 0.4);
    m.plant->AddForceElement<LinearSpringDamper>(
        *m.link3, p_L3P, *m.link4, p_L4Q, 1.0 /* free length */,
        100.0 /* stiffness */, 5.0 /* damping */);
    m.plant->AddForceElement<LinearSpringDamper>(*m.link4, p_L4Q, *m.link3,
                                                 p_L3P, 2.0, 50.0, 2.0);
  };
  const TestModel unfused_model = MakeModel(false, 0.0, add_springs);
  const TestModel fused_model = MakeModel(true, 0.0, add_springs);
  ExpectSameDynamics(unfused_model, fused_model);  // Sets the states.

  const MultibodyPlant<double>& unfused_plant = *unfused_model.plant;
  const MultibodyPlant<double>& fused_plant = *fused_model.plant;
  const Context<double>& unfused_context = *unfused_model.context;
  const Context<double>& fused_context = *fused_model.context;
  const double unfused_energy =
      unfused_plant.CalcPotentialEnergy(unfused_context);
  const double unfused_conservative_power =
      unfused_plant.CalcConservativePower(unfused_context);
  const double unfused_nonconservative_power =
      unfused_plant.CalcNonConservativePower(unfused_context);
  ASSERT_NE(unfused_nonconservative_power, 0.0);
  EXPECT_NEAR(fused_plant.CalcPotentialEnergy(fused_context), unfused_energy,
              kTolerance * std::abs(unfused_energy));
  EXPECT_NEAR(fused_plant.CalcConservativePower(fused_context),
              unfused_conservative_power,
              kTolerance * std::abs(unfused_conservative_power));
  EXPECT_NEAR(fused_plant.CalcNonConservativePower(fused_context),
              unfused_nonconservative_power,
              kTolerance * std::abs(unfused_nonconservative_power));
}

/* In a continuous plant, contact forces on follower Link3 must be shifted to
the origin of its mobod. A compliant sphere on Link3 is pressed into a rigid box
on Link4 (which is welded to World). Checked for point and hydroelastic contact.
Which of a contact's two bodies is A and which is B follows the order their
geometries were registered in, so both orders are checked. This also checks that
the generalized contact forces output port works for a fused model. */
GTEST_TEST(FusedTest, ContinuousContactForces) {
  const double kRadius = 0.1;        // Sphere radius.
  const double kPenetration = 0.01;  // Of the box into the sphere.
  geometry::ProximityProperties sphere_properties, box_properties;
  geometry::AddCompliantHydroelasticProperties(kRadius / 2, 1e5,
                                               &sphere_properties);
  geometry::AddRigidHydroelasticProperties(kRadius / 2, &box_properties);
  for (geometry::ProximityProperties* properties :
       {&sphere_properties, &box_properties}) {
    geometry::AddContactMaterial(0.5 /* dissipation */,
                                 1e4 /* point stiffness */,
                                 CoulombFriction<double>(0.5, 0.5), properties);
  }

  // The sphere's center S is offset from Link3's origin.
  const Vector3d p_L3S(0.05, 0.02, -0.03);
  auto register_sphere = [&](const TestModel& m) {
    m.plant->RegisterCollisionGeometry(*m.link3, RigidTransformd(p_L3S),
                                       geometry::Sphere(kRadius), "sphere",
                                       sphere_properties);
  };

  // At angle θ = kAngle, Link3's origin is at (cos θ − sin θ, sin θ + cos θ, 0)
  // and its orientation is Rz(θ) R₂₃ (see MakeModel()). Put the box's -y face
  // kPenetration inside the sphere there. Link4 is at (4, 0, 0) with no
  // rotation.
  const double c = std::cos(kAngle), s = std::sin(kAngle);
  const Vector3d p_WS = Vector3d(c - s, s + c, 0.0) +
                        RotationMatrixd::MakeZRotation(kAngle) * kR_23 * p_L3S;
  const Vector3d box_size(1.0, 0.2, 1.0);
  const Vector3d p_WBoxCenter =
      p_WS + Vector3d(0.0, kRadius - kPenetration + box_size.y() / 2, 0.0);
  auto register_box = [&](const TestModel& m) {
    m.plant->RegisterCollisionGeometry(
        *m.link4, RigidTransformd(p_WBoxCenter - Vector3d(4.0, 0.0, 0.0)),
        geometry::Box(box_size), "box", box_properties);
  };

  const std::pair<const char*, ContactModel> contact_models[] = {
      {"point", ContactModel::kPoint},
      {"hydroelastic", ContactModel::kHydroelastic}};
  for (const auto& [name, contact_model] : contact_models) {
    for (bool sphere_first : {true, false}) {
      SCOPED_TRACE(fmt::format("{} contact, {} registered first", name,
                               sphere_first ? "sphere" : "box"));
      auto add_contact = [&](const TestModel& m) {
        m.plant->set_contact_model(contact_model);
        if (sphere_first) register_sphere(m);
        register_box(m);
        if (!sphere_first) register_sphere(m);
      };
      const TestModel unfused_model = MakeModel(false, 0.0, add_contact);
      const TestModel fused_model = MakeModel(true, 0.0, add_contact);
      ExpectSameDynamics(unfused_model, fused_model);  // Sets the states.

      auto calc_tau_contact = [](const TestModel& m) {
        return m.plant
            ->get_generalized_contact_forces_output_port(
                m.revolute->model_instance())
            .Eval(*m.context);
      };
      const VectorX<double> unfused_tau_contact =
          calc_tau_contact(unfused_model);
      ASSERT_EQ(unfused_tau_contact.size(), 1);
      // Make sure there is contact.
      ASSERT_GT(std::abs(unfused_tau_contact[0]), 1.0);
      EXPECT_TRUE(CompareMatrices(calc_tau_contact(fused_model),
                                  unfused_tau_contact, kTolerance,
                                  MatrixCompareType::relative));
    }
  }
}

/* SAP and CENIC each find a constraint's forces on its links at the links'
origins. To compute joint reaction forces, they must shift those forces to the
origins of the links' mobods. A distance constraint between follower Link3 and
Link4 (which is welded to World) loads Link3. SAP is checked with a discrete
plant and CENIC with a continuous one; each reports the reaction forces from its
most recent step. */
GTEST_TEST(FusedTest, ConstraintReactionForces) {
  constexpr double kTimeStep = 0.01;
  auto add_constraint = [](const TestModel& m) {
    // The constraint's points are closer together than its length, so it
    // pushes them apart.
    m.plant->AddDistanceConstraint(*m.link3, Vector3d(0.1, -0.2, 0.3), *m.link4,
                                   Vector3d(-3.5, 1.0, 0.4), 1.0 /* length */,
                                   1e3 /* stiffness */, 10.0 /* damping */);
    m.plant->SetUseSampledOutputPorts(true);  // CENIC requires this.
  };

  // Takes one step from (kAngle, kThetaDot) and returns the reaction forces.
  auto calc_reaction_forces = [&](TestModel* m) {
    SetState(*m, kAngle, kThetaDot);
    std::unique_ptr<systems::Simulator<double>> simulator;
    if (m->plant->is_discrete()) {
      m->plant->ExecuteForcedEvents(m->context, /* publish = */ false);
    } else {
      // The simulator takes over the diagram's context, so m->context remains
      // valid as long as the simulator exists.
      simulator = std::make_unique<systems::Simulator<double>>(
          *m->diagram, std::move(m->diagram_context));
      auto& integrator = simulator->reset_integrator<CenicIntegrator<double>>();
      integrator.set_fixed_step_mode(true);
      integrator.set_maximum_step_size(kTimeStep);
      simulator->AdvanceTo(kTimeStep);
    }
    return m->plant->get_reaction_forces_output_port()
        .Eval<std::vector<SpatialForce<double>>>(*m->context);
  };

  for (double time_step : {0.0, kTimeStep}) {
    SCOPED_TRACE(time_step == 0.0 ? "CENIC" : "SAP");
    TestModel unfused_model = MakeModel(false, time_step, add_constraint);
    TestModel fused_model = MakeModel(true, time_step, add_constraint);
    const std::vector<SpatialForce<double>> unfused_reaction_forces =
        calc_reaction_forces(&unfused_model);
    const std::vector<SpatialForce<double>> fused_reaction_forces =
        calc_reaction_forces(&fused_model);
    ExpectSameReactionForces(unfused_model, unfused_reaction_forces,
                             fused_model, fused_reaction_forces);
  }
}

/* Holds a model for testing welds whose reaction force is required, along with
its context. */
struct ReactionTestModel {
  std::unique_ptr<MultibodyPlant<double>> plant;
  std::unique_ptr<Context<double>> context;
  const RevoluteJoint<double>* revolute{};
  const WeldJoint<double>* weld_W0{};
  const WeldJoint<double>* weld_12{};
  const WeldJoint<double>* weld_23{};
  const WeldJoint<double>* weld_34{};
  const RigidBody<double>* link4{};
};

/* Builds the chain

  World =weld_W0=> L0 --revolute--> L1 =weld_12=> L2 =weld_23=> L3 =weld_34=> L4

in which the joint frames are offset from the link frames, every weld but
weld_34 has a nonzero X_FM, and each link has distinct, offset mass properties.
If `reaction_forces_required` is true, the reaction forces of weld_W0 and
weld_23 are required. Then if welded links are fused the mobods are World, {L0},
{L1 L2}, and {L3 L4}: weld_W0 would otherwise fuse L0 into World, and weld_23
would otherwise fuse two composites into one. If `reverse_23` is true, weld_23
names L3 as its parent rather than L2, for the same physical connection. The
revolute joint is given a nonzero position and velocity, and output ports are
not sampled, so the reaction forces are available without taking a step. */
ReactionTestModel MakeReactionTestModel(bool fuse_welded_links,
                                        bool reaction_forces_required,
                                        bool reverse_23,
                                        double time_step = 0.0) {
  ReactionTestModel m;
  m.plant = std::make_unique<MultibodyPlant<double>>(time_step);
  MultibodyPlant<double>& plant = *m.plant;
  plant.SetFuseWeldedLinks(fuse_welded_links);
  plant.SetUseSampledOutputPorts(false);

  std::vector<const RigidBody<double>*> links;
  for (int i = 0; i < 5; ++i) {
    links.push_back(&plant.AddRigidBody(
        fmt::format("L{}", i), SpatialInertia<double>::SolidBoxWithMass(
                                   1.0 + i, 0.1 + 0.05 * i, 0.2, 0.3)
                                   .Shift(Vector3d(0.1 * i, -0.05, 0.02 * i))));
  }
  m.link4 = links[4];

  m.weld_W0 = &plant.AddJoint<WeldJoint>(
      "weld_W0", plant.world_body(), RigidTransformd(Vector3d(0, 0, 1)),
      *links[0], {},
      RigidTransformd(RollPitchYawd(0.1, 0.2, 0.3), Vector3d::Zero()),
      reaction_forces_required);
  m.revolute = &plant.AddJoint<RevoluteJoint>(
      "revolute", *links[0], RigidTransformd(Vector3d(0.1, 0, 0)), *links[1],
      RigidTransformd(Vector3d(0, 0.05, 0)), Vector3d::UnitY());
  m.weld_12 = &plant.AddJoint<WeldJoint>(
      "weld_12", *links[1], RigidTransformd(Vector3d(0.5, 0, 0)), *links[2], {},
      RigidTransformd(RollPitchYawd(0.3, -0.2, 0.1), Vector3d::Zero()));
  const RigidTransformd X_FM_23(RollPitchYawd(-0.4, 0.5, 0.2),
                                Vector3d(0.1, 0.2, -0.1));
  const RigidTransformd X_2F(Vector3d(0.4, 0.1, 0));
  const RigidTransformd X_3M(Vector3d(-0.05, 0, 0.1));
  if (!reverse_23) {
    m.weld_23 =
        &plant.AddJoint<WeldJoint>("weld_23", *links[2], X_2F, *links[3], X_3M,
                                   X_FM_23, reaction_forces_required);
  } else {
    m.weld_23 =
        &plant.AddJoint<WeldJoint>("weld_23", *links[3], X_3M, *links[2], X_2F,
                                   X_FM_23.inverse(), reaction_forces_required);
  }
  m.weld_34 = &plant.AddJoint<WeldJoint>("weld_34", *links[3],
                                         RigidTransformd(Vector3d(0, 0.3, 0)),
                                         *links[4], {}, RigidTransformd());
  plant.Finalize();

  m.context = plant.CreateDefaultContext();
  m.revolute->set_angle(m.context.get(), 0.7);
  m.revolute->set_angular_rate(m.context.get(), -1.3);
  return m;
}

// Returns the LinkJointGraph's record of the given joint.
template <typename T>
const internal::LinkJointGraph::Joint& GetGraphJoint(
    const MultibodyPlant<T>& plant, const Joint<T>& joint) {
  return GetInternalTree(plant).graph().joint_by_index(joint.index());
}

// Returns true if the given joint is modeled by a mobilizer.
template <typename T>
bool IsModeled(const MultibodyPlant<T>& plant, const Joint<T>& joint) {
  return GetGraphJoint(plant, joint).mobod_index().is_valid();
}

/* A weld whose reaction force is required tells the graph that it must be
modeled, and so is not fused. Requiring reaction forces changes nothing if
welded links aren't fused. */
GTEST_TEST(ReactionForceRequiredTest, Topology) {
  for (bool reverse_23 : {false, true}) {
    SCOPED_TRACE(fmt::format("reverse_23 = {}", reverse_23));
    for (bool required : {false, true}) {
      const ReactionTestModel unfused = MakeReactionTestModel(
          /* fuse_welded_links= */ false, required, reverse_23);
      EXPECT_EQ(GetInternalTree(*unfused.plant).num_mobods(), 6);
    }
    EXPECT_EQ(
        GetInternalTree(*MakeReactionTestModel(
                             /* fuse_welded_links= */ true,
                             /* reaction_forces_required= */ false, reverse_23)
                             .plant)
            .num_mobods(),
        2);

    const ReactionTestModel m =
        MakeReactionTestModel(/* fuse_welded_links= */ true,
                              /* reaction_forces_required= */ true, reverse_23);
    EXPECT_EQ(GetInternalTree(*m.plant).num_mobods(), 4);
    for (const WeldJoint<double>* weld : {m.weld_W0, m.weld_23}) {
      SCOPED_TRACE(weld->name());
      EXPECT_TRUE(weld->reaction_force_required());
      EXPECT_TRUE(GetGraphJoint(*m.plant, *weld).must_be_modeled());
      EXPECT_TRUE(IsModeled(*m.plant, *weld));
    }
    for (const WeldJoint<double>* weld : {m.weld_12, m.weld_34}) {
      SCOPED_TRACE(weld->name());
      EXPECT_FALSE(weld->reaction_force_required());
      EXPECT_FALSE(GetGraphJoint(*m.plant, *weld).must_be_modeled());
      EXPECT_FALSE(IsModeled(*m.plant, *weld));
    }
  }
}

/* With welded links fused, a weld whose reaction force is required reports the
same reaction force as it does in an unfused model, while a fused weld reports
NaN. Requiring reaction forces doesn't change the kinematics. Checked for
continuous and discrete plants. */
GTEST_TEST(ReactionForceRequiredTest, ReactionForcesMatchUnfused) {
  using SpatialForces = std::vector<SpatialForce<double>>;
  // The reaction forces are tens of newtons.
  constexpr double kForceTolerance = 1e-10;
  constexpr double kKinematicsTolerance = 1e-12;
  for (double time_step : {0.0, 0.01}) {
    for (bool reverse_23 : {false, true}) {
      SCOPED_TRACE(fmt::format("time_step = {}, reverse_23 = {}", time_step,
                               reverse_23));
      const ReactionTestModel unfused = MakeReactionTestModel(
          /* fuse_welded_links= */ false,
          /* reaction_forces_required= */ false, reverse_23, time_step);
      const ReactionTestModel fused = MakeReactionTestModel(
          /* fuse_welded_links= */ true, /* reaction_forces_required= */ true,
          reverse_23, time_step);
      auto eval_reactions = [](const ReactionTestModel& m) {
        return m.plant->get_reaction_forces_output_port().Eval<SpatialForces>(
            *m.context);
      };
      const SpatialForces& F_unfused = eval_reactions(unfused);
      const SpatialForces& F_fused = eval_reactions(fused);

      for (const Joint<double>* joint : std::vector<const Joint<double>*>{
               unfused.weld_W0, unfused.revolute, unfused.weld_23}) {
        SCOPED_TRACE(joint->name());
        const int k = joint->ordinal();
        // CompareMatrices() treats NaN as equal to NaN, so make sure the
        // reference value is a number. These joints all carry a load.
        ASSERT_FALSE(F_unfused[k].get_coeffs().hasNaN());
        EXPECT_GT(F_unfused[k].get_coeffs().norm(), 1.0);
        EXPECT_TRUE(CompareMatrices(F_fused[k].get_coeffs(),
                                    F_unfused[k].get_coeffs(),
                                    kForceTolerance));
      }
      for (const WeldJoint<double>* weld : {unfused.weld_12, unfused.weld_34}) {
        SCOPED_TRACE(weld->name());
        EXPECT_TRUE(
            F_fused[weld->ordinal()].get_coeffs().array().isNaN().all());
      }

      const RigidBody<double>& L4_unfused = *unfused.link4;
      const RigidBody<double>& L4_fused = *fused.link4;
      EXPECT_TRUE(
          L4_fused.EvalPoseInWorld(*fused.context)
              .IsNearlyEqualTo(L4_unfused.EvalPoseInWorld(*unfused.context),
                               kKinematicsTolerance));
      EXPECT_TRUE(CompareMatrices(
          L4_fused.EvalSpatialVelocityInWorld(*fused.context).get_coeffs(),
          L4_unfused.EvalSpatialVelocityInWorld(*unfused.context).get_coeffs(),
          kKinematicsTolerance));
      EXPECT_TRUE(CompareMatrices(
          L4_fused.EvalSpatialAccelerationInWorld(*fused.context).get_coeffs(),
          L4_unfused.EvalSpatialAccelerationInWorld(*unfused.context)
              .get_coeffs(),
          1e3 * kKinematicsTolerance));
    }
  }
}

/* The required reaction forces survive scalar conversion, both on the joints
and in the topology. */
template <typename T>
void CheckConvertedReactionTestModel(const MultibodyPlant<T>& converted,
                                     const ReactionTestModel& m) {
  EXPECT_EQ(GetInternalTree(converted).num_mobods(), 4);
  for (const WeldJoint<double>* weld :
       {m.weld_W0, m.weld_12, m.weld_23, m.weld_34}) {
    SCOPED_TRACE(weld->name());
    const WeldJoint<T>& converted_weld =
        converted.template GetJointByName<WeldJoint>(weld->name());
    EXPECT_EQ(converted_weld.reaction_force_required(),
              weld->reaction_force_required());
    EXPECT_EQ(IsModeled(converted, converted_weld),
              weld->reaction_force_required());
  }
}

GTEST_TEST(ReactionForceRequiredTest, ScalarConversion) {
  const ReactionTestModel m =
      MakeReactionTestModel(/* fuse_welded_links= */ true,
                            /* reaction_forces_required= */ true,
                            /* reverse_23= */ false);
  CheckConvertedReactionTestModel(
      *systems::System<double>::ToAutoDiffXd(*m.plant), m);
  CheckConvertedReactionTestModel(
      *systems::System<double>::ToSymbolic(*m.plant), m);
}

/* WeldFrames() passes its reaction_force_required argument on to the WeldJoint
it adds. */
GTEST_TEST(ReactionForceRequiredTest, WeldFrames) {
  MultibodyPlant<double> plant(0.0);
  plant.SetFuseWeldedLinks(true);
  const SpatialInertia<double> M =
      SpatialInertia<double>::SolidCubeWithMass(1.0, 0.1);
  const RigidBody<double>& body_A = plant.AddRigidBody("A", M);
  const RigidBody<double>& body_B = plant.AddRigidBody("B", M);
  const RigidBody<double>& body_C = plant.AddRigidBody("C", M);
  const RigidTransformd X_BC(Vector3d(0.0, 0.0, 1.0));
  const WeldJoint<double>& weld_WA =
      plant.WeldFrames(plant.world_frame(), body_A.body_frame());
  const WeldJoint<double>& weld_AB =
      plant.WeldFrames(body_A.body_frame(), body_B.body_frame(), {}, true);
  const WeldJoint<double>& weld_BC =
      plant.WeldFrames(body_B.body_frame(), body_C.body_frame(), X_BC, true);
  EXPECT_FALSE(weld_WA.reaction_force_required());
  EXPECT_TRUE(weld_AB.reaction_force_required());
  EXPECT_TRUE(weld_AB.X_FM().IsExactlyIdentity());
  EXPECT_TRUE(weld_BC.reaction_force_required());
  EXPECT_TRUE(weld_BC.X_FM().IsExactlyEqualTo(X_BC));

  // A is fused into World, while B and C each keep their own mobod.
  plant.Finalize();
  EXPECT_EQ(GetInternalTree(plant).num_mobods(), 3);
  EXPECT_FALSE(IsModeled(plant, weld_WA));
  EXPECT_TRUE(IsModeled(plant, weld_AB));
  EXPECT_TRUE(IsModeled(plant, weld_BC));
}

}  // namespace
}  // namespace multibody
}  // namespace drake
