#include "drake/geometry/meshcat_visualizer.h"

#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <msgpack.hpp>

#include "drake/common/find_resource.h"
#include "drake/common/test_utilities/eigen_matrix_compare.h"
#include "drake/common/test_utilities/expect_throws_message.h"
#include "drake/common/value.h"
#include "drake/geometry/meshcat_path_internal.h"
#include "drake/geometry/meshcat_types_internal.h"
#include "drake/geometry/proximity_properties.h"
#include "drake/multibody/parsing/parser.h"
#include "drake/multibody/plant/multibody_plant.h"
#include "drake/systems/analysis/simulator.h"
#include "drake/systems/framework/bus_value.h"
#include "drake/systems/framework/diagram_builder.h"
#include "drake/systems/primitives/constant_vector_source.h"

namespace drake {
namespace geometry {
namespace {

using drake::multibody::DeformableModel;
using drake::multibody::fem::DeformableBodyConfig;
using internal::DrakeMeshcatPath;
using multibody::AddMultibodyPlantSceneGraph;

// The tests in this file require a dependency on MultibodyPlant.  One could
// implement the tests without that dependency, but not without duplicating (or
// sharing) a significant amount of setup code like we see in
// DrakeVisualizerTest.
//
// Relative to DrakeVisualizerTest, this file does not have to provide test
// coverage for the message passing, nor for the variety of geometry types.
// Those are covered by the tests for Meshcat.  Here we only aim to demonstrate
// that we call Meshcat correctly from MeshcatVisualizer.
//
// The MultibodyPlant-based tests don't build MeshcatVisualizer<AutoDiffXd>
// directly. Parsing with AutoDiffXd is not supported and populating the MBP is
// more work than it's worth. The scalar-converted instance is tested and that
// provides sufficient evidence for the validity of the scalar type.
//
// Visualizing deformable geometry is a special case (see
// DeformableGeometryScalarTypes below).

class MeshcatVisualizerWithIiwaTest : public ::testing::Test {
 protected:
  MeshcatVisualizerWithIiwaTest() : meshcat_(std::make_shared<Meshcat>()) {}

  void SetUpDiagram(MeshcatVisualizerParams params = {}) {
    systems::DiagramBuilder<double> builder;
    auto [plant, scene_graph] = AddMultibodyPlantSceneGraph(&builder, 0.001);
    plant_ = &plant;
    scene_graph_ = &scene_graph;
    multibody::Parser(plant_).AddModelsFromUrl(
        "package://drake_models/iiwa_description/urdf/"
        "iiwa14_spheres_collision.urdf");
    plant.WeldFrames(plant.world_frame(),
                     plant.GetBodyByName("base").body_frame());
    plant.Finalize();

    auto zero_torque =
        builder.template AddSystem<systems::ConstantVectorSource<double>>(
            Eigen::VectorXd::Zero(7));
    builder.Connect(zero_torque->get_output_port(),
                    plant.get_actuation_input_port());

    visualizer_ = &MeshcatVisualizer<double>::AddToBuilder(
        &builder, scene_graph, meshcat_, std::move(params));

    diagram_ = builder.Build();
    context_ = diagram_->CreateDefaultContext();
  }

  void CheckVisible(const std::string& path, bool visibility) {
    ASSERT_TRUE(meshcat_->HasPath(path));
    const std::string property = meshcat_->GetPackedProperty(path, "visible");
    ASSERT_GT(property.size(), 0);
    msgpack::object_handle oh =
        msgpack::unpack(property.data(), property.size());
    auto data = oh.get().as<internal::SetPropertyData<bool>>();
    EXPECT_EQ(data.property, "visible");
    EXPECT_EQ(data.value, visibility);
  }

  std::shared_ptr<Meshcat> meshcat_;
  multibody::MultibodyPlant<double>* plant_{};
  SceneGraph<double>* scene_graph_{};
  MeshcatVisualizer<double>* visualizer_{};
  std::unique_ptr<systems::Diagram<double>> diagram_{};
  std::unique_ptr<systems::Context<double>> context_{};
};

TEST_F(MeshcatVisualizerWithIiwaTest, BasicTest) {
  SetUpDiagram();

  // Visibility remains unset until geometry gets added.
  EXPECT_EQ(meshcat_->GetPackedProperty("/drake/visualizer", "visible").size(),
            0);

  EXPECT_FALSE(meshcat_->HasPath("/drake/visualizer/iiwa14"));
  diagram_->ForcedPublish(*context_);
  EXPECT_TRUE(meshcat_->HasPath("/drake/visualizer/iiwa14"));
  for (int link = 0; link < 8; link++) {
    EXPECT_NE(meshcat_->GetPackedTransform(
                  fmt::format("/drake/visualizer/iiwa14/iiwa_link_{}", link)),
              "");
  }
  CheckVisible("/drake/visualizer", true);

  // Confirm that the transforms change after running a simulation.
  const std::string packed_X_W7 =
      meshcat_->GetPackedTransform("visualizer/iiwa14/iiwa_link_7");
  systems::Simulator<double> simulator(*diagram_);
  simulator.AdvanceTo(0.1);
  EXPECT_NE(meshcat_->GetPackedTransform("visualizer/iiwa14/iiwa_link_7"),
            packed_X_W7);
}

TEST_F(MeshcatVisualizerWithIiwaTest, PublishPeriod) {
  MeshcatVisualizerParams params;
  params.publish_period = 0.123;
  SetUpDiagram(params);
  auto periodic_events_map = visualizer_->MapPeriodicEventsByTiming();
  for (const auto& data_and_vector : periodic_events_map) {
    EXPECT_EQ(data_and_vector.second.size(), 1);  // only one periodic event
    EXPECT_EQ(data_and_vector.first.period_sec(), params.publish_period);
    EXPECT_EQ(data_and_vector.first.offset_sec(), 0.0);
  }
}

// A negative or NaN publish period is rejected.
TEST_F(MeshcatVisualizerWithIiwaTest, BadPublishPeriod) {
  for (const double period : {-1.0, std::numeric_limits<double>::quiet_NaN()}) {
    MeshcatVisualizerParams params;
    params.publish_period = period;
    DRAKE_EXPECT_THROWS_MESSAGE(SetUpDiagram(params),
                                ".*non-negative publish period.*");
  }
}

// A zero publish period means publishing on every step, not periodically.
TEST_F(MeshcatVisualizerWithIiwaTest, PerStepPublish) {
  MeshcatVisualizerParams params;
  params.publish_period = 0.0;
  SetUpDiagram(params);
  EXPECT_TRUE(visualizer_->MapPeriodicEventsByTiming().empty());
  auto events = visualizer_->AllocateCompositeEventCollection();
  visualizer_->GetPerStepEvents(visualizer_->GetMyContextFromRoot(*context_),
                                events.get());
  EXPECT_TRUE(events->HasPublishEvents());

  // The visualizer still tracks the simulation. (Publish first, so that the
  // baseline is the initial pose and not an empty string.)
  diagram_->ForcedPublish(*context_);
  const std::string packed_X_W7 =
      meshcat_->GetPackedTransform("visualizer/iiwa14/iiwa_link_7");
  systems::Simulator<double> simulator(*diagram_);
  simulator.AdvanceTo(0.1);
  EXPECT_NE(meshcat_->GetPackedTransform("visualizer/iiwa14/iiwa_link_7"),
            packed_X_W7);
}

// Confirms that all geometry registered to iiwa_link_7 in the urdf (in all
// three allowed roles) gets properly added.
TEST_F(MeshcatVisualizerWithIiwaTest, Roles) {
  // This also tests adding multiple MeshcatVisualizers to a single meshcat,
  // which is a common workflow in Python notebooks.
  MeshcatVisualizerParams params;
  for (Role role : {Role::kProximity, Role::kIllustration, Role::kPerception}) {
    params.role = role;
    SetUpDiagram(params);
    EXPECT_FALSE(meshcat_->HasPath("visualizer/iiwa14/iiwa_link_7"));
    diagram_->ForcedPublish(*context_);
    EXPECT_TRUE(meshcat_->HasPath("visualizer/iiwa14/iiwa_link_7"));
    auto& inspector = scene_graph_->model_inspector();
    FrameId iiwa_link_7 = plant_->GetBodyFrameIdOrThrow(
        plant_->GetBodyByName("iiwa_link_7").index());
    for (GeometryId geom_id : inspector.GetGeometries(iiwa_link_7, role)) {
      EXPECT_TRUE(meshcat_->HasPath(
          DrakeMeshcatPath::FromMeshcatPath("visualizer/iiwa14/iiwa_link_7")
              .AppendScopedName(inspector.GetName(geom_id))
              .ToString()));
    }
    meshcat_->Delete();
  }

  params.role = Role::kUnassigned;
  DRAKE_EXPECT_THROWS_MESSAGE(SetUpDiagram(params), ".*Role::kUnassigned.*");
}

// Tests that adding multiple MeshcatVisualizers using the same role to a
// single meshcat works, as this is a common workflow in Python notebooks.
TEST_F(MeshcatVisualizerWithIiwaTest, DuplicateRole) {
  MeshcatVisualizerParams params;
  params.role = Role::kIllustration;
  SetUpDiagram(params);
  SetUpDiagram(params);
}

TEST_F(MeshcatVisualizerWithIiwaTest, Prefix) {
  MeshcatVisualizerParams params;

  // Absolute path.
  params.prefix = "/foo";
  SetUpDiagram(params);
  EXPECT_EQ(visualizer_->get_name(), "meshcat_visualizer(/foo)");
  EXPECT_FALSE(meshcat_->HasPath("/foo/iiwa14"));
  diagram_->ForcedPublish(*context_);
  EXPECT_TRUE(meshcat_->HasPath("/foo/iiwa14"));
  EXPECT_FALSE(meshcat_->HasPath("/drake/visualizer"));

  // Relative path.
  params.prefix = "foo";
  EXPECT_FALSE(meshcat_->HasPath("/drake/foo/iiwa14"));
  SetUpDiagram(params);
  EXPECT_EQ(visualizer_->get_name(), "meshcat_visualizer(foo)");
  diagram_->ForcedPublish(*context_);
  EXPECT_TRUE(meshcat_->HasPath("/drake/foo/iiwa14"));
  EXPECT_FALSE(meshcat_->HasPath("/drake/visualizer"));
}

TEST_F(MeshcatVisualizerWithIiwaTest, NotVisibleByDefault) {
  // Set "visible" to start out false.
  MeshcatVisualizerParams params;
  params.visible_by_default = false;

  // Create and run the diagram.
  SetUpDiagram(params);
  systems::Simulator<double> simulator(*diagram_);
  simulator.AdvanceTo(0.1);

  // Confirm that the path was added but was set to be invisible.
  CheckVisible("/drake/visualizer", false);
}

TEST_F(MeshcatVisualizerWithIiwaTest, DeletePrefixOnInitialization) {
  MeshcatVisualizerParams params;
  params.delete_on_initialization_event = true;
  SetUpDiagram(params);
  // Scribble a transform onto the scene tree beneath the visualizer prefix.
  meshcat_->SetTransform("/drake/visualizer/my_random_path",
                         math::RigidTransformd());
  EXPECT_TRUE(meshcat_->HasPath("/drake/visualizer/my_random_path"));

  {  // Send an initialization event.
    auto events = diagram_->AllocateCompositeEventCollection();
    diagram_->GetInitializationEvents(*context_, events.get());
    const systems::EventStatus status =
        diagram_->Publish(*context_, events->get_publish_events());
    EXPECT_TRUE(status.succeeded());
  }
  // Confirm that my scribble was deleted.
  EXPECT_FALSE(meshcat_->HasPath("/drake/visualizer/my_random_path"));

  // Repeat, but this time with delete prefix disabled.
  params.delete_on_initialization_event = false;
  SetUpDiagram(params);
  meshcat_->SetTransform("/drake/visualizer/my_random_path",
                         math::RigidTransformd());
  {  // Send an initialization event.
    auto events = diagram_->AllocateCompositeEventCollection();
    diagram_->GetInitializationEvents(*context_, events.get());
    const systems::EventStatus status =
        diagram_->Publish(*context_, events->get_publish_events());
    EXPECT_TRUE(status.did_nothing());
  }
  // Confirm that my scribble remains.
  EXPECT_TRUE(meshcat_->HasPath("/drake/visualizer/my_random_path"));
}

TEST_F(MeshcatVisualizerWithIiwaTest, Delete) {
  SetUpDiagram();
  diagram_->ForcedPublish(*context_);
  EXPECT_TRUE(meshcat_->HasPath("/drake/visualizer"));
  visualizer_->Delete();
  EXPECT_FALSE(meshcat_->HasPath("/drake/visualizer"));
}

// If the results of Publish have been recorded to `animation`, then a
// SetTransform will have been set; we can check this by querying the
// "position".
bool has_iiwa_frame(const MeshcatAnimation& animation, int frame) {
  return animation
      .get_key_frame<std::vector<double>>(0, "visualizer/iiwa14/iiwa_link_1",
                                          "position")
      .has_value();
}

TEST_F(MeshcatVisualizerWithIiwaTest, Recording) {
  MeshcatVisualizerParams params;
  SetUpDiagram(params);

  // Publish once without recording and confirm that we don't have the iiwa
  // frame.
  diagram_->ForcedPublish(*context_);
  visualizer_->StartRecording();
  auto animation = visualizer_->get_mutable_recording();
  EXPECT_FALSE(has_iiwa_frame(*animation, 0));

  // Publish again *with* recording and confirm that we do now have the frame.
  diagram_->ForcedPublish(*context_);
  EXPECT_TRUE(has_iiwa_frame(*animation, 0));

  // Deleting the recording removes that frame.
  visualizer_->DeleteRecording();
  animation = visualizer_->get_mutable_recording();
  EXPECT_FALSE(has_iiwa_frame(*animation, 0));

  // We are still recording, so publish *will* add it.
  diagram_->ForcedPublish(*context_);
  EXPECT_TRUE(has_iiwa_frame(*animation, 0));

  // But if we stop recording, then it's not added.
  visualizer_->StopRecording();
  visualizer_->DeleteRecording();
  animation = visualizer_->get_mutable_recording();
  EXPECT_FALSE(has_iiwa_frame(*animation, 0));
  diagram_->ForcedPublish(*context_);
  EXPECT_FALSE(has_iiwa_frame(*animation, 0));

  // Now publish a time 0.0 and time = 1.0 and confirm we have the frames.
  animation = visualizer_->StartRecording();
  diagram_->ForcedPublish(*context_);
  context_->SetTime(1.0);
  diagram_->ForcedPublish(*context_);
  EXPECT_TRUE(has_iiwa_frame(*animation, 0));
  EXPECT_TRUE(
      has_iiwa_frame(*animation, std::floor(1.0 / params.publish_period)));

  // Confirm that PublishRecording runs.  Its correctness is established by
  // meshcat_manual_test.
  visualizer_->PublishRecording();
}

TEST_F(MeshcatVisualizerWithIiwaTest, RecordingWithoutSetTransform) {
  SetUpDiagram();
  diagram_->ForcedPublish(*context_);
  std::string X_7_message =
      meshcat_->GetPackedTransform("/drake/visualizer/iiwa14/iiwa_link_7");

  // Now update the position of the iiwa.
  plant_->SetPositions(&plant_->GetMyMutableContextFromRoot(context_.get()),
                       Eigen::VectorXd::Constant(7, .1));

  bool set_transforms_while_recording = false;
  visualizer_->StartRecording(set_transforms_while_recording);
  // This publish should *not* change the transform in the Meshcat scene tree.
  diagram_->ForcedPublish(*context_);
  EXPECT_EQ(
      meshcat_->GetPackedTransform("/drake/visualizer/iiwa14/iiwa_link_7"),
      X_7_message);

  set_transforms_while_recording = true;
  visualizer_->StartRecording(set_transforms_while_recording);
  // This publish *should* change the transform in the Meshcat scene tree.
  diagram_->ForcedPublish(*context_);
  EXPECT_NE(
      meshcat_->GetPackedTransform("/drake/visualizer/iiwa14/iiwa_link_7"),
      X_7_message);
}

// Confirm that the default frame rates match the publish period of the
// visualizer. Otherwise the rounding to an animation frame done in
// MeshcatAnimation can lead to odd visualization artifacts, like the first
// visualized frame not being the initial state. (Technically, it's OK to have
// the visualizer's publish period be any integer multiple of the meshcat
// recording's keyframe period; for expediency, we just test for exact
// equality.)
TEST_F(MeshcatVisualizerWithIiwaTest, RecordingFrameRate) {
  MeshcatVisualizerParams params;
  SetUpDiagram(params);

  // StartRecording via the MeshcatVisualizer API.
  visualizer_->StartRecording();
  MeshcatAnimation* animation = &meshcat_->get_mutable_recording();
  EXPECT_EQ(1.0 / animation->frames_per_second(), params.publish_period);
  visualizer_->DeleteRecording();

  // Set the animation to a different frame rate before our final test, for good
  // measure.
  meshcat_->StartRecording(12.3);
  animation = &meshcat_->get_mutable_recording();
  EXPECT_EQ(animation->frames_per_second(), 12.3);
  visualizer_->DeleteRecording();

  // StartRecording via the Meshcat API.
  meshcat_->StartRecording();
  animation = &meshcat_->get_mutable_recording();
  EXPECT_EQ(1.0 / animation->frames_per_second(), params.publish_period);
}

// With per-step publishing there is no publish period to derive a recording
// frame rate from, so the default period is used.
TEST_F(MeshcatVisualizerWithIiwaTest, RecordingFrameRatePerStep) {
  MeshcatVisualizerParams params;
  params.publish_period = 0.0;
  SetUpDiagram(params);

  visualizer_->StartRecording();
  const MeshcatAnimation& animation = meshcat_->get_mutable_recording();
  EXPECT_EQ(1.0 / animation.frames_per_second(),
            MeshcatVisualizerParams{}.publish_period);
}

TEST_F(MeshcatVisualizerWithIiwaTest, ScalarConversion) {
  SetUpDiagram();

  auto ad_diagram = diagram_->ToAutoDiffXd();
  auto ad_context = ad_diagram->CreateDefaultContext();

  // Call publish to provide code coverage for the AutoDiffXd version of
  // UpdateMeshcat / SetObjects SetTransforms.  We simply confirm that the code
  // doesn't blow up.
  ad_diagram->ForcedPublish(*ad_context);
}

// When opted-in by the user, we should display the hydroelastic tessellation
// instead of the primitive shape.
GTEST_TEST(MeshcatVisualizerTest, HydroGeometry) {
  auto meshcat = std::make_shared<Meshcat>();
  for (bool show_hydroelastic : {false, true}) {
    // Load a scene with hydroelastic geometry.
    systems::DiagramBuilder<double> builder;
    auto [plant, scene_graph] = AddMultibodyPlantSceneGraph(&builder, 0.001);
    multibody::Parser(&plant).AddModelsFromUrl(
        "package://drake/multibody/meshcat/test/hydroelastic.sdf");
    plant.Finalize();

    // Dig out a GeometryId that we just loaded.
    const auto& inspector = scene_graph.model_inspector();
    const auto& collision_pairs = inspector.GetCollisionCandidates();
    ASSERT_GT(collision_pairs.size(), 0);
    const GeometryId sphere1 = collision_pairs.begin()->first;
    ASSERT_EQ(inspector.GetName(sphere1), "two_bodies::body1_collision");

    // Add a proximity visualizer, with or without hydro.
    const std::string prefix = show_hydroelastic ? "show_hydro" : "non_hydro";
    MeshcatVisualizerParams params;
    params.role = Role::kProximity;
    params.show_hydroelastic = show_hydroelastic;
    params.prefix = prefix;
    MeshcatVisualizer<double>::AddToBuilder(&builder, scene_graph, meshcat,
                                            params);

    // Send the geometry to Meshcat.
    auto diagram = builder.Build();
    auto context = diagram->CreateDefaultContext();
    diagram->ForcedPublish(*context);

    // Read back the mesh for a hydroelastic shape. Its size (in bytes) will
    // tell us whether or not hydro was used -- the normal representation is
    // just the ellipse axes (very small); the hydro representation is all
    // of the tessellated faces (very large).
    const std::string data = meshcat->GetPackedObject(
        DrakeMeshcatPath::FromMeshcatPath(fmt::format("/drake/{}", prefix))
            .AppendScopedName("two_bodies::body1")
            .AppendScopedName(inspector.GetName(sphere1))
            .ToString());
    if (show_hydroelastic) {
      EXPECT_GT(data.size(), 5000);
      // The BufferGeometry has explicitly declared its material to be flat
      // shaded. The encoding includes the property name and the value \xC3 for
      // true. (False is \xC2.)
      EXPECT_THAT(data, testing::HasSubstr("flatShading\xC3")) << data;
    } else {
      EXPECT_LT(data.size(), 1000);
    }
  }
}

// When visualizing proximity geometry, if a geometry has a convex hull it is
// used in place of the geometry.
GTEST_TEST(MeshcatVisualizerTest, ConvexHull) {
  auto meshcat = std::make_shared<Meshcat>();

  // Load a scene with mesh collision geometry.
  systems::DiagramBuilder<double> builder;
  auto [plant, scene_graph] = AddMultibodyPlantSceneGraph(&builder, 0.001);
  multibody::Parser(&plant).AddModelsFromUrl(
      "package://drake/geometry/render/test/box.sdf");
  plant.Finalize();

  // Dig out a GeometryId that we just loaded.
  const auto& inspector = scene_graph.model_inspector();
  const GeometryId box_id =
      inspector.GetAllGeometryIds(Role::kProximity).front();
  ASSERT_EQ(inspector.GetName(box_id), "box::collision");
  ASSERT_NE(inspector.GetConvexHull(box_id), nullptr);
  ASSERT_EQ(inspector.GetShape(box_id).type_name(), "Mesh");
  // We didn't add anything with a hydroelastic representation.
  ASSERT_TRUE(std::holds_alternative<std::monostate>(
      inspector.maybe_get_hydroelastic_mesh(box_id)));

  // Add a proximity visualizer.
  // We set show_hydroelastic to true to make sure the convex hull still comes
  // through for meshes that don't have hydro representations (see above).
  // This does *not* test the case where a mesh has both a hydro representation
  // and a convex mesh. The test criterion below (BufferGeometry) is unable to
  // distinguish between visualized hydro geometry and convex hull.
  MeshcatVisualizerParams params{.role = Role::kProximity,
                                 .show_hydroelastic = true};
  MeshcatVisualizer<double>::AddToBuilder(&builder, scene_graph, meshcat,
                                          params);

  // Send the geometry to Meshcat.
  auto diagram = builder.Build();
  auto context = diagram->CreateDefaultContext();
  diagram->ForcedPublish(*context);

  // Read back the mesh shape. The message would have type _meshfile_object if
  // the obj had been sent. If, however, the generated convex hull is sent, the
  // type will be BufferGeometry.
  const std::string data = meshcat->GetPackedObject(
      DrakeMeshcatPath::FromMeshcatPath(fmt::format("/drake/{}", params.prefix))
          .AppendScopedName("box::box")
          .AppendScopedName(inspector.GetName(box_id))
          .ToString());
  EXPECT_THAT(data, testing::HasSubstr("BufferGeometry"));
}

// Confirms that paths are added for different geometry types -- in this case
// a Mesh referencing a VTK file and a Sphere representing all primitives.
GTEST_TEST(MeshcatVisualizerTest, DeformableGeometry) {
  auto meshcat = std::make_shared<Meshcat>();

  /* Set up a deformable bodies. Values are just an example here */
  DeformableBodyConfig<double> deformable_config;
  deformable_config.set_youngs_modulus(1e4);
  deformable_config.set_poissons_ratio(0.4);
  deformable_config.set_mass_density(1e3);
  deformable_config.set_stiffness_damping_coefficient(0.01);

  ProximityProperties prox_props;
  IllustrationProperties illus_props;

  const math::RigidTransformd X_WB(Vector3<double>(0.0, 0.0, 0.0));
  const Mesh mesh(FindResourceOrThrow(
      "drake/examples/multibody/deformable/models/torus.vtk"));
  const Sphere sphere(1.0);

  const double kRezHint = 0.5;

  std::vector<const Shape*> testing_shapes{&mesh, &sphere};

  for (const auto& shape : testing_shapes) {
    SCOPED_TRACE(shape->type_name());

    // Load a scene with mesh collision geometry.
    systems::DiagramBuilder<double> builder;
    auto [plant, scene_graph] = AddMultibodyPlantSceneGraph(&builder, 0.001);

    DeformableModel<double>& deformable_model =
        plant.mutable_deformable_model();

    auto instance = std::make_unique<GeometryInstance>(X_WB, *shape, "object");
    instance->set_proximity_properties(prox_props);
    instance->set_illustration_properties(illus_props);
    deformable_model.RegisterDeformableBody(std::move(instance),
                                            deformable_config, kRezHint);

    plant.Finalize();

    // We set show_hydroelastic to true to make sure the deformable still comes
    // through for meshes that don't have hydro representations (see above).
    const MeshcatVisualizerParams params{
        .role = Role::kIllustration,
        .prefix = std::string(shape->type_name()),
        .show_hydroelastic = true};
    MeshcatVisualizer<double>::AddToBuilder(&builder, scene_graph, meshcat,
                                            params);

    auto diagram = builder.Build();
    auto context = diagram->CreateDefaultContext();

    auto expected_path = fmt::format(
        "/drake/{}/deformable_geometries/DefaultModelInstance/object",
        params.prefix);
    EXPECT_FALSE(meshcat->HasPath(expected_path));
    // Send the geometry to Meshcat.
    diagram->ForcedPublish(*context);
    EXPECT_TRUE(meshcat->HasPath(expected_path));

    // Note: When this no longer throws, this test should be converted to run
    // against both scalar types and the test DeformableGeometryScalarTypes can
    // be removed.
    DRAKE_EXPECT_THROWS_MESSAGE(
        diagram->ToAutoDiffXd(),
        ".*because its DeformableModel has 1 registered deformable body.*");
  }
}

// Confirms that a SceneGraph geometry version change (here caused by updating
// illustration properties) triggers re-registration of a deformable geometry
// in MeshcatVisualizer, including picking up the new color.
GTEST_TEST(MeshcatVisualizerTest, DeformableGeometrySceneGraphVersionChange) {
  auto meshcat = std::make_shared<Meshcat>();

  DeformableBodyConfig<double> config;
  config.set_youngs_modulus(1e4);
  config.set_poissons_ratio(0.4);
  config.set_mass_density(1e3);
  config.set_stiffness_damping_coefficient(0.01);

  systems::DiagramBuilder<double> builder;
  auto [plant, scene_graph] = AddMultibodyPlantSceneGraph(&builder, 0.001);
  DeformableModel<double>& deformable_model = plant.mutable_deformable_model();

  IllustrationProperties illus_props;
  const Rgba red(1, 0, 0);
  const Rgba blue(0, 0, 1);
  illus_props.AddProperty("phong", "diffuse", red);

  auto instance = std::make_unique<GeometryInstance>(math::RigidTransformd{},
                                                     Sphere(1.0), "body");
  instance->set_proximity_properties(ProximityProperties{});
  instance->set_illustration_properties(illus_props);
  const auto body_id =
      deformable_model.RegisterDeformableBody(std::move(instance), config, 0.5);

  plant.Finalize();

  const GeometryId geom_id = deformable_model.GetGeometryId(body_id);

  MeshcatVisualizer<double>::AddToBuilder(
      &builder, scene_graph, meshcat,
      MeshcatVisualizerParams{.role = Role::kIllustration});

  auto diagram = builder.Build();
  auto context = diagram->CreateDefaultContext();

  // First publish establishes the deformable in Meshcat with the initial color.
  diagram->ForcedPublish(*context);
  const std::string path =
      "/drake/visualizer/deformable_geometries/DefaultModelInstance/body";
  ASSERT_TRUE(meshcat->HasPath(path));
  const std::string packed_initial = meshcat->GetPackedObject(path);
  ASSERT_FALSE(packed_initial.empty());

  // Updating illustration properties bumps the geometry version. On the next
  // publish, MeshcatVisualizer should detect the change, re-register the
  // deformable (picking up the new color), and re-send the mesh to Meshcat.
  IllustrationProperties new_illus_props;
  new_illus_props.AddProperty("phong", "diffuse", blue);
  auto& sg_context =
      diagram->GetMutableSubsystemContext(scene_graph, context.get());
  scene_graph.AssignRole(&sg_context, *plant.get_source_id(), geom_id,
                         new_illus_props, RoleAssign::kReplace);

  diagram->ForcedPublish(*context);
  ASSERT_TRUE(meshcat->HasPath(path));
  // We use the fact that the packed data doesn't match as evidence that the
  // geometry changed because of the SceneGraph change. If this assumption
  // proves too aggressive in the future, we can be more explicit about the
  // nature of the change.
  EXPECT_NE(meshcat->GetPackedObject(path), packed_initial);
}

// MeshcatVisualizer supports deformable geometry for both T = double and
// T = AutoDiffXd. The MultibodyPlant-based test above exercises the double
// path; the AutoDiffXd deformable pipeline is not yet supported by
// MultibodyPlant (DeformableModel::CloneToAutoDiffXd produces an empty model),
// so here we drive a SceneGraph<AutoDiffXd> directly to confirm the visualizer
// registers and broadcasts deformable geometry.
template <typename T>
void TestDeformableScalar() {
  SCOPED_TRACE(fmt::format("TestDeformableScalar<{}>", NiceTypeName::Get<T>()));
  auto meshcat = std::make_shared<Meshcat>();

  SceneGraph<T> scene_graph;
  const SourceId s_id = scene_graph.RegisterSource("test");

  const math::RigidTransformd X_WG(Vector3<double>(0.0, 0.0, 0.0));
  const Mesh shape(FindResourceOrThrow(
      "drake/examples/multibody/deformable/models/torus.vtk"));
  auto instance = std::make_unique<GeometryInstance>(X_WG, shape, "object");
  instance->set_illustration_properties(IllustrationProperties());
  constexpr double kRezHint = 0.5;
  const GeometryId deformable_id = scene_graph.RegisterDeformableGeometry(
      s_id, scene_graph.world_frame_id(), std::move(instance), kRezHint);

  // The reference mesh determines the number of vertex configuration values.
  const VolumeMesh<double>* reference_mesh =
      scene_graph.model_inspector().GetReferenceMesh(deformable_id);
  ASSERT_NE(reference_mesh, nullptr);

  auto sg_context = scene_graph.CreateDefaultContext();
  GeometryConfigurationVector<T> configurations;
  configurations.set_value(
      deformable_id, VectorX<T>::Zero(reference_mesh->num_vertices() * 3));
  scene_graph.get_source_configuration_port(s_id).FixValue(sg_context.get(),
                                                           configurations);
  const auto& query_object =
      scene_graph.get_query_output_port().template Eval<QueryObject<T>>(
          *sg_context);

  const MeshcatVisualizerParams params{.role = Role::kIllustration};
  MeshcatVisualizer<T> visualizer(meshcat, params);
  auto vis_context = visualizer.CreateDefaultContext();
  visualizer.query_object_input_port().FixValue(vis_context.get(),
                                                query_object);

  const std::string expected_path =
      "/drake/visualizer/deformable_geometries/object";
  EXPECT_FALSE(meshcat->HasPath(expected_path));
  visualizer.ForcedPublish(*vis_context);
  EXPECT_TRUE(meshcat->HasPath(expected_path));
}

GTEST_TEST(MeshcatVisualizerTest, DeformableGeometryScalarTypes) {
  TestDeformableScalar<double>();
  TestDeformableScalar<AutoDiffXd>();
}

GTEST_TEST(MeshcatVisualizerTest, MultipleModels) {
  auto meshcat = std::make_shared<Meshcat>();

  systems::DiagramBuilder<double> builder;
  auto [plant, scene_graph] = AddMultibodyPlantSceneGraph(&builder, 0.001);
  const std::string urdf_url =
      "package://drake_models/iiwa_description/urdf/"
      "iiwa14_no_collision.urdf";
  auto iiwa0 = multibody::Parser(&plant).AddModelsFromUrl(urdf_url).at(0);
  plant.WeldFrames(plant.world_frame(),
                   plant.GetBodyByName("base", iiwa0).body_frame());
  auto iiwa1 =
      multibody::Parser(&plant, "second").AddModelsFromUrl(urdf_url).at(0);
  plant.WeldFrames(plant.world_frame(),
                   plant.GetBodyByName("base", iiwa1).body_frame());
  plant.Finalize();

  auto zero_torque = builder.AddSystem<systems::ConstantVectorSource>(
      Eigen::VectorXd::Zero(7));
  builder.Connect(zero_torque->get_output_port(),
                  plant.get_actuation_input_port(iiwa0));
  builder.Connect(zero_torque->get_output_port(),
                  plant.get_actuation_input_port(iiwa1));

  // Use the query_output_port version of AddToBuilder.
  MeshcatVisualizer<double>::AddToBuilder(
      &builder, scene_graph.get_query_output_port(), meshcat);

  auto diagram = builder.Build();
  auto context = diagram->CreateDefaultContext();

  EXPECT_FALSE(meshcat->HasPath("/drake/visualizer/iiwa14"));
  EXPECT_FALSE(meshcat->HasPath("/drake/visualizer/second/iiwa14"));

  diagram->ForcedPublish(*context);

  EXPECT_TRUE(meshcat->HasPath("/drake/visualizer/iiwa14"));
  EXPECT_TRUE(meshcat->HasPath("/drake/visualizer/second/iiwa14"));
  for (int link = 0; link < 8; link++) {
    EXPECT_NE(meshcat->GetPackedTransform(
                  fmt::format("/drake/visualizer/iiwa14/iiwa_link_{}", link)),
              "");
    EXPECT_NE(meshcat->GetPackedTransform(fmt::format(
                  "/drake/visualizer/second/iiwa14/iiwa_link_{}", link)),
              "");
  }
}

// Decodes the most recent transform that `meshcat` holds for `path`.
Eigen::Matrix4d GetTransformMatrix(const Meshcat& meshcat,
                                   std::string_view path) {
  const std::string message = meshcat.GetPackedTransform(path);
  EXPECT_FALSE(message.empty());
  if (message.empty()) {
    return Eigen::Matrix4d::Constant(std::numeric_limits<double>::quiet_NaN());
  }
  msgpack::object_handle oh = msgpack::unpack(message.data(), message.size());
  const auto decoded = oh.get().as<internal::SetTransformData>();
  return Eigen::Map<const Eigen::Matrix4d>(decoded.matrix);
}

// A "/" in a frame or geometry name is replaced by "⌿" (U+233F) in its Meshcat
// path, so a body
// named "a/b" is not nested under a body named "a" (#25303). Were it nested,
// Meshcat would compose the two world poses and draw "a/b" in the wrong place.
GTEST_TEST(MeshcatVisualizerTest, SlashInNames) {
  auto meshcat = std::make_shared<Meshcat>();

  systems::DiagramBuilder<double> builder;
  auto [plant, scene_graph] = AddMultibodyPlantSceneGraph(&builder, 0.0);
  const auto M =
      multibody::SpatialInertia<double>::SolidBoxWithMass(1.0, 0.1, 0.1, 0.1);
  const auto& a = plant.AddRigidBody("a", M);
  const auto& b = plant.AddRigidBody("a/b", M);
  plant.RegisterVisualGeometry(a, math::RigidTransformd(), Box(0.1, 0.1, 0.1),
                               "box", Eigen::Vector4d(1, 0, 0, 1));
  plant.RegisterVisualGeometry(b, math::RigidTransformd(), Box(0.1, 0.1, 0.1),
                               "box/1", Eigen::Vector4d(1, 0, 0, 1));
  // A is flipped upside down; B hangs below it.
  const math::RigidTransformd X_WA(math::RotationMatrixd::MakeXRotation(M_PI),
                                   Eigen::Vector3d(0, 0, 2));
  const math::RigidTransformd X_AB(Eigen::Vector3d(0, 0, -0.5));
  plant.WeldFrames(plant.world_frame(), a.body_frame(), X_WA);
  plant.WeldFrames(a.body_frame(), b.body_frame(), X_AB);
  plant.Finalize();
  MeshcatVisualizer<double>::AddToBuilder(&builder, scene_graph, meshcat);
  auto diagram = builder.Build();
  auto context = diagram->CreateDefaultContext();
  diagram->ForcedPublish(*context);

  // Body "a/b" is a sibling of "a", not its child, and its geometry "box/1" is
  // a single element.
  EXPECT_TRUE(meshcat->HasPath("/drake/visualizer/a⌿b/box⌿1"));
  EXPECT_FALSE(meshcat->HasPath("/drake/visualizer/a/b"));
  // Each body's transform is its pose in the world.
  const double kTol = 1e-14;
  EXPECT_TRUE(
      CompareMatrices(GetTransformMatrix(*meshcat, "/drake/visualizer/a"),
                      X_WA.GetAsMatrix4(), kTol));
  EXPECT_TRUE(
      CompareMatrices(GetTransformMatrix(*meshcat, "/drake/visualizer/a⌿b"),
                      (X_WA * X_AB).GetAsMatrix4(), kTol));
}

// Use geometry properties to control which geometry is shown.
GTEST_TEST(MeshcatVisualizerTest, AcceptingProperty) {
  for (bool include_unspecified_accepting : {true, false}) {
    for (const std::string accepting : {"", "prefix", "no_match"}) {
      SCOPED_TRACE(fmt::format("include_unspecified = {}, accepting_str = {}",
                               include_unspecified_accepting,
                               accepting.empty() ? "null" : accepting.c_str()));

      // Load a simple model with one geometry.
      auto meshcat = std::make_shared<Meshcat>();
      systems::DiagramBuilder<double> builder;
      auto [plant, scene_graph] = AddMultibodyPlantSceneGraph(&builder, 0.001);
      multibody::Parser(&plant).AddModelsFromUrl(
          "package://drake/geometry/render/test/box.sdf");
      plant.Finalize();

      // Add the accepting tag (if given) to the geometry.
      auto& inspector = scene_graph.model_inspector();
      const FrameId body_frame =
          plant.GetBodyFrameIdOrThrow(plant.GetBodyByName("box").index());
      const auto geom_ids =
          inspector.GetGeometries(body_frame, Role::kIllustration);
      DRAKE_DEMAND(geom_ids.size() == 1);
      const GeometryId geom_id = *geom_ids.begin();
      const IllustrationProperties* old_props =
          scene_graph.model_inspector().GetIllustrationProperties(geom_id);
      DRAKE_DEMAND(old_props != nullptr);
      if (!accepting.empty()) {
        IllustrationProperties new_props(*old_props);
        new_props.AddProperty("meshcat", "accepting", accepting);
        scene_graph.AssignRole(*plant.get_source_id(), geom_id, new_props,
                               RoleAssign::kReplace);
      }

      // Create the visualizer.
      MeshcatVisualizerParams params;
      params.include_unspecified_accepting = include_unspecified_accepting;
      params.prefix = "prefix";
      MeshcatVisualizer<double>::AddToBuilder(&builder, scene_graph, meshcat,
                                              params);
      auto diagram = builder.Build();
      auto context = diagram->CreateDefaultContext();

      // Publish geometry. Check whether the shape was published.
      const std::string geom_path =
          DrakeMeshcatPath::FromMeshcatPath("prefix/box/box")
              .AppendScopedName(inspector.GetName(geom_id))
              .ToString();
      const bool should_show =
          (accepting == "prefix") ||
          (include_unspecified_accepting && accepting.empty());
      diagram->ForcedPublish(*context);
      EXPECT_EQ(meshcat->HasPath(geom_path), should_show);
    }
  }
}

// Tests to see if the given meshcat instance has had the named double-valued
// property set for the given path. Returns the value if so, nullopt otherwise.
std::optional<double> GetDoubleProperty(const Meshcat& meshcat,
                                        const std::string& path,
                                        const std::string& property) {
  const std::string bytes = meshcat.GetPackedProperty(path, property);
  if (bytes.empty()) {
    return {};
  }
  msgpack::object_handle oh = msgpack::unpack(bytes.data(), bytes.size());
  auto decoded = oh.get().as<internal::SetPropertyData<double>>();
  return decoded.value;
}

// Tests to see if the given meshcat instance has had the named vector-valued
// property set for the given path. Returns the value if so, nullopt otherwise.
std::optional<std::vector<double>> GetVectorProperty(
    const Meshcat& meshcat, const std::string& path,
    const std::string& property) {
  const std::string bytes = meshcat.GetPackedProperty(path, property);
  if (bytes.empty()) {
    return {};
  }
  msgpack::object_handle oh = msgpack::unpack(bytes.data(), bytes.size());
  auto decoded = oh.get().as<internal::SetPropertyData<std::vector<double>>>();
  return decoded.value;
}

// Exercises MeshcatVisualizer's surface-velocity contract. Constructor data
// associates a SceneGraph frame id with (1) an axis expressed in that frame and
// (2) a BusValue signal name. MeshcatVisualizer has the following
// responsibilities:
//
//   1. For geometry on a configured frame, the visualizer must always set
//     `crawl_axis`, expressed in the *geometry* frame.
//   2. When the port contains the configured signal, the visualizer must also
//      copy its value to `crawl_displacement`.
//   3. The negative path for which geometries do not have those properties
//      set. See the test for details.
//
// We create a small diagram with a SceneGraph and a MeshcatVisualizer. One
// frame is provided surface velocity data and one not. We then perturb the
// state of the inputs and confirm that the properties are set only when we
// expect them to be.
GTEST_TEST(MeshcatVisualizerTest, SurfaceDisplacement) {
  // First build a diagram with SceneGraph and MeshcatVisualizer. We'll export
  // some ports to facilitate the test.

  auto meshcat = std::make_shared<Meshcat>();
  systems::DiagramBuilder<double> builder;

  // Add and populate SceneGraph (a prerequisite to specifying surface velocity
  // data for MeshcatVisualizer).
  auto* scene_graph = builder.AddSystem<SceneGraph<double>>();
  const SourceId source_id = scene_graph->RegisterSource("source");

  // Registers a frame and geometry, returning their ids. They share the same
  // name.
  auto add_geometry = [scene_graph, source_id](const std::string& name) {
    const FrameId f_id =
        scene_graph->RegisterFrame(source_id, GeometryFrame(name));
    // Make X_BG != I, so we can tell that axis_B is re-expressed as axis_G.
    const math::RigidTransformd X_BG(
        math::RotationMatrixd::MakeZRotation(M_PI / 2.0),
        Eigen::Vector3d::Zero());
    auto instance = std::make_unique<GeometryInstance>(
        X_BG, std::make_unique<Box>(1.0, 0.5, 0.1), name);
    instance->set_illustration_properties(IllustrationProperties());
    const GeometryId g_id =
        scene_graph->RegisterGeometry(source_id, f_id, std::move(instance));
    return std::pair<FrameId, GeometryId>{f_id, g_id};
  };

  const auto [moving_frame_id, moving_geo_id] = add_geometry("moving");
  const auto [static_frame_id, static_geo_id] = add_geometry("static");

  // Now add MeshcatVisualizer; only the moving frame is configured for surface
  // velocity.
  // We'll claim a single signal for surface displacements.
  const std::string signal_name = "signal_name_doesn't_have_to_match_anything";
  const std::map<FrameId, MeshcatVisualizerSurfaceVelocityData> surface_data{
      {moving_frame_id,
       {.displacement_signal_name = signal_name,
        .axis_B = Eigen::Vector3d::UnitX()}}};
  auto& visualizer = MeshcatVisualizer<double>::AddToBuilder(
      &builder, *scene_graph, meshcat, {}, surface_data);

  // Export the input ports.
  const systems::InputPortIndex poses_input = builder.ExportInput(
      scene_graph->get_source_pose_port(source_id), "source_poses");
  const systems::InputPortIndex displacements_input = builder.ExportInput(
      visualizer.surface_displacements_input_port(), "surface_displacements");

  auto diagram = builder.Build();
  auto context = diagram->CreateDefaultContext();

  // Specific frame poses are irrelevant to this test, we simply need *some*
  // poses that can be evaluated.
  FramePoseVector<double> poses;
  poses.set_value(moving_frame_id, math::RigidTransformd{});
  poses.set_value(static_frame_id, math::RigidTransformd{});
  diagram->get_input_port(poses_input).FixValue(context.get(), poses);

  // Determine the paths of our added geometries.
  const auto& inspector = scene_graph->model_inspector();
  const std::string moving_geo_path =
      DrakeMeshcatPath::FromMeshcatPath("visualizer/moving")
          .AppendScopedName(inspector.GetName(moving_geo_id))
          .ToString();
  const std::string static_geo_path =
      DrakeMeshcatPath::FromMeshcatPath("visualizer/static")
          .AppendScopedName(inspector.GetName(static_geo_id))
          .ToString();

  // Surface axes are sent when geometry is first published. The axis is
  // expressed in frame B and must be transformed into geometry frame G.
  diagram->ForcedPublish(*context);
  // Geometry affixed to frame with declared surface velocity reports crawl
  // axis in the geometry frame.
  const std::optional<std::vector<double>> axis =
      GetVectorProperty(*meshcat, moving_geo_path, "crawl_axis");
  ASSERT_TRUE(axis.has_value());
  EXPECT_TRUE(CompareMatrices(Eigen::Map<const Eigen::Vector3d>(axis->data()),
                              -Eigen::Vector3d::UnitY(), 1e-15));
  // Geometry with no surface velocity, as no axis.
  EXPECT_FALSE(
      GetVectorProperty(*meshcat, static_geo_path, "crawl_axis").has_value());
  // No bus connected --> the crawl_displacement doesn't get set for anyone.
  EXPECT_FALSE(
      GetDoubleProperty(*meshcat, moving_geo_path, "crawl_displacement")
          .has_value());
  EXPECT_FALSE(
      GetDoubleProperty(*meshcat, static_geo_path, "crawl_displacement")
          .has_value());

  // A connected bus without the configured signal also leaves the geometry
  // unchanged.
  systems::BusValue bus;
  bus.Set("wrong_signal", Value<double>(1.0));
  diagram->get_input_port(displacements_input).FixValue(context.get(), bus);
  diagram->ForcedPublish(*context);
  EXPECT_FALSE(
      GetDoubleProperty(*meshcat, moving_geo_path, "crawl_displacement")
          .has_value());
  EXPECT_FALSE(
      GetDoubleProperty(*meshcat, static_geo_path, "crawl_displacement")
          .has_value());

  // Now we add a *valid* signal to the bus. The bad signal is still ignored,
  // but the valid signal is used.
  bus.Set(signal_name, Value<double>(2.25));
  diagram->get_input_port(displacements_input).FixValue(context.get(), bus);
  diagram->ForcedPublish(*context);
  const std::optional<double> displacement =
      GetDoubleProperty(*meshcat, moving_geo_path, "crawl_displacement");
  ASSERT_TRUE(displacement.has_value());
  EXPECT_EQ(*displacement, 2.25);
  EXPECT_FALSE(
      GetDoubleProperty(*meshcat, static_geo_path, "crawl_displacement")
          .has_value());
}

// Full system acceptance test of setting alpha slider values (including the
// initial value).
TEST_F(MeshcatVisualizerWithIiwaTest, AlphaSlidersSystemCheck) {
  // Note: due to the quantizing effect of the slider, we can't set an
  // arbitrary value for the initial slider value and expect a perfect match.
  // Only values that are integer multiples of 0.02 will work.
  const MeshcatVisualizerParams params{.enable_alpha_slider = true,
                                       .initial_alpha_slider_value = 0.5};
  SetUpDiagram(params);
  systems::Simulator<double> simulator(*diagram_);

  EXPECT_EQ(meshcat_->GetSliderValue("visualizer α"), 0.5);

  // Simulate for a moment and publish to populate the visualizer.
  simulator.AdvanceTo(0.1);
  diagram_->ForcedPublish(*context_);

  meshcat_->SetSliderValue("visualizer α", 0.5);

  // Simulate and publish again to cause an update.
  simulator.AdvanceTo(0.1);
  diagram_->ForcedPublish(*context_);
}

// Check the effect that changing alpha sliders has on geometry opacity.
// MeshcatVisualizer now has limited logic for controlling alpha based on slider
// value -- the majority of the heavy lifting is done by meshcat.js.
// MeshcatVisualizer is responsible for initializing all of the initial alphas
// and efficiently updating after the fact. We'll be checking that the expected
// messages have been sent.
GTEST_TEST(MeshcatVisualizerTest, AlphaSliderCheckResults) {
  // Load a simple model with one geometry.
  auto meshcat = std::make_shared<Meshcat>();
  systems::DiagramBuilder<double> builder;
  auto [plant, scene_graph] = AddMultibodyPlantSceneGraph(&builder, 0.001);
  multibody::Parser(&plant).AddModelsFromUrl(
      "package://drake/geometry/render/test/box.sdf");
  plant.Finalize();

  // Get the geometry id so we can create the path for the geometry.
  auto& inspector = scene_graph.model_inspector();
  const FrameId body_frame =
      plant.GetBodyFrameIdOrThrow(plant.GetBodyByName("box").index());
  const auto geom_ids =
      inspector.GetGeometries(body_frame, Role::kIllustration);
  DRAKE_DEMAND(geom_ids.size() == 1);
  const GeometryId geom_id = *geom_ids.begin();
  const std::string geom_path =
      DrakeMeshcatPath::FromMeshcatPath("visualizer/box/box")
          .AppendScopedName(inspector.GetName(geom_id))
          .ToString();

  // Create the visualizer.
  MeshcatVisualizerParams params;
  params.prefix = "visualizer";
  params.enable_alpha_slider = true;
  MeshcatVisualizer<double>::AddToBuilder(&builder, scene_graph, meshcat,
                                          params);
  auto diagram = builder.Build();
  auto context = diagram->CreateDefaultContext();

  // After instantiation, the first publish should initialize the modulated
  // opacity for each geometry individually with the initial value of 1.
  diagram->ForcedPublish(*context);
  const std::optional<double> init_alpha =
      GetDoubleProperty(*meshcat, geom_path, "modulated_opacity");
  ASSERT_TRUE(init_alpha.has_value());
  EXPECT_EQ(*init_alpha, 1.0);

  // The opacity value started as one, attempting to redundantly "change" it to
  // the same value will do nothing.
  meshcat->SetSliderValue("visualizer α", 1.0);
  diagram->ForcedPublish(*context);
  ASSERT_FALSE(GetDoubleProperty(*meshcat, params.prefix, "modulated_opacity")
                   .has_value());

  // For a somewhat arbitrary sequence of opacity values, we're confirming that
  // the slider value is always set to the "modulating_opacity" property.
  // These values must be integer multiples of 0.02 between 0.02 and 1 -- this
  // is how the slider is configured -- and 1 must not come first -- because
  // the slider value started as one, and setting it redundantly is ignored.
  for (const double slider_value : {0.2, 0.76, 1.0, 0.02}) {
    meshcat->SetSliderValue("visualizer α", slider_value);
    diagram->ForcedPublish(*context);

    // We should have dispatched a set property on the *visualizer root* with
    // the given slider value.
    const std::optional<double> mod_opacity_value =
        GetDoubleProperty(*meshcat, params.prefix, "modulated_opacity");
    ASSERT_TRUE(mod_opacity_value.has_value());
    EXPECT_EQ(*mod_opacity_value, slider_value);
  }
}

GTEST_TEST(MeshcatVisualizerTest, RealtimeRate) {
  // MeshcatVisualizer doesn't compute realtime rate, but it is responsible for
  // calling Meshcat::SetSimulationTime() (which has been tested elsewhere).
  // Here we just need proof that we're doing so when we publish.
  //
  // To that end, we'll change the times in the context and force publish. We'll
  // confirm that meshcat reports that simulation time.
  systems::DiagramBuilder<double> builder;
  auto [plant, scene_graph] = AddMultibodyPlantSceneGraph(&builder, 0.0);
  plant.Finalize();
  MeshcatParams meshcat_params{.realtime_rate_period = 0.125 /*seconds*/};
  auto meshcat = std::make_shared<Meshcat>(meshcat_params);
  auto& visualizer =
      MeshcatVisualizer<double>::AddToBuilder(&builder, scene_graph, meshcat);
  auto diagram = builder.Build();
  auto context = diagram->CreateDefaultContext();
  auto& vis_context = visualizer.GetMyContextFromRoot(*context);

  constexpr double kT = 1.5;
  context->SetTime(kT);
  visualizer.ForcedPublish(vis_context);
  ASSERT_EQ(meshcat->GetSimulationTime(), kT);
}

TEST_F(MeshcatVisualizerWithIiwaTest, Graphviz) {
  SetUpDiagram();
  EXPECT_THAT(visualizer_->GetGraphvizString(),
              testing::HasSubstr("-> meshcat_in"));
}

GTEST_TEST(MeshcatVisualizerTest, DiffuseMapIllustrationProperty) {
  auto meshcat = std::make_shared<Meshcat>();
  systems::DiagramBuilder<double> builder;
  auto [plant, scene_graph] =
      multibody::AddMultibodyPlantSceneGraph(&builder, 0.001);
  const std::string sdf_content = R"""(
<?xml version="1.0"?>
<sdf version="1.7">
  <model name="box">
    <link name="box">
      <visual name="visual">
        <geometry>
          <box><size>0.2 0.2 0.02</size></box>
        </geometry>
        <material>
          <drake:diffuse_map>package://drake/geometry/render/test/meshes/rainbow_stripes.png</drake:diffuse_map>
        </material>
      </visual>
    </link>
  </model>
</sdf>
)""";
  multibody::Parser(&plant).AddModelsFromString(sdf_content, "sdf");
  plant.Finalize();

  // Confirm there's a single geometry with illustration properties and it has
  // the expected diffuse map.
  const auto& inspector = scene_graph.model_inspector();
  std::vector<GeometryId> g_ids =
      inspector.GetAllGeometryIds(Role::kIllustration);
  ASSERT_EQ(g_ids.size(), 1);
  const GeometryId geom_id = g_ids.front();
  const IllustrationProperties* props =
      inspector.GetIllustrationProperties(geom_id);
  ASSERT_NE(props, nullptr);
  ASSERT_TRUE(props->HasProperty("phong", "diffuse_map"));

  MeshcatVisualizer<double>::AddToBuilder(&builder, scene_graph, meshcat);
  auto diagram = builder.Build();
  auto context = diagram->CreateDefaultContext();
  diagram->ForcedPublish(*context);

  const std::string geom_path =
      DrakeMeshcatPath::FromMeshcatPath("visualizer/box/box")
          .AppendScopedName(inspector.GetName(geom_id))
          .ToString();
  ASSERT_TRUE(meshcat->HasPath(geom_path));
  // A mere indicator that the texture information was provided to Meshcat. See
  // the SetObjectWithDiffuseMap test in meshcat_test.cc or
  // meshcat_manual_test for the more definitive tests. This merely serves as
  // regression protection.
  EXPECT_THAT(meshcat->GetPackedObject(geom_path),
              testing::HasSubstr("cas-v1/"));
}

}  // namespace
}  // namespace geometry
}  // namespace drake
