#include "drake/multibody/parsing/detail_mujoco_parser.h"

#include <filesystem>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <fmt/format.h>
#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include "drake/common/find_resource.h"
#include "drake/common/find_runfiles.h"
#include "drake/common/test_utilities/diagnostic_policy_test_base.h"
#include "drake/common/test_utilities/eigen_matrix_compare.h"
#include "drake/common/test_utilities/expect_throws_message.h"
#include "drake/common/test_utilities/maybe_pause_for_user.h"
#include "drake/common/text_logging.h"
#include "drake/geometry/test_utilities/meshcat_environment.h"
#include "drake/multibody/tree/ball_rpy_joint.h"
#include "drake/multibody/tree/geometry_spatial_inertia.h"
#include "drake/multibody/tree/prismatic_joint.h"
#include "drake/multibody/tree/revolute_joint.h"
#include "drake/multibody/tree/weld_joint.h"
#include "drake/systems/sensors/rgbd_sensor.h"
#include "drake/visualization/visualization_config_functions.h"

namespace drake {
namespace multibody {
namespace internal {
namespace {

using ::testing::MatchesRegex;

using drake::internal::DiagnosticPolicy;
using Eigen::AngleAxisd;
using Eigen::Vector2d;
using Eigen::Vector3d;
using Eigen::Vector4d;
using Eigen::VectorXd;
using geometry::FrameId;
using geometry::GeometryId;
using geometry::Role;
using geometry::SceneGraph;
using geometry::SceneGraphInspector;
using math::RigidTransformd;
using math::RollPitchYawd;
using math::RotationMatrixd;

const double kInf = std::numeric_limits<double>::infinity();

class MujocoParserTest : public test::DiagnosticPolicyTestBase {
 public:
  MujocoParserTest() {
    std::tie(plant_, scene_graph_) =
        AddMultibodyPlantSceneGraph(&builder_, 0.1);
  }

  void RemoveSceneGraph() {
    builder_.RemoveSystem(*scene_graph_);
    scene_graph_ = nullptr;
    // Now recreate the plant (to unregister the scene graph).
    builder_.RemoveSystem(*plant_);
    plant_ = builder_.AddSystem<MultibodyPlant>(0.1);
  }

  std::optional<ModelInstanceIndex> AddModelFromFile(
      const std::string& file_name, const std::string& model_name) {
    internal::CollisionFilterGroupResolver resolver{plant_};
    ParsingWorkspace w{options_,  package_map_, diagnostic_policy_,
                       &builder_, plant_,       &resolver,
                       NoSelect};
    auto result = wrapper_.AddModel({DataSource::kFilename, &file_name},
                                    model_name, {}, w);
    resolver.Resolve(diagnostic_policy_);
    return result;
  }

  std::optional<ModelInstanceIndex> AddModelFromString(
      const std::string& file_contents, const std::string& model_name) {
    internal::CollisionFilterGroupResolver resolver{plant_};
    ParsingWorkspace w{options_,  package_map_, diagnostic_policy_,
                       &builder_, plant_,       &resolver,
                       NoSelect};
    auto result = wrapper_.AddModel({DataSource::kContents, &file_contents},
                                    model_name, {}, w);
    resolver.Resolve(diagnostic_policy_);
    return result;
  }

  std::vector<ModelInstanceIndex> AddAllModelsFromFile(
      const std::string& file_name,
      const std::optional<std::string>& parent_model_name) {
    internal::CollisionFilterGroupResolver resolver{plant_};
    ParsingWorkspace w{options_,  package_map_, diagnostic_policy_,
                       &builder_, plant_,       &resolver,
                       NoSelect};
    auto result = wrapper_.AddAllModels({DataSource::kFilename, &file_name},
                                        parent_model_name, w);
    resolver.Resolve(diagnostic_policy_);
    return result;
  }

  std::vector<ModelInstanceIndex> AddAllModelsFromString(
      const std::string& file_contents,
      const std::optional<std::string>& parent_model_name) {
    internal::CollisionFilterGroupResolver resolver{plant_};
    ParsingWorkspace w{options_,  package_map_, diagnostic_policy_,
                       &builder_, plant_,       &resolver,
                       NoSelect};
    auto result = wrapper_.AddAllModels({DataSource::kContents, &file_contents},
                                        parent_model_name, w);
    resolver.Resolve(diagnostic_policy_);
    return result;
  }

  // Mujoco cannot delegate to any other parsers.
  static ParserInterface& NoSelect(const drake::internal::DiagnosticPolicy&,
                                   const std::string&) {
    DRAKE_UNREACHABLE();
  }

 protected:
  systems::DiagramBuilder<double> builder_;
  ParsingOptions options_;
  PackageMap package_map_;
  MultibodyPlant<double>* plant_{};
  SceneGraph<double>* scene_graph_{};
  MujocoParserWrapper wrapper_;

  std::string box_obj_{std::filesystem::canonical(FindResourceOrThrow(
      "drake/multibody/parsing/test/box_package/meshes/box.obj"))};
  std::string non_convex_obj_{std::filesystem::canonical(
      FindResourceOrThrow("drake/geometry/test/non_convex_mesh.obj"))};
  std::string box_urdf_{std::filesystem::canonical(FindResourceOrThrow(
      "drake/multibody/parsing/test/box_package/urdfs/box.urdf"))};
};

// In addition to confirming that the parser can successfully parse the model,
// this test can be used to manually inspect the resulting visualization.
GTEST_TEST(MujocoParserExtraTest, Visualize) {
  systems::DiagramBuilder<double> builder;
  std::shared_ptr<geometry::Meshcat> meshcat =
      geometry::GetTestEnvironmentMeshcat();
  auto [plant, scene_graph] = AddMultibodyPlantSceneGraph(&builder, 0.0);

  ParsingOptions options;
  PackageMap package_map;
  MujocoParserWrapper wrapper;
  internal::CollisionFilterGroupResolver resolver{&plant};
  internal::DiagnosticPolicy diagnostic_policy;
  ParsingWorkspace w{
      options,
      package_map,
      diagnostic_policy,
      nullptr,
      &plant,
      &resolver,
      [](const drake::internal::DiagnosticPolicy&,
         const std::string&) -> drake::multibody::internal::ParserInterface& {
        DRAKE_UNREACHABLE();
      }};
  const std::string model_name = "quadruped";
  const std::string filename = FindResourceOrThrow(fmt::format(
      "drake/multibody/parsing/dm_control/suite/{}.xml", model_name));
  wrapper.AddModel({DataSource::kFilename, &filename}, model_name, {}, w);
  resolver.Resolve(diagnostic_policy);
  plant.Finalize();
  visualization::AddDefaultVisualization(&builder, meshcat);

  auto diagram = builder.Build();
  auto context = diagram->CreateDefaultContext();
  diagram->ExecuteInitializationEvents(context.get());
  diagram->ForcedPublish(*context);
  common::MaybePauseForUser();
}

TEST_F(MujocoParserTest, CartPole) {
  const std::string filename = FindResourceOrThrow(
      "drake/multibody/parsing/dm_control/suite/cartpole.xml");
  AddModelFromFile(filename, "cartpole");
  // For this parse, ignore all warnings.
  warning_records_.clear();

  plant_->Finalize();
  // Check the kinematics. Passing this test requires a correct parsing of
  // joint defaults.
  auto context = plant_->CreateDefaultContext();
  const double x = 0.1;
  const double theta = 0.2;
  const double l = 1.0;
  const double z_offset_from_model = 1.0;
  plant_->SetPositions(context.get(), Vector2d(x, theta));
  Vector3d p_WP;
  plant_->CalcPointsPositions(*context, plant_->GetFrameByName("pole_1"),
                              Vector3d{0, 0, l}, plant_->world_frame(), &p_WP);
  EXPECT_TRUE(CompareMatrices(
      p_WP,
      Vector3d{x + l * sin(theta), 0, z_offset_from_model + l * cos(theta)},
      1e-14));
}

TEST_F(MujocoParserTest, Acrobot) {
  const std::string filename = FindResourceOrThrow(
      "drake/multibody/parsing/dm_control/suite/acrobot.xml");
  AddModelFromFile(filename, "acrobot");
  // For this parse, ignore all warnings.
  warning_records_.clear();

  plant_->Finalize();
  // Check the kinematics. Passing this test requires a correct parsing of the
  // joint position being defined in the child body frame, not the parent
  // body frame.
  auto context = plant_->CreateDefaultContext();
  const Vector2d q = {0.1, 0.2};
  const double l1 = 1.0;
  const double l2 = 0.5;
  const double z_offset_from_model = 2.0;
  plant_->SetPositions(context.get(), q);
  Vector3d p_WP;
  plant_->CalcPointsPositions(*context, plant_->GetFrameByName("lower_arm"),
                              Vector3d{0, 0, l2}, plant_->world_frame(), &p_WP);
  EXPECT_TRUE(CompareMatrices(
      p_WP,
      Vector3d{l1 * sin(q[0]) + l2 * sin(q[0] + q[1]), 0,
               z_offset_from_model + l1 * cos(q[0]) + l2 * cos(q[0] + q[1])},
      1e-14));
}

TEST_F(MujocoParserTest, Option) {
  std::string xml = R"""(
<mujoco model="test">
  <option gravity="0 -9.81 0"/>
</mujoco>
)""";

  AddModelFromString(xml, "test");
  EXPECT_TRUE(CompareMatrices(plant_->gravity_field().gravity_vector(),
                              Vector3d{0, -9.81, 0}));
}

TEST_F(MujocoParserTest, EmptyString) {
  EXPECT_TRUE(AddAllModelsFromString("", {}).empty());
  EXPECT_THAT(TakeError(), MatchesRegex(".*XML_ERROR_EMPTY_DOCUMENT.*"));
}

TEST_F(MujocoParserTest, EmptyFile) {
  EXPECT_TRUE(AddAllModelsFromFile("/dev/null", {}).empty());
  EXPECT_THAT(TakeError(), MatchesRegex(".*XML_ERROR_EMPTY_DOCUMENT.*"));
}

TEST_F(MujocoParserTest, NoMujocoRoot) {
  std::string xml = "<stuff/>";
  EXPECT_TRUE(AddAllModelsFromString(xml, {}).empty());
  EXPECT_THAT(TakeError(), MatchesRegex(".*not.*mujoco tag.*"));
}

TEST_F(MujocoParserTest, NoName) {
  std::string xml = "<mujoco/>";
  EXPECT_TRUE(AddAllModelsFromString(xml, {}).empty());
  EXPECT_THAT(TakeError(), MatchesRegex(".*robot must have a name.*"));
}

TEST_F(MujocoParserTest, GeometryTypes) {
  std::string xml = R"""(
<mujoco model="test">
  <default class="default_box">
    <geom type="box" size="0.1 0.2 0.3"/>
    <default class="sub">
      <geom size="0.4 0.5 0.6"/>
    </default>
  </default>
  <worldbody>
    <geom name="default" size="0.1"/>
    <geom name="plane" type="plane"/>
    <geom name="sphere" type="sphere" size="0.1"/>
    <geom name="capsule" type="capsule" size="0.1 2.0"/>
    <geom name="ellipsoid" type="ellipsoid" size="0.1 0.2 0.3"/>
    <geom name="cylinder" type="cylinder" size="0.1 2.0"/>
    <geom name="box" type="box" size="0.1 2.0 3.0"/>
    <geom name="box_from_default" class="default_box"/>
    <geom name="ellipsoid_from_default" type="ellipsoid" class="default_box"/>
    <geom name="box_from_sub" class="sub"/>
  </worldbody>
</mujoco>
)""";

  AddModelFromString(xml, "test");
  const SceneGraphInspector<double>& inspector =
      scene_graph_->model_inspector();

  auto CheckShape = [&inspector](const std::string& geometry_name,
                                 std::string_view shape_type) {
    GeometryId geom_id = inspector.GetGeometryIdByName(
        inspector.world_frame_id(), Role::kProximity, geometry_name);
    EXPECT_EQ(inspector.GetShape(geom_id).type_name(), shape_type);
    geom_id = inspector.GetGeometryIdByName(inspector.world_frame_id(),
                                            Role::kPerception, geometry_name);
    EXPECT_EQ(inspector.GetShape(geom_id).type_name(), shape_type);
    geom_id = inspector.GetGeometryIdByName(inspector.world_frame_id(),
                                            Role::kIllustration, geometry_name);
    EXPECT_EQ(inspector.GetShape(geom_id).type_name(), shape_type);
  };

  // TODO(russt): Check the sizes of the shapes.  (It seems that none of our
  // existing parser tests actually check the sizes of of the shapes; the Reify
  // workflow makes it painful.)  Note that we do have some coverage from this
  // by testing for inertias set from the geometry below.

  CheckShape("default", "Sphere");
  CheckShape("plane", "HalfSpace");
  CheckShape("sphere", "Sphere");
  CheckShape("capsule", "Capsule");
  CheckShape("ellipsoid", "Ellipsoid");
  CheckShape("cylinder", "Cylinder");
  CheckShape("box", "Box");
  CheckShape("box_from_default", "Box");
  CheckShape("ellipsoid_from_default", "Ellipsoid");
  CheckShape("box_from_sub", "Box");
}

// Confirm that multiple instances of the same geometry defaults get unique
// names.
TEST_F(MujocoParserTest, UniqueGeometryNames) {
  std::string xml = R"""(
<mujoco model="test">
  <default class="default_box">
    <geom type="box" size="0.1 0.2 0.3"/>
  </default>
  <worldbody>
    <geom class="default_box"/>
    <geom class="default_box"/>
  </worldbody>
</mujoco>
)""";

  AddModelFromString(xml, "test");
  const SceneGraphInspector<double>& inspector =
      scene_graph_->model_inspector();
  EXPECT_NO_THROW(inspector.GetGeometryIdByName(inspector.world_frame_id(),
                                                Role::kProximity, "geom0"));
  EXPECT_NO_THROW(inspector.GetGeometryIdByName(inspector.world_frame_id(),
                                                Role::kProximity, "geom1"));
}

TEST_F(MujocoParserTest, UnrecognizedGeometryTypes) {
  std::string xml = R"""(
<mujoco model="test">
  <worldbody>
    <geom name="garbage" type="garbage"/>
  </worldbody>
</mujoco>
)""";
  AddModelFromString(xml, "test_unrecognized");
  EXPECT_THAT(TakeError(), MatchesRegex(".*Unrecognized.*"));
}

TEST_F(MujocoParserTest, DefaultError) {
  std::string xml = R"""(
<mujoco model="test">
  <default class="default_box">
    <geom type="box" size="0.1 0.2 0.3"/>
    <default/>
  </default>
</mujoco>
)""";

  AddModelFromString(xml, "test");
  EXPECT_THAT(TakeError(), MatchesRegex(".*class.*attribute is required.*"));
}

TEST_F(MujocoParserTest, GeometryPose) {
  // By default, angles are in degrees.
  std::string xml = R"""(
<mujoco model="test">
  <compiler eulerseq="XYZ"/>
  <default class="default_pose">
    <geom pos="1 2 3" quat="0 1 0 0"/>
  </default>
  <worldbody>
    <geom name="identity" type="sphere" size="0.1" />
    <geom name="quat" quat="0 1 0 0" pos="1 2 3" type="sphere" size="0.1" />
    <geom name="axisangle" axisangle="4 5 6 30" pos="1 2 3" type="sphere"
          size="0.1" />
    <geom name="euler" euler="30 45 60" pos="1 2 3" type="sphere" size="0.1" />
    <geom name="xyaxes" xyaxes="0 1 0 -1 0 0" pos="1 2 3" type="sphere"
          size="0.1" />
    <geom name="zaxis" zaxis="0 1 0" pos="1 2 3" type="sphere" size="0.1" />
    <geom name="fromto_capsule" fromto="-1 -3 -3 -1 -1 -3"
          quat="0.2 0.4 0.3 .1" pos="1 2 3" type="capsule" size="0.1" />
    <geom name="fromto_cylinder" fromto="-1 -3 -3 -1 -1 -3"
          quat="0.2 0.4 0.3 .1" pos="1 2 3" type="cylinder" size="0.1" />
    <geom name="from_default" type="sphere" size="0.1" class="default_pose" />
    <geom name="from_default2" type="sphere" size="0.1" class="default_pose"
          euler="30 45 60"/> <!-- euler should overwrite quat -->
  </worldbody>
</mujoco>
)""";

  // Explicitly set radians. Eulerseq is default "xyz".
  std::string radians_xml = R"""(
<mujoco model="test">
  <compiler angle="radian"/>
  <worldbody>
    <geom name="axisangle_rad" axisangle="4 5 6 0.5" pos="1 2 3" type="sphere"
          size="0.1" />
    <geom name="euler_rad" euler="0.5 0.7 1.05" pos="1 2 3" type="sphere"
          size="0.1" />
  </worldbody>
</mujoco>
)""";

  // Explicitly set degrees. Eulerseq is "ZYZ".
  std::string degrees_xml = R"""(
<mujoco model="test">
  <compiler angle="degree" eulerseq="ZYZ"/>
  <worldbody>
    <geom name="axisangle_deg" axisangle="4 5 6 30" pos="1 2 3" type="sphere"
          size="0.1" />
    <geom name="euler_deg" euler="30 45 60" pos="1 2 3" type="sphere"
          size="0.1" />
  </worldbody>
</mujoco>
)""";

  AddModelFromString(xml, "test");
  AddModelFromString(radians_xml, "radians_test");
  AddModelFromString(degrees_xml, "degrees_test");

  const SceneGraphInspector<double>& inspector =
      scene_graph_->model_inspector();

  auto CheckPose = [&inspector](const std::string& geometry_name,
                                const RigidTransformd& X_FG) {
    GeometryId geom_id = inspector.GetGeometryIdByName(
        inspector.world_frame_id(), Role::kProximity, geometry_name);
    EXPECT_TRUE(inspector.GetPoseInFrame(geom_id).IsNearlyEqualTo(X_FG, 1e-14))
        << geometry_name;
    geom_id = inspector.GetGeometryIdByName(inspector.world_frame_id(),
                                            Role::kPerception, geometry_name);
    EXPECT_TRUE(inspector.GetPoseInFrame(geom_id).IsNearlyEqualTo(X_FG, 1e-14))
        << geometry_name;
    geom_id = inspector.GetGeometryIdByName(inspector.world_frame_id(),
                                            Role::kIllustration, geometry_name);
    EXPECT_TRUE(inspector.GetPoseInFrame(geom_id).IsNearlyEqualTo(X_FG, 1e-14))
        << geometry_name;
  };

  const Vector3d p{1, 2, 3};
  CheckPose("identity", RigidTransformd());
  CheckPose("quat", RigidTransformd(Eigen::Quaternion<double>{0, 1, 0, 0}, p));
  CheckPose("axisangle",
            RigidTransformd(AngleAxisd(M_PI / 6.0, Vector3d{4, 5, 6}), p));
  CheckPose("euler", RigidTransformd(
                         RollPitchYawd{M_PI / 6.0, M_PI / 4.0, M_PI / 3.0}, p));
  CheckPose("xyaxes",
            RigidTransformd(RotationMatrixd::MakeZRotation(M_PI / 2.0), p));
  CheckPose("zaxis",
            RigidTransformd(RotationMatrixd::MakeXRotation(-M_PI / 2.0), p));
  CheckPose("fromto_capsule",
            RigidTransformd(RotationMatrixd::MakeXRotation(-M_PI / 2.0), -p));
  CheckPose("fromto_cylinder",
            RigidTransformd(RotationMatrixd::MakeXRotation(-M_PI / 2.0), -p));
  CheckPose("from_default",
            RigidTransformd(Eigen::Quaternion<double>{0, 1, 0, 0}, p));
  CheckPose(
      "from_default2",
      RigidTransformd(RollPitchYawd{M_PI / 6.0, M_PI / 4.0, M_PI / 3.0}, p));

  CheckPose("axisangle_rad",
            RigidTransformd(AngleAxisd(0.5, Vector3d{4, 5, 6}), p));
  CheckPose("euler_rad",
            RigidTransformd(RotationMatrixd::MakeXRotation(0.5) *
                                RotationMatrixd::MakeYRotation(0.7) *
                                RotationMatrixd::MakeZRotation(1.05),
                            p));
  CheckPose("axisangle_deg",
            RigidTransformd(AngleAxisd(M_PI / 6.0, Vector3d{4, 5, 6}), p));
  CheckPose("euler_deg",
            RigidTransformd(RotationMatrixd::MakeZRotation(M_PI / 3.0) *
                                RotationMatrixd::MakeYRotation(M_PI / 4.0) *
                                RotationMatrixd::MakeZRotation(M_PI / 6.0),
                            p));
}

TEST_F(MujocoParserTest, GeometryPoseErrors) {
  const std::string xml = R"""(
<mujoco model="test">
  <worldbody>
    <geom name="two_angles" type="sphere" size="0.1" pos="1 2 3"
          quat="0 1 0 0" euler="30 45 60" />
  </worldbody>
</mujoco>
)""";
  AddModelFromString(xml, "test");
  EXPECT_THAT(
      TakeError(),
      MatchesRegex(".*has more than one orientation attribute specified.*"));
  EXPECT_THAT(
      TakeError(),
      MatchesRegex(".*has more than one orientation attribute specified.*"));
}

TEST_F(MujocoParserTest, GeometryProperties) {
  std::string xml = R"""(
<mujoco model="test">
  <asset>
    <material name="Orange" rgba="1 0.5 0 1"/>
  </asset>
  <default class="default_rgba">
    <geom rgba="0 1 0 1"/>
  </default>
  <worldbody>
    <geom name="default" type="sphere" size="0.1"/>
    <geom name="default_rgba" type="sphere" size="0.1" class="default_rgba"/>
    <geom name="sphere" type="sphere" size="0.1" friction="0.9 0.0 0.0"
          rgba="1 0 0 1"/>
    <geom name="orange" type="sphere" size="0.1" material="Orange"/>
    <geom name="red" type="sphere" size="0.1" material="Orange" rgba="1 0 0 1"/>
    <geom name="green" type="sphere" size="0.1" material="Orange"
          class="default_rgba"/>
    <geom name="no_collision" contype="0" conaffinity="0" />
    <geom name="no_visual" size="0.1" group="3" />
  </worldbody>
</mujoco>
)""";

  AddModelFromString(xml, "test");

  const SceneGraphInspector<double>& inspector =
      scene_graph_->model_inspector();

  auto CheckProperties = [&inspector](const std::string& geometry_name,
                                      double mu, const Vector4d& rgba,
                                      bool has_collision = true,
                                      bool has_visual = true) {
    if (has_collision) {
      GeometryId geom_id = inspector.GetGeometryIdByName(
          inspector.world_frame_id(), Role::kProximity, geometry_name);
      const geometry::ProximityProperties* proximity_prop =
          inspector.GetProximityProperties(geom_id);
      EXPECT_TRUE(proximity_prop);
      EXPECT_TRUE(proximity_prop->HasProperty("material", "coulomb_friction"));
      const auto& friction =
          proximity_prop->GetProperty<CoulombFriction<double>>(
              "material", "coulomb_friction");
      EXPECT_EQ(friction.static_friction(), mu);
      EXPECT_EQ(friction.dynamic_friction(), mu);
    } else {
      DRAKE_EXPECT_THROWS_MESSAGE(
          inspector.GetGeometryIdByName(inspector.world_frame_id(),
                                        Role::kProximity, geometry_name),
          ".*has no geometry.*");
    }

    if (has_visual) {
      GeometryId geom_id = inspector.GetGeometryIdByName(
          inspector.world_frame_id(), Role::kPerception, geometry_name);
      const geometry::PerceptionProperties* perception_prop =
          inspector.GetPerceptionProperties(geom_id);
      EXPECT_TRUE(perception_prop);
      EXPECT_TRUE(perception_prop->HasProperty("phong", "diffuse"));
      EXPECT_TRUE(CompareMatrices(
          perception_prop->GetProperty<Vector4d>("phong", "diffuse"), rgba));
    } else {
      DRAKE_EXPECT_THROWS_MESSAGE(
          inspector.GetGeometryIdByName(inspector.world_frame_id(),
                                        Role::kPerception, geometry_name),
          ".*has no geometry.*");
    }

    if (has_visual) {
      GeometryId geom_id = inspector.GetGeometryIdByName(
          inspector.world_frame_id(), Role::kIllustration, geometry_name);
      const geometry::IllustrationProperties* illustration_prop =
          inspector.GetIllustrationProperties(geom_id);
      EXPECT_TRUE(illustration_prop);
      EXPECT_TRUE(illustration_prop->HasProperty("phong", "diffuse"));
      EXPECT_TRUE(CompareMatrices(
          illustration_prop->GetProperty<Vector4d>("phong", "diffuse"), rgba));
    } else {
      DRAKE_EXPECT_THROWS_MESSAGE(
          inspector.GetGeometryIdByName(inspector.world_frame_id(),
                                        Role::kIllustration, geometry_name),
          ".*has no geometry.*");
    }
  };

  CheckProperties("default", 1.0, Vector4d{.5, .5, .5, 1});
  CheckProperties("default_rgba", 1.0, Vector4d{0, 1, 0, 1});
  CheckProperties("sphere", 0.9, Vector4d{1, 0, 0, 1});
  CheckProperties("orange", 1.0, Vector4d{1, 0.5, 0, 1});
  // If both material and rgba are specified, rgba wins.
  CheckProperties("red", 1.0, Vector4d{1, 0, 0, 1});
  CheckProperties("green", 1.0, Vector4d{0, 1, 0, 1});
  CheckProperties("no_collision", 1.0, Vector4d{.5, .5, .5, 1},
                  false /* has collision */, true /* has visual */);
  CheckProperties("no_visual", 1.0, Vector4d{.5, .5, .5, 1},
                  true /* has collision */, false /* has visual */);

  // Confirm that the default geometry is a zero-radius sphere.
  GeometryId no_collision_id = inspector.GetGeometryIdByName(
      inspector.world_frame_id(), Role::kIllustration, "no_collision");
  const geometry::Sphere* no_collision_shape =
      dynamic_cast<const geometry::Sphere*>(
          &inspector.GetShape(no_collision_id));
  ASSERT_NE(no_collision_shape, nullptr);
  EXPECT_EQ(no_collision_shape->radius(), 0.0);
}

TEST_F(MujocoParserTest, Include) {
  EXPECT_EQ(plant_->num_model_instances(), 2);
  // This scene.xml defines a scene with two pendula, defined using <include>
  // (and a nested <include>).
  AddAllModelsFromFile(
      FindResourceOrThrow(
          "drake/multibody/parsing/test/mujoco_parser_test/scene.xml"),
      {});
  FlushDiagnostics();
  plant_->Finalize();
  EXPECT_EQ(plant_->num_model_instances(), 3);
  EXPECT_EQ(plant_->num_positions(), 2);
  EXPECT_EQ(plant_->num_velocities(), 2);

  // In order for the total mass to be correct, the geom from the nested
  // include inside pendulum.xml must have been processed.
  auto context = plant_->CreateDefaultContext();
  EXPECT_EQ(plant_->CalcTotalMass(*context), 2.0);
}

// Regression test for https://github.com/RobotLocomotion/drake/issues/22638:
// mesh assets declared in nested includes must resolve relative to the
// included XML (RB-Y1-style layouts), not only relative to the main MJCF.
TEST_F(MujocoParserTest, NestedIncludeRelativeAssets) {
  const std::string scene_file = FindResourceOrThrow(
      "drake/multibody/parsing/test/mujoco_parser_test/nested_include_assets/"
      "scene.xml");
  const std::string expected_mesh = std::filesystem::canonical(
      FindResourceOrThrow("drake/multibody/parsing/test/mujoco_parser_test/"
                          "nested_include_assets/nested/assets/box.obj"));

  AddAllModelsFromFile(scene_file, {});
  FlushDiagnostics();

  const SceneGraphInspector<double>& inspector =
      scene_graph_->model_inspector();
  GeometryId geom_id = inspector.GetGeometryIdByName(
      inspector.world_frame_id(), Role::kProximity, "box_geom");
  const auto* mesh =
      dynamic_cast<const geometry::Mesh*>(&inspector.GetShape(geom_id));
  ASSERT_NE(mesh, nullptr);
  DRAKE_DEMAND(mesh->source().is_path());
  EXPECT_EQ(mesh->source().path(), expected_mesh);
}

class BoxMeshTest : public MujocoParserTest {
 public:
  // Load and evaluate a box mesh, specified in various ways by caller-supplied
  // asset and compiler xml text.
  //
  // Note: This method can only be used once per test case, since it hard-codes
  // the geometry name.
  void TestBoxMesh(std::string expected_filename, std::string mesh_asset,
                   std::string compiler = "",
                   const Vector3d& expected_scale = Vector3d::Constant(1.0)) {
    std::string xml = fmt::format(
        R"""(
<mujoco model="test">
  {}
  <asset>
    {}
  </asset>
  <worldbody>
    <geom name="box_geom" type="mesh" mesh="box"/>
  </worldbody>
</mujoco>
)""",
        compiler, mesh_asset);

    AddModelFromString(xml, "test");

    const SceneGraphInspector<double>& inspector =
        scene_graph_->model_inspector();
    GeometryId geom_id = inspector.GetGeometryIdByName(
        inspector.world_frame_id(), Role::kProximity, "box_geom");
    auto* mesh =
        dynamic_cast<const geometry::Mesh*>(&inspector.GetShape(geom_id));
    EXPECT_NE(mesh, nullptr);
    DRAKE_DEMAND(mesh->source().is_path());
    EXPECT_EQ(mesh->source().path(), expected_filename);
    EXPECT_TRUE(CompareMatrices(mesh->scale3(), expected_scale));
  }
};

TEST_F(MujocoParserTest, GeometryPropertiesErrors) {
  std::string xml = R"""(
<mujoco model="test">
  <asset>
    <material/>
  </asset>
</mujoco>
)""";

  AddModelFromString(xml, "test");
  EXPECT_THAT(TakeError(), MatchesRegex(".*Material.*must have a name.*"));
}

TEST_F(BoxMeshTest, MeshFileDirectNoName) {
  // Absolute path referencing the obj with the default heuristic for `name`.
  std::string mesh_asset = fmt::format(R"""(<mesh file="{}"/>)""", box_obj_);
  TestBoxMesh(box_obj_, mesh_asset);
}

TEST_F(BoxMeshTest, MeshFileDirect) {
  // Absolute path, referencing the obj directly and with a `name` attribute.
  std::string mesh_asset =
      fmt::format(R"""(<mesh name="box" file="{}"/>)""", box_obj_);
  TestBoxMesh(box_obj_, mesh_asset);
}

TEST_F(BoxMeshTest, MeshFileRelativePath) {
  // Relative path (from string, so path is relative to cwd).
  std::string mesh_asset = R"""(
<mesh name="box" file="multibody/parsing/test/box_package/meshes/box.obj"/>)""";
  TestBoxMesh(box_obj_, mesh_asset);
}

TEST_F(BoxMeshTest, MeshFileAbsolutePathCompiler) {
  // Absolute path in the meshdir compiler attribute.
  std::string mesh_asset = R"""(<mesh name="box" file="box.obj"/>)""";
  // Additionally confirm that meshdir takes priority over assetdir.
  std::string compiler =
      fmt::format(R"""(<compiler assetdir="invalid_name" meshdir="{}"/>)""",
                  std::filesystem::path(box_obj_).parent_path().string());
  TestBoxMesh(box_obj_, mesh_asset, compiler);
}

TEST_F(BoxMeshTest, MeshFileAbsolutePathCompilerUsingAssetDir) {
  // Absolute path in the meshdir compiler attribute.
  std::string mesh_asset = R"""(<mesh name="box" file="box.obj"/>)""";
  std::string compiler =
      fmt::format(R"""(<compiler assetdir="{}"/>)""",
                  std::filesystem::path(box_obj_).parent_path().string());
  TestBoxMesh(box_obj_, mesh_asset, compiler);
}

TEST_F(BoxMeshTest, MeshFileRelativePathCompiler) {
  // Relative path + meshdir compiler attribute.
  std::string mesh_asset = R"""(<mesh name="box" file="box.obj"/>)""";
  std::string compiler =
      R"""(<compiler meshdir="multibody/parsing/test/box_package/meshes"/>)""";
  TestBoxMesh(box_obj_, mesh_asset, compiler);
}

TEST_F(BoxMeshTest, MeshFileScale) {
  // Test the scale attribute.
  std::string mesh_asset = fmt::format(
      R"""(<mesh name="box" file="{}" scale="2 3 1.5"/>)""", box_obj_);
  TestBoxMesh(box_obj_, mesh_asset, "", Vector3d(2, 3, 1.5));
}

TEST_F(BoxMeshTest, MeshFileScaleViaDefault) {
  // Test the scale set via mesh defaults. According to the mjcf docs, this is
  // the only supported mesh default.
  std::string mesh_asset =
      fmt::format(R"""(<mesh name="box" file="{}"/>)""", box_obj_);
  std::string defaults = R"""(<default><mesh scale="2 3 4"/></default>)""";
  TestBoxMesh(box_obj_, mesh_asset, defaults, Vector3d(2, 3, 4));
}

TEST_F(MujocoParserTest, MeshFileReferencePose) {
  // refpos/refquat shift the mesh asset frame; Drake applies the inverse to
  // the geom pose so vertices match MuJoCo.
  const std::string xml = fmt::format(R"""(
<mujoco model="test">
  <asset>
    <mesh name="box" file="{}" refpos="1 2 3" refquat="0 1 0 0"/>
  </asset>
  <worldbody>
    <geom name="box_geom" type="mesh" mesh="box"/>
  </worldbody>
</mujoco>
)""",
                                      box_obj_);

  AddModelFromString(xml, "test");
  const auto& inspector = scene_graph_->model_inspector();
  const GeometryId geom_id = inspector.GetGeometryIdByName(
      inspector.world_frame_id(), Role::kProximity, "box_geom");
  const RigidTransformd expected(Eigen::Quaternion<double>(0, 1, 0, 0),
                                 Vector3d(-1, 2, 3));
  EXPECT_TRUE(
      inspector.GetPoseInFrame(geom_id).IsNearlyEqualTo(expected, 1e-14));
}

TEST_F(MujocoParserTest, MeshFileReferencePoseWithScale) {
  // MuJoCo computes scale * R⁻¹ * (v - refpos), so refpos is in unscaled file
  // units. Drake scales the vertices at load time, so the parser must scale
  // refpos to match. A uniform scale with a non-identity refquat is exact, so
  // there must be no warning (the fixture fails on unconsumed warnings).
  const std::string xml = fmt::format(R"""(
<mujoco model="test">
  <asset>
    <mesh name="box" file="{}" scale="2 2 2" refpos="1 2 3" refquat="0 1 0 0"/>
  </asset>
  <worldbody>
    <geom name="box_geom" type="mesh" mesh="box"/>
  </worldbody>
</mujoco>
)""",
                                      box_obj_);

  AddModelFromString(xml, "test");
  const auto& inspector = scene_graph_->model_inspector();
  const GeometryId geom_id = inspector.GetGeometryIdByName(
      inspector.world_frame_id(), Role::kProximity, "box_geom");
  const RigidTransformd expected(Eigen::Quaternion<double>(0, 1, 0, 0),
                                 Vector3d(-2, 4, 6));
  EXPECT_TRUE(
      inspector.GetPoseInFrame(geom_id).IsNearlyEqualTo(expected, 1e-14));
}

TEST_F(MujocoParserTest, MeshFileReferencePoseNonUniformScaleWarns) {
  // A refquat combined with a non-uniform scale is not a rigid transform, so
  // we warn. The rotation (120 degrees about (1, 1, 1)) permutes the axes, so
  // it does not commute with the scale.
  const std::string xml = fmt::format(R"""(
<mujoco model="test">
  <asset>
    <mesh name="box" file="{}" scale="1 2 3" refpos="1 2 3"
          refquat="0.5 0.5 0.5 0.5"/>
  </asset>
  <worldbody>
    <geom name="box_geom" type="mesh" mesh="box"/>
  </worldbody>
</mujoco>
)""",
                                      box_obj_);

  AddModelFromString(xml, "test");
  EXPECT_THAT(TakeWarning(),
              MatchesRegex(".*refquat \\[0.5, 0.5, 0.5, 0.5\\]ᵀ.*non-uniform "
                           "scale \\[1, 2, 3\\]ᵀ.*"));
}

TEST_F(MujocoParserTest, MeshFileReferencePoseNonUniformScaleNoRefquat) {
  // With an identity refquat, a non-uniform scale is exactly representable (no
  // warning), and refpos is scaled component-wise.
  const std::string xml = fmt::format(R"""(
<mujoco model="test">
  <asset>
    <mesh name="box" file="{}" scale="1 2 3" refpos="1 2 3"/>
  </asset>
  <worldbody>
    <geom name="box_geom" type="mesh" mesh="box"/>
  </worldbody>
</mujoco>
)""",
                                      box_obj_);

  AddModelFromString(xml, "test");
  const auto& inspector = scene_graph_->model_inspector();
  const GeometryId geom_id = inspector.GetGeometryIdByName(
      inspector.world_frame_id(), Role::kProximity, "box_geom");
  EXPECT_TRUE(inspector.GetPoseInFrame(geom_id).IsNearlyEqualTo(
      RigidTransformd(Vector3d(-1, -4, -9)), 1e-14));
}

TEST_F(MujocoParserTest, MeshFileReferencePoseOnlyRefpos) {
  const std::string xml = fmt::format(R"""(
<mujoco model="test">
  <asset>
    <mesh name="box" file="{}" refpos="1 2 3"/>
  </asset>
  <worldbody>
    <geom name="box_geom" type="mesh" mesh="box"/>
  </worldbody>
</mujoco>
)""",
                                      box_obj_);

  AddModelFromString(xml, "test");
  const auto& inspector = scene_graph_->model_inspector();
  const GeometryId geom_id = inspector.GetGeometryIdByName(
      inspector.world_frame_id(), Role::kProximity, "box_geom");
  EXPECT_TRUE(inspector.GetPoseInFrame(geom_id).IsNearlyEqualTo(
      RigidTransformd(Vector3d(-1, -2, -3)), 1e-14));
}

TEST_F(MujocoParserTest, MeshFileReferencePoseComposedWithGeomPose) {
  // The pose given in the XML geom is really X_BR (R is the MuJoCo reference
  // frame), and Drake needs X_BG = X_BR * X_RG, where X_RG = X_GR⁻¹. A
  // non-trivial X_BR makes the product order matter.
  const std::string xml = fmt::format(R"""(
<mujoco model="test">
  <asset>
    <mesh name="box" file="{}" refpos="1 2 3" refquat="0 1 0 0"/>
  </asset>
  <worldbody>
    <geom name="box_geom" type="mesh" mesh="box" pos="0.5 -1 2"
          quat="0.7071067811865476 0 0 0.7071067811865476"/>
  </worldbody>
</mujoco>
)""",
                                      box_obj_);

  AddModelFromString(xml, "test");
  const auto& inspector = scene_graph_->model_inspector();
  const GeometryId geom_id = inspector.GetGeometryIdByName(
      inspector.world_frame_id(), Role::kProximity, "box_geom");
  const RigidTransformd X_BR(
      Eigen::Quaternion<double>(std::sqrt(0.5), 0, 0, std::sqrt(0.5)),
      Vector3d(0.5, -1, 2));
  const RigidTransformd X_GR(Eigen::Quaternion<double>(0, 1, 0, 0),
                             Vector3d(1, 2, 3));
  const RigidTransformd X_RG = X_GR.inverse();
  const RigidTransformd expected = X_BR * X_RG;
  EXPECT_TRUE(
      inspector.GetPoseInFrame(geom_id).IsNearlyEqualTo(expected, 1e-14));
  // Guard against the test being insensitive to the order.
  EXPECT_FALSE((X_RG * X_BR).IsNearlyEqualTo(expected, 1e-6));
}

TEST_F(MujocoParserTest, MeshFileReferencePoseNegatedIdentityQuat) {
  // refquat="-1 0 0 0" is the identity rotation, so a non-uniform scale is
  // exact and must not warn.
  const std::string xml = fmt::format(R"""(
<mujoco model="test">
  <asset>
    <mesh name="box" file="{}" scale="1 2 3" refquat="-1 0 0 0"/>
  </asset>
  <worldbody>
    <geom name="box_geom" type="mesh" mesh="box"/>
  </worldbody>
</mujoco>
)""",
                                      box_obj_);

  AddModelFromString(xml, "test");
}

TEST_F(MujocoParserTest, MeshFileReferencePoseZeroRefquat) {
  const std::string xml = fmt::format(R"""(
<mujoco model="test">
  <asset>
    <mesh name="box" file="{}" refquat="0 0 0 0"/>
  </asset>
  <worldbody>
    <geom name="box_geom" type="mesh" mesh="box"/>
  </worldbody>
</mujoco>
)""",
                                      box_obj_);

  AddModelFromString(xml, "test");
  EXPECT_THAT(TakeError(),
              MatchesRegex(".*refquat.*non-zero.*got \\[0, 0, 0, 0\\]ᵀ.*"));
  // The mesh was skipped, so the geom refers to an unknown mesh.
  EXPECT_THAT(TakeWarning(), MatchesRegex(".*unknown mesh.*"));
}

TEST_F(MujocoParserTest, MeshFileReferencePoseNonFinite) {
  // Non-finite text like "inf" or "nan" is rejected by the attribute parser
  // before it gets to us. But finite inputs can still overflow: the refquat
  // norm, or refpos after scaling. Those are errors that report the offending
  // values, and the mesh is skipped.
  const std::string xml = fmt::format(R"""(
<mujoco model="test">
  <asset>
    <mesh name="big_refpos" file="{0}" scale="10 1 1" refpos="1e308 0 0"/>
    <mesh name="big_refquat" file="{0}" refquat="1e200 1e200 0 0"/>
  </asset>
  <worldbody>
    <geom name="g0" type="mesh" mesh="big_refpos"/>
    <geom name="g1" type="mesh" mesh="big_refquat"/>
  </worldbody>
</mujoco>
)""",
                                      box_obj_);

  AddModelFromString(xml, "test");
  EXPECT_THAT(
      TakeError(),
      MatchesRegex(".*refpos must be finite.*got refpos "
                   "\\[1e\\+308, 0, 0\\]ᵀ and scale \\[10, 1, 1\\]ᵀ.*"));
  EXPECT_THAT(TakeError(), MatchesRegex(".*refquat must be finite.*got "
                                        "\\[1e\\+200, 1e\\+200, 0, 0\\]ᵀ.*"));
  for (int i = 0; i < 2; ++i) {
    EXPECT_THAT(TakeWarning(), MatchesRegex(".*unknown mesh.*"));
  }
}

TEST_F(MujocoParserTest, MeshFileReferencePoseInertia) {
  // The inertia is computed from the Drake mesh (in its local frame G), so
  // with the geom frame shifted to G the body's center of mass must follow
  // X_BG = X_BR * X_RG (where X_BR is the identity here). The box mesh is
  // centered at G's origin, so p_BCom = X_BG * 0 = -R_GR⁻¹ * p_GR.
  const std::string xml = fmt::format(R"""(
<mujoco model="test">
  <asset>
    <mesh name="box" file="{}" refpos="1 2 3" refquat="0 1 0 0"/>
  </asset>
  <worldbody>
    <body name="b">
      <geom name="box_geom" type="mesh" mesh="box" mass="1.0"/>
    </body>
  </worldbody>
</mujoco>
)""",
                                      box_obj_);

  AddModelFromString(xml, "test");
  plant_->Finalize();
  auto context = plant_->CreateDefaultContext();
  const SpatialInertia<double> M_BBo_B =
      plant_->GetBodyByName("b").CalcSpatialInertiaInBodyFrame(*context);
  EXPECT_TRUE(CompareMatrices(M_BBo_B.get_com(), Vector3d(-1, 2, 3), 1e-14));
}

// CalcSpatialInertia() cannot necessarily compute a physical spatial inertia
// for meshes which don't adhere to its requirements. The parser detects this
// and provides a fallback so that it doesn't choke.
TEST_F(MujocoParserTest, BadMeshSpatialInertiaFallback) {
  // This obj is known to produce a non-physical spatial inertia in
  // CalcSpatialInertia().
  const RlocationOrError rlocation = FindRunfile(
      "mujoco_menagerie_internal/hello_robot_stretch/assets/link_head_1.obj");
  ASSERT_EQ(rlocation.error, "");
  const geometry::Mesh bad_mesh(rlocation.abspath, 1.0);

  // We know the spatial inertia is bad because CalcSpatialInertia()
  // throws. Keep this confirmation that the mesh in question truly is "bad".
  DRAKE_EXPECT_THROWS_MESSAGE(CalcSpatialInertia(bad_mesh, 1.0),
                              ".*IsPhysicallyValid[\\s\\S]*");

  std::string xml = fmt::format(R"""(
<mujoco model="test">
  <asset>
    <mesh name="box" file="{}"/>  </asset>
  <worldbody>
    <body name="body1">
      <geom name="box_geom" type="mesh" mesh="box"/>
    </body>
  </worldbody>
</mujoco>
)""",
                                rlocation.abspath);

  EXPECT_NO_THROW(AddModelFromString(xml, "test"));
  EXPECT_THAT(TakeWarning(), MatchesRegex(".*IsPhysicallyValid.*"));
  EXPECT_THAT(TakeWarning(), MatchesRegex(".*fallback.*"));
  // Note: This test doesn't cover the properties of the fallback; just the fact
  // that we're using it (and not choking).
}

// Some meshes are so broken that even falling back to a convex hull can't save
// us. Verify we get a useful error message.
TEST_F(MujocoParserTest, BadMeshSpatialInertiaTotalFail) {
  // This obj is known to produce a negative volume in CalcSpatialInertia().
  const RlocationOrError rlocation =
      FindRunfile("drake/multibody/parsing/test/neg_volume.obj");
  ASSERT_EQ(rlocation.error, "");
  const geometry::Mesh bad_mesh(rlocation.abspath, 1.0);

  // We know the spatial inertia is bad because CalcSpatialInertia()
  // throws. Keep this confirmation that the mesh in question truly is **bad**.
  DRAKE_EXPECT_THROWS_MESSAGE(CalcSpatialInertia(bad_mesh, 1.0),
                              ".*volume.*is -1.*");

  std::string xml = fmt::format(R"""(
<mujoco model="test">
  <asset>
    <mesh name="box" file="{}"/>  </asset>
  <worldbody>
    <body name="body1">
      <geom name="box_geom" type="mesh" mesh="box"/>
    </body>
  </worldbody>
</mujoco>
)""",
                                rlocation.abspath);

  EXPECT_NO_THROW(AddModelFromString(xml, "test"));
  EXPECT_THAT(TakeWarning(), MatchesRegex(".*volume.*is -1.*"));
  EXPECT_THAT(TakeWarning(), MatchesRegex(".*fallback.*"));
  // Note: These errors are reported as a result of attempted fallback to a
  // convex hull.
  EXPECT_THAT(TakeError(), MatchesRegex(".*even.*convex hull.*"));
  EXPECT_THAT(TakeError(), MatchesRegex(".*IsPhysicallyValid.*"));
}

TEST_F(MujocoParserTest, MeshFileRelativePathFromFile) {
  const std::string file = FindResourceOrThrow(
      "drake/multibody/parsing/test/box_package/mjcfs/box.xml");

  AddModelFromFile(file, "test");

  const SceneGraphInspector<double>& inspector =
      scene_graph_->model_inspector();
  GeometryId geom_id = inspector.GetGeometryIdByName(
      inspector.world_frame_id(), Role::kProximity, "box_geom");
  auto* mesh =
      dynamic_cast<const geometry::Mesh*>(&inspector.GetShape(geom_id));

  EXPECT_NE(mesh, nullptr);
  ASSERT_TRUE(mesh->source().is_path());
  EXPECT_EQ(mesh->source().path(), box_obj_);
  EXPECT_TRUE(CompareMatrices(mesh->scale3(), Vector3d::Constant(1.0)));
}

// A physically invalid inertia in an <inertial> tag is reported through the
// diagnostic policy, in all build modes, and the parser continues with a
// plausible placeholder.
TEST_F(MujocoParserTest, InertialInvalidInertia) {
  constexpr const char* kBase = R"""(
<mujoco model="{}">
  <worldbody>
    <body name="body1">
      <inertial mass="{}" {}/>
    </body>
  </worldbody>
</mujoco>
)""";

  // Moments that violate the triangle inequality: 1 + 1 < 5.
  EXPECT_NO_THROW(AddModelFromString(
      fmt::format(kBase, "diag", 1, "diaginertia='1 1 5'"), "diag"));
  EXPECT_THAT(TakeWarning(), MatchesRegex(".*While parsing inertia matrix.*"));

  EXPECT_NO_THROW(AddModelFromString(
      fmt::format(kBase, "full", 1, "fullinertia='1 1 5 0 0 0'"), "full"));
  EXPECT_THAT(TakeWarning(), MatchesRegex(".*While parsing inertia matrix.*"));

  // Negative mass is also invalid.
  EXPECT_NO_THROW(AddModelFromString(
      fmt::format(kBase, "negative_mass", -1, "diaginertia='1 1 1'"),
      "negative_mass"));
  EXPECT_THAT(TakeWarning(), MatchesRegex(".*central inertia.*"));

  // Each time, the body got a physically valid placeholder.
  for (const char* name : {"diag", "full", "negative_mass"}) {
    const SpatialInertia<double>& M =
        plant_->GetBodyByName("body1", plant_->GetModelInstanceByName(name))
            .default_spatial_inertia();
    EXPECT_TRUE(M.IsPhysicallyValid()) << name;
    EXPECT_GT(M.get_mass(), 0.0) << name;
  }
}

// An invalid inertia on a body whose inertial frame is offset from the body
// frame still yields a physically valid placeholder.
TEST_F(MujocoParserTest, InertialInvalidInertiaWithOffset) {
  AddModelFromString(R"""(
<mujoco model="test">
  <worldbody>
    <body name="body1">
      <inertial pos="0.1 0.2 0.3" mass="1" diaginertia="1 1 5"/>
    </body>
  </worldbody>
</mujoco>
)""",
                     "test");
  EXPECT_THAT(TakeWarning(), MatchesRegex(".*While parsing inertia matrix.*"));
  EXPECT_TRUE(plant_->GetBodyByName("body1")
                  .default_spatial_inertia()
                  .IsPhysicallyValid());
}

// The pose of the inertial frame applies to a diaginertia. Here F is rotated
// 90 degrees about z (swapping x and y moments) and offset from B.
TEST_F(MujocoParserTest, InertialDiagInertiaWithPose) {
  AddModelFromString(R"""(
<mujoco model="test">
  <worldbody>
    <body name="body1">
      <inertial pos="0.1 0.2 0.3" euler="0 0 90" mass="2"
                diaginertia="1 2 3"/>
    </body>
  </worldbody>
</mujoco>
)""",
                     "test");
  const SpatialInertia<double> expected =
      SpatialInertia<double>::MakeFromCentralInertia(
          2.0, Vector3d(0.1, 0.2, 0.3), RotationalInertia<double>(2, 1, 3));
  EXPECT_TRUE(CompareMatrices(plant_->GetBodyByName("body1")
                                  .default_spatial_inertia()
                                  .CopyToFullMatrix6(),
                              expected.CopyToFullMatrix6(), 1e-12));
}

// A massless body (zero mass and zero inertia) is valid.
TEST_F(MujocoParserTest, InertialMassless) {
  AddModelFromString(R"""(
<mujoco model="test">
  <worldbody>
    <body name="body1">
      <inertial mass="0" diaginertia="0 0 0"/>
    </body>
  </worldbody>
</mujoco>
)""",
                     "test");
  EXPECT_EQ(plant_->GetBodyByName("body1").default_mass(), 0.0);
}

TEST_F(MujocoParserTest, InertialFromGeometry) {
  std::string xml = fmt::format(R"""(
<mujoco model="test">
  <default class="main">
    <geom mass="2.53"/>
    <default class="default_box">
      <geom type="box" size="0.1 0.2 0.3"/>
      <default class="sub">
        <geom size="0.4 0.5 0.6"/>
      </default>
    </default>
  </default>
  <asset>
    <mesh name="box_mesh" file="{}"/>
    <mesh name="non_convex_mesh" file="{}"/>
  </asset>
  <worldbody>
    <geom name="plane" type="plane" />
    <body name="default">
      <geom name="default" size="0.1"/>
    </body>
    <body name="sphere">
      <inertial mass="524" diaginertia="1 2 3"/>
      <geom name="sphere" type="sphere" size="0.1"/>
    </body>
    <body name="capsule">
      <geom name="capsule" type="capsule" size="0.1 2.0"/>
    </body>
    <body name="ellipsoid">
      <geom name="ellipsoid" type="ellipsoid" size="0.1 0.2 0.3"/>
    </body>
    <body name="cylinder">
      <geom name="cylinder" type="cylinder" size="0.1 2.0"/>
    </body>
    <body name="box">
      <geom name="box" type="box" size="0.1 2.0 3.0"/>
    </body>
    <body name="box_from_default">
      <geom name="box_from_default" class="default_box"/>
    </body>
    <body name="ellipsoid_from_default">
      <geom name="ellipsoid_from_default" type="ellipsoid" class="default_box"/>
    </body>
    <body name="box_from_sub" childclass="sub">
      <geom name="box_from_sub"/>
    </body>
    <body name="two_spheres">
      <geom name="thing1" type="sphere" size="0.1"/>
      <geom name="thing2" type="sphere" size="0.2"/>
    </body>
    <body name="offset_cylinder">
      <geom name="offset_cylinder" type="cylinder" size="0.4 2.0" pos="2 0 0"
            zaxis="1 0 0"/>
    </body>
    <body name="box_from_mesh">
      <geom name="box_from_mesh" type="mesh" mesh="box_mesh" mass="1.0"/>
    </body>
    <body name="non_convex_body">
      <geom name="non_convex" type="mesh" mesh="non_convex_mesh" mass="1.0"/>
    </body>
  </worldbody>
</mujoco>
)""",
                                box_obj_, non_convex_obj_);

  AddModelFromString(xml, "test");

  xml = fmt::format(R"""(
<mujoco model="test_auto">
  <compiler inertiafromgeom="auto"/>
  <asset>
    <mesh name="box_mesh" file="{}"/>
    <mesh name="non_convex_mesh" file="{}"/>
  </asset>
  <worldbody>
    <body name="sphere_auto">
      <inertial mass="524" diaginertia="1 2 3"/>
      <geom name="sphere" mass="2.53" type="sphere" size="0.1"/>
    </body>
    <body name="box_w_density">
      <geom name="box_w_density" density="123" type="box" size=".4 .5 .6"/>
    </body>
    <body name="box_default_density">
      <geom name="box_w_density" type="box" size=".4 .5 .6"/>
    </body>
    <body name="box_from_mesh_w_density">
      <geom name="box_from_mesh_w_density" type="mesh" mesh="box_mesh"
            density="1.0"/>
    </body>
    <body name="non_convex_body_w_density">
      <geom name="non_convex_w_density" type="mesh" mesh="non_convex_mesh"
            density="1.0"/>
    </body>
  </worldbody>
</mujoco>
)""",
                    box_obj_, non_convex_obj_);

  AddModelFromString(xml, "test_auto");

  xml = R"""(
<mujoco model="test_true">
  <compiler inertiafromgeom="true"/>
  <default class="main">
    <geom mass="2.53"/>
  </default>
  <worldbody>
    <body name="sphere_true">
      <inertial mass="524" diaginertia="1 2 3"/>
      <geom name="sphere" type="sphere" size="0.1"/>
    </body>
  </worldbody>
</mujoco>
)""";

  AddModelFromString(xml, "test_true");

  xml = R"""(
<mujoco model="test_false">
  <compiler inertiafromgeom="false"/>
  <default class="main">
    <geom mass="2.53"/>
  </default>
  <worldbody>
    <body name="sphere_false">
      <inertial mass="524" diaginertia="1 2 3"/>
      <geom name="sphere" type="sphere" size="0.1"/>
    </body>
    <body name="full_inertia">
      <inertial mass="1.23" fullinertia="2 2 2 -.75 -.75 -.75"/>
    </body>
    <body name="full_inertia_w_pose">
      <inertial mass="1.23" fullinertia="2 2 2 -.75 -.75 -.75"
               quat="0.2 0.4 0.3 .1" pos="1 2 3"/>
    </body>
  </worldbody>
</mujoco>
)""";

  AddModelFromString(xml, "test_false");

  plant_->Finalize();

  auto context = plant_->CreateDefaultContext();

  auto check_body = [this, &context](const std::string& body_name,
                                     const UnitInertia<double>& unit_M_BBo_B) {
    SCOPED_TRACE(fmt::format("checking body {}", body_name));
    const RigidBody<double>& body = plant_->GetBodyByName(body_name);
    EXPECT_TRUE(CompareMatrices(
        body.CalcSpatialInertiaInBodyFrame(*context).CopyToFullMatrix6(),
        SpatialInertia<double>(2.53, Vector3d::Zero(), unit_M_BBo_B)
            .CopyToFullMatrix6(),
        1e-14));
  };

  auto check_body_spatial = [this, &context](
                                const std::string& body_name,
                                const SpatialInertia<double>& M_BBo_B,
                                double tol = 1e-14) {
    SCOPED_TRACE(fmt::format("checking body {} (spatial)", body_name));
    const RigidBody<double>& body = plant_->GetBodyByName(body_name);
    EXPECT_TRUE(CompareMatrices(
        body.CalcSpatialInertiaInBodyFrame(*context).CopyToFullMatrix6(),
        M_BBo_B.CopyToFullMatrix6(), tol));
  };

  const SpatialInertia<double> inertia_from_inertial_tag =
      SpatialInertia<double>::MakeFromCentralInertia(
          524, Vector3d::Zero(), RotationalInertia<double>(1, 2, 3));

  // This line documents that the world body (which has "plane" geometry in this
  // example) has NaN inertia, and that's ok:
  EXPECT_TRUE(plant_->world_body().default_spatial_inertia().IsNaN());

  check_body("default", UnitInertia<double>::SolidSphere(0.1));
  check_body_spatial("sphere", inertia_from_inertial_tag);
  check_body("capsule",
             UnitInertia<double>::SolidCapsule(0.1, 4.0, Vector3d::UnitZ()));
  check_body("ellipsoid", UnitInertia<double>::SolidEllipsoid(0.1, 0.2, 0.3));
  check_body("cylinder",
             UnitInertia<double>::SolidCylinder(0.1, 4.0, Vector3d::UnitZ()));
  check_body("box", UnitInertia<double>::SolidBox(0.2, 4.0, 6.0));
  check_body("box_from_default", UnitInertia<double>::SolidBox(0.2, 0.4, 0.6));
  check_body("ellipsoid_from_default",
             UnitInertia<double>::SolidEllipsoid(0.1, 0.2, 0.3));
  check_body("box_from_sub", UnitInertia<double>::SolidBox(0.8, 1.0, 1.2));
  SpatialInertia<double> M_BBo_B =
      SpatialInertia<double>::SolidSphereWithMass(2.53, 0.1);
  M_BBo_B += SpatialInertia<double>::SolidSphereWithMass(2.53, 0.2);
  check_body_spatial("two_spheres", M_BBo_B);
  // Use the equation for the moment of inertia of a cylinder about one end.
  M_BBo_B = SpatialInertia<double>(
      2.53,                                    // mass
      Vector3d{2.0, 0.0, 0.0},                 // Center of mass
      UnitInertia<double>(0.16 / 2.0,          // 1/2 r²
                          .04 + (16.0 / 3.0),  // 1/4 r^2+ 1/3 L^2)
                          .04 + (16.0 / 3.0)));
  check_body_spatial("offset_cylinder", M_BBo_B);
  check_body_spatial("box_from_mesh",
                     SpatialInertia<double>::SolidCubeWithMass(1.0, 2.0),
                     1e-13);
  // This unit inertia and center of mass were collected empirically from the
  // results of multibody::CalcSpatialInertia() on the non-convex mesh. The
  // important fact is that it differs from the result obtained by estimating
  // inertia on an oriented bounding box.
  const UnitInertia<double> non_convex_unit_inertia{0.168,  0.168,  0.168,
                                                    -0.034, -0.034, -0.034};
  const Vector3d non_convex_com = Vector3d::Constant(0.2166666666666666);
  check_body_spatial(
      "non_convex_body",
      SpatialInertia<double>{1.0, non_convex_com, non_convex_unit_inertia},
      1e-13);

  check_body_spatial("sphere_auto", inertia_from_inertial_tag);
  check_body("sphere_true", UnitInertia<double>::SolidSphere(0.1));
  check_body_spatial("sphere_false", inertia_from_inertial_tag);

  check_body_spatial(
      "box_w_density",
      SpatialInertia<double>::SolidBoxWithDensity(123, 0.8, 1.0, 1.2));
  check_body_spatial(
      "box_default_density",
      SpatialInertia<double>::SolidBoxWithDensity(1000, 0.8, 1.0, 1.2));
  check_body_spatial("box_from_mesh_w_density",
                     SpatialInertia<double>::SolidCubeWithMass(8.0, 2.0),
                     1e-12);
  check_body_spatial(
      "non_convex_body_w_density",
      SpatialInertia<double>{0.1, non_convex_com, non_convex_unit_inertia},
      1e-13);

  // A cube rotating about its corner.
  RotationalInertia<double> I_BFo_B(2, 2, 2, -.75, -.75, -.75);
  check_body_spatial("full_inertia",
                     SpatialInertia<double>::MakeFromCentralInertia(
                         1.23, Vector3d::Zero(), I_BFo_B));
  // The rotational component of this inertia is ignored, because the full
  // inertia was specified.
  check_body_spatial("full_inertia_w_pose",
                     SpatialInertia<double>::MakeFromCentralInertia(
                         1.23, Vector3d{1, 2, 3}, I_BFo_B));
}

TEST_F(MujocoParserTest, CompilerErrors) {
  std::string xml = R"""(
<mujoco model="test">
  <compiler coordinate="global" angle="grad" inertiafromgeom="QQQ" eulerseq="abc"/>
  <worldbody>
    <body name="trigger_bad_euler_seq" euler="30 45 60"/>
  </worldbody>
</mujoco>
)""";

  AddModelFromString(xml, "test");
  EXPECT_THAT(TakeWarning(), MatchesRegex(".*grad.*angle.*ignored.*"));
  EXPECT_THAT(TakeWarning(),
              MatchesRegex(".*inertiafromgeom.*interpret.*ignored.*"));
  EXPECT_THAT(TakeError(), MatchesRegex(".*coordinate.*not supported.*"));
  EXPECT_THAT(
      TakeError(),
      MatchesRegex(".*Illegal value 'abc' for the eulerseq in compiler.*"));
}

TEST_F(MujocoParserTest, CompilerErrorsShortEulerSeq) {
  // Eulerseq is 1 character instead of 3.
  std::string xml = R"""(
<mujoco model="test">
  <compiler eulerseq="a"/>
  <worldbody>
    <body name="trigger_bad_euler_seq" euler="30 45 60"/>
  </worldbody>
</mujoco>
)""";

  AddModelFromString(xml, "test");
  EXPECT_THAT(
      TakeError(),
      MatchesRegex(".*Illegal value 'a' for the eulerseq in compiler.*"));
}

TEST_F(MujocoParserTest, AssetErrors) {
  std::string quad_cube_stl =
      FindResourceOrThrow("drake/geometry/test/quad_cube.stl");

  std::string xml = fmt::format(R"""(
<mujoco model="test">
  <asset>
    <mesh name="box_mesh" file="{}" scale="1 3 5"/>
    <mesh name="wrong_format" file="{}"/>
    <mesh name="missing_file" file="bad_file_name"/>
    <mesh name="no_file_name"/>
    <texture name="bad_texture" file="bad_file_name"/>
  </asset>
</mujoco>
)""",
                                box_obj_, quad_cube_stl);

  AddModelFromString(xml, "test");
  EXPECT_THAT(TakeError(), MatchesRegex(".*only supports.*obj format.*"));
  EXPECT_THAT(TakeError(), MatchesRegex(".*not.*found.*"));
  EXPECT_THAT(TakeWarning(), MatchesRegex(".*not specify.*file.*ignored.*"));
  EXPECT_THAT(TakeWarning(), MatchesRegex(".*texture.*troubleshooting.*"));
}

TEST_F(MujocoParserTest, AssetDirErrors) {
  std::string xml = R"""(
<mujoco model="test">
  <compiler assetdir="invalid_dir"/>
  <asset>
    <mesh name="box_mesh" file="box.obj" />
  </asset>
  <worldbody>
    <geom name="box_geom" type="mesh" mesh="box_mesh"/>
  </worldbody>
</mujoco>
)""";

  AddModelFromString(xml, "test");
  EXPECT_THAT(TakeError(), MatchesRegex(".*mesh asset.*could not be found.*"));
  EXPECT_THAT(TakeWarning(), MatchesRegex(".*specified unknown mesh.*"));
}

TEST_F(MujocoParserTest, BodyError) {
  std::string xml = R"""(
<mujoco model="test">
  <compiler inertiafromgeom="false"/>
  <worldbody>
    <body name="sphere"/>
  </worldbody>
</mujoco>
)""";

  AddModelFromString(xml, "test");
  EXPECT_THAT(TakeError(), MatchesRegex(".*must specify an inertia.*"));
}

TEST_F(MujocoParserTest, Joint) {
  std::string xml = R"""(
<mujoco model="test">
  <compiler eulerseq="XYZ"/>
  <default>
    <geom type="sphere" size="1"/>
    <default class="default_joint">
      <joint type="hinge" damping="0.24" frictionloss="0.15" pos="-.1 -.2 -.3"
             axis="1 0 0" limited="true" range="-30 60" />
    </default>
  </default>
  <worldbody>
    <body name="freejoint" pos="1 2 3" euler="30 45 60">
      <freejoint name="xfreejoint"/>  <!-- ignored -->
    </body>
    <body name="free" pos="1 2 3" euler="30 45 60">
      <joint type="free" name="xfree"/>  <!-- ignored -->
    </body>
    <body name="ball" pos="1 2 3" euler="30 45 60">
      <joint type="ball" name="ball" damping="0.1" pos=".1 .2 .3"/>
    </body>
    <body name="slide" pos="1 2 3" euler="30 45 60">
      <joint type="slide" name="slide" damping="0.2" frictionloss="0.7"
             pos=".1 .2 .3" axis="1 0 0" limited="true" range="-2 1.5"/>
    </body>
    <body name="hinge" pos="1 2 3" euler="30 45 60">
      <joint type="hinge" name="hinge" damping="0.3" frictionloss="0.8"
             pos=".1 .2 .3" axis="0 1 0" limited="true" range="-30 60"/>
    </body>
    <body name="hinge_w_joint_defaults" pos="1 2 3" euler="30 45 60">
      <joint type="hinge" name="hinge_w_joint_defaults" class="default_joint" />
    </body>
    <body name="slide_w_ref">
      <joint type="slide" name="slide_w_ref" ref="1.1"/>
    </body>
    <body name="hinge_w_ref">
      <joint type="hinge" name="hinge_w_ref" ref="15"/>
    </body>
    <body name="default" pos="1 2 3" euler="30 45 60">
      <!-- without the limited=true tag -->
      <joint name="default" damping="0.4" range="-20 15"/>
    </body>
    <body name="weld" pos="1 2 3" euler="30 45 60"/>
    <body name="two_hinges" pos="1 2 3" euler="30 45 60">
      <joint type="hinge" name="hinge1" damping="0.5" pos=".1 .2 .3"
             axis="1 0 0"/>
      <joint type="hinge" name="hinge2" damping="0.6" pos=".1 .2 .3"
             axis="0 1 0"/>
    </body>
    <body name="default_joint">
      <!-- provides code coverage for defaults logic. -->
      <joint/>
    </body>
  </worldbody>
</mujoco>
)""";

  AddModelFromString(xml, "test");
  plant_->Finalize();

  auto context = plant_->CreateDefaultContext();

  RigidTransformd X_WB(RollPitchYawd{M_PI / 6.0, M_PI / 4.0, M_PI / 3.0},
                       Vector3d{1.0, 2.0, 3.0});
  Vector3d pos{.1, .2, .3};

  // Note: for free bodies Drake ignores the given Mujoco joint name and makes
  // its own floating joint named like the body.
  const RigidBody<double>& freejoint_body = plant_->GetBodyByName("freejoint");
  EXPECT_FALSE(plant_->HasJointNamed("xfreejoint"));
  EXPECT_TRUE(plant_->HasJointNamed("freejoint"));
  EXPECT_TRUE(freejoint_body.is_floating_base_body());
  EXPECT_TRUE(plant_->GetFreeBodyPose(*context, freejoint_body)
                  .IsNearlyEqualTo(X_WB, 1e-14));

  const RigidBody<double>& free_body = plant_->GetBodyByName("free");
  EXPECT_FALSE(plant_->HasJointNamed("xfree"));
  EXPECT_TRUE(plant_->HasJointNamed("free"));
  EXPECT_TRUE(free_body.is_floating_base_body());
  EXPECT_TRUE(plant_->GetFreeBodyPose(*context, free_body)
                  .IsNearlyEqualTo(X_WB, 1e-14));

  const BallRpyJoint<double>& ball_joint =
      plant_->GetJointByName<BallRpyJoint>("ball");
  EXPECT_EQ(ball_joint.default_damping(), 0.1);
  EXPECT_TRUE(
      ball_joint.frame_on_child().CalcPoseInBodyFrame(*context).IsNearlyEqualTo(
          RigidTransformd(pos), 1e-14));
  EXPECT_TRUE(
      plant_->GetBodyByName("ball").EvalPoseInWorld(*context).IsNearlyEqualTo(
          X_WB, 1e-14));

  const PrismaticJoint<double>& slide_joint =
      plant_->GetJointByName<PrismaticJoint>("slide");
  EXPECT_EQ(slide_joint.default_damping(), 0.2);
  EXPECT_EQ(slide_joint.default_dry_friction(), 0.7);
  EXPECT_TRUE(slide_joint.frame_on_child()
                  .CalcPoseInBodyFrame(*context)
                  .IsNearlyEqualTo(RigidTransformd(pos), 1e-14));
  EXPECT_TRUE(
      CompareMatrices(slide_joint.translation_axis(), Vector3d{1, 0, 0}));
  EXPECT_TRUE(
      plant_->GetBodyByName("slide").EvalPoseInWorld(*context).IsNearlyEqualTo(
          X_WB, 1e-14));
  EXPECT_TRUE(
      CompareMatrices(slide_joint.position_lower_limits(), Vector1d{-2.0}));
  EXPECT_TRUE(
      CompareMatrices(slide_joint.position_upper_limits(), Vector1d{1.5}));

  const RevoluteJoint<double>& hinge_joint =
      plant_->GetJointByName<RevoluteJoint>("hinge");
  EXPECT_EQ(hinge_joint.default_damping(), 0.3);
  EXPECT_EQ(hinge_joint.default_dry_friction(), 0.8);
  EXPECT_TRUE(hinge_joint.frame_on_child()
                  .CalcPoseInBodyFrame(*context)
                  .IsNearlyEqualTo(RigidTransformd(pos), 1e-14));
  EXPECT_TRUE(CompareMatrices(hinge_joint.revolute_axis(), Vector3d{0, 1, 0}));
  EXPECT_TRUE(
      plant_->GetBodyByName("hinge").EvalPoseInWorld(*context).IsNearlyEqualTo(
          X_WB, 1e-14));
  EXPECT_TRUE(CompareMatrices(hinge_joint.position_lower_limits(),
                              Vector1d{-M_PI / 6.0}, 1e-14));
  EXPECT_TRUE(CompareMatrices(hinge_joint.position_upper_limits(),
                              Vector1d{M_PI / 3.0}, 1e-14));

  const RevoluteJoint<double>& hinge_w_joint_defaults_joint =
      plant_->GetJointByName<RevoluteJoint>("hinge_w_joint_defaults");
  EXPECT_EQ(hinge_w_joint_defaults_joint.default_damping(), 0.24);
  EXPECT_EQ(hinge_w_joint_defaults_joint.default_dry_friction(), 0.15);
  EXPECT_TRUE(
      hinge_w_joint_defaults_joint.frame_on_child()
          .CalcPoseInBodyFrame(*context)
          .IsNearlyEqualTo(RigidTransformd(Vector3d{-0.1, -0.2, -0.3}), 1e-14));
  EXPECT_TRUE(CompareMatrices(hinge_w_joint_defaults_joint.revolute_axis(),
                              Vector3d{1, 0, 0}));
  EXPECT_TRUE(plant_->GetBodyByName("hinge_w_joint_defaults")
                  .EvalPoseInWorld(*context)
                  .IsNearlyEqualTo(X_WB, 1e-14));
  EXPECT_TRUE(CompareMatrices(
      plant_->GetJointByName("hinge_w_joint_defaults").position_lower_limits(),
      Vector1d{-M_PI / 6.0}, 1e-14));
  EXPECT_TRUE(CompareMatrices(
      plant_->GetJointByName("hinge_w_joint_defaults").position_upper_limits(),
      Vector1d{M_PI / 3.0}, 1e-14));

  const RevoluteJoint<double>& hinge_w_ref_joint =
      plant_->GetJointByName<RevoluteJoint>("hinge_w_ref");
  const double hinge_ref = 15.0 * M_PI / 180.0;
  EXPECT_NEAR(hinge_w_ref_joint.get_default_angle(), hinge_ref, 1e-14);
  EXPECT_TRUE(plant_->GetBodyByName("hinge_w_ref")
                  .EvalPoseInWorld(*context)
                  .IsNearlyIdentity(1e-14));
  hinge_w_ref_joint.set_angle(context.get(), 0.0);
  EXPECT_TRUE(
      CompareMatrices(plant_->GetBodyByName("hinge_w_ref")
                          .EvalPoseInWorld(*context)
                          .GetAsMatrix34(),
                      RigidTransformd(AngleAxisd(-hinge_ref, Vector3d{0, 0, 1}),
                                      Vector3d{0, 0, 0})
                          .GetAsMatrix34(),
                      1e-14));

  const PrismaticJoint<double>& slide_w_ref_joint =
      plant_->GetJointByName<PrismaticJoint>("slide_w_ref");
  EXPECT_EQ(slide_w_ref_joint.get_default_translation(), 1.1);
  EXPECT_TRUE(plant_->GetBodyByName("slide_w_ref")
                  .EvalPoseInWorld(*context)
                  .IsNearlyIdentity(1e-14));
  slide_w_ref_joint.set_translation(context.get(), 0.0);
  EXPECT_TRUE(CompareMatrices(plant_->GetBodyByName("slide_w_ref")
                                  .EvalPoseInWorld(*context)
                                  .translation(),
                              Vector3d{0, 0, -1.1}, 1e-14));

  const RevoluteJoint<double>& default_joint =
      plant_->GetJointByName<RevoluteJoint>("default");
  EXPECT_EQ(default_joint.default_damping(), 0.4);
  EXPECT_TRUE(default_joint.frame_on_child()
                  .CalcPoseInBodyFrame(*context)
                  .IsNearlyIdentity(1e-14));
  EXPECT_TRUE(
      CompareMatrices(default_joint.revolute_axis(), Vector3d{0, 0, 1}));
  EXPECT_TRUE(plant_->GetBodyByName("default")
                  .EvalPoseInWorld(*context)
                  .IsNearlyEqualTo(X_WB, 1e-14));
  EXPECT_TRUE(
      CompareMatrices(plant_->GetJointByName("default").position_lower_limits(),
                      Vector1d{-M_PI / 9.0}));
  EXPECT_TRUE(
      CompareMatrices(plant_->GetJointByName("default").position_upper_limits(),
                      Vector1d{M_PI / 12.0}));

  const RevoluteJoint<double>& hinge1_joint =
      plant_->GetJointByName<RevoluteJoint>("hinge1");
  EXPECT_EQ(hinge1_joint.default_damping(), 0.5);
  EXPECT_TRUE(CompareMatrices(hinge1_joint.revolute_axis(), Vector3d{1, 0, 0}));
  EXPECT_TRUE(hinge1_joint.frame_on_parent()
                  .CalcPoseInBodyFrame(*context)
                  .IsNearlyEqualTo(RigidTransformd(pos), 1e-14));
  const RevoluteJoint<double>& hinge2_joint =
      plant_->GetJointByName<RevoluteJoint>("hinge2");
  EXPECT_EQ(hinge2_joint.default_damping(), 0.6);
  EXPECT_TRUE(CompareMatrices(hinge2_joint.revolute_axis(), Vector3d{0, 1, 0}));
  EXPECT_TRUE(hinge2_joint.frame_on_child()
                  .CalcPoseInBodyFrame(*context)
                  .IsNearlyEqualTo(RigidTransformd(pos), 1e-14));
  EXPECT_TRUE(plant_->GetBodyByName("two_hinges")
                  .EvalPoseInWorld(*context)
                  .IsNearlyEqualTo(X_WB, 1e-14));

  EXPECT_TRUE(
      plant_->GetBodyByName("weld").EvalPoseInWorld(*context).IsNearlyEqualTo(
          X_WB, 1e-14));
  const WeldJoint<double>& weld_joint =
      plant_->GetJointByName<WeldJoint>("world_welds_to_weld");
  EXPECT_TRUE(weld_joint.X_FM().IsNearlyEqualTo(X_WB, 1e-14));
}

TEST_F(MujocoParserTest, JointErrors) {
  std::string xml = R"""(
<mujoco model="test">
  <worldbody>
    <body name="free" pos="1 2 3" euler="30 45 60">
      <joint type="free" name="free" damping="10" frictionloss="1"/>
      <joint type="hinge"/>
    </body>
    <body>
      <joint type="ball" limited="true" range="-1 1" frictionloss="1"/>
    </body>
    <body>
      <joint type="impossible"/>
    </body>
  </worldbody>
</mujoco>
)""";

  AddModelFromString(xml, "test");
  EXPECT_THAT(TakeWarning(),
              MatchesRegex(".*Damping.*not supported for free.*"));
  EXPECT_THAT(TakeWarning(),
              MatchesRegex(".*Friction loss.*not supported for free.*"));
  EXPECT_THAT(TakeWarning(), MatchesRegex(".*range.*unsupported.*ignored.*"));
  EXPECT_THAT(TakeWarning(),
              MatchesRegex(".*one degree of freedom.*ignored.*"));
  EXPECT_THAT(TakeError(), MatchesRegex(".*a free joint is defined.*"));
  EXPECT_THAT(TakeError(), MatchesRegex(".*Unknown joint type.*"));
}

// A free joint adds no Joint, but an invalid friction loss is still an error,
// as it is for every other joint type.
TEST_F(MujocoParserTest, FreeJointInvalidFrictionLoss) {
  std::string xml = R"""(
<mujoco model="test">
  <worldbody>
    <body name="free" pos="1 2 3">
      <joint type="free" name="free" frictionloss="-1"/>
    </body>
  </worldbody>
</mujoco>
)""";

  AddModelFromString(xml, "test");
  EXPECT_THAT(TakeError(), MatchesRegex(".*'free'.*invalid dry friction.*"));
}

std::string MakeAutoLimitsXML(bool auto_limits,
                              const std::string& motor_limit_prefix) {
  return fmt::format(R"""(
  <mujoco model="test">
    <compiler autolimits="{0}" angle="radian"/>
    <worldbody>
      <body>
        <joint type="hinge" name="hinge0" limited="true"/>
        <joint type="hinge" name="hinge1" range="-1 1"/>
        <joint type="hinge" name="hinge2" range="-2 2" limited="auto"/>
        <joint type="hinge" name="hinge3" range="-3 3" limited="true"/>
        <joint type="hinge" name="hinge4" range="-4 4" limited="false"/>
        <joint type="hinge" name="hinge6" range="-5 5" limited="bad"/>
      </body>
    </worldbody>
    <actuator>
      <!-- Drake does not allow effort limits to be zero. -->
      <!-- <motor joint="hinge0" {1}limited="true"/> -->
      <motor joint="hinge1" {1}range="-1 1"/>
      <motor joint="hinge2" {1}range="-2 2" {1}limited="auto"/>
      <motor joint="hinge3" {1}range="-3 3" {1}limited="true"/>
      <motor joint="hinge4" {1}range="-4 4" {1}limited="false"/>
      <motor joint="hinge6" {1}range="-5 5" {1}limited="bad"/>
    </actuator>
  </mujoco>
  )""",
                     auto_limits, motor_limit_prefix);
}

TEST_F(MujocoParserTest, AutoLimitsTrue) {
  const std::string kXml = MakeAutoLimitsXML(true, "ctrl");
  AddModelFromString(kXml, "test");
  plant_->Finalize();
  EXPECT_EQ(plant_->num_positions(), 6);
  VectorXd expected_limits(6);
  expected_limits << 0.0, 1.0, 2.0, 3.0, kInf, kInf;
  EXPECT_TRUE(
      CompareMatrices(plant_->GetPositionLowerLimits(), -expected_limits));
  EXPECT_TRUE(
      CompareMatrices(plant_->GetPositionUpperLimits(), expected_limits));
  EXPECT_THAT(TakeError(),
              MatchesRegex(".*The 'limited' attribute must be one of.*"));
  EXPECT_TRUE(CompareMatrices(plant_->GetEffortLowerLimits(),
                              -expected_limits.tail<5>()));
  EXPECT_TRUE(CompareMatrices(plant_->GetEffortUpperLimits(),
                              expected_limits.tail<5>()));
  EXPECT_THAT(TakeError(),
              MatchesRegex(".*The 'ctrllimited' attribute must be one of.*"));
}

TEST_F(MujocoParserTest, AutoLimitsFalse) {
  const std::string kXml = MakeAutoLimitsXML(false, "force");
  AddModelFromString(kXml, "test");
  plant_->Finalize();
  EXPECT_EQ(plant_->num_positions(), 6);
  VectorXd expected_limits(6);
  expected_limits << 0.0, kInf, kInf, 3.0, kInf, kInf;
  EXPECT_TRUE(
      CompareMatrices(plant_->GetPositionLowerLimits(), -expected_limits));
  EXPECT_TRUE(
      CompareMatrices(plant_->GetPositionUpperLimits(), expected_limits));
  EXPECT_THAT(TakeError(),
              MatchesRegex(".*The 'range' attribute was specified.*but "
                           "'autolimits' is disabled."));
  EXPECT_THAT(TakeError(),
              MatchesRegex(".*The 'range' attribute was specified.*but "
                           "'autolimits' is disabled."));
  EXPECT_THAT(TakeError(),
              MatchesRegex(".*The 'limited' attribute must be one of.*"));
  EXPECT_TRUE(CompareMatrices(plant_->GetEffortLowerLimits(),
                              -expected_limits.tail<5>()));
  EXPECT_TRUE(CompareMatrices(plant_->GetEffortUpperLimits(),
                              expected_limits.tail<5>()));
  EXPECT_THAT(TakeError(),
              MatchesRegex(".*The 'forcerange' attribute was specified.*but "
                           "'autolimits' is disabled."));
  EXPECT_THAT(TakeError(),
              MatchesRegex(".*The 'forcerange' attribute was specified.*but "
                           "'autolimits' is disabled."));
  EXPECT_THAT(TakeError(),
              MatchesRegex(".*The 'forcelimited' attribute must be one of.*"));
}

TEST_F(MujocoParserTest, InertialErrors) {
  std::string xml = R"""(
<mujoco model="test">
  <worldbody>
    <body>
      <inertial/>
    </body>
    <body>
      <inertial mass="10"/>
    </body>
    <body>
      <geom name="negative_mass" type="sphere" size="1" mass="-1"/>
    </body>
  </worldbody>
</mujoco>
)""";

  AddModelFromString(xml, "test");
  EXPECT_THAT(TakeError(), MatchesRegex(".*inertial.*must include.*mass.*"));
  EXPECT_THAT(
      TakeError(),
      MatchesRegex(".*inertial.*must include.*diaginertia or fullinertia.*"));
  EXPECT_THAT(TakeError(),
              MatchesRegex(".*negative_mass.*IsPhysicallyValid.*"));
}

TEST_F(MujocoParserTest, GeomAutoName) {
  std::string xml = R"""(
<mujoco model="test">
  <worldbody>
    <body>
      <geom type="sphere" size="1"/>
    </body>
  </worldbody>
</mujoco>
)""";

  AddModelFromString(xml, "test");
  auto& inspector = scene_graph_->model_inspector();
  auto geom_ids = inspector.GetAllGeometryIds();
  EXPECT_EQ(geom_ids.size(), 2);
  for (auto geom_id : geom_ids) {
    EXPECT_EQ(inspector.GetName(geom_id), fmt::format("test::geom0"));
  }
}

TEST_F(MujocoParserTest, GeomErrors) {
  std::string xml = R"""(
<mujoco model="test">
  <worldbody>
    <body>
      <geom/>
      <geom type="capsule"/>
      <geom type="capsule" fromto="1 2 3 4 5 6"/>
      <geom type="ellipsoid"/>
      <geom type="ellipsoid" fromto="1 2 3 4 5 6"/>
      <geom type="cylinder"/>
      <geom type="cylinder" fromto="1 2 3 4 5 6"/>
      <geom type="box"/>
      <geom type="box" fromto="1 2 3 4 5 6"/>
      <geom type="mesh"/>
      <geom type="mesh" mesh="nonsense"/>
      <geom type="hfield"/>
      <geom type="capsule" mesh="nonsense"/>
      <geom type="plane" mesh="nonsense"/>
    </body>
  </worldbody>
</mujoco>
)""";

  AddModelFromString(xml, "test");

  EXPECT_THAT(TakeWarning(), MatchesRegex(".*zero-radius spheres.*"));
  EXPECT_THAT(TakeWarning(),
              MatchesRegex(".*fromto.*ellipsoid.*unsupported.*ignored.*"));
  EXPECT_THAT(TakeWarning(),
              MatchesRegex(".*fromto.*box.*unsupported.*ignored.*"));
  EXPECT_THAT(TakeWarning(), MatchesRegex(".*unknown mesh.*ignored.*"));
  EXPECT_THAT(TakeWarning(), MatchesRegex(".*hfield.*unsupported.*ignored.*"));

  EXPECT_THAT(TakeError(),
              MatchesRegex(".*size.*capsule.*must have.*two elements.*"));
  EXPECT_THAT(
      TakeError(),
      MatchesRegex(".*size.*capsule.*fromto.*must have.*one element.*"));
  EXPECT_THAT(TakeError(),
              MatchesRegex(".*size.*ellipsoid.*must have.*three elements.*"));
  EXPECT_THAT(TakeError(),
              MatchesRegex(".*size.*cylinder.*must have.*two elements.*"));
  EXPECT_THAT(
      TakeError(),
      MatchesRegex(".*size.*cylinder.*fromto.*must have.*one element.*"));
  EXPECT_THAT(TakeError(),
              MatchesRegex(".*size.*box.*must have.*three elements.*"));
  EXPECT_THAT(TakeError(),
              MatchesRegex(".*mesh.*did not set the mesh attribute.*"));
  EXPECT_THAT(TakeError(), MatchesRegex(".*size of the shape from the mesh.*"));
  EXPECT_THAT(
      TakeError(),
      MatchesRegex(
          ".*specified a 'mesh', but this is not allowed for type 'plane'.*"));
}

TEST_F(MujocoParserTest, Motor) {
  std::string xml = R"""(
<mujoco model="test">
  <default>
    <geom type="sphere" size="1"/>
    <default class="mymotors">
      <motor ctrllimited="true" ctrlrange="-1 1"/>
    </default>
    <default class="mypositions">
      <position ctrllimited="true" ctrlrange="-2 2"/>
    </default>
  </default>
  <worldbody>
    <body>
      <joint type="hinge" name="hinge0" axis="0 1 0"/>
    </body>
    <body>
      <joint type="hinge" name="hinge1" axis="0 1 0"/>
    </body>
    <body>
      <joint type="hinge" name="hinge2" axis="0 1 0"/>
    </body>
    <body>
      <joint type="hinge" name="hinge3" axis="0 1 0"/>
    </body>
    <body>
      <joint type="hinge" name="hinge4" axis="0 1 0" armature="12"/>
    </body>
    <body>
      <joint type="hinge" name="hinge5" axis="0 1 0"/>
    </body>
    <body>
      <joint type="hinge" name="hinge6" axis="0 1 0"/>
    </body>
    <body>
      <joint type="hinge" name="hinge7" axis="0 1 0"/>
    </body>
    <body>
      <joint type="hinge" name="hinge8" axis="0 1 0"/>
    </body>
    <body>
      <joint type="hinge" name="hinge9" axis="0 1 0"/>
    </body>
  </worldbody>
  <actuator>
    <motor joint="hinge0"/>
    <!-- intentionally asymmetric effort limits to cover the warning code -->
    <motor name="motor1" joint="hinge1" ctrllimited="true" ctrlrange="-1 2"/>
    <motor name="motor2" joint="hinge2" ctrllimited="true" ctrlrange="-3 2"
           forcelimited="true" forcerange="-.5 .4"/>
    <!-- malformed limits will be ignored -->
    <motor name="motor3" joint="hinge3" ctrllimited="true" ctrlrange="2 1"
           forcelimited="true" forcerange="2 1"/>
    <!-- gear ratio -->
    <motor joint="hinge4" gear="2 0 0 0 0 0"/>
    <!-- gear ratios with the wrong number of entries still work, but emit a warning -->
    <motor joint="hinge5" gear="3 0 0"/>
    <position name="position0" joint="hinge6"/>
    <position name="position1" joint="hinge7" ctrllimited="true" ctrlrange="-2 2"
           forcelimited="true" forcerange="-.4 .4" kp="4" kd="1"/>
    <motor joint="hinge8" class="mymotors"/>
    <position joint="hinge9" class="mypositions"/>
  </actuator>
</mujoco>
)""";

  AddModelFromString(xml, "test");
  EXPECT_THAT(TakeWarning(), MatchesRegex(".*motor1.*ctrlrange.*"));
  EXPECT_THAT(TakeWarning(), MatchesRegex(".*motor2.*ctrlrange.*"));
  EXPECT_THAT(TakeWarning(), MatchesRegex(".*motor2.*forcerange.*"));
  EXPECT_THAT(TakeWarning(), MatchesRegex(".*motor3.*ctrlrange.*"));
  EXPECT_THAT(TakeWarning(), MatchesRegex(".*motor3.*forcerange.*"));
  EXPECT_THAT(TakeWarning(), MatchesRegex(".*1 value or 6 values.*gear.*"));

  plant_->Finalize();

  EXPECT_EQ(plant_->get_actuation_input_port().size(), 10);

  JointActuatorIndex actuator_index{0};

  const JointActuator<double>& motor0 =
      plant_->get_joint_actuator(actuator_index++);
  EXPECT_EQ(motor0.name(), "motor0");
  EXPECT_EQ(motor0.joint().name(), "hinge0");
  EXPECT_EQ(motor0.effort_limit(), std::numeric_limits<double>::infinity());
  EXPECT_EQ(motor0.default_gear_ratio(), 1);
  EXPECT_EQ(motor0.default_rotor_inertia(), 0);
  EXPECT_FALSE(motor0.has_controller());

  const JointActuator<double>& motor1 =
      plant_->get_joint_actuator(actuator_index++);
  EXPECT_EQ(motor1.name(), "motor1");
  EXPECT_EQ(motor1.joint().name(), "hinge1");
  EXPECT_EQ(motor1.effort_limit(), 2);

  const JointActuator<double>& motor2 =
      plant_->get_joint_actuator(actuator_index++);
  EXPECT_EQ(motor2.name(), "motor2");
  EXPECT_EQ(motor2.joint().name(), "hinge2");
  EXPECT_EQ(motor2.effort_limit(), .5);

  const JointActuator<double>& motor3 =
      plant_->get_joint_actuator(actuator_index++);
  EXPECT_EQ(motor3.name(), "motor3");
  EXPECT_EQ(motor3.joint().name(), "hinge3");
  EXPECT_EQ(motor3.effort_limit(), std::numeric_limits<double>::infinity());

  const JointActuator<double>& motor4 =
      plant_->get_joint_actuator(actuator_index++);
  EXPECT_EQ(motor4.name(), "motor4");
  EXPECT_EQ(motor4.joint().name(), "hinge4");
  EXPECT_EQ(motor4.effort_limit(), std::numeric_limits<double>::infinity());
  EXPECT_EQ(motor4.default_gear_ratio(), 2);
  EXPECT_NEAR(motor4.default_reflected_inertia(), 12, 1e-14);

  const JointActuator<double>& motor5 =
      plant_->get_joint_actuator(actuator_index++);
  EXPECT_EQ(motor5.name(), "motor5");
  EXPECT_EQ(motor5.joint().name(), "hinge5");
  EXPECT_EQ(motor5.effort_limit(), std::numeric_limits<double>::infinity());
  EXPECT_EQ(motor5.default_gear_ratio(), 3);
  EXPECT_EQ(motor5.default_rotor_inertia(), 0);

  // Check default parsing for motors. Note that currently all motors will be
  // parsed before all positions, despite the order in which they occur in the
  // XML.
  const JointActuator<double>& motor6 =
      plant_->get_joint_actuator(actuator_index++);
  EXPECT_EQ(motor6.name(), "motor6");
  EXPECT_EQ(motor6.joint().name(), "hinge8");
  EXPECT_EQ(motor6.effort_limit(), 1);  // from the mymotors default.

  // Verify that omitting kp and kd for position tag results in the MuJoCo
  // default controller gains.
  const JointActuator<double>& position0 =
      plant_->get_joint_actuator(actuator_index++);
  EXPECT_EQ(position0.name(), "position0");
  EXPECT_EQ(position0.joint().name(), "hinge6");
  EXPECT_EQ(position0.effort_limit(), std::numeric_limits<double>::infinity());
  EXPECT_EQ(position0.get_controller_gains().p, 1);
  EXPECT_EQ(position0.get_controller_gains().d, 0);

  // Verify that the supported tags are parsed correctly (the effort limit is
  // the mininum of the absolute value of the control range and the force
  // range).
  const JointActuator<double>& position1 =
      plant_->get_joint_actuator(actuator_index++);
  EXPECT_EQ(position1.name(), "position1");
  EXPECT_EQ(position1.joint().name(), "hinge7");
  EXPECT_EQ(position1.effort_limit(), 0.4);
  EXPECT_EQ(position1.get_controller_gains().p, 4);
  EXPECT_EQ(position1.get_controller_gains().d, 1);

  // Check default parsing for positions.
  const JointActuator<double>& position2 =
      plant_->get_joint_actuator(actuator_index++);
  EXPECT_EQ(position2.name(), "motor9");  // both positions and motors have
                                          // "motor{}" as the default name.
  EXPECT_EQ(position2.joint().name(), "hinge9");
  EXPECT_EQ(position2.effort_limit(), 2);  // from the mypositions default.
}

TEST_F(MujocoParserTest, Camera) {
  std::string xml = R"""(
<mujoco model="test">
  <default>
    <geom type="sphere" size="1"/>
    <camera fovy="35"/>
    <default class="mycameras">
      <camera name="from_default" pos="1 2 3"/>
    </default>
  </default>
  <worldbody>
    <camera name="world_camera" fovy="30" resolution="100 100"/>
    <body name="camera_body">
      <camera name="body_camera" resolution="200 200"/>
      <camera class="mycameras"/>
      <camera/> <!-- all defaults -->
    </body>
  </worldbody>
</mujoco>
)""";

  AddModelFromString(xml, "test");

  auto& world_camera =
      builder_.GetDowncastSubsystemByName<systems::sensors::RgbdSensor>(
          "rgbd_sensor_test/world_camera");
  systems::sensors::CameraInfo info =
      world_camera.default_color_render_camera().core().intrinsics();
  EXPECT_EQ(info.width(), 100);
  EXPECT_EQ(info.height(), 100);
  EXPECT_NEAR(info.fov_y(), 30 * M_PI / 180, 1e-14);

  auto& body_camera =
      builder_.GetDowncastSubsystemByName<systems::sensors::RgbdSensor>(
          "rgbd_sensor_test/body_camera");
  info = body_camera.default_color_render_camera().core().intrinsics();
  EXPECT_EQ(info.width(), 200);
  EXPECT_EQ(info.height(), 200);
  EXPECT_NEAR(info.fov_y(), 35 * M_PI / 180, 1e-14);  // from "main" default.

  auto& from_default =
      builder_.GetDowncastSubsystemByName<systems::sensors::RgbdSensor>(
          "rgbd_sensor_test/from_default");
  info = from_default.default_color_render_camera().core().intrinsics();
  EXPECT_EQ(info.width(), 640);
  EXPECT_EQ(info.height(), 480);
  const math::RigidTransformd& X_PB = from_default.default_X_PB();
  EXPECT_EQ(X_PB.translation(), Vector3d(1, 2, 3));

  // Check that camera{} naming works.
  auto& camera3 =
      builder_.GetDowncastSubsystemByName<systems::sensors::RgbdSensor>(
          "rgbd_sensor_test/camera3");
  info = camera3.default_color_render_camera().core().intrinsics();
  EXPECT_NEAR(info.fov_y(), 35 * M_PI / 180, 1e-14);  // from "main" default.
}

// Test to make sure that the camera parsing only adds a single RgbdSensor to
// the diagram.
TEST_F(MujocoParserTest, OnlyOneCamera) {
  std::string xml = R"""(
<mujoco model="test">
  <worldbody>
    <camera name="world_camera" fovy="30" resolution="100 100"/>
  </worldbody>
</mujoco>
)""";

  AddModelFromString(xml, "test");

  auto systems = builder_.GetSystems();
  EXPECT_EQ(systems.size(), 3);
  for (const auto& system : systems) {
    EXPECT_THAT(system->get_name(),
                testing::AnyOf("plant", "scene_graph",
                               "rgbd_sensor_test/world_camera"));
  }
}

TEST_F(MujocoParserTest, CameraWithoutSceneGraph) {
  std::string xml = R"""(
<mujoco model="test">
  <default>
    <geom type="sphere" size="1"/>
  </default>
  <worldbody>
    <camera name="world_camera" fovy="30" resolution="100 100"/>
  </worldbody>
</mujoco>
)""";

  RemoveSceneGraph();
  AddModelFromString(xml, "test");
  EXPECT_THAT(TakeWarning(),
              MatchesRegex(".*camera element ignored.*scene graph.*"));
}

class ContactTest : public MujocoParserTest,
                    public testing::WithParamInterface<std::tuple<bool, bool>> {
};

TEST_P(ContactTest, Contact) {
  auto [include_contact, adjacent_bodies_collision_filters] = GetParam();

  static constexpr char xml_base[] = R"""(
  <mujoco model="test">
    <default>
      <geom type="sphere" size="1"/>
    </default>
    <worldbody>
      <body name="base">
        <geom name="base_geom"/>
        <body name="body1">
          <geom name="body1_geom"/>
          <joint type="hinge"/>
        </body>
        <body name="body2">
          <geom name="body2_geom"/>
          <joint type="hinge"/>
        </body>
      </body>
    </worldbody>
    {}
  </mujoco>
  )""";
  static constexpr char contact_node[] = R"""(
    <contact>
      <pair name="pair1" geom1="base_geom" geom2="body1_geom"/>
      <exclude name="exclude1" body1="body1" body2="body2" />
    </contact>
  )""";

  std::string xml = fmt::format(xml_base, include_contact ? contact_node : "");
  plant_->set_adjacent_bodies_collision_filters(
      adjacent_bodies_collision_filters);
  AddModelFromString(xml, "test");
  plant_->Finalize();

  const SceneGraphInspector<double>& inspector =
      scene_graph_->model_inspector();
  GeometryId base_geom = inspector.GetGeometries(
      plant_->GetBodyFrameIdOrThrow(plant_->GetBodyByName("base").index()),
      geometry::Role::kProximity)[0];
  GeometryId body1_geom = inspector.GetGeometries(
      plant_->GetBodyFrameIdOrThrow(plant_->GetBodyByName("body1").index()),
      geometry::Role::kProximity)[0];
  GeometryId body2_geom = inspector.GetGeometries(
      plant_->GetBodyFrameIdOrThrow(plant_->GetBodyByName("body2").index()),
      geometry::Role::kProximity)[0];
  if (include_contact) {
    if (adjacent_bodies_collision_filters) {
      // In this case, the parser will have emitted a warning, and the
      // collision filter gets overwritten during Finalize().
      EXPECT_THAT(TakeWarning(), MatchesRegex(".*Finalize.*will overwrite.*"));
      EXPECT_TRUE(inspector.CollisionFiltered(base_geom, body1_geom));
    } else {
      // No warning is emitted; the parsed filter is consistent with the
      // defaults.
      EXPECT_FALSE(inspector.CollisionFiltered(base_geom, body1_geom));
    }
    EXPECT_TRUE(inspector.CollisionFiltered(body1_geom, body2_geom));
  } else {
    if (adjacent_bodies_collision_filters) {
      EXPECT_TRUE(inspector.CollisionFiltered(base_geom, body1_geom));
    } else {
      EXPECT_FALSE(inspector.CollisionFiltered(base_geom, body1_geom));
    }
    EXPECT_FALSE(inspector.CollisionFiltered(body1_geom, body2_geom));
  }
}

INSTANTIATE_TEST_SUITE_P(ContactTests, ContactTest,
                         testing::Combine(testing::Bool(), testing::Bool()));

// A contact pair must refer to the geometries with exactly the given names,
// even when another geometry's name ends with the same text.
TEST_F(MujocoParserTest, ContactPairNameSuffix) {
  static constexpr char xml_base[] = R"""(
<mujoco model="test">
  <default>
    <geom type="sphere" size="1"/>
  </default>
  <worldbody>
    <body name="finger">
      <freejoint/>
      {}
    </body>
    <body name="object">
      <freejoint/>
      <geom name="ball"/>
    </body>
  </worldbody>
  <contact>
    <exclude body1="finger" body2="object"/>
    <pair geom1="pad" geom2="ball"/>
  </contact>
</mujoco>
)""";
  const std::string pad = R"""(<geom name="pad"/>)""";
  const std::string side_pad = R"""(<geom name="side_pad"/>)""";

  AddModelFromString(fmt::format(xml_base, pad + side_pad), "pad_first");
  AddModelFromString(fmt::format(xml_base, side_pad + pad), "side_pad_first");

  const SceneGraphInspector<double>& inspector =
      scene_graph_->model_inspector();
  for (const std::string model : {"pad_first", "side_pad_first"}) {
    SCOPED_TRACE(model);
    const ModelInstanceIndex instance = plant_->GetModelInstanceByName(model);
    auto get_geometry = [&](const std::string& body, const std::string& geom) {
      return inspector.GetGeometryIdByName(
          plant_->GetBodyFrameIdOrThrow(
              plant_->GetBodyByName(body, instance).index()),
          Role::kProximity, model + "::" + geom);
    };
    const GeometryId ball = get_geometry("object", "ball");
    EXPECT_FALSE(
        inspector.CollisionFiltered(get_geometry("finger", "pad"), ball));
    EXPECT_TRUE(
        inspector.CollisionFiltered(get_geometry("finger", "side_pad"), ball));
  }
}

// The registered name of a geometry has no model prefix in the default model
// instance, and loses the leading whitespace of the model name. A contact pair
// must find the geometry in both cases.
TEST_F(MujocoParserTest, ContactPairNameScoping) {
  const std::string xml = R"""(
<mujoco model="test">
  <default>
    <geom type="sphere" size="1"/>
  </default>
  <worldbody>
    <body name="finger">
      <freejoint/>
      <geom name="pad"/>
    </body>
    <body name="object">
      <freejoint/>
      <geom name="ball"/>
    </body>
  </worldbody>
  <contact>
    <exclude body1="finger" body2="object"/>
    <pair geom1="pad" geom2="ball"/>
  </contact>
</mujoco>
)""";

  internal::CollisionFilterGroupResolver resolver{plant_};
  ParsingWorkspace w{options_,  package_map_, diagnostic_policy_,
                     &builder_, plant_,       &resolver,
                     NoSelect};
  wrapper_.MergeModel({DataSource::kContents, &xml}, "test",
                      default_model_instance(), w);
  resolver.Resolve(diagnostic_policy_);
  const std::optional<ModelInstanceIndex> padded =
      AddModelFromString(xml, " padded");
  ASSERT_TRUE(padded.has_value());

  const SceneGraphInspector<double>& inspector =
      scene_graph_->model_inspector();
  for (const ModelInstanceIndex& instance :
       {default_model_instance(), *padded}) {
    SCOPED_TRACE(plant_->GetModelInstanceName(instance));
    auto get_geometry = [&](const std::string& body) {
      return inspector.GetGeometries(
          plant_->GetBodyFrameIdOrThrow(
              plant_->GetBodyByName(body, instance).index()),
          Role::kProximity)[0];
    };
    EXPECT_FALSE(inspector.CollisionFiltered(get_geometry("finger"),
                                             get_geometry("object")));
  }
}

// A contact pair takes precedence over the exclusion of its bodies, no matter
// how the elements are ordered or grouped.
TEST_F(MujocoParserTest, ContactPairOverridesExclude) {
  static constexpr char xml_base[] = R"""(
<mujoco model="test">
  <default>
    <geom type="sphere" size="1"/>
  </default>
  <worldbody>
    <body name="finger">
      <freejoint/>
      <geom name="pad"/>
    </body>
    <body name="object">
      <freejoint/>
      <geom name="ball"/>
    </body>
  </worldbody>
  <contact>{}</contact>
</mujoco>
)""";
  const std::string exclude = R"""(<exclude body1="finger" body2="object"/>)""";
  const std::string pair = R"""(<pair geom1="pad" geom2="ball"/>)""";
  const std::string split = "</contact><contact>";

  const SceneGraphInspector<double>& inspector =
      scene_graph_->model_inspector();
  int count = 0;
  for (const std::string& contact :
       {exclude + pair, pair + exclude, exclude + split + pair,
        pair + split + exclude}) {
    SCOPED_TRACE(contact);
    const std::string model = fmt::format("model{}", count++);
    AddModelFromString(fmt::format(xml_base, contact), model);
    const ModelInstanceIndex instance = plant_->GetModelInstanceByName(model);
    auto get_geometry = [&](const std::string& body) {
      return inspector.GetGeometries(
          plant_->GetBodyFrameIdOrThrow(
              plant_->GetBodyByName(body, instance).index()),
          Role::kProximity)[0];
    };
    EXPECT_FALSE(inspector.CollisionFiltered(get_geometry("finger"),
                                             get_geometry("object")));
  }
}

TEST_F(MujocoParserTest, ContactWarnings) {
  std::string xml = R"""(
<mujoco model="test">
  <default>
    <geom type="sphere" size="1"/>
    <pair name="with_friction" friction="0.5"/>
  </default>
  <worldbody>
    <body name="base">
      <geom name="base_geom"/>
      <body name="body1">
        <geom name="body1_geom"/>
        <joint type="hinge"/>
      </body>
      <body name="body2">
        <geom name="body2_geom"/>
        <joint type="hinge"/>
      </body>
    </body>
  </worldbody>
  <contact>
    <pair name="with_default" geom1="body1_geom" geom2="body2_geom" class="with_friction"/>
    <pair name="no-geom1" geom2="body1_geom"/>
    <pair name="no-geom2" geom1="body1_geom"/>
    <pair name="unknown-geom1" geom1="QQQ" geom2="body1_geom"/>
    <pair name="unknown-geom2" geom1="body1_geom" geom2="QQQ"/>
    <exclude name="no-body1" body2="body2" />
    <exclude name="no-body2" body1="body1" />
  </contact>
</mujoco>
)""";

  AddModelFromString(xml, "test");

  EXPECT_THAT(TakeWarning(),
              MatchesRegex(".*exclude.*not have.*body1.*body2.*ignored.*"));
  EXPECT_THAT(TakeWarning(),
              MatchesRegex(".*exclude.*not have.*body1.*body2.*ignored.*"));
  EXPECT_THAT(TakeWarning(),
              MatchesRegex(".*friction.*pair.*unsupported.*ignored.*"));
  EXPECT_THAT(TakeWarning(),
              MatchesRegex(".*pair.*not have.*geom1.*geom2.*ignored.*"));
  EXPECT_THAT(TakeWarning(),
              MatchesRegex(".*pair.*not have.*geom1.*geom2.*ignored.*"));
  EXPECT_THAT(TakeWarning(), MatchesRegex(".*pair.*unknown geom1.*ignored.*"));
  EXPECT_THAT(TakeWarning(), MatchesRegex(".*pair.*unknown geom2.*ignored.*"));
}

// TODO(rpoyner-tri) consider how to convert these to diagnostics.
TEST_F(MujocoParserTest, ContactThrows) {
  static constexpr char xml_base[] = R"""(
<mujoco model="test">
  <worldbody>
    <body name="base">
      <body name="body1">
        <joint type="hinge"/>
      </body>
      <body name="body2">
        <joint type="hinge"/>
      </body>
    </body>
  </worldbody>
  <contact>
    <exclude name="unknown-body" body1="{}" body2="{}" />
  </contact>
</mujoco>
)""";

  DRAKE_EXPECT_THROWS_MESSAGE(
      AddModelFromString(fmt::format(xml_base, "QQQ", "body2"), "bad_body1"),
      ".*no RigidBody named 'QQQ' anywhere.*");
  DRAKE_EXPECT_THROWS_MESSAGE(
      AddModelFromString(fmt::format(xml_base, "body1", "QQQ"), "bad_body2"),
      ".*no RigidBody named 'QQQ' anywhere.*");
}

TEST_F(MujocoParserTest, EqualityTest) {
  std::string xml = R"""(
<mujoco model="test">
  <worldbody>
    <body name="body1" pos="-1 0 0">
      <geom type="box" size="0.1 0.2 0.3"/>
      <joint type="hinge"/>
    </body>
    <body name="body2" pos="1 0 0">
      <geom type="box" size="0.1 0.2 0.3"/>
      <joint type="hinge"/>
    </body>
  </worldbody>
  <equality>
    <connect body1="body1" anchor="1 2 3" body2="body2"/>
    <connect body1="body1" anchor="4 5 6"/>
  </equality>
</mujoco>
)""";

  plant_->set_discrete_contact_approximation(
      DiscreteContactApproximation::kSap);
  AddModelFromString(xml, "test");
  const auto constraint_ids = plant_->GetConstraintIds();
  const auto& spec1 = plant_->get_ball_constraint_specs(constraint_ids[0]);
  const auto& spec2 = plant_->get_ball_constraint_specs(constraint_ids[1]);
  EXPECT_EQ(constraint_ids.size(), 2);
  EXPECT_FALSE(spec1.p_BQ.has_value());
  EXPECT_FALSE(spec2.p_BQ.has_value());

  plant_->Finalize();

  EXPECT_EQ(spec1.body_A, plant_->GetBodyByName("body1").index());
  EXPECT_EQ(spec1.body_B, plant_->GetBodyByName("body2").index());
  Vector3d p_AP(1, 2, 3);
  EXPECT_TRUE(CompareMatrices(spec1.p_AP, p_AP));
  RigidTransformd X_WA(Vector3d(-1, 0, 0)), X_WB(Vector3d(1, 0, 0));
  Vector3d p_BQ = X_WB.inverse() * X_WA * p_AP;  // since Q == P.
  ASSERT_TRUE(spec1.p_BQ.has_value());
  EXPECT_TRUE(CompareMatrices(spec1.p_BQ.value(), p_BQ, 1e-14));

  auto context = plant_->CreateDefaultContext();
  EXPECT_EQ(spec2.body_A, plant_->GetBodyByName("body1").index());
  EXPECT_EQ(spec2.body_B, plant_->world_body().index());
  p_AP = Vector3d(4, 5, 6);
  EXPECT_TRUE(CompareMatrices(spec2.p_AP, p_AP));
  Vector3d p_WQ = X_WA * p_AP;
  ASSERT_TRUE(spec2.p_BQ.has_value());
  EXPECT_TRUE(CompareMatrices(spec2.p_BQ.value(), p_WQ, 1e-14));
}

TEST_F(MujocoParserTest, BadEqualityTest) {
  std::string xml = R"""(
<mujoco model="test">
  <worldbody>
    <body name="body1">
      <geom type="box" size="0.1 0.2 0.3"/>
      <joint type="hinge" pos="-1 0 0"/>
    </body>
    <body name="body2">
      <geom type="box" size="0.1 0.2 0.3"/>
      <joint type="hinge" pos="1 0 0"/>
    </body>
  </worldbody>
  <equality>
    <connect body1="body1" body2="body2"/>
    <connect/>
    <connect site1="site1" site2="site2"/>
    <connect body1="body1" site1="site1"/>
    <connect body1="nonsense" anchor="1 2 3"/>
    <connect body1="body1" anchor="1 2 3" body2="nonsense"/>
  </equality>
</mujoco>
)""";

  plant_->set_discrete_contact_approximation(
      DiscreteContactApproximation::kSap);
  AddModelFromString(xml, "test");
  EXPECT_THAT(TakeError(), MatchesRegex(".*anchor.*"));
  EXPECT_THAT(TakeError(), MatchesRegex(".*body1.*anchor.*site1.*site2.*"));
  EXPECT_THAT(TakeWarning(), MatchesRegex(".*site1.*site2.*"));
  EXPECT_THAT(TakeError(), MatchesRegex(".*body1.*site1.*"));
  EXPECT_THAT(TakeError(), MatchesRegex(".*body1.*nonsense.*"));
  EXPECT_THAT(TakeError(), MatchesRegex(".*body2.*nonsense.*"));
  const auto constraint_ids = plant_->GetConstraintIds();
  EXPECT_EQ(constraint_ids.size(), 0);
}

}  // namespace
}  // namespace internal
}  // namespace multibody
}  // namespace drake
