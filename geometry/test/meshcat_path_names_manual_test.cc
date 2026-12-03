#include <algorithm>
#include <iostream>
#include <limits>
#include <memory>
#include <string>

#include <gflags/gflags.h>

#include "drake/geometry/meshcat.h"
#include "drake/geometry/meshcat_visualizer.h"
#include "drake/geometry/rgba.h"
#include "drake/geometry/shape_specification.h"
#include "drake/math/rigid_transform.h"
#include "drake/multibody/meshcat/contact_visualizer.h"
#include "drake/multibody/meshcat/meshcat_mouse_spring.h"
#include "drake/multibody/plant/multibody_plant.h"
#include "drake/systems/analysis/simulator.h"
#include "drake/systems/framework/diagram_builder.h"

DEFINE_double(duration, std::numeric_limits<double>::infinity(),
              "How many seconds to simulate; by default, the simulation runs "
              "until the 'Stop simulation' button is pressed in Meshcat.");

/* Populates a MultibodyPlant with model instances, bodies, and geometries
whose names are hostile to Meshcat's "/"-delimited paths (they contain "/",
"\", "::", leading, trailing, and repeated slashes, and so on) and visualizes
them, so that a reviewer can see how those names are rendered.

The console instructions describe the intended behavior, i.e., with "/" and
"\" in names escaped (as "\/" and "\\") in Meshcat paths. Without that
escaping, this scene renders differently (see the instructions).

To test, you must manually run
`bazel run //geometry:meshcat_path_names_manual_test`, open the printed URL,
and follow the instructions on your console. */

namespace drake {
namespace geometry {
namespace {

using Eigen::Vector2d;
using Eigen::Vector3d;
using math::RigidTransformd;
using multibody::AddMultibodyPlantSceneGraph;
using multibody::default_model_instance;
using multibody::ModelInstanceIndex;
using multibody::MultibodyPlant;
using multibody::RigidBody;
using multibody::SpatialInertia;
using multibody::meshcat::ContactVisualizer;
using multibody::meshcat::ContactVisualizerParams;
using multibody::meshcat::MeshcatMouseSpring;

constexpr double kSize = 0.15;

// Adds a free body named `name` to `instance` with a box for its illustration
// and proximity geometry, placed in row `row` at position `col` (both counted
// from zero).
// The body's visual geometry is named `visual_name` (unless it is empty, in
// which case it has no visual geometry).
const RigidBody<double>& AddBlock(MultibodyPlant<double>* plant,
                                  ModelInstanceIndex instance,
                                  const std::string& name, int row, int col,
                                  const Rgba& color,
                                  const std::string& visual_name = "box") {
  const RigidBody<double>& body = plant->AddRigidBody(
      name, instance, SpatialInertia<double>::SolidCubeWithMass(0.1, kSize));
  const Box box(kSize, kSize, kSize);
  if (!visual_name.empty()) {
    plant->RegisterVisualGeometry(body, RigidTransformd{}, box, visual_name,
                                  color.rgba());
  }
  plant->RegisterCollisionGeometry(body, RigidTransformd{}, box, "box",
                                   multibody::CoulombFriction<double>(1, 1));
  const Vector2d xy(0.5 * col - 1.25, 1.0 - 0.5 * row);
  plant->SetDefaultFloatingBaseBodyPose(
      body, RigidTransformd(Vector3d(xy.x(), xy.y(), kSize / 2 + 0.01)));
  return body;
}

int do_main() {
  auto meshcat = std::make_shared<Meshcat>();

  systems::DiagramBuilder<double> builder;
  auto [plant, scene_graph] = AddMultibodyPlantSceneGraph(&builder, 1e-3);

  const ModelInstanceIndex kDefault = default_model_instance();
  const Rgba kGray(0.5, 0.5, 0.5);
  const Rgba kRed(0.9, 0.2, 0.2);
  const Rgba kOrange(0.95, 0.6, 0.1);
  const Rgba kYellow(0.9, 0.9, 0.2);
  const Rgba kGreen(0.2, 0.8, 0.2);
  const Rgba kCyan(0.2, 0.8, 0.9);
  const Rgba kBlue(0.2, 0.3, 0.9);
  const Rgba kPurple(0.6, 0.2, 0.8);

  // The ground; even it has a slash in its name.
  {
    const RigidBody<double>& ground = plant.AddRigidBody(
        "ground/plane", kDefault,
        SpatialInertia<double>::SolidBoxWithMass(1, 3, 3, 0.1));
    const Box box(3, 3, 0.1);
    const RigidTransformd X_BG(Vector3d(0, 0, -0.05));
    plant.RegisterVisualGeometry(ground, X_BG, box, "ground/box", kGray.rgba());
    plant.RegisterCollisionGeometry(ground, X_BG, box, "ground/box",
                                    multibody::CoulombFriction<double>(1, 1));
    plant.WeldFrames(plant.world_frame(), ground.body_frame());
  }

  // Row 0: Slashes in body names.
  AddBlock(&plant, kDefault, "a", 0, 0, kRed);
  AddBlock(&plant, kDefault, "a/b", 0, 1, kOrange);
  AddBlock(&plant, kDefault, "a\\/b", 0, 2, kYellow);
  // A name that merely looks like "a/b": it uses U+2215 DIVISION SLASH.
  AddBlock(&plant, kDefault, "a\u2215b", 0, 3, kPurple);

  // Row 1: Slashes and "::" split between model instance and body names.
  const ModelInstanceIndex instance_m_n = plant.AddModelInstance("m/n");
  const ModelInstanceIndex instance_m = plant.AddModelInstance("m");
  AddBlock(&plant, instance_m_n, "p", 1, 0, kYellow);
  AddBlock(&plant, instance_m, "n/p", 1, 1, kOrange);
  // Nested model instance names (as produced by parsing nested SDFormat
  // models) put "::" in the model instance name.
  const ModelInstanceIndex instance_outer = plant.AddModelInstance("outer");
  const ModelInstanceIndex instance_outer_inner =
      plant.AddModelInstance("outer::inner");
  AddBlock(&plant, instance_outer, "x", 1, 2, kGreen);
  AddBlock(&plant, instance_outer_inner, "k", 1, 3, kCyan);

  // Row 2: Backslashes, and slashes at the start, at the end, repeated, and
  // alone.
  AddBlock(&plant, kDefault, "back\\slash", 2, 0, kCyan);
  AddBlock(&plant, kDefault, "trailing\\", 2, 1, kCyan);
  AddBlock(&plant, kDefault, "/leading", 2, 2, kCyan);
  AddBlock(&plant, kDefault, "trailing/", 2, 3, kCyan);
  AddBlock(&plant, kDefault, "dou//ble", 2, 4, kCyan);
  AddBlock(&plant, kDefault, "/", 2, 5, kCyan);

  // Row 3: Slashes and "::" scopes in geometry names.
  {
    const RigidBody<double>& body =
        AddBlock(&plant, kDefault, "g", 3, 0, kBlue, "");
    const Box half(kSize, kSize, kSize / 2);
    plant.RegisterVisualGeometry(body,
                                 RigidTransformd(Vector3d(0, 0, kSize / 4)),
                                 half, "top/half", kBlue.rgba());
    plant.RegisterVisualGeometry(body,
                                 RigidTransformd(Vector3d(0, 0, -kSize / 4)),
                                 half, "bottom/half", kPurple.rgba());
  }
  {
    // A geometry name with "::" in it is treated as a scoped name.
    const RigidBody<double>& body =
        AddBlock(&plant, kDefault, "h", 3, 1, kBlue);
    plant.RegisterVisualGeometry(body, RigidTransformd(Vector3d(0, 0, kSize)),
                                 Sphere(kSize / 2), "deco::top",
                                 kPurple.rgba());
  }

  plant.Finalize();

  MeshcatVisualizerParams illustration_params;
  illustration_params.prefix = "illustration";
  MeshcatVisualizer<double>::AddToBuilder(&builder, scene_graph, meshcat,
                                          illustration_params);
  MeshcatVisualizerParams proximity_params;
  proximity_params.role = Role::kProximity;
  proximity_params.prefix = "proximity";
  proximity_params.visible_by_default = false;
  proximity_params.default_color = Rgba(1, 1, 1, 0.5);
  MeshcatVisualizer<double>::AddToBuilder(&builder, scene_graph, meshcat,
                                          proximity_params);
  ContactVisualizer<double>::AddToBuilder(&builder, plant, meshcat,
                                          ContactVisualizerParams{});
  MeshcatMouseSpring::AddToBuilder(&builder, &plant, scene_graph, meshcat);

  auto diagram = builder.Build();
  systems::Simulator<double> simulator(*diagram);
  simulator.set_target_realtime_rate(1.0);
  simulator.Initialize();

  meshcat->SetCameraPose(Vector3d(0, -2.5, 2.5), Vector3d(0, 0, 0));

  std::cout << R"""(
NOTE: These instructions describe the intended behavior, i.e., with "/" and "\"
in names escaped (as "\/" and "\\") in Meshcat paths. Without that escaping,
the scene differs: for example, the body "a/b" is drawn nested in the body "a"
(issue #25303), the first two bodies in row 1 fight over the same path, and the
scene tree shows each "/" as a level of nesting.

A collection of blocks rests on a gray ground plane. Every model instance, body,
and geometry is named to stress Meshcat paths. The blocks are laid out in rows,
from the far row 0 to the near row 3. Each row tests one theme; its blocks are
listed from left to right, and rows have different numbers of blocks. Every
visible block should rest flat on the ground.

In the Meshcat controls, expand "Scene > drake > illustration" to see the names.
Each name is displayed as written (the escaping isn't shown). The geometries of
a body in a non-default model instance appear under a repeat of the model
instance name (e.g., "m/n" > "p" > "m/n" > "box"); that is how MultibodyPlant
names geometries.

Each block can be dragged with the mouse (ctrl + left mouse button); dragging a
block should move only that block.

Row 0 -- slashes in body names: a "/" in a name must not nest one body in
another (issue #25303), and names that look escaped, or that contain the
look-alike slash "∕" (U+2215, which the browser uses internally in place of an
escaped "/"), must stay distinct. 4 blocks, all siblings in the scene tree:
  1. "a" (red)
  2. "a/b" (orange; not nested in "a")
  3. "a\/b" (yellow)
  4. "a∕b" (purple; its name contains the look-alike U+2215)

Row 1 -- slashes and "::" split between model instance and body names; without
escaping, blocks 1 and 2 would share the path "m/n/p". 4 blocks:
  1. body "p" in model instance "m/n" (yellow)        -> "m/n" > "p"
  2. body "n/p" in model instance "m" (orange)        -> "m" > "n/p"
  3. body "x" in model instance "outer" (green)       -> "outer" > "x"
  4. body "k" in model instance "outer::inner" (cyan) -> "outer" > "inner" > "k"
     (a nested model instance name, as produced by nested SDFormat models)

Row 2 -- backslashes, and slashes at the start, at the end, repeated, and
alone. 6 cyan blocks:
  1. "back\slash"
  2. "trailing\"
  3. "/leading"
  4. "trailing/"
  5. "dou//ble"
  6. "/"

Row 3 -- slashes and "::" scopes in geometry names. 2 blocks:
  1. body "g": geometries "top/half" (blue) and "bottom/half" (purple) form a
     single cube -> "g" > "top/half" and "g" > "bottom/half"
  2. body "h": the geometry "box" (blue) and the geometry "deco::top" (a purple
     sphere resting on the box) -> "h" > "box" and "h" > "deco" > "top"

Enable "proximity" in the Meshcat controls to see the collision geometry; it
should match the illustration geometry. Contact forces between the blocks and
the ground are drawn under "contact_forces"; their names combine the two
bodies' names (e.g., "ground/plane+a/b").
)""";
  std::cout << "Open " << meshcat->web_url() << " to view the scene.\n";

  const std::string kStop = "Stop simulation";
  meshcat->AddButton(kStop);
  std::cout << "Press the '" << kStop << "' button in Meshcat to exit.\n";
  while (meshcat->GetButtonClicks(kStop) < 1 &&
         simulator.get_context().get_time() < FLAGS_duration) {
    simulator.AdvanceTo(
        std::min(simulator.get_context().get_time() + 0.1, FLAGS_duration));
  }
  meshcat->DeleteButton(kStop);

  return 0;
}

}  // namespace
}  // namespace geometry
}  // namespace drake

int main(int argc, char* argv[]) {
  gflags::ParseCommandLineFlags(&argc, &argv, true);
  return drake::geometry::do_main();
}
