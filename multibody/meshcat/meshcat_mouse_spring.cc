#include "drake/multibody/meshcat/meshcat_mouse_spring.h"

#include <algorithm>
#include <cmath>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "drake/common/drake_assert.h"
#include "drake/common/text_logging.h"
#include "drake/geometry/meshcat_path_internal.h"
#include "drake/geometry/scene_graph_inspector.h"
#include "drake/multibody/math/spatial_algebra.h"
#include "drake/multibody/plant/externally_applied_spatial_force.h"

namespace drake {
namespace multibody {
namespace meshcat {

using Eigen::Vector3d;
using geometry::FrameId;
using geometry::Meshcat;
using geometry::SceneGraph;
using geometry::SceneGraphInspector;
using math::RigidTransform;
using systems::Context;
using systems::DiagramBuilder;

MeshcatMouseSpring::MeshcatMouseSpring(std::shared_ptr<Meshcat> meshcat,
                                       const MultibodyPlant<double>* plant,
                                       const SceneGraph<double>& scene_graph,
                                       double stiffness,
                                       double max_displacement)
    : systems::LeafSystem<double>(),
      meshcat_(std::move(meshcat)),
      plant_(DRAKE_DEREF(plant)),
      stiffness_(stiffness),
      max_displacement_(max_displacement) {
  DRAKE_THROW_UNLESS(meshcat_ != nullptr);
  // N.B. Unlike geometry::meshcat::MeshcatVisualizer, we don't need to track
  // geometry changes because bodies cannot be changed after plant finalization.
  DRAKE_THROW_UNLESS(plant_.is_finalized());
  DRAKE_THROW_UNLESS(plant_.geometry_source_is_registered());
  DRAKE_THROW_UNLESS(stiffness_ >= 0.0);
  DRAKE_THROW_UNLESS(std::isfinite(max_displacement_));
  DRAKE_THROW_UNLESS(max_displacement_ > 0.0);

  BuildPathToBodyMap(scene_graph);

  body_poses_input_port_ =
      this->DeclareAbstractInputPort(
              "body_poses", Value<std::vector<RigidTransform<double>>>())
          .get_index();
  body_spatial_velocities_input_port_ =
      this->DeclareAbstractInputPort(
              "body_spatial_velocities",
              Value<std::vector<SpatialVelocity<double>>>())
          .get_index();
  applied_spatial_force_output_port_ =
      this->DeclareAbstractOutputPort(
              "applied_spatial_force",
              std::vector<ExternallyAppliedSpatialForce<double>>{},
              &MeshcatMouseSpring::CalcAppliedSpatialForce)
          .get_index();
}

MeshcatMouseSpring::~MeshcatMouseSpring() = default;

void MeshcatMouseSpring::BuildPathToBodyMap(
    const SceneGraph<double>& scene_graph) {
  const SceneGraphInspector<double>& inspector = scene_graph.model_inspector();
  // Paths shared by more than one body. Such a path can't identify a single
  // body, so it is excluded from path_to_body_.
  std::set<std::vector<std::string>> ambiguous;
  for (const FrameId frame_id : inspector.GetAllFrameIds()) {
    if (frame_id == inspector.world_frame_id()) continue;
    const RigidBody<double>* body = plant_.GetBodyFromFrameId(frame_id);
    if (body == nullptr) continue;  // Not a body frame of this plant.
    // We assume the paths will come from MeshcatVisualizer, so use the same
    // logic to build path names here.
    const geometry::internal::DrakeMeshcatPath path =
        geometry::internal::DrakeMeshcatPath::FromScopedName(
            inspector.GetName(frame_id));
    const std::vector<std::string>& key = path.segments();
    if (ambiguous.contains(key)) {
      log()->warn(
          "MeshcatMouseSpring: the body '{}' has the same Meshcat path '{}' as "
          "other bodies, so it can't be dragged.",
          inspector.GetName(frame_id), path.ToString());
      continue;
    }
    const auto [iter, inserted] = path_to_body_.emplace(key, body->index());
    if (!inserted) {
      // Distinct body names can produce the same path (e.g., "a/b" and "a⌿b",
      // because "/" is replaced by "⌿"). Dragging either body would be
      // ambiguous, so neither can be dragged.
      log()->warn(
          "MeshcatMouseSpring: the bodies '{}' and '{}' have the same Meshcat "
          "path '{}', so neither can be dragged. (A \"/\" in a name is "
          "replaced by \"{}\" in its Meshcat path.)",
          inspector.GetName(plant_.GetBodyFrameIdOrThrow(iter->second)),
          inspector.GetName(frame_id), path.ToString(),
          geometry::internal::DrakeMeshcatPath::kSlashReplacement);
      path_to_body_.erase(iter);
      ambiguous.insert(key);
    }
  }
}

std::vector<ExternallyAppliedSpatialForce<double>>
MeshcatMouseSpring::CalcAppliedSpatialForceFromDrag(
    const std::optional<Meshcat::VirtualSpringKinematics>& drag,
    const std::vector<RigidTransform<double>>& X_WB_all,
    const std::vector<SpatialVelocity<double>>& V_WB_all) const {
  if (!drag.has_value()) {
    return {};
  }

  const std::optional<BodyIndex> maybe_body_index =
      internal::FindBodyForPath(path_to_body_, drag->path);
  if (!maybe_body_index.has_value()) {
    // The dragged object doesn't belong to a movable body of this plant.
    return {};
  }
  const BodyIndex body_index = *maybe_body_index;

  const RigidTransform<double>& X_WB = X_WB_all[body_index];
  const SpatialVelocity<double>& V_WB = V_WB_all[body_index];

  // The attachment point Bq (a point fixed to body B) and the cursor target T,
  // in world.
  const Vector3d& p_WBq = drag->body_point_in_world;
  const Vector3d& p_WT = drag->target_point_in_world;

  // The attachment point expressed in the body frame, where the force is
  // applied.
  const Vector3d p_BoBq_B = X_WB.inverse() * p_WBq;

  // The world velocity of the attachment point, for damping.
  const Vector3d p_BoBq_W = p_WBq - X_WB.translation();
  const Vector3d v_WBq = V_WB.Shift(p_BoBq_W).translational();

  // The spring's displacement, clamped to shield from possible UI insanity.
  Vector3d d_W = p_WT - p_WBq;
  const double d_norm = d_W.norm();
  if (d_norm > max_displacement_) {
    d_W *= max_displacement_ / d_norm;
  }

  // Spring + damper acceleration.
  const Vector3d a_W = stiffness_ * d_W - std::sqrt(stiffness_) * v_WBq;

  // Note that we're using default_mass() because getting access to the current
  // parameterized mass is more trouble than it's worth. For links that have
  // been split into a primary and shadows, we use the full user-specified mass
  // of the original link for both the primary and its shadows.
  // That's because we expect the primary and shadows to be welded together,
  // so they move together and will feel like the original link.
  // TODO(vincekurtz): consider using composite mass instead of body mass.
  const double mass = plant_.get_body(body_index).primary_link().default_mass();
  const Vector3d f_W = mass * a_W;

  ExternallyAppliedSpatialForce<double> force;
  force.body_index = body_index;
  force.p_BoBq_B = p_BoBq_B;
  force.F_Bq_W = SpatialForce<double>(Vector3d::Zero(), f_W);
  return {force};
}

void MeshcatMouseSpring::CalcAppliedSpatialForce(
    const Context<double>& context,
    std::vector<ExternallyAppliedSpatialForce<double>>* forces) const {
  *forces = CalcAppliedSpatialForceFromDrag(
      meshcat_->GetVirtualSpringKinematics(),
      get_body_poses_input_port().Eval<std::vector<RigidTransform<double>>>(
          context),
      get_body_spatial_velocities_input_port()
          .Eval<std::vector<SpatialVelocity<double>>>(context));
}

MeshcatMouseSpring& MeshcatMouseSpring::AddToBuilder(
    DiagramBuilder<double>* builder, const MultibodyPlant<double>* plant,
    const SceneGraph<double>& scene_graph, std::shared_ptr<Meshcat> meshcat,
    double stiffness, double max_displacement) {
  DRAKE_THROW_UNLESS(builder != nullptr);
  DRAKE_THROW_UNLESS(plant != nullptr);
  auto& spring = *builder->AddSystem<MeshcatMouseSpring>(
      std::move(meshcat), plant, scene_graph, stiffness, max_displacement);
  spring.set_name("meshcat_mouse_spring");
  builder->Connect(plant->get_body_poses_output_port(),
                   spring.get_body_poses_input_port());
  builder->Connect(plant->get_body_spatial_velocities_output_port(),
                   spring.get_body_spatial_velocities_input_port());
  builder->Connect(spring.get_applied_spatial_force_output_port(),
                   plant->get_applied_spatial_force_input_port());
  return spring;
}

namespace internal {

std::optional<BodyIndex> FindBodyForPath(
    const std::map<std::vector<std::string>, BodyIndex>& path_to_body,
    const std::string& path) {
  // Identify the body associated with `path`.
  //
  //  1) Search for each body's node names as a contiguous run of the node names
  //     in `path`. Matching whole node names means "foo" doesn't match
  //     "some_foo".
  //  2) Because not all bodies are named with "model/body" (i.e., those
  //     bodies in the default model and world model instances), we need to make
  //     sure "body" doesn't match "m1/body", "m2/body", etc. As both "body"
  //     and "m1/body" would match "/drake/foo/m1/body", we prefer the match
  //     with the *most* node names.
  //
  // Note: we don't have to worry about multiple matches (e.g., matching body
  // "m/b" to the path "/drake/foo/m/b/and/m/b") because we are only interested
  // in Meshcat paths that correspond to MultibodyPlant links. Those are
  // generally defined in SceneGraph as a flat list of bodies and, therefore,
  // appear in Meshcat without nesting. Anything nested in that manner came from
  // an alternative, and therefore ignorable, source.
  //
  // This search allows us to identify the body whether the user drags on the
  // illustration or proximity geometry -- as long as the geometry is ultimately
  // a child of an identifiable body.
  //
  // The browser reports `path` verbatim from its scene tree, so its node names
  // already have "/" replaced in the same way as the body names.
  const geometry::internal::DrakeMeshcatPath dragged =
      geometry::internal::DrakeMeshcatPath::FromMeshcatPath(path);
  const std::vector<std::string>& haystack = dragged.segments();
  std::optional<BodyIndex> body_index;
  size_t best_len = 0;
  for (const auto& [needle, index] : path_to_body) {
    // A match with fewer-or-equal node names can't beat the current best.
    if (needle.size() <= best_len) continue;
    if (std::search(haystack.begin(), haystack.end(), needle.begin(),
                    needle.end()) != haystack.end()) {
      best_len = needle.size();
      body_index = index;
    }
  }
  return body_index;
}

}  // namespace internal

}  // namespace meshcat
}  // namespace multibody
}  // namespace drake
