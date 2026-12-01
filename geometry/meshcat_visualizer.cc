#include "drake/geometry/meshcat_visualizer.h"

#include <algorithm>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>

#include <fmt/format.h>

#include "drake/common/extract_double.h"
#include "drake/common/overloaded.h"
#include "drake/geometry/meshcat_graphviz.h"
#include "drake/geometry/meshcat_internal.h"
#include "drake/geometry/proximity/polygon_to_triangle_mesh.h"
#include "drake/geometry/proximity/volume_to_surface_mesh.h"
#include "drake/geometry/utilities.h"
#include "drake/systems/framework/bus_value.h"

namespace drake {
namespace geometry {

template <typename T>
MeshcatVisualizer<T>::MeshcatVisualizer(
    std::shared_ptr<Meshcat> meshcat, MeshcatVisualizerParams params,
    std::map<FrameId, MeshcatVisualizerSurfaceVelocityData> surface_data)
    : systems::LeafSystem<T>(systems::SystemTypeTag<MeshcatVisualizer>{}),
      meshcat_(std::move(meshcat)),
      surface_velocity_data_(std::move(surface_data)),
      params_(std::move(params)),
      alpha_slider_name_(std::string(params_.prefix + " α")) {
  DRAKE_DEMAND(meshcat_ != nullptr);
  if (!(params_.publish_period >= 0.0)) {
    throw std::runtime_error(fmt::format(
        "MeshcatVisualizer requires a non-negative publish period; {} was "
        "given",
        params_.publish_period));
  }
  if (params_.role == Role::kUnassigned) {
    throw std::runtime_error(
        "MeshcatVisualizer cannot be used for geometries with the "
        "Role::kUnassigned value. Please choose kProximity, kPerception, or "
        "kIllustration");
  }

  if (params_.publish_period > 0) {
    this->DeclarePeriodicPublishEvent(params_.publish_period, 0.0,
                                      &MeshcatVisualizer<T>::UpdateMeshcat);
  } else {
    this->DeclarePerStepPublishEvent(&MeshcatVisualizer<T>::UpdateMeshcat);
  }
  this->DeclareForcedPublishEvent(&MeshcatVisualizer<T>::UpdateMeshcat);

  if (params_.delete_on_initialization_event) {
    this->DeclareInitializationPublishEvent(
        &MeshcatVisualizer<T>::OnInitialization);
  }

  query_object_input_port_ =
      this->DeclareAbstractInputPort("query_object", Value<QueryObject<T>>())
          .get_index();

  surface_displacements_input_port_ =
      this->DeclareAbstractInputPort("surface_displacement",
                                     Value<systems::BusValue>())
          .get_index();

  if (params_.enable_alpha_slider) {
    alpha_value_ = params_.initial_alpha_slider_value;
    meshcat_->AddSlider(alpha_slider_name_, 0.02, 1.0, 0.02, alpha_value_);
  }
}

template <typename T>
template <typename U>
MeshcatVisualizer<T>::MeshcatVisualizer(const MeshcatVisualizer<U>& other)
    : MeshcatVisualizer(other.meshcat_, other.params_,
                        other.surface_velocity_data_) {}

template <typename T>
MeshcatVisualizer<T>::~MeshcatVisualizer() = default;

template <typename T>
void MeshcatVisualizer<T>::Delete() const {
  meshcat_->Delete(params_.prefix);
  version_ = std::nullopt;
}

template <typename T>
MeshcatAnimation* MeshcatVisualizer<T>::StartRecording(
    bool set_transforms_while_recording) {
  if (params_.publish_period > 0.0) {
    meshcat_->StartRecording(1.0 / params_.publish_period,
                             set_transforms_while_recording);
  } else {
    // Per-step updates have no period to derive a frame rate from, so use the
    // default period. It only sets the playback resolution: each
    // transform is recorded at the frame of its simulation time.
    meshcat_->StartRecording(1.0 / MeshcatVisualizerParams{}.publish_period,
                             set_transforms_while_recording);
  }
  return &meshcat_->get_mutable_recording();
}

template <typename T>
void MeshcatVisualizer<T>::StopRecording() {
  meshcat_->StopRecording();
}

template <typename T>
void MeshcatVisualizer<T>::PublishRecording() const {
  meshcat_->PublishRecording();
}

template <typename T>
void MeshcatVisualizer<T>::DeleteRecording() {
  meshcat_->DeleteRecording();
}

template <typename T>
MeshcatAnimation* MeshcatVisualizer<T>::get_mutable_recording() {
  return &meshcat_->get_mutable_recording();
}

template <typename T>
MeshcatVisualizer<T>& MeshcatVisualizer<T>::AddToBuilder(
    systems::DiagramBuilder<T>* builder, const SceneGraph<T>& scene_graph,
    std::shared_ptr<Meshcat> meshcat, MeshcatVisualizerParams params,
    std::map<FrameId, MeshcatVisualizerSurfaceVelocityData> surface_data) {
  return AddToBuilder(builder, scene_graph.get_query_output_port(),
                      std::move(meshcat), std::move(params),
                      std::move(surface_data));
}

template <typename T>
MeshcatVisualizer<T>& MeshcatVisualizer<T>::AddToBuilder(
    systems::DiagramBuilder<T>* builder,
    const systems::OutputPort<T>& query_object_port,
    std::shared_ptr<Meshcat> meshcat, MeshcatVisualizerParams params,
    std::map<FrameId, MeshcatVisualizerSurfaceVelocityData> surface_data) {
  const std::string aspirational_name =
      fmt::format("meshcat_visualizer({})", params.prefix);
  auto& visualizer = *builder->template AddSystem<MeshcatVisualizer<T>>(
      std::move(meshcat), std::move(params), std::move(surface_data));
  if (!builder->HasSubsystemNamed(aspirational_name)) {
    visualizer.set_name(aspirational_name);
  }
  builder->Connect(query_object_port, visualizer.query_object_input_port());
  return visualizer;
}

template <typename T>
systems::EventStatus MeshcatVisualizer<T>::UpdateMeshcat(
    const systems::Context<T>& context) const {
  const auto& query_object =
      query_object_input_port().template Eval<QueryObject<T>>(context);
  const GeometryVersion& current_version =
      query_object.inspector().geometry_version();
  if (!version_.has_value()) {
    // When our current version is null, that means we haven't added any
    // geometry to Meshcat yet, which means we also need to establish our
    // default visibility just prior to sending the geometry.
    meshcat_->SetProperty(params_.prefix, "visible",
                          params_.visible_by_default);
  }
  if (!version_.has_value() ||
      !version_->IsSameAs(current_version, params_.role)) {
    SetObjects(query_object);
    SetAlphas(/* initializing = */ true);
    version_ = current_version;
  }
  SetTransforms(context, query_object);
  BroadcastDeformables(query_object);
  SetSurfaceDisplacements(context);
  if (params_.enable_alpha_slider) {
    double new_alpha_value = meshcat_->GetSliderValue(alpha_slider_name_);
    if (new_alpha_value != alpha_value_) {
      alpha_value_ = new_alpha_value;
      SetAlphas(/* initializing = */ false);
    }
  }
  meshcat_->SetSimulationTime(ExtractDoubleOrThrow(context.get_time()));

  return systems::EventStatus::Succeeded();
}

template <typename T>
void MeshcatVisualizer<T>::RegisterDeformable(
    const QueryObject<T>& query_object, GeometryId deformable_id) const {
  // We should only register after clearing all previously registered
  // deformables; so we should never redundantly register a deformable.
  DRAKE_DEMAND(!dynamic_deformable_geometries_.contains(deformable_id));

  const auto& inspector = query_object.inspector();
  const std::vector<internal::RenderMesh>& render_meshes =
      inspector.GetDrivenRenderMeshes(deformable_id, params_.role);
  const int num_render_meshes = ssize(render_meshes);
  dynamic_deformable_geometries_[deformable_id].reserve(num_render_meshes);

  // GeometryState only supports driven meshes (embedded OBJ with multiple
  // material groups) for the perception role, not illustration. For
  // illustration, RegisterDrivenMesh always produces exactly one mesh from
  // the control-mesh surface. See geometry_state.cc RegisterDrivenMesh and
  // the TODO therein. Remove this demand when illustration driven-mesh
  // support is added and update BroadcastDeformables and its tests.
  DRAKE_DEMAND(num_render_meshes == 1);
  for (int i = 0; i < num_render_meshes; ++i) {
    const Rgba& diffuse_color = render_meshes[i].material.has_value()
                                    ? render_meshes[i].material->diffuse
                                    : params_.default_color;

    dynamic_deformable_geometries_[deformable_id].push_back(
        {internal::MakeTriangleSurfaceMesh(render_meshes[i]), diffuse_color});
  }
}

template <typename T>
void MeshcatVisualizer<T>::BroadcastDeformables(
    const QueryObject<T>& query_object) const {
  for (auto& [deformable_id, colored_meshes] : dynamic_deformable_geometries_) {
    const int num_render_meshes = std::size(colored_meshes);
    const std::string& path = geometries_.at(deformable_id);

    // The driven mesh configurations are inherently double-valued (any
    // derivatives carried by T would be empty), so we discard the scalar type
    // when reporting positions to Meshcat.
    const std::vector<VectorX<T>> vertex_positions =
        query_object.GetDrivenMeshConfigurationsInWorld(deformable_id,
                                                        params_.role);
    DRAKE_DEMAND(std::ssize(vertex_positions) == num_render_meshes);

    for (int i = 0; i < num_render_meshes; ++i) {
      colored_meshes[i].mesh.SetAllPositions(
          internal::convert_to_double(vertex_positions[i]));

      const std::string final_sub_path =
          num_render_meshes == 1 ? path : fmt::format("{}/{}", path, i);
      meshcat_->SetObject(final_sub_path, colored_meshes[i].mesh,
                          colored_meshes[i].diffuse);
    }
    meshcat_->SetTransform(path, math::RigidTransformd::Identity());
  }
}

template <typename T>
void MeshcatVisualizer<T>::SetObjects(
    const QueryObject<T>& query_object) const {
  const auto& inspector = query_object.inspector();
  // Frames registered previously that are not set again here should be deleted.
  std::map<FrameId, std::string> frames_to_delete{};
  dynamic_frames_.swap(frames_to_delete);
  dynamic_deformable_geometries_.clear();  // no need to swap

  // Geometries registered previously that are not set again here should be
  // deleted.
  std::map<GeometryId, std::string> geometries_to_delete{};
  geometries_.swap(geometries_to_delete);

  surface_velocity_geometries_.clear();

  // TODO(SeanCurtis-TRI): Mimic the full tree structure in SceneGraph.
  // SceneGraph supports arbitrary hierarchies of frames just like Meshcat.
  // This code is arbitrarily flattening it because the current SceneGraph API
  // is insufficient to support walking the tree.
  for (FrameId frame_id : inspector.GetAllFrameIds()) {
    const std::string frame_name = frame_id == inspector.world_frame_id()
                                       ? std::string{}
                                       : inspector.GetName(frame_id);
    std::string frame_path =
        frame_id == inspector.world_frame_id()
            ? params_.prefix
            : fmt::format("{}/{}", params_.prefix, frame_name);
    // MultibodyPlant declares frames with SceneGraph using "::". We replace
    // those with `/` here to expose the full tree to Meshcat.
    size_t pos = 0;
    while ((pos = frame_path.find("::", pos)) != std::string::npos) {
      frame_path.replace(pos++, 2, "/");
    }

    const MeshcatVisualizerSurfaceVelocityData* surface_velocity_data = nullptr;
    if (const auto it = surface_velocity_data_.find(frame_id);
        it != surface_velocity_data_.end()) {
      surface_velocity_data = &it->second;
    }

    bool frame_has_any_geometry = false;
    for (GeometryId geom_id : inspector.GetGeometries(frame_id, params_.role)) {
      const GeometryProperties& properties =
          *inspector.GetProperties(geom_id, params_.role);
      if (properties.HasProperty("meshcat", "accepting")) {
        if (properties.GetProperty<std::string>("meshcat", "accepting") !=
            params_.prefix) {
          continue;
        }
      } else if (!params_.include_unspecified_accepting) {
        continue;
      }

      // We'll turn scoped names into meshcat paths.
      const std::string geometry_name =
          internal::TransformGeometryName(geom_id, inspector);
      std::string path = fmt::format("{}/{}", frame_path, geometry_name);
      const Rgba rgba = properties.GetPropertyOrDefault("phong", "diffuse",
                                                        params_.default_color);
      const std::string diffuse_map = properties.GetPropertyOrDefault(
          "phong", "diffuse_map", std::string{});

      // The "object" will typically be the geometry's shape. But, for the
      // proximity role, we prefer, first, the hydroelastic surface if
      // available, or, second, the convex hull. Record if we've used one of
      // those proxies.
      bool geometry_already_set = false;
      bool is_a_deformable_geometry = inspector.IsDeformableGeometry(geom_id);

      if constexpr (std::is_same_v<T, double>) {
        if (params_.show_hydroelastic) {
          auto maybe_mesh = inspector.maybe_get_hydroelastic_mesh(geom_id);
          std::visit<void>(
              overloaded{[](std::monostate) {},
                         [&](const TriangleSurfaceMesh<double>* mesh) {
                           DRAKE_DEMAND(mesh != nullptr);
                           meshcat_->SetObject(path, *mesh, rgba);
                           geometry_already_set = true;
                         },
                         [&](const VolumeMesh<double>* mesh) {
                           DRAKE_DEMAND(!is_a_deformable_geometry);
                           DRAKE_DEMAND(mesh != nullptr);
                           meshcat_->SetObject(
                               path, ConvertVolumeToSurfaceMesh(*mesh), rgba);
                           geometry_already_set = true;
                         }},
              maybe_mesh);
        }
      }

      // For non-deformables, proximity role favors convex hulls if available.
      if (const PolygonSurfaceMesh<double>* hull = nullptr;
          (!geometry_already_set) && (params_.role == Role::kProximity) &&
          (!is_a_deformable_geometry) &&  // Use convex hull for non-deformables
          (hull = inspector.GetConvexHull(geom_id))) {
        // Convert polygonal surface mesh to triangle surface mesh.
        const TriangleSurfaceMesh<double> tri_hull =
            internal::MakeTriangleFromPolygonMesh(*hull);
        meshcat_->SetObject(path, tri_hull, rgba);
        geometry_already_set = true;
      }

      if (!geometry_already_set) {
        // Test if this geometry is a deformable geometry that we want to
        // visualize. For now, we only accept deformable geometry imported from
        // a .vtk extension.
        if (is_a_deformable_geometry) {
          path = fmt::format("{}/{}/{}", frame_path, "deformable_geometries",
                             geometry_name);

          RegisterDeformable(query_object, geom_id);
        } else {
          // Fall back to the geometry's shape.
          meshcat_->SetObject(path, inspector.GetShape(geom_id), rgba,
                              diffuse_map);
        }
      }

      if (!is_a_deformable_geometry) {
        meshcat_->SetTransform(path, inspector.GetPoseInFrame(geom_id));
      }

      geometries_[geom_id] = path;
      geometries_to_delete.erase(geom_id);  // Don't delete this one.
      frame_has_any_geometry = true;

      if (surface_velocity_data != nullptr) {
        const Eigen::Vector3d& axis_B = surface_velocity_data->axis_B;
        // GetPoseInFrame() returns X_FG, but X_BF = I, so we're ok.
        const math::RigidTransformd& X_BG = inspector.GetPoseInFrame(geom_id);
        const Eigen::Vector3d axis_G = X_BG.rotation().inverse() * axis_B;
        meshcat_->SetProperty(
            path, "crawl_axis",
            std::vector<double>{axis_G.x(), axis_G.y(), axis_G.z()});
        surface_velocity_geometries_[geom_id] =
            surface_velocity_data->displacement_signal_name;
      }
    }

    if (frame_has_any_geometry && (frame_id != inspector.world_frame_id())) {
      dynamic_frames_[frame_id] = frame_path;
      frames_to_delete.erase(frame_id);  // Don't delete this one.
    }
  }

  // A frame's path can lie under another frame's path (e.g., when a body name
  // contains "/"). Meshcat composes the transforms along a path, so record the
  // nearest such ancestor frame; SetTransforms() poses the frame relative to
  // it.
  dynamic_frame_parents_.clear();
  std::map<std::string, FrameId> frame_ids_by_path;
  for (const auto& [frame_id, path] : dynamic_frames_) {
    frame_ids_by_path.emplace(path, frame_id);
  }
  for (const auto& [frame_id, path] : dynamic_frames_) {
    std::string_view ancestor_path(path);
    size_t pos;
    while ((pos = ancestor_path.rfind('/')) != std::string_view::npos) {
      ancestor_path = ancestor_path.substr(0, pos);
      const auto it = frame_ids_by_path.find(std::string(ancestor_path));
      if (it != frame_ids_by_path.end()) {
        dynamic_frame_parents_[frame_id] = it->second;
        break;
      }
    }
  }

  for (const auto& [geom_id, path] : geometries_to_delete) {
    unused(geom_id);
    meshcat_->Delete(path);
  }
  for (const auto& [frame_id, path] : frames_to_delete) {
    unused(frame_id);
    meshcat_->Delete(path);
  }
}

template <typename T>
void MeshcatVisualizer<T>::SetTransforms(
    const systems::Context<T>& context,
    const QueryObject<T>& query_object) const {
  for (const auto& [frame_id, path] : dynamic_frames_) {
    const math::RigidTransformd X_WF =
        internal::convert_to_double(query_object.GetPoseInWorld(frame_id));
    const auto parent = dynamic_frame_parents_.find(frame_id);
    if (parent == dynamic_frame_parents_.end()) {
      meshcat_->SetTransform(path, X_WF,
                             ExtractDoubleOrThrow(context.get_time()));
    } else {
      // Meshcat will compose this with the parent path's transform X_WP.
      const math::RigidTransformd X_WP = internal::convert_to_double(
          query_object.GetPoseInWorld(parent->second));
      meshcat_->SetTransform(path, X_WP.InvertAndCompose(X_WF),
                             ExtractDoubleOrThrow(context.get_time()));
    }
  }
}

template <typename T>
void MeshcatVisualizer<T>::SetAlphas(bool initializing) const {
  if (initializing) {
    for (const auto& [_, geo_path] : geometries_) {
      meshcat_->SetProperty(geo_path, "modulated_opacity", alpha_value_);
    }
  } else {
    // The geometries visualized by this visualizer (stored in geometries_) all
    // have a common prefix and for a well-configured visualizer, it is a
    // *unique* prefix. So, we can rely on meshcat's behavior to update all
    // materials in a tree with a single invocation on the root path. This
    // requires that all object instantiations are complete in the visualizer
    // instance.
    meshcat_->SetProperty(params_.prefix, "modulated_opacity", alpha_value_);
  }
}

template <typename T>
void MeshcatVisualizer<T>::SetSurfaceDisplacements(
    const systems::Context<T>& context) const {
  if (surface_velocity_geometries_.empty()) return;
  const double time = ExtractDoubleOrThrow(context.get_time());

  // Push the cumulative crawl_displacement.
  const auto& disp_port =
      this->get_input_port(surface_displacements_input_port_);
  if (!disp_port.HasValue(context)) return;
  const auto& disp_bus = disp_port.template Eval<systems::BusValue>(context);
  for (const auto& [geom_id, displacement_signal_name] :
       surface_velocity_geometries_) {
    const AbstractValue* v = disp_bus.Find(displacement_signal_name);
    // By design, if a surface displacement signal is missing, we expect to see
    // no motion. Therefore, we don't change its "crawl_displacement" property.
    if (v == nullptr) continue;
    meshcat_->SetProperty(geometries_.at(geom_id), "crawl_displacement",
                          v->get_value<double>(), time);
  }
}

template <typename T>
systems::EventStatus MeshcatVisualizer<T>::OnInitialization(
    const systems::Context<T>&) const {
  Delete();
  return systems::EventStatus::Succeeded();
}

template <typename T>
typename systems::LeafSystem<T>::GraphvizFragment
MeshcatVisualizer<T>::DoGetGraphvizFragment(
    const typename systems::LeafSystem<T>::GraphvizFragmentParams& params)
    const {
  internal::MeshcatGraphviz meshcat_graphviz(params_.prefix,
                                             /* subscribe = */ false);
  return meshcat_graphviz.DecorateResult(
      systems::LeafSystem<T>::DoGetGraphvizFragment(
          meshcat_graphviz.DecorateParams(params)));
}

}  // namespace geometry
}  // namespace drake

DRAKE_DEFINE_CLASS_TEMPLATE_INSTANTIATIONS_ON_DEFAULT_NONSYMBOLIC_SCALARS(
    class ::drake::geometry::MeshcatVisualizer);
