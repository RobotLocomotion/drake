#include "drake/geometry/render_gl/internal_render_engine_gl.h"

#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <optional>
#include <unordered_set>
#include <utility>

#include <fmt/format.h>
#include <tiny_gltf.h>

#include "drake/common/diagnostic_policy.h"
#include "drake/common/drake_assert.h"
#include "drake/common/overloaded.h"
#include "drake/common/pointer_cast.h"
#include "drake/common/scope_exit.h"
#include "drake/common/string_map.h"
#include "drake/common/text_logging.h"
#include "drake/common/unused.h"
#include "drake/common/yaml/yaml_io.h"
#include "drake/geometry/proximity/polygon_to_triangle_mesh.h"
#include "drake/geometry/render/colorize_image.h"

namespace drake {
namespace geometry {
namespace render_gl {
namespace internal {

using Eigen::Matrix3f;
using Eigen::Matrix4d;
using Eigen::Matrix4f;
using Eigen::Vector2d;
using Eigen::Vector3d;
using Eigen::Vector3f;
using geometry::internal::DefineMaterial;
using geometry::internal::LoadRenderMeshesFromObj;
using geometry::internal::MakeDiffuseMaterial;
using geometry::internal::MaybeMakeMeshFallbackMaterial;
using geometry::internal::RenderMaterial;
using geometry::internal::RenderMesh;
using geometry::internal::TextureKey;
using geometry::internal::TextureSource;
using geometry::internal::UvState;
using math::RigidTransformd;
using math::RotationMatrixd;
using render::ColorRenderCamera;
using render::DepthRenderCamera;
using render::LightParameter;
using render::RenderCameraCore;
using render::RenderEngine;
using render::RenderLabel;
using std::make_shared;
using std::make_unique;
using std::map;
using std::set;
using std::shared_ptr;
using std::string;
using std::unique_ptr;
using std::unordered_map;
using std::vector;
using systems::sensors::ImageDepth32F;
using systems::sensors::ImageLabel16I;
using systems::sensors::ImageRgba8U;
using systems::sensors::ImageTraits;
using systems::sensors::PixelType;

namespace {

namespace fs = std::filesystem;

// A shader program that handles lighting computations. All shaders for color
// images should derive from *this* class. Depth and label do not need lighting.
class LightingShader : public ShaderProgram {
 public:
  DRAKE_DEFAULT_COPY_AND_MOVE_AND_ASSIGN(LightingShader);
  LightingShader(const std::vector<LightParameter>& lights, bool cast_shadows)
      : light_count_(ssize(lights)) {
    DRAKE_DEMAND(!lights.empty());
    if (cast_shadows) {
      for (int i = 0; i < light_count_; ++i) {
        const render::LightType type =
            render::light_type_from_string(lights[i].type);
        const bool valid_spot = type == render::LightType::kSpot &&
                                lights[i].cone_angle > 0 &&
                                lights[i].cone_angle < 90;
        if (lights[i].direction.squaredNorm() > 0 &&
            (valid_spot || type == render::LightType::kDirectional)) {
          shadow_light_indices_.push_back(i);
        }
      }
    }
  }

  /* Sets all light uniforms in an already-compiled-and-linked shader program.
   It should be called in two cases:

    1. A final, derived class should invoke it in its constructor body after
       calling LoadFromSources().
    2. A cloned shader program should invoke it.

   @pre An OpenGL context is active.
   @pre `lights` is the same size as the light configuration provided to the
        LightingShader constructor. */
  void SetAllLights(const std::vector<LightParameter>& lights) const {
    DRAKE_DEMAND(ssize(lights) == light_count_);
    Use();
    for (int i = 0; i < ssize(lights); ++i) {
      SetLightParameters(i, lights[i]);
    }
    Unuse();
  }

  // Not all lights cast shadows. For L total lights, and S shadow casting
  // lights, j = shadow_light_indices_[i], i ∈ [0, S) and j ∈ [0, L). I.e., the
  // iᵗʰ shadow casting light is the jᵗʰ light in the render engine.
  const std::vector<int>& shadow_light_indices() const {
    return shadow_light_indices_;
  }

  void SetShadowMaps(GLuint texture,
                     const std::vector<Matrix4f>& T_DlightWs) const {
    if (shadow_light_indices_.empty()) return;
    DRAKE_DEMAND(T_DlightWs.size() == shadow_light_indices_.size());
    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D_ARRAY, texture);
    glUniform1i(shadow_map_loc_, 1);
    glUniformMatrix4fv(shadow_matrices_loc_, ssize(T_DlightWs), GL_FALSE,
                       T_DlightWs[0].data());
  }

 protected:
  // Derived classes have the chance to configure additional uniforms.
  virtual void DoConfigureMoreUniforms() {}

  std::string VertexShaderSource() const {
    const std::string define =
        shadow_light_indices_.empty()
            ? ""
            : fmt::format("#define SHADOW_MAP_COUNT {}\n",
                          shadow_light_indices_.size());
    return fmt::format("#version 330\n{}{}", define, kVertexShader);
  }

  std::string FragmentShaderSource() const {
    std::string defines = fmt::format("#define LIGHT_COUNT {}\n", light_count_);
    if (!shadow_light_indices_.empty()) {
      defines += fmt::format("#define SHADOW_MAP_COUNT {}\n",
                             shadow_light_indices_.size());
    }
    return fmt::format("#version 330\n{}{}", defines, kFragmentShader);
  }

  // This provides GLSL code necessary for performing lighting calculations:
  //   - Transforms the vertex into camera's device *and* world coordinates.
  //   - Transforms the normal into world coordinates to be interpolated
  //     across the triangle (for lighting calculations).
  //   - Transforms the vertex into shadow map device coordinates.
  // Derived classes are responsible for introducing their own inputs, uniforms
  // (etc.) and defining the main() function. That main function should do
  // whatever work is unique to the shader and invoke PrepareLighting() so that
  // the transformed vertex is evaluated.
  static constexpr char kVertexShader[] = R"""(
layout(location = 0) in vec3 p_MV;
layout(location = 1) in vec3 n_M;
uniform mat4 T_DM;  // Transform from model to device coordinates. This is the
                    // product of the so-called projection matrix and model-view
                    // matrix.
uniform mat4 T_WM;  // The pose of the geometry (model) in the world.
uniform mat3 T_WM_normals;  // Rotation * inverse_scale to transform normals.
// TODO(SeanCurtis-TRI): Rather than propagating normal and position vertex in
// the *world* frame, compute them in camera frame. It saves one transform per
// vertex (for which there are a lot) and replaces it with CPU-side
// transformations of the lights into the camera frame. It also reduces the
// number of uniforms; T_WM is no longer necessary.
out vec3 n_W;
out vec3 p_WV; // Vertex position in world space.
#ifdef SHADOW_MAP_COUNT
// Dlight is the device frame of the corresponding shadow-casting light.
uniform mat4 shadow_T_DlightW[SHADOW_MAP_COUNT];
out vec4 light_clip_position[SHADOW_MAP_COUNT];
#endif

void PrepareLighting() {
  // gl_Position is p_DV; the vertex position in device coordinates.
  gl_Position = T_DM * vec4(p_MV, 1);

  n_W = normalize(T_WM_normals * n_M);
  p_WV = (T_WM * vec4(p_MV, 1)).xyz;
#ifdef SHADOW_MAP_COUNT
  for (int i = 0; i < SHADOW_MAP_COUNT; ++i) {
    light_clip_position[i] = shadow_T_DlightW[i] * vec4(p_WV, 1.0);
  }
#endif  // SHADOW_MAP_COUNT
}
)""";

  // This provides GLSL code necessary for performing lighting calculations.
  // There is no main() method. Derived classes are responsible for introducing
  // their own inputs, uniforms (etc.) and defining the main() function. The
  // main function should compute the diffuse value at the fragment and call
  // GetIlluminatedColor() to get the illuminated result.
  static constexpr char kFragmentShader[] = R"""(
uniform mat4 X_WC;  // Transform light position from camera to world.
in vec3 n_W;
in vec3 p_WV;

// TODO(SeanCurtis-TRI): We should packing these uniforms more tightly. vec3s
//   are stored as vec4 anyways, so we might as well reduce the uniform calls
//   and squeeze the size.
//
//   Type is the fourth field of light color.
//   intensity is the fourth field of atten_coeff.
//   cos_half_angle is the fourth field of direction.
struct Light {
    // 1 for Point Light
    // 2 for Spot Light
    // 3 for Directional Light
    int type;
    vec3 color;
    // Only used for Point and Spot lights. position.xyz expresses the position
    // of the light in *some* frame. The fourth value determines the frame:
    // 0 := p_WL, 1 := p_CL.
    vec4 position;
    // Attenuation Coefficients (Constant, Linear, Quadratic),
    // Only used for Point and Spot lights
    vec3 atten_coeff;
    float intensity;
    // Ony used for Spot Lights
    float cos_half_angle;
    // Used for Spot lights and directional lights. dir expresses the
    // direction the light is pointing in *some* frame. position.w determines
    // the frame: 0 := dir_WL, 1 := dir_CL.
    vec3 dir;
    // The texture-array layer containing this light's shadow map, or -1 if
    // this light does not cast shadows.
    int shadow_map_layer;
};

uniform Light lights[LIGHT_COUNT];

#ifdef SHADOW_MAP_COUNT
uniform sampler2DArrayShadow shadow_map;
in vec4 light_clip_position[SHADOW_MAP_COUNT];

// Returns light_clip_position[layer].
//
// Ordinarily, we'd simply expect `light_clip_position[layer]` to work, but some
// versions of Mesa (e.g., 25.2 as shipped in Ubuntu 24.04) crash while linking
// a shader that indexes into an input array of size 1 with an index determined
// at runtime (i.e., `layer`). With a single shadow map, the only valid layer is
// 0, so we index it with a constant instead (avoiding the problem).
//
// @pre 0 <= layer < SHADOW_MAP_COUNT.
vec4 GetLightClipPosition(int layer) {
#if SHADOW_MAP_COUNT == 1
  return light_clip_position[0];
#else
  return light_clip_position[layer];
#endif
}

float GetShadowVisibility(int layer) {
  if (layer < 0) return 1.0;
  vec4 clip_position = GetLightClipPosition(layer);
  vec3 ndc = clip_position.xyz / clip_position.w;
  // Mapping device values to uv coordinates, the call to glClipControl() in
  // InitGlState() flips the v coordinate (compare with the u coordinate).
  vec2 uv = vec2(0.5 + ndc.x * 0.5, 0.5 - ndc.y * 0.5);
  // The shader isn't responsible for applying a bias; that is handled via
  // glPolygonOffset. If bias needs to be tweaked, modify the call to
  // glPolygonOffset() in RenderShadowMaps().
  float reference = ndc.z * 0.5 + 0.5;
  if (uv.x <= 0.0 || uv.x >= 1.0 || uv.y <= 0.0 || uv.y >= 1.0 ||
      reference <= 0.0 || reference >= 1.0) {
    return 1.0;
  }
  return texture(shadow_map, vec4(uv, float(layer), reference));
}
#else
float GetShadowVisibility(int unused_layer) { return 1.0; }
#endif

vec3 GetLightPositionInWorld(Light light) {
  vec3 v_W = light.position.xyz;  // Interpreting v as v_W.
  if (light.position.w == 1) {
    v_W = (X_WC * vec4(light.position.xyz, 1.0)).xyz;  // Interpreting v as v_C.
  }
  return v_W;
}

vec3 GetLightDirectionInWorld(Light light) {
  vec3 v_W = light.dir;  // Interpreting v as v_W.
  if (light.position.w == 1) {
    v_W = mat3(X_WC) * light.dir;  // Interpreting v as v_C.
  }
  return v_W;
}

float GetPointExposure(Light light, vec3 dir_FL_W, vec3 nhat_W) {
  return max(dot(nhat_W, dir_FL_W), 0.0);
}

float GetSpotExposure(Light light, vec3 dir_FL_W, vec3 nhat_W) {
  // TODO: Add a penumbra to the light.
  vec3 dir_L_W = GetLightDirectionInWorld(light);
  // If the angle θ between the light vector and the direction from fragment
  // to light is greater than the light's half cone angle θₗ it is not
  // illuminated. Alternatively, no light if cos(θ) < cos(θₗ).
  float cos_theta = max(dot(dir_FL_W, -dir_L_W), 0.0);
  if (cos_theta < light.cos_half_angle) {
      return 0.0;
  }
  return GetPointExposure(light, dir_FL_W, nhat_W);
}

float GetDirectionalExposure(Light light, vec3 nhat_W) {
  vec3 dir_L_W = GetLightDirectionInWorld(light);
  return max(dot(nhat_W, normalize(-dir_L_W)), 0.0);
}

vec3 GetLightIllumination(Light light, vec3 nhat_W) {
  // Position vector from fragment to light.
  vec3 p_WL = GetLightPositionInWorld(light);
  // p_WV is interpolated to be p_WF (position of the fragment).
  vec3 p_FL_W = p_WL - p_WV;
  float dist_FL = length(p_FL_W);
  vec3 dir_FL_W = vec3(0, 0, 0);
  if (dist_FL > 0) {
    dir_FL_W = p_FL_W / dist_FL;
  }

  // "Exposure" is the fraction of the light's full luminance that shines on
  // the given fragment. A *good* value would lie in [0, 1]. As long as
  // light.type is one of {1, 2, 3}, we'll compute a valid exposure value. On
  // the off chance that an unexpected light.type is provided, we'll return
  // an absurdly large exposure value to make it obvious that something is wrong
  // (extreme over exposure); a zero value would merely cause the erroneous
  // light to have no effect.
  float exposure = 10;
  if (light.type == 1) {
    exposure = GetPointExposure(light, dir_FL_W, nhat_W);
  } else if (light.type == 2) {
    exposure = GetSpotExposure(light, dir_FL_W, nhat_W);
  } else {  // light.type == 3
    exposure = GetDirectionalExposure(light, nhat_W);
  }
  if (exposure <= 0.0) return vec3(0.0, 0.0, 0.0);

  // Attenuation.
  float inv_attenuation = light.atten_coeff[0] +
                          (light.atten_coeff[1] +
                           light.atten_coeff[2] * dist_FL) * dist_FL;

  return GetShadowVisibility(light.shadow_map_layer) * light.color * exposure *
         light.intensity / inv_attenuation;
}

vec4 GetIlluminatedColor(vec4 diffuse) {
  // NOTE: Depending on triangle size and variance of normal direction over
  // that triangle, n_W may not be unit length; to play it safe, we blindly
  // normalize it. Consider *not* normalizing it if it improves performance
  // without degrading visual quality.
  vec3 nhat_W = normalize(n_W);

  vec3 illum = vec3(0.0, 0.0, 0.0);
  for (int i = 0; i < LIGHT_COUNT; ++i) {
    illum += GetLightIllumination(lights[i], nhat_W);
  }
  return vec4(illum * diffuse.rgb, diffuse.a);
}

)""";

 private:
  GLint GetLightFieldLocation(int index, std::string field_name) const {
    DRAKE_ASSERT(index >= 0 && index < light_count_);
    return GetUniformLocation(fmt::format("lights[{}].{}", index, field_name));
  }

  void DoConfigureUniforms() final {
    T_WM_normals_loc_ = GetUniformLocation("T_WM_normals");
    T_WM_loc_ = GetUniformLocation("T_WM");
    X_WC_loc_ = GetUniformLocation("X_WC");
    if (!shadow_light_indices_.empty()) {
      shadow_map_loc_ = GetUniformLocation("shadow_map");
      shadow_matrices_loc_ = GetUniformLocation("shadow_T_DlightW[0]");
    }
    DoConfigureMoreUniforms();
  }

  void DoSetModelViewMatrix(const Matrix4f& X_CW, const Matrix4f& T_WM,
                            const Matrix3f& N_WM) const override {
    glUniformMatrix3fv(T_WM_normals_loc_, 1, GL_FALSE, N_WM.data());
    glUniformMatrix4fv(T_WM_loc_, 1, GL_FALSE, T_WM.data());

    Matrix4f X_WC = Eigen::Matrix4f::Identity();
    X_WC.block<3, 3>(0, 0) = X_CW.block<3, 3>(0, 0).transpose();
    X_WC.block<3, 1>(0, 3) = X_WC.block<3, 3>(0, 0) * (-X_CW.block<3, 1>(0, 3));
    glUniformMatrix4fv(X_WC_loc_, 1, GL_FALSE, X_WC.data());
  }

  void SetLightParameters(int index, const LightParameter& light) const {
    glUniform1i(GetLightFieldLocation(index, "type"),
                static_cast<int>(render::light_type_from_string(light.type)));
    if (!shadow_light_indices_.empty()) {
      const auto iter = std::find(shadow_light_indices_.begin(),
                                  shadow_light_indices_.end(), index);
      const int shadow_map_layer =
          iter == shadow_light_indices_.end()
              ? -1
              : static_cast<int>(iter - shadow_light_indices_.begin());
      glUniform1i(GetLightFieldLocation(index, "shadow_map_layer"),
                  shadow_map_layer);
    }
    Vector3f color = light.color.rgba().head<3>().cast<float>();
    glUniform3fv(GetLightFieldLocation(index, "color"), 1, color.data());
    Eigen::Vector4f position;
    position.head<3>() = light.position.cast<float>();
    const render::LightFrame frame =
        render::light_frame_from_string(light.frame);
    position(3) = frame == render::LightFrame::kWorld ? 0.0f : 1.0f;
    glUniform4fv(GetLightFieldLocation(index, "position"), 1, position.data());
    Vector3f atten_coeff = light.attenuation_values.cast<float>();
    glUniform3fv(GetLightFieldLocation(index, "atten_coeff"), 1,
                 atten_coeff.data());
    glUniform1f(GetLightFieldLocation(index, "intensity"),
                static_cast<float>(light.intensity));

    if (light.type == "spot") {
      // Note: Using the cosine here to speed up the shader so it doesn't have
      // to use cos or acos internally.
      glUniform1f(GetLightFieldLocation(index, "cos_half_angle"),
                  static_cast<float>(cos(light.cone_angle * (M_PI / 180.0))));
    }

    if (light.type != "point") {
      Vector3f direction = light.direction.cast<float>();
      glUniform3fv(GetLightFieldLocation(index, "dir"), 1, direction.data());
    }
  }

  // The location of the "T_WM_normals" uniform in the shader. This transforms
  // the *normals* to the world frame.
  GLint T_WM_normals_loc_{};

  // The location of the "T_WM" uniform in the shader.
  GLint T_WM_loc_{};

  // The transform between world and camera frame (used for transforming light
  // positions defined in the camera frame).
  GLint X_WC_loc_{};

  int light_count_{};
  std::vector<int> shadow_light_indices_;
  GLint shadow_map_loc_{};
  GLint shadow_matrices_loc_{};
};

/* The built-in shader for Rgba diffuse colored objects. This shader supports
 all geometries; it uses the material's diffuse color and ignores any diffuse
 map. */
class DefaultRgbaColorShader final : public LightingShader {
 public:
  DRAKE_DEFAULT_COPY_AND_MOVE_AND_ASSIGN(DefaultRgbaColorShader);

  DefaultRgbaColorShader(const std::vector<LightParameter>& lights,
                         bool cast_shadows)
      : LightingShader(lights, cast_shadows) {
    LoadFromSources(
        fmt::format("{}{}", VertexShaderSource(), kVertexShader),
        fmt::format("{}{}", FragmentShaderSource(), kFragmentShader));
    SetAllLights(lights);
  }

  void SetInstanceParameters(const ShaderProgramData& data) const final {
    glUniform4fv(diffuse_color_loc_, 1,
                 data.value().get_value<Vector4<float>>().data());
  }

 private:
  void DoConfigureMoreUniforms() final {
    diffuse_color_loc_ = GetUniformLocation("diffuse_color");
  }

  std::unique_ptr<ShaderProgram> DoClone() const final {
    return make_unique<DefaultRgbaColorShader>(*this);
  }

  std::optional<ShaderProgramData> DoCreateProgramData(
      const PerceptionProperties&, const RenderMaterial& material) const final {
    const Vector4<float> v4 = material.diffuse.rgba().template cast<float>();
    return ShaderProgramData{shader_id(), AbstractValue::Make(v4)};
  }

  // The location of the "diffuse_color" uniform in the shader.
  GLint diffuse_color_loc_{};

  // For diffuse color, we only need to transform the vertex data and use the
  // diffuse color in the fragment shader. So, we'll simply invoke the lighting
  // function.
  static constexpr char kVertexShader[] = R"""(
void main() {
  PrepareLighting();
})""";

  // Simply illuminate the diffuse color at the fragment and output it.
  static constexpr char kFragmentShader[] = R"""(
uniform vec4 diffuse_color;
out vec4 color;

void main() {
  if (diffuse_color.a == 0.0) {
    discard;
  }
  color = GetIlluminatedColor(diffuse_color);
})""";
};

/* The built-in shader for texture diffuse colored objects. This shader supports
 all geometries whose material has a diffuse map (an on-disk path or a key into
 the texture library) that the texture library can provide. */
class DefaultTextureColorShader final : public LightingShader {
 public:
  DRAKE_DEFAULT_COPY_AND_MOVE_AND_ASSIGN(DefaultTextureColorShader);

  /* Constructs the texture shader with the given library. The library will be
   used to access OpenGl textures.

   When the RenderEngineGl is cloned, instances of this shader program are
   likewise cloned, each with a shared ptr to the *same* texture library. This
   is alright, because the owning RenderEngineGl instances share that library
   as well -- so the shader program instances are consistent with the render
   engine instances. */
  DefaultTextureColorShader(shared_ptr<TextureLibrary> library,
                            const std::vector<LightParameter>& lights,
                            bool cast_shadows)
      : LightingShader(lights, cast_shadows), library_(std::move(library)) {
    DRAKE_DEMAND(library_ != nullptr);
    LoadFromSources(
        fmt::format("{}{}", VertexShaderSource(), kVertexShader),
        fmt::format("{}{}", FragmentShaderSource(), kFragmentShader));
    SetAllLights(lights);
  }

  void SetInstanceParameters(const ShaderProgramData& data) const final {
    glActiveTexture(GL_TEXTURE0);
    glUniform1i(diffuse_map_loc_, 0);  // This texture is GL_TEXTURE0.
    const auto& my_data = data.value().get_value<InstanceData>();
    glBindTexture(GL_TEXTURE_2D, my_data.texture_id);
    glUniform4fv(diffuse_color_loc_, 1, my_data.diffuse_color.data());
    glUniform2fv(diffuse_scale_loc_, 1, my_data.texture_scale.data());
    glUniform1i(texture_flip_loc_, my_data.flip_y);
  }

 private:
  void DoConfigureMoreUniforms() final {
    diffuse_map_loc_ = GetUniformLocation("diffuse_map");
    diffuse_color_loc_ = GetUniformLocation("diffuse_color");
    diffuse_scale_loc_ = GetUniformLocation("diffuse_map_scale");
    texture_flip_loc_ = GetUniformLocation("texture_flip_y");
  }

  std::unique_ptr<ShaderProgram> DoClone() const final {
    return make_unique<DefaultTextureColorShader>(*this);
  }

  struct InstanceData {
    GLuint texture_id{};
    Vector4<float> diffuse_color;
    Vector2<float> texture_scale;
    bool flip_y{};
  };

  std::optional<ShaderProgramData> DoCreateProgramData(
      const PerceptionProperties& properties,
      const RenderMaterial& material) const final {
    const std::optional<string> file_name = std::visit<std::optional<string>>(
        overloaded{[](const auto&) -> std::optional<string> {
                     // No map, or an in-memory file the library can't access.
                     return std::nullopt;
                   },
                   [](const fs::path& path) -> std::optional<string> {
                     return path.string();
                   },
                   [](const TextureKey& key) -> std::optional<string> {
                     return key.value;
                   }},
        material.diffuse_map);
    if (!file_name.has_value() || file_name->empty()) return std::nullopt;

    std::optional<GLuint> texture_id = library_->GetTextureId(*file_name);
    if (!texture_id.has_value()) return std::nullopt;

    // In constructing the material with a texture map, the UVs have already
    // been validated.

    // The diffuse_scale isn't part of RenderMaterial; it remains a property.
    const auto& scale = properties.GetPropertyOrDefault(
        "phong", "diffuse_scale", Vector2d(1, 1));
    return ShaderProgramData{
        shader_id(), AbstractValue::Make(InstanceData{
                         *texture_id, material.diffuse.rgba().cast<float>(),
                         scale.cast<float>(), material.flip_y})};
  }

  std::shared_ptr<TextureLibrary> library_{};

  // The location of the "diffuse_map" uniform in the shader.
  GLint diffuse_map_loc_{};

  // The location of the "diffuse_color" uniform in the shader.
  GLint diffuse_color_loc_{};

  // The location of the "diffuse_scale" uniform in the shader.
  GLint diffuse_scale_loc_{};

  // The location of the "texture_flip_y" uniform in the shader.
  GLint texture_flip_loc_{};

  // For diffuse *map*, we need to propagate texture coordinates along with
  // transforming the vertex data. So, invoke the lighting function and output
  // texture coordinates.
  static constexpr char kVertexShader[] = R"""(
layout(location = 2) in vec2 tex_coord_in;
out vec2 tex_coord;
void main() {
  PrepareLighting();
  // TODO(SeanCurtis-TRI): Support transforms for texture coordinates.
  tex_coord = tex_coord_in;
})""";

  // We define the diffuse color by modulating the diffuse_map with the material
  // color and then illuminate it.
  static constexpr char kFragmentShader[] = R"""(
uniform sampler2D diffuse_map;
uniform vec4 diffuse_color;
uniform vec2 diffuse_map_scale;
uniform bool texture_flip_y;
in vec2 tex_coord;
out vec4 color;

void main() {
  // Note: We're clipping the texture coordinates *here* using fract() rather
  //  than setting the texture to GL_REPEAT. Setting it GL_REPEAT can lead to
  //  unsightly visual artifacts when a texture is supposed to exactly align
  //  with a triangle edge, but there are floating point errors in interpolation
  //  which cause the texture to be sampled on the other side.
  vec2 uv = fract(tex_coord * diffuse_map_scale);
  if (texture_flip_y) {
    uv.y = 1.0 - uv.y;
  }
  vec4 rgba = diffuse_color * texture(diffuse_map, uv);
  if (rgba.a == 0.0) {
    discard;
  }
  color = GetIlluminatedColor(rgba);
})""";
};

/* A position-only shader for populating shadow-map depth attachments. */
class ShadowDepthShader final : public ShaderProgram {
 public:
  DRAKE_DEFAULT_COPY_AND_MOVE_AND_ASSIGN(ShadowDepthShader);

  ShadowDepthShader() { LoadFromSources(kVertexShader, kFragmentShader); }

 private:
  void DoConfigureUniforms() final {}

  std::unique_ptr<ShaderProgram> DoClone() const final {
    return make_unique<ShadowDepthShader>(*this);
  }

  static constexpr char kVertexShader[] = R"""(
#version 330
layout(location = 0) in vec3 p_MV;
uniform mat4 T_DM;
void main() {
  gl_Position = T_DM * vec4(p_MV, 1.0);
})""";

  static constexpr char kFragmentShader[] = R"""(
#version 330
void main() {}
)""";
};

/* The built-in shader for objects in depth images. By default, the shader
 supports all geometries.  */
class DefaultDepthShader final : public ShaderProgram {
 public:
  DRAKE_DEFAULT_COPY_AND_MOVE_AND_ASSIGN(DefaultDepthShader);

  DefaultDepthShader() : ShaderProgram() {
    LoadFromSources(kVertexShader, kFragmentShader);
  }

  void SetDepthCameraParameters(const DepthRenderCamera& camera) const final {
    glUniform1f(depth_z_near_loc_, camera.depth_range().min_depth());
    glUniform1f(depth_z_far_loc_, camera.depth_range().max_depth());
  }

 private:
  void DoConfigureUniforms() final {
    depth_z_near_loc_ = GetUniformLocation("depth_z_near");
    depth_z_far_loc_ = GetUniformLocation("depth_z_far");
  }

  std::unique_ptr<ShaderProgram> DoClone() const final {
    return make_unique<DefaultDepthShader>(*this);
  }

  std::optional<ShaderProgramData> DoCreateProgramData(
      const PerceptionProperties&, const RenderMaterial&) const final {
    // The depth shader supports all geometries, but requires no data.
    return ShaderProgramData{shader_id(), nullptr};
  }

  // Uniform locations.
  GLint depth_z_near_loc_{};
  GLint depth_z_far_loc_{};

  // The vertex shader computes two pieces of information per vertex: its
  // transformed position and its depth. Both get linearly interpolated across
  // the rasterized triangle's fragments.
  static constexpr char kVertexShader[] = R"""(
#version 330

layout(location = 0) in vec3 p_MV;
out float depth;
uniform mat4 T_DM;

void main() {
  vec4 p_DV = T_DM * vec4(p_MV, 1);
  // For Drake's perspective projection, w_D equals physical camera depth.
  depth = p_DV.w;
  gl_Position = p_DV;
})""";

  // The fragment shader "clamps" the depth of the fragment to the specified
  // sensor range. Values closer than depth_z_near are set to zero, values
  // farther than depth_z_far are pushed to infinity. This "clamped" depth
  // value gets written to the frame buffer.
  static constexpr char kFragmentShader[] = R"""(
#version 330

in float depth;
// Depth is encoded such that values closer than depth_z_near or farther than
// depth_z_far get saturated to zero and infinity, respectively.
layout(location = 0) out float encoded_depth;
uniform float depth_z_near;
uniform float depth_z_far;

void main() {
  // We need a value for infinity; 1 / 0 is only guaranteed to work for
  // OpenGL >= 4.1. We apply the bit encoding of IEEE 32-bit infinity
  // directly.
  // https://stackoverflow.com/questions/10435253/glsl-infinity-constant
  // Note: endianness is not a concern.  OpenGL has client pixel data in client
  // byte ordering.
  // https://www.khronos.org/opengl/wiki/Pixel_Transfer#Endian_issues
  // This literal gets represented with the client's byte order, so the
  // corresponding float will likewise have the right byte order.
  const float pos_infinity = intBitsToFloat(0x7F800000);
  if (depth < depth_z_near)
    encoded_depth = 0;
  else if (depth > depth_z_far)
    encoded_depth = pos_infinity;
  else
    encoded_depth = depth;
})""";
};

/* The built-in shader for objects in label images. The support this shader
 gives for geometry depends on the label encoder function. The shader program
 assumes the encoder will either provide a label or throw based on the given
 perception properties.  */
class DefaultLabelShader final : public ShaderProgram {
 public:
  DRAKE_DEFAULT_COPY_AND_MOVE_AND_ASSIGN(DefaultLabelShader);

  /* Constructs the label shader with the given `label_encoder`.

   @param label_encoder  A function that extracts the RenderLabel value from a
                         set of PerceptionProperties. If such a label can't be
                         defined, the function should throw.
  */
  explicit DefaultLabelShader(
      std::function<GLint(const PerceptionProperties&)> label_encoder)
      : ShaderProgram(), label_encoder_(std::move(label_encoder)) {
    LoadFromSources(kVertexShader, kFragmentShader);
  }

  void SetInstanceParameters(const ShaderProgramData& data) const final {
    glUniform1i(encoded_label_loc_, data.value().get_value<GLint>());
  }

 private:
  void DoConfigureUniforms() final {
    encoded_label_loc_ = GetUniformLocation("encoded_label");
  }

  std::unique_ptr<ShaderProgram> DoClone() const final {
    return make_unique<DefaultLabelShader>(*this);
  }

  std::optional<ShaderProgramData> DoCreateProgramData(
      const PerceptionProperties& properties,
      const RenderMaterial&) const final {
    return ShaderProgramData{shader_id(),
                             AbstractValue::Make(label_encoder_(properties))};
  }

  std::function<GLint(const PerceptionProperties&)> label_encoder_;

  GLint encoded_label_loc_{};

  // The vertex shader simply transforms the vertices.
  static constexpr char kVertexShader[] = R"""(
#version 330
layout(location = 0) in vec3 p_MV;
uniform mat4 T_DM;
void main() {
  gl_Position = T_DM * vec4(p_MV, 1);
})""";

  // For each fragment from a geometry, it simply writes the provided label.
  static constexpr char kFragmentShader[] = R"""(
#version 330
layout(location = 0) out int label;
uniform int encoded_label;
void main() {
  label = encoded_label;
})""";
};

// Transforms used to render and sample a shadow map for one light.
//
// We have the following frames:
//   W: world frame
//   Lphysical: the physical light-camera frame (+z forward).
//   Lgl: the  corresponding OpenGL camera frame (-z forward).
//   Dlight: the light's homogeneous clip/device coordinate system.
//
// When *rendering* the shadow map, the light serves as the camera, with its
// position and orientation analogous to a camera's pose. For rendering, we
// need the physical view transform (X_LphysicalW) and projection matrix
// (T_DlightLgl). ShaderProgram inserts X_LglLphysical and composes the
// model-to-light-device matrix for each instance.
//
// When sampling, we use T_DlightW to transform vertex positions into the
// light's device frame so we know where in the shadow map to sample.
struct ShadowCameraTransforms {
  // Physical light view transform passed to SetModelViewMatrix().
  Matrix4f X_LphysicalW;

  // OpenGL projection matrix passed to SetProjectionMatrix().
  Matrix4f T_DlightLgl;

  // Precomposed transform used during shadow lookup:
  // T_DlightW = T_DlightLgl * X_LglLphysical * X_LphysicalW.
  Matrix4f T_DlightW;
};

// The near clipping distance for every shadow camera. It is unrelated to any
// render camera's clipping range; it only needs to be positive (for the spot
// light's perspective projection) and small. The shadow camera fits are
// responsible for keeping all relevant geometry strictly beyond it.
constexpr float kShadowNear = 0.01f;

// The shadow camera fits pad and clamp the fitted volume with the following
// tolerances (lengths in meters).

// The smallest extent (width, height, or depth) of a directional light's fitted
// volume. A degenerate extent (e.g., a planar receiver seen edge-on by the
// light) would otherwise produce a singular projection.
constexpr float kMinShadowExtent = 0.01f;

// The depth of a shadow camera's fitted volume is padded at both ends by this
// fraction of the depth (subject to a minimum padding) so that the nearest and
// farthest geometry lie strictly inside the near and far planes.
constexpr float kShadowDepthPadFraction = 0.01f;

// The minimum depth padding for a directional light's fitted volume.
constexpr float kMinShadowDepthPad = 0.01f;

// The minimum lateral padding on each side of a directional light's fitted
// volume. Ordinarily, the padding is a fixed number of texels; this keeps it
// from vanishing when the fitted volume is tiny.
constexpr float kMinShadowLateralPad = 0.005f;

// An axis-aligned bounding box, measured and expressed in some frame implied
// by context (e.g., a mesh's frame, the world frame, or a light frame). Used to
// fit the extents of light frusta for shadow maps.
class Bounds3f {
 public:
  DRAKE_DEFAULT_COPY_AND_MOVE_AND_ASSIGN(Bounds3f);

  // Creates an empty (invalid) bound, suitable for accumulation via Extend().
  Bounds3f() = default;

  // Creates the bound spanning the box defined by the given corners. The
  // result is invalid if minimum is not componentwise less than or equal to
  // maximum.
  Bounds3f(const Vector3f& minimum, const Vector3f& maximum)
      : minimum_(minimum), maximum_(maximum) {}

  const Vector3f& minimum() const { return minimum_; }
  const Vector3f& maximum() const { return maximum_; }

  // Reports if the bound contains any points at all.
  bool is_valid() const { return (minimum_.array() <= maximum_.array()).all(); }

  // Grows the bound (as necessary) to include the point p.
  void Extend(const Vector3f& p) {
    minimum_ = minimum_.cwiseMin(p);
    maximum_ = maximum_.cwiseMax(p);
  }

  // Grows the bound (as necessary) to include `other`. An invalid `other` has
  // no effect.
  void Extend(const Bounds3f& other) {
    if (!other.is_valid()) return;
    Extend(other.minimum_);
    Extend(other.maximum_);
  }

  // Reports if this bound and `other` have any points in common. Invalid
  // bounds intersect nothing.
  bool Intersects(const Bounds3f& other) const {
    return is_valid() && other.is_valid() &&
           (minimum_.array() <= other.maximum_.array()).all() &&
           (other.minimum_.array() <= maximum_.array()).all();
  }

 private:
  Vector3f minimum_ =
      Vector3f::Constant(std::numeric_limits<float>::infinity());
  Vector3f maximum_ = -minimum_;
};

// Creates an axis-aligned bounding box (in frame B) of the axis-aligned
// bounding box defined in frame A (by p_A_min and p_A_max), based on the
// relationship between the frames: T_BA. Note: T_BA is an *affine* transform
// and may include scale and shear factors. The box's image in B is therefore a
// parallelepiped; this reports the axis-aligned bound *on* that shape.
//
// There is no need to enumerate the parallelepiped's eight corners. Writing M
// for the linear block of T_BA, the bound's extent along B's iᵗʰ axis is the
// accumulated contribution of each of A's axes through row i of M:
//
//   minimum(i) = p_BoAo_B(i) +
//                Σⱼ min(M(i,j)⋅p_A_min(j), M(i,j)⋅p_A_max(j))
//
// and likewise for maximum (with max in place of min). Each term is
// independently extremized because the box's extents along A's axes are
// themselves independent. (See Arvo, "Transforming Axis-Aligned Bounding
// Boxes", Graphics Gems, 1990.)
Bounds3f CalcTransformedBounds(const Vector3f& p_A_min, const Vector3f& p_A_max,
                               const Matrix4f& T_BA) {
  // An empty input bound must remain empty. Transforming it would combine
  // infinities into a spuriously valid (unbounded) or NaN-valued bound.
  if (!Bounds3f(p_A_min, p_A_max).is_valid()) return {};
  // The linear block of T_BA -- rotation and, possibly, scale and shear.
  const Matrix3f M_BA = T_BA.block<3, 3>(0, 0);
  // lower(i, j) = M(i,j)⋅p_A_min(j); upper(i, j) = M(i,j)⋅p_A_max(j).
  const Matrix3f lower = M_BA * p_A_min.asDiagonal();
  const Matrix3f upper = M_BA * p_A_max.asDiagonal();
  const Vector3f p_BoAo_B = T_BA.block<3, 1>(0, 3);
  return Bounds3f(p_BoAo_B + lower.cwiseMin(upper).rowwise().sum(),
                  p_BoAo_B + lower.cwiseMax(upper).rowwise().sum());
}

// A plane, n⋅p + d = 0, whose unit normal n points to the plane's outer side.
// (We don't use geometry::internal::Plane<T> from geometry/proximity; it isn't
// instantiated on float, the scalar of all of the shadow-fitting math.)
struct Plane {
  Vector3f n;
  float d{};
  // A bound on the magnitudes of the terms summed to compute d (before any
  // cancellation among them); it scales the rounding tolerance of tests
  // against this plane.
  float offset_scale{};
};

// The six planes bounding a camera's view frustum, with outward normals.
using FrustumPlanes = std::array<Plane, 6>;

// The view frustum of a camera, measured and expressed in some frame F.
class CameraFrustum {
 public:
  DRAKE_DEFAULT_COPY_AND_MOVE_AND_ASSIGN(CameraFrustum);

  // Creates the view frustum of the given `camera`, measured and expressed in
  // frame F, given the camera's pose X_FC. X_FC must be rigid (i.e., not T_FC).
  CameraFrustum(const ColorRenderCamera& camera, const Matrix4f& X_FC) {
    const auto& intrinsics = camera.core().intrinsics();
    const float clip_near = camera.core().clipping().near();
    const float clip_far = camera.core().clipping().far();
    int index = 0;
    for (float z : {clip_near, clip_far}) {
      for (float v : {0.0f, static_cast<float>(intrinsics.height())}) {
        for (float u : {0.0f, static_cast<float>(intrinsics.width())}) {
          const Vector3f p_CV(
              (u - intrinsics.center_x()) * z / intrinsics.focal_x(),
              (v - intrinsics.center_y()) * z / intrinsics.focal_y(), z);
          p_FVs_[index] = (X_FC * p_CV.homogeneous()).head<3>();
          bounds_.Extend(p_FVs_[index]);
          ++index;
        }
      }
    }

    // The bounding planes are defined in the camera frame C and then
    // transformed to F. We *don't* compute them from the world-frame corners:
    // the side faces' near-plane edges are tiny relative to the corners'
    // coordinates, so normals computed from them in float lose nearly all
    // precision when the camera is far from F's origin (e.g., with the camera
    // 1 km from the origin, the frustum's own far corners would lie decimeters
    // outside its planes).
    //
    // In C, the near and far planes are z = near and z = far. Each side plane
    // contains C's origin (the apex) and an image edge; e.g., the left edge
    // (u = 0) is the plane x = a⋅z where a = (0 - cx) / fx.
    const float a_left = -intrinsics.center_x() / intrinsics.focal_x();
    const float a_right =
        (intrinsics.width() - intrinsics.center_x()) / intrinsics.focal_x();
    const float a_top = -intrinsics.center_y() / intrinsics.focal_y();
    const float a_bottom =
        (intrinsics.height() - intrinsics.center_y()) / intrinsics.focal_y();
    const std::array<Plane, 6> planes_C{
        {{.n = Vector3f(0, 0, -1), .d = clip_near},
         {.n = Vector3f(0, 0, 1), .d = -clip_far},
         {.n = Vector3f(-1, 0, a_left).normalized(), .d = 0},
         {.n = Vector3f(1, 0, -a_right).normalized(), .d = 0},
         {.n = Vector3f(0, -1, a_top).normalized(), .d = 0},
         {.n = Vector3f(0, 1, -a_bottom).normalized(), .d = 0}}};
    // Substituting p_C = R_CF⋅(p_F - p_FCo) into n_C⋅p_C + d_C gives
    // n_F = R_FC⋅n_C and d_F = d_C - n_F⋅p_FCo.
    const Matrix3f R_FC = X_FC.block<3, 3>(0, 0);
    const Vector3f p_FCo = X_FC.block<3, 1>(0, 3);
    // n_F is unit length, so |n_F⋅p_FCo| ≤ |p_FCo|.
    const float origin_norm = p_FCo.norm();
    for (int f = 0; f < 6; ++f) {
      const Vector3f n_F = R_FC * planes_C[f].n;
      planes_[f] = Plane{.n = n_F,
                         .d = planes_C[f].d - n_F.dot(p_FCo),
                         .offset_scale = std::abs(planes_C[f].d) + origin_norm};
    }
  }

  // Reports the axis-aligned bound on the frustum, measured and expressed in
  // this frustum's frame F.
  const Bounds3f& bounds() const { return bounds_; }

  // Reports the axis-aligned bound on the frustum, measured and expressed in
  // an arbitrary frame G (in practice, a light frame), given X_GF.
  Bounds3f CalcBoundsIn(const Matrix4f& X_GF) const {
    Bounds3f result;
    for (const Vector3f& p_FV : p_FVs_) {
      result.Extend((X_GF * p_FV.homogeneous()).head<3>());
    }
    return result;
  }

  // Reports the six planes bounding the frustum (near, far, left, right, top,
  // bottom), with outward unit normals, measured and expressed in frame F.
  const FrustumPlanes& planes() const { return planes_; }

 private:
  // The frustum is a truncated pyramid; it is represented by its eight corners.
  // They are its extreme points, so bounding the corners in any frame bounds
  // the whole frustum in that frame.
  std::array<Vector3f, 8> p_FVs_;
  Bounds3f bounds_;
  FrustumPlanes planes_;
};

// Creates the intersection of two axis-aligned bounding boxes.
Bounds3f IntersectBounds(const Bounds3f& a, const Bounds3f& b) {
  return Bounds3f(a.minimum().cwiseMax(b.minimum()),
                  a.maximum().cwiseMin(b.maximum()));
}

// Reports properties of a single geometry instance relating to shadows (casting
// and receiving).
//
// Remember that each mesh has an axis-aligned bounding box defined in its
// local frame (aabb_N). An instance will have an arbitrary transform T_WN
// mapping the mesh frame to a pose in the world (which may include scale
// or shear factors). Applying T_WN to aabb_N gives us a bounding
// parallelepiped (3d parallelogram) posed in world: pp_W.
//
// We never materialize pp_W. We keep aabb_N and T_WN and let CalcBoundsIn()
// bound pp_W directly in whichever frame we need it (one frame per light, plus
// the world). That is exactly as tight as enumerating pp_W's corners and
// bounding those -- CalcTransformedBounds() reports the true axis-aligned bound
// on the transformed box.
//
// Note: for rigid geometry, aabb_N is constant. For deformable geometry, aabb_N
// gets updated as the vertices move.
class ShadowInstanceBounds {
 public:
  DRAKE_DEFAULT_COPY_AND_MOVE_AND_ASSIGN(ShadowInstanceBounds);

  // Creates the bounds for an instance of a mesh whose bounding box (aabb_N)
  // spans [p_N_min, p_N_max], posed in the world by T_WN. Whether the instance
  // is a visible receiver is determined against the camera's frustum_W,
  // measured and expressed in the world frame.
  ShadowInstanceBounds(const Vector3f& p_N_min, const Vector3f& p_N_max,
                       const Matrix4f& T_WN, bool receives_shadows,
                       bool casts_shadows, const CameraFrustum& frustum_W)
      : p_N_min_(p_N_min),
        p_N_max_(p_N_max),
        T_WN_(T_WN),
        casts_shadows_(casts_shadows) {
    is_visible_receiver_ = receives_shadows && MayIntersect(frustum_W);
  }

  // Reports the axis-aligned bound on pp_W, measured and expressed in an
  // arbitrary frame F (in practice, a light frame), given X_FW. As a relatively
  // tight fit to the mesh, it is used in two ways:
  //  - to fit the light frustum as tightly as possible (tighter than
  //    transforming the world-frame bound reported by CalcBoundsInWorld()
  //    into F), and
  //  - to determine if a geometry can actually cast shadows (i.e., if it lies
  //    within a light's frustum).
  Bounds3f CalcBoundsIn(const Matrix4f& X_FW) const {
    return CalcTransformedBounds(p_N_min_, p_N_max_, X_FW * T_WN_);
  }

  // A special case of `CalcBoundsIn()`, optimized for the world frame.
  Bounds3f CalcBoundsInWorld() const {
    return CalcTransformedBounds(p_N_min_, p_N_max_, T_WN_);
  }

  // Reports true if the geometry can *receive* shadows (i.e., alpha > 0) *and*
  // the camera can potentially see it (see MayIntersect()). Only such
  // receivers influence the fit of a light's shadow camera. This is
  // independent of the light, so it is determined once per rendered image.
  bool is_visible_receiver() const { return is_visible_receiver_; }

  // Reports true if the geometry can cast shadows (i.e., is fully opaque).
  bool casts_shadows() const { return casts_shadows_; }

 private:
  // Reports false if pp_W provably doesn't intersect the camera frustum (which
  // must be measured and expressed in the world frame). This is conservative:
  // a true result doesn't guarantee intersection. An instance with an empty
  // bound intersects nothing.
  //
  // This is a two-stage test:
  //  1. A cheap comparison of pp_W's world-frame bound with the frustum's
  //     bound. When the view is small, it quickly rejects most of the scene.
  //  2. The frustum's AABB is much larger than the frustum itself
  //     (particularly near the camera). Without a finer test, an object
  //     entirely outside the view, but inside the AABB, would inflate the
  //     fit; worse, the fit would jump discontinuously as camera motion
  //     carried the object across the AABB's boundary. So we also test pp_W
  //     against each of the frustum's planes, rejecting it if it lies wholly
  //     on a plane's outer side. This is exact for pp_W itself (not a bound
  //     on it): each plane is expressed in N and tested against aabb_N's
  //     corner that is deepest into the plane's inner side.
  //
  // To remain conservative in the face of float rounding, a corner must be
  // outside a plane by more than a tolerance. The tolerance is proportional to
  // the magnitudes of the terms summed to compute the signed distance, so it
  // scales with the distance of the camera and the instance from the world
  // origin. Erring on the side of "intersecting" merely forgoes some culling.
  bool MayIntersect(const CameraFrustum& frustum_W) const {
    // The world-frame bound of an empty aabb_N is itself empty and intersects
    // nothing, so the plane test below only ever sees valid bounds.
    if (!CalcBoundsInWorld().Intersects(frustum_W.bounds())) return false;
    // The plane coefficients and the signed distance each accumulate a handful
    // of rounding errors, each bounded by a small multiple of ε times the
    // magnitude of the terms involved. Note: we use norms (rather than, e.g.,
    // |n|⋅|p| component-wise) because the error in a unit normal is absolute
    // in every direction, even those along which the normal is small.
    // Empirically, a factor of 8 suffices to never cull an instance touching
    // a frustum corner; we double it for margin.
    constexpr float kTolerance = 16 * std::numeric_limits<float>::epsilon();
    const Matrix3f M_WN = T_WN_.block<3, 3>(0, 0);
    const Vector3f p_WNo = T_WN_.block<3, 1>(0, 3);
    for (const Plane& plane_W : frustum_W.planes()) {
      // Substituting p_W = M_WN⋅p_N + p_WNo into n_W⋅p_W + d_W gives the plane
      // in N (with a normal that needn't be unit length).
      const Vector3f n_N = M_WN.transpose() * plane_W.n;
      const float d_N = plane_W.n.dot(p_WNo) + plane_W.d;
      const Vector3f p_N_deepest =
          (n_N.array() > 0).select(p_N_min_.array(), p_N_max_.array()).matrix();
      // n_W is unit length, so |n_W|⋅|p_WNo| = |p_WNo|. For d_W's term, we use
      // the magnitudes that produced d_W (offset_scale) rather than |d_W|; d_W
      // can suffer catastrophic cancellation (e.g., a far plane passing near
      // the world origin), leaving |d_W| small but its error large.
      const float scale =
          n_N.norm() * p_N_deepest.norm() + p_WNo.norm() + plane_W.offset_scale;
      if (n_N.dot(p_N_deepest) + d_N > kTolerance * scale) return false;
    }
    return true;
  }

  // The mesh's bounding box (aabb_N), measured and expressed in the mesh
  // frame N.
  Vector3f p_N_min_;
  Vector3f p_N_max_;
  // The instance's affine transform posing (and scaling) the mesh in the world.
  Matrix4f T_WN_;
  bool casts_shadows_{false};
  bool is_visible_receiver_{false};
};

// Computes the physical view transform for a light. The frame is arbitrarily
// oriented around the direction vector.
Matrix4f CalcX_LphysicalW(const Vector3f& p_WL, const Vector3f& direction_W) {
  const Vector3f z_W = direction_W.normalized();
  // Pick a direction reasonably orthogonal to z_W.
  const Vector3f reference =
      std::abs(z_W.z()) < 0.9f ? Vector3f::UnitZ() : Vector3f::UnitY();
  const Vector3f x_W = reference.cross(z_W).normalized();
  const Vector3f y_W = z_W.cross(x_W);
  Matrix4f X_LphysicalW = Matrix4f::Identity();
  X_LphysicalW.block<3, 3>(0, 0).row(0) = x_W.transpose();
  X_LphysicalW.block<3, 3>(0, 0).row(1) = y_W.transpose();
  X_LphysicalW.block<3, 3>(0, 0).row(2) = z_W.transpose();
  X_LphysicalW.block<3, 1>(0, 3) = -X_LphysicalW.block<3, 3>(0, 0) * p_WL;
  return X_LphysicalW;
}

// Returns the transform from the physical light-camera frame Lphysical (+x
// right, +y down, and +z forward) to the OpenGL light-camera frame Lgl (+x
// right, -y down, and -z forward). The frames are related by a 180-degree
// rotation about their common x-axis.
Matrix4f X_LglLphysical() {
  Matrix4f result = Matrix4f::Identity();
  result(1, 1) = -1;
  result(2, 2) = -1;
  return result;
}

// Special case of RenderCameraCore::CalcProjectionMatrix(). This is the
// projection matrix for computing shadow maps. As such, we can make simplifying
// assumptions:
//   focal_x = focal_y = cot(half_angle)
//   w = h
//   center_x = center_y = w / 2 = h / 2
// So, it's simpler to implement it directly than to defer to the camera code.
Matrix4f MakePerspectiveProjection(float half_angle, float z_near,
                                   float z_far) {
  Matrix4f result = Matrix4f::Zero();
  const float focal = 1.0f / std::tan(half_angle);
  result(0, 0) = focal;
  result(1, 1) = focal;
  result(2, 2) = -(z_far + z_near) / (z_far - z_near);
  result(2, 3) = -2 * z_far * z_near / (z_far - z_near);
  result(3, 2) = -1;
  return result;
}

// Orthographic projection matrix for directional lights.
Matrix4f MakeOrthographicProjection(float left, float right, float bottom,
                                    float top, float z_near, float z_far) {
  Matrix4f result = Matrix4f::Identity();
  result(0, 0) = 2 / (right - left);
  result(1, 1) = 2 / (top - bottom);
  result(2, 2) = -2 / (z_far - z_near);
  result(0, 3) = -(right + left) / (right - left);
  result(1, 3) = -(top + bottom) / (top - bottom);
  result(2, 3) = -(z_far + z_near) / (z_far - z_near);
  return result;
}

// Computes the direction of the given `light`, expressed in the world frame.
// `X_WC` (the camera's pose) is required for lights defined in the camera
// frame.
Vector3f GetLightDirectionInWorld(const LightParameter& light,
                                  const Matrix4f& X_WC) {
  Vector3f dir = light.direction.cast<float>();
  if (render::light_frame_from_string(light.frame) ==
      render::LightFrame::kCamera) {
    const Vector3f direction_C = dir;
    return X_WC.block<3, 3>(0, 0) * direction_C;
  }
  // It's already expressed in the world frame.
  return dir;
}

// Computes the position of the given `light`, measured and expressed in the
// world frame. `X_WC` (the camera's pose) is required for lights defined in
// the camera frame.
Vector3f GetLightPositionInWorld(const LightParameter& light,
                                 const Matrix4f& X_WC) {
  Vector3f p = light.position.cast<float>();
  if (render::light_frame_from_string(light.frame) ==
      render::LightFrame::kCamera) {
    const Vector3f& p_CL = p;
    return (X_WC * p_CL.homogeneous()).head<3>();
  }
  // It's already expressed in the world frame.
  return p;
}

// Creates the transform matrices necessary to render a depth image from a
// spot light's perspective.
//
// The depth range is fitted to the farthest potentially visible receiver
// inside the light cone. That is both necessary and sufficient:
//  - A receiver fragment beyond z_far is reported as lit (see
//    GetShadowVisibility()), so z_far must reach every visible receiver.
//  - A caster beyond the farthest visible receiver cannot shadow anything the
//    camera sees, so it needs no depth range of its own. (Opaque casters are
//    also receivers, so nearer casters are covered.)
//
// Returns nullopt if no potentially visible receiver lies inside the light
// cone. In that case, no visible fragment will consult this light's shadow map,
// so the caller need not render one.
std::optional<ShadowCameraTransforms> CalcSpotShadowCameraTransforms(
    const LightParameter& light, const CameraFrustum& frustum_W,
    const Matrix4f& X_WC, const std::vector<ShadowInstanceBounds>& instances) {
  const Vector3f direction_W = GetLightDirectionInWorld(light, X_WC);
  const Vector3f p_WL = GetLightPositionInWorld(light, X_WC);

  ShadowCameraTransforms result;
  result.X_LphysicalW = CalcX_LphysicalW(p_WL, direction_W);
  const Bounds3f frustum_bounds_L = frustum_W.CalcBoundsIn(result.X_LphysicalW);
  bool has_receiver = false;
  float z_far = 0.0f;
  const float tan_half_angle =
      static_cast<float>(std::tan(light.cone_angle * M_PI / 180.0));
  for (const ShadowInstanceBounds& instance : instances) {
    if (!instance.is_visible_receiver()) continue;
    // Only the portion of a receiver the camera can potentially see matters.
    const Bounds3f bounds_L = IntersectBounds(
        instance.CalcBoundsIn(result.X_LphysicalW), frustum_bounds_L);
    if (!bounds_L.is_valid()) continue;
    // Geometry entirely in front of the shadow camera's near plane can't
    // appear in the shadow map.
    if (bounds_L.maximum().z() <= kShadowNear) continue;
    // At the AABB's farthest depth, the cone is largest. If it still cannot
    // reach the AABB's nearest point to the cone axis, the geometry cannot
    // contribute to this shadow map.
    const float distance_x =
        std::max({bounds_L.minimum().x(), -bounds_L.maximum().x(), 0.0f});
    const float distance_y =
        std::max({bounds_L.minimum().y(), -bounds_L.maximum().y(), 0.0f});
    const float minimum_radius = std::hypot(distance_x, distance_y);
    if (minimum_radius > tan_half_angle * bounds_L.maximum().z()) continue;
    has_receiver = true;
    z_far = std::max(z_far, bounds_L.maximum().z());
  }
  if (!has_receiver) return std::nullopt;
  // Pad beyond the farthest receiver, but always keep the far plane well beyond
  // the near plane.
  z_far =
      std::max(z_far + std::max(kShadowNear, kShadowDepthPadFraction * z_far),
               2 * kShadowNear);
  result.T_DlightLgl = MakePerspectiveProjection(
      light.cone_angle * M_PI / 180.0, kShadowNear, z_far);
  result.T_DlightW =
      result.T_DlightLgl * X_LglLphysical() * result.X_LphysicalW;
  return result;
}

// Creates the transform matrices necessary to render a depth image from a
// directional light's perspective. The orthographic view volume is fitted to
// the potentially visible receivers, extended along the light direction to
// include the casters upstream of them.
//
// Returns nullopt if no receiver is potentially visible. In that case, no
// visible fragment will consult this light's shadow map, so the caller need not
// render one.
std::optional<ShadowCameraTransforms> CalcDirectionalShadowCameraTransforms(
    const LightParameter& light, const CameraFrustum& frustum_W,
    const Matrix4f& X_WC, int map_size,
    const std::vector<ShadowInstanceBounds>& instances) {
  const Vector3f direction_W = GetLightDirectionInWorld(light, X_WC);

  // First express all bounds in a light frame whose origin is arbitrary. Its
  // x and y coordinates are invariant under the later translation of the
  // origin along the light direction.
  const Matrix4f X_L0W = CalcX_LphysicalW(Vector3f::Zero(), direction_W);
  const Bounds3f frustum_bounds_L = frustum_W.CalcBoundsIn(X_L0W);

  Bounds3f receiver_bounds_L;
  for (const ShadowInstanceBounds& instance : instances) {
    if (!instance.is_visible_receiver()) continue;
    const Bounds3f instance_bounds_L = instance.CalcBoundsIn(X_L0W);
    receiver_bounds_L.Extend(
        IntersectBounds(instance_bounds_L, frustum_bounds_L));
  }

  if (!receiver_bounds_L.is_valid()) return std::nullopt;

  // The depth range must span the visible receivers and any casters upstream
  // of them. Casters only ever extend the near end: a caster deeper than the
  // deepest visible receiver cannot occlude it.
  float minimum_z = receiver_bounds_L.minimum().z();
  const float maximum_z = receiver_bounds_L.maximum().z();
  for (const ShadowInstanceBounds& instance : instances) {
    if (!instance.casts_shadows()) continue;
    const Bounds3f caster_bounds_L = instance.CalcBoundsIn(X_L0W);
    const bool overlaps_receiver =
        caster_bounds_L.minimum().x() <= receiver_bounds_L.maximum().x() &&
        caster_bounds_L.maximum().x() >= receiver_bounds_L.minimum().x() &&
        caster_bounds_L.minimum().y() <= receiver_bounds_L.maximum().y() &&
        caster_bounds_L.maximum().y() >= receiver_bounds_L.minimum().y();
    if (!overlaps_receiver) continue;
    minimum_z = std::min(minimum_z, caster_bounds_L.minimum().z());
  }

  float width = std::max(
      receiver_bounds_L.maximum().x() - receiver_bounds_L.minimum().x(),
      kMinShadowExtent);
  float height = std::max(
      receiver_bounds_L.maximum().y() - receiver_bounds_L.minimum().y(),
      kMinShadowExtent);
  // Reserve two texels on every side for filtering and conservative AABBs.
  const float pad_x = std::max(2.0f * width / map_size, kMinShadowLateralPad);
  const float pad_y = std::max(2.0f * height / map_size, kMinShadowLateralPad);
  width += 2.0f * pad_x;
  height += 2.0f * pad_y;
  float center_x = 0.5f * (receiver_bounds_L.minimum().x() +
                           receiver_bounds_L.maximum().x());
  float center_y = 0.5f * (receiver_bounds_L.minimum().y() +
                           receiver_bounds_L.maximum().y());
  // Stabilize the projection under camera motion: when the fitted extent is
  // unchanged (e.g., a large receiver clipped by the frustum), snapping the
  // center to whole texels keeps the texel grid fixed in the world so shadow
  // edges don't crawl. The shift is at most half a texel, well within the
  // padding.
  const float texel_x = width / map_size;
  const float texel_y = height / map_size;
  center_x = std::round(center_x / texel_x) * texel_x;
  center_y = std::round(center_y / texel_y) * texel_y;

  const float depth = std::max(maximum_z - minimum_z, kMinShadowExtent);
  const float depth_pad =
      std::max(kMinShadowDepthPad, kShadowDepthPadFraction * depth);
  // Place the light origin upstream of the nearest geometry such that the
  // geometry's depth range, [minimum_z, maximum_z], maps to
  // [kShadowNear + depth_pad, kShadowNear + depth_pad + depth]. The padding
  // keeps the nearest geometry strictly beyond the near plane (and the
  // farthest strictly short of the far plane).
  const Vector3f p_WL =
      direction_W.normalized() * (minimum_z - kShadowNear - depth_pad);
  ShadowCameraTransforms result;
  result.X_LphysicalW = CalcX_LphysicalW(p_WL, direction_W);
  const float left = center_x - width * 0.5f;
  const float right = center_x + width * 0.5f;
  const float bottom = -(center_y + height * 0.5f);
  const float top = -(center_y - height * 0.5f);
  const float z_far = kShadowNear + depth + 2.0f * depth_pad;
  result.T_DlightLgl =
      MakeOrthographicProjection(left, right, bottom, top, kShadowNear, z_far);
  result.T_DlightW =
      result.T_DlightLgl * X_LglLphysical() * result.X_LphysicalW;
  return result;
}

// We want to make sure the lights are as clean as possible. So, we'll
// re-normalize unit vectors (where possible). We're not testing for "bad"
// values because those values which *might* be considered "bad" can be used
// by users for debugging.
RenderEngineGlParams CleanupLights(RenderEngineGlParams params) {
  if (params.shadow_map_size <= 0) {
    throw std::runtime_error(
        "RenderEngineGl shadow_map_size must be positive.");
  }
  for (auto& light : params.lights) {
    if (light.type != "point") {
      const double dir_magnitude = light.direction.norm();
      if (dir_magnitude > 0) {
        // Zero vectors will remain zero, blacking the light out. But we want
        // all other vectors as close to unit length as possible.
        light.direction /= dir_magnitude;
      }
    }
  }
  return params;
}

}  // namespace

RenderEngineGl::GlBuffer::GlBuffer() {
  glCreateBuffers(1, &name_);
}

RenderEngineGl::GlBuffer::~GlBuffer() {
  glDeleteBuffers(1, &name_);
}

RenderEngineGl::RenderEngineGl(RenderEngineGlParams params)
    : RenderEngine(RenderLabel::kDontCare),
      opengl_context_(make_unique<OpenGlContext>()),
      texture_library_(make_shared<TextureLibrary>()),
      parameters_(CleanupLights(std::move(params))) {
  // The default light parameters have been crafted to create the default
  // "headlamp" camera.
  fallback_lights_.push_back({});
  // Configuration of basic OpenGl state.
  opengl_context_->MakeCurrent();

  InitGlState();

  if (parameters_.cast_shadows) {
    if (parameters_.shadow_map_size >
        OpenGlContext::max_allowable_texture_size()) {
      throw std::runtime_error(fmt::format(
          "RenderEngineGl shadow_map_size {} exceeds the maximum allowable "
          "texture size {}.",
          parameters_.shadow_map_size,
          OpenGlContext::max_allowable_texture_size()));
    }
  }

  // Color shaders. See documentation on GetShaderProgram. We want color from
  // texture to be "more preferred" than color from rgba, so we add the
  // texture color shader *after* the rgba color shader.
  const auto& lights = active_lights();
  auto rgba_shader =
      make_unique<DefaultRgbaColorShader>(lights, parameters_.cast_shadows);
  auto texture_shader = make_unique<DefaultTextureColorShader>(
      texture_library_, lights, parameters_.cast_shadows);
  DRAKE_DEMAND(texture_shader->shadow_light_indices() ==
               rgba_shader->shadow_light_indices());
  AddShader(std::move(rgba_shader), RenderType::kColor);
  AddShader(std::move(texture_shader), RenderType::kColor);
  MaybeAllocateShadowMapResources();

  // Depth shaders -- a single shader that accepts all geometry.
  AddShader(make_unique<DefaultDepthShader>(), RenderType::kDepth);

  // Label shaders -- a single shader that accepts all geometry (unless it has
  // an invalid RenderLabel -- see RenderEngine::GetLabelOrThrow).
  // Extracts the label from properties (with error checking) and returns the
  // integer value to represent it.
  auto label_encoder = [this](const PerceptionProperties& props) {
    const RenderLabel& label = this->GetRenderLabelOrThrow(props);
    return static_cast<GLint>(static_cast<RenderLabel::ValueType>(label));
  };
  AddShader(make_unique<DefaultLabelShader>(label_encoder), RenderType::kLabel);
}

// There are various per-RenderEngineGl-instance OpenGl objects created. These
// are enumerated in DoClone(): vertex array objects, ShaderPrograms, etc. They
// need to be deleted by hand because they require the context to be bound.
RenderEngineGl::~RenderEngineGl() {
  ScopeExit unbind([]() {
    OpenGlContext::ClearCurrent();
  });

  opengl_context_->MakeCurrent();

  // Delete vertex array objects.
  for (auto& geometry : geometries_) {
    if (!geometry.is_defined()) continue;
    glDeleteVertexArrays(1, &geometry.vertex_array);
  }
  // Drop this engine's ownership of the buffers it shares with its clones,
  // deleting the buffers that no clone uses anymore. This must happen here,
  // while the context is bound, rather than when the members are destroyed.
  geometry_buffers_.clear();

  // Delete programs.
  for (auto& shader_type : shader_programs_) {
    for (auto& [_, program_ptr] : shader_type) {
      program_ptr->Free();
    }
  }
  if (shadow_shader_ != nullptr) shadow_shader_->Free();
  if (shadow_frame_buffer_ != 0) {
    glDeleteFramebuffers(1, &shadow_frame_buffer_);
  }
  if (shadow_texture_ != 0) glDeleteTextures(1, &shadow_texture_);
}

void RenderEngineGl::UpdateViewpoint(const RigidTransformd& X_WR) {
  X_CW_ = X_WR.inverse();
}

void RenderEngineGl::ImplementGeometry(const Box& box, void* user_data) {
  const int geometry = GetBox();
  AddPrimitiveInstance(geometry, user_data,
                       Vector3d(box.width(), box.depth(), box.height()));
}

void RenderEngineGl::ImplementGeometry(const Capsule& capsule,
                                       void* user_data) {
  const int resolution = 50;
  RenderMesh render_mesh =
      MakeCapsule(resolution, capsule.radius(), capsule.length());

  const int geometry = CreateGlGeometry(render_mesh);
  AddPrimitiveInstance(geometry, user_data, Vector3d::Ones());

  // Each capsule has its own OpenGL geometry, released with the capsule.
  const auto& data = *static_cast<RegistrationData*>(user_data);
  owned_geometries_[data.id].push_back(geometry);
}

void RenderEngineGl::ImplementGeometry(const Convex& convex, void* user_data) {
  RegistrationData* data = static_cast<RegistrationData*>(user_data);
  CacheConvexHullMesh(convex, *data);
  // Note: CacheConvexHullMesh() either succeeds or throws.
  ImplementMeshesForSource(user_data, convex.scale3(), convex.source(),
                           /* is_convex=*/true);
}

void RenderEngineGl::ImplementGeometry(const Cylinder& cylinder,
                                       void* user_data) {
  const int geometry = GetCylinder();
  const double r = cylinder.radius();
  const double l = cylinder.length();
  AddPrimitiveInstance(geometry, user_data, Vector3d(r, r, l));
}

void RenderEngineGl::ImplementGeometry(const Ellipsoid& ellipsoid,
                                       void* user_data) {
  const int geometry = GetSphere();
  AddPrimitiveInstance(geometry, user_data,
                       Vector3d(ellipsoid.a(), ellipsoid.b(), ellipsoid.c()));
}

void RenderEngineGl::ImplementGeometry(const HalfSpace&, void* user_data) {
  const int geometry = GetHalfSpace();
  AddPrimitiveInstance(geometry, user_data, kUnitScale);
}

void RenderEngineGl::ImplementGeometry(const Mesh& mesh, void* user_data) {
  RegistrationData* data = static_cast<RegistrationData*>(user_data);
  CacheFileMeshesMaybe(mesh.source(), data);
  if (data->accepted) {
    ImplementMeshesForSource(user_data, mesh.scale3(), mesh.source(),
                             /* is_convex=*/false);
  }
}

void RenderEngineGl::ImplementGeometry(const Sphere& sphere, void* user_data) {
  const int geometry = GetSphere();
  const double r = sphere.radius();
  AddPrimitiveInstance(geometry, user_data, Vector3d(r, r, r));
}

void RenderEngineGl::InitGlState() {
  DRAKE_ASSERT(opengl_context_->IsCurrent());

  glEnable(GL_CULL_FACE);
  glCullFace(GL_BACK);
  glClipControl(GL_UPPER_LEFT, GL_NEGATIVE_ONE_TO_ONE);
  glClearDepth(1.0);
  glEnable(GL_DEPTH_TEST);
  // Generally, there should be no blending for depth and label images. We'll
  // selectively enable blending for color images.
  glDisable(GL_BLEND);
  // We blend the rgb values (the first two parameters), but simply accumulate
  // transparency (the last two parameters).
  glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ONE, GL_ONE);
}

void RenderEngineGl::ImplementMeshesForSource(void* user_data,
                                              const Vector3<double>& scale,
                                              const MeshSource& mesh_source,
                                              bool is_convex) {
  const std::string file_key = mesh_source.GetCacheKey(is_convex);
  // If mesh_source is in memory, we want to pass an *empty* filename to
  // MaybeMakeMeshFallbackmaterial() to avoid looking for foo.png.
  const fs::path filename =
      mesh_source.is_path() ? mesh_source.path() : fs::path();
  const RegistrationData& data = *static_cast<RegistrationData*>(user_data);

  for (const auto& gl_mesh : meshes_.at(file_key)) {
    // If there is a material associated with the mesh, we will use it.
    // Otherwise, we recreate the fallback material based on user data and
    // defaults.
    const RenderMaterial material =
        gl_mesh.mesh_material.has_value()
            ? *gl_mesh.mesh_material
            : *MaybeMakeMeshFallbackMaterial(
                  data.properties, filename, parameters_.default_diffuse,
                  drake::internal::DiagnosticPolicy(), gl_mesh.uv_state);
    // By the time the render material gets here, its diffuse map should either
    // be a path or a key into an in-memory image already registered with the
    // texture library. It should never be MemoryFile.
    if (std::holds_alternative<MemoryFile>(material.diffuse_map)) {
      throw std::logic_error("Should be path or key.");
    }
    AddGeometryInstance(gl_mesh.mesh_index, user_data, scale, material);
  }

  // Register use of the cached meshes to support cache eviction.
  DRAKE_DEMAND(!geometry_mesh_keys_.contains(data.id));
  ++mesh_key_uses_[file_key];
  geometry_mesh_keys_.emplace(data.id, file_key);
}

bool RenderEngineGl::DoRegisterVisual(GeometryId id, const Shape& shape,
                                      const PerceptionProperties& properties,
                                      const RigidTransformd& X_WG) {
  opengl_context_->MakeCurrent();
  RegistrationData data{.id = id,
                        .X_WG = RigidTransformd{X_WG},
                        .properties = properties,
                        .default_diffuse = parameters_.default_diffuse};
  shape.Reify(this, &data);
  return data.accepted;
}

bool RenderEngineGl::DoRegisterDeformableVisual(
    GeometryId id, const std::vector<RenderMesh>& render_meshes,
    const PerceptionProperties& properties) {
  opengl_context_->MakeCurrent();
  std::vector<int> gl_mesh_indices;
  for (const auto& render_mesh : render_meshes) {
    const int mesh_index =
        CreateGlGeometry(render_mesh, /* is_deformable */ true);
    DRAKE_DEMAND(mesh_index >= 0);
    gl_mesh_indices.emplace_back(mesh_index);
    RenderMaterial material =
        render_mesh.material.has_value()
            ? *render_mesh.material
            : MakeDiffuseMaterial(parameters_.default_diffuse);
    // TODO(SeanCurtis-TRI): For now, we'll assume that deformable materials
    // must all come from disk. Later, we'll expand it to include in-memory. The
    // challenge is that we're using geometry properties as a middle man and
    // ("phong", "diffuse_map") should only contain a string containing a file
    // path. If the image is in memory, we need to do something else.
    if (!std::holds_alternative<fs::path>(material.diffuse_map)) {
      material.diffuse_map = std::monostate{};
    }
    RegistrationData data{id, RigidTransformd::Identity(), properties,
                          parameters_.default_diffuse};
    AddGeometryInstance(mesh_index, &data, kUnitScale, material);
  }
  // Each deformable mesh has its own OpenGL geometry, released with it.
  owned_geometries_.emplace(id, gl_mesh_indices);
  deformable_meshes_.emplace(id, std::move(gl_mesh_indices));
  return true;
}

void RenderEngineGl::DoUpdateVisualPose(GeometryId id,
                                        const RigidTransformd& X_WG) {
  const Eigen::Matrix4f X_WG_f = X_WG.GetAsMatrix4().template cast<float>();
  const Eigen::Matrix3f R_WG_f =
      X_WG.rotation().matrix().template cast<float>();
  for (auto& instance : visuals_.at(id).instances) {
    instance.T_WN = X_WG_f * instance.T_GN;
    instance.N_WN = R_WG_f * instance.N_GN;
  }
}

void RenderEngineGl::DoUpdateDeformableConfigurations(
    GeometryId id, const std::vector<VectorX<double>>& q_WGs,
    const std::vector<VectorX<double>>& nhats_W) {
  DRAKE_DEMAND(deformable_meshes_.contains(id));
  std::vector<int>& gl_mesh_indices = deformable_meshes_.at(id);
  DRAKE_DEMAND(q_WGs.size() == gl_mesh_indices.size());

  for (int i = 0; i < ssize(q_WGs); ++i) {
    const VectorX<GLfloat> q_WG = q_WGs[i].cast<GLfloat>();
    const VectorX<GLfloat> nhat_W = nhats_W[i].cast<GLfloat>();
    // Find the OpenGL geometry.
    const int geometry_index = gl_mesh_indices[i];
    DRAKE_DEMAND(0 <= geometry_index && geometry_index < ssize(geometries_));
    OpenGlGeometry& geometry = geometries_[geometry_index];
    DRAKE_DEMAND(q_WG.size() % 3 == 0);
    // Deformable vertex positions are expressed in the world frame (T_WN is
    // the identity), so they serve directly as the mesh-frame bound.
    Bounds3f bounds_N;
    for (int v = 0; v < q_WG.size(); v += 3) {
      bounds_N.Extend(q_WG.segment<3>(v));
    }
    geometry.p_N_min = bounds_N.minimum();
    geometry.p_N_max = bounds_N.maximum();
    // Update vertex position data.
    std::size_t positions_offset = 0;
    glNamedBufferSubData(geometry.vertex_buffer,
                         positions_offset * sizeof(GLfloat),
                         q_WG.size() * sizeof(GLfloat), q_WG.data());
    // Update vertex normal data.
    std::size_t normals_offset = q_WG.size();
    glNamedBufferSubData(geometry.vertex_buffer,
                         normals_offset * sizeof(GLfloat),
                         nhat_W.size() * sizeof(GLfloat), nhat_W.data());
  }
}

bool RenderEngineGl::DoRemoveGeometry(GeometryId id) {
  // Removing the geometry releases the OpenGL geometries it owns (capsules and
  // deformable meshes) and the cached meshes it was the last user of; that
  // requires the context. Bind it before changing anything, so that failing to
  // bind (e.g., because the context is current on another thread) leaves the
  // engine unchanged. Like DoRegisterVisual(), it's left bound.
  auto owned_iter = owned_geometries_.find(id);
  auto key_iter = geometry_mesh_keys_.find(id);
  const bool evicts = key_iter != geometry_mesh_keys_.end() &&
                      mesh_key_uses_.at(key_iter->second) == 1;
  if (owned_iter != owned_geometries_.end() || evicts) {
    opengl_context_->MakeCurrent();
  }

  bool removed = false;
  // Clean up the convenience look up table for deformable if the id is
  // associated with a deformable geometry.
  deformable_meshes_.erase(id);
  // Now remove the instances associated with the id (stored in visuals_).
  auto iter = visuals_.find(id);
  if (iter != visuals_.end()) {
    // Multiple instances may have the same shader. We don't want to attempt
    // removing the geometry id from the corresponding family redundantly.
    std::unordered_set<ShaderId> visited_families;
    // Remove from the shader families to which it belongs!
    auto maybe_remove_from_family =
        [this, &visited_families](GeometryId g_id, const auto& shader_data,
                                  RenderType render_type) {
          const ShaderId s_id = shader_data[render_type].shader_id();
          if (visited_families.contains(s_id)) {
            return;
          }
          visited_families.insert(s_id);
          auto& geometries = shader_families_[render_type].at(s_id);
          auto num_removed = geometries.erase(g_id);
          DRAKE_DEMAND(num_removed == 1);
        };
    for (const auto& instance : iter->second.instances) {
      maybe_remove_from_family(id, instance.shader_data, RenderType::kColor);
      maybe_remove_from_family(id, instance.shader_data, RenderType::kDepth);
      maybe_remove_from_family(id, instance.shader_data, RenderType::kLabel);
    }
    visuals_.erase(iter);
    removed = true;
  }

  if (owned_iter != owned_geometries_.end()) {
    for (const int index : owned_iter->second) {
      ReleaseGlGeometry(index);
    }
    owned_geometries_.erase(owned_iter);
    removed = true;
  }

  // Drop this geometry's use of its mesh cache entry, evicting the entry if
  // this was its last user. N.B. A cache entry can be empty (e.g., a glTF file
  // that defines no meshes); a geometry registered with such a file has no
  // instances in visuals_ but is still a user of the entry.
  if (key_iter != geometry_mesh_keys_.end()) {
    const std::string key = std::move(key_iter->second);
    geometry_mesh_keys_.erase(key_iter);
    int& uses = mesh_key_uses_.at(key);
    DRAKE_DEMAND(uses > 0);
    if (--uses == 0) {
      EvictCachedMeshes(key);
    }
    removed = true;
  }
  return removed;
}

unique_ptr<RenderEngine> RenderEngineGl::DoClone() const {
  // The clone still requires some last-minute patching before it can work
  // correctly.
  // N.B. The copy shares ownership of this engine's buffers.
  auto clone = unique_ptr<RenderEngineGl>(new RenderEngineGl(*this));

  ScopeExit unbind([]() {
    OpenGlContext::ClearCurrent();
  });
  clone->opengl_context_->MakeCurrent();

  // Note: changes in graphics drivers have led to artifacts where frame buffers
  // are not necessarily shared across contexts. So, to be safe, we'll clear
  // the clone's frame buffers (it will recreate them as needed). This should
  // also benefit parallel rendering as two clones will no longer attempt to
  // render to the same render targets.
  for (auto& buffer : clone->frame_buffers_) {
    buffer.clear();
  }
  clone->shadow_texture_ = 0;
  clone->shadow_frame_buffer_ = 0;

  clone->InitGlState();

  // Update the vertex array objects on the shared vertex buffers.
  clone->UpdateVertexArrays();

  // We need to separate the ShaderProgram uniform namespaces so that setting
  // a uniform value in one thread doesn't affect the others. This uses the
  // inelegant expedient of creating a *new* shader program (in the OpenGl
  // sense) using the same compiled shaders as the original. If the OpenGl
  // context were bound during duplication, this could be done as part of the
  // copying of a ShaderProgram. For now, it has to be done as clean up here.
  for (auto& shader_type : clone->shader_programs_) {
    for (auto& [_, program_ptr] : shader_type) {
      program_ptr->Relink();
    }
  }
  if (clone->shadow_shader_ != nullptr) clone->shadow_shader_->Relink();

  // Restore the lighting uniforms in the clone's newly linked programs.
  clone->RestoreLightingUniforms();

  return clone;
}

void RenderEngineGl::RenderAt(const ShaderProgram& shader_program,
                              RenderType render_type) const {
  const Matrix4f& X_CW = X_CW_.GetAsMatrix4().matrix().cast<float>();
  // We rely on the calling method to clear all appropriate buffers; this method
  // may be called multiple times per image (based on the number of shaders
  // being used) and, therefore, can't do the clearing itself.

  for (const GeometryId& g_id :
       shader_families_.at(render_type).at(shader_program.shader_id())) {
    for (const auto& instance : visuals_.at(g_id).instances) {
      if (instance.shader_data.at(render_type).shader_id() !=
          shader_program.shader_id()) {
        continue;
      }
      const OpenGlGeometry& geometry = geometries_[instance.geometry];
      glBindVertexArray(geometry.vertex_array);

      shader_program.SetInstanceParameters(instance.shader_data[render_type]);
      shader_program.SetModelViewMatrix(X_CW, instance.T_WN, instance.N_WN);

      glDrawElements(geometry.mode, geometry.index_count, geometry.type, 0);
    }
  }
  // Unbind the vertex array back to the default of 0.
  glBindVertexArray(0);
}

void RenderEngineGl::MaybeAllocateShadowMapResources() {
  const std::vector<int>& shadow_light_indices = this->shadow_light_indices();
  // No shadow-casting lights implies no allocation.
  if (shadow_light_indices.empty()) return;

  if (shadow_shader_ == nullptr) {
    shadow_shader_ = make_unique<ShadowDepthShader>();
  }

  DRAKE_DEMAND(shadow_texture_ == 0);
  DRAKE_DEMAND(shadow_frame_buffer_ == 0);

  glGenTextures(1, &shadow_texture_);
  glBindTexture(GL_TEXTURE_2D_ARRAY, shadow_texture_);
  glTexImage3D(GL_TEXTURE_2D_ARRAY, 0, GL_DEPTH_COMPONENT24,
               parameters_.shadow_map_size, parameters_.shadow_map_size,
               shadow_light_indices.size(), 0, GL_DEPTH_COMPONENT,
               GL_UNSIGNED_INT, nullptr);
  glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_BORDER);
  glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_BORDER);
  glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_COMPARE_MODE,
                  GL_COMPARE_REF_TO_TEXTURE);
  glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_COMPARE_FUNC, GL_LEQUAL);
  const GLfloat border[] = {1, 1, 1, 1};
  glTexParameterfv(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_BORDER_COLOR, border);
  glBindTexture(GL_TEXTURE_2D_ARRAY, 0);

  glGenFramebuffers(1, &shadow_frame_buffer_);
  glBindFramebuffer(GL_FRAMEBUFFER, shadow_frame_buffer_);
  glFramebufferTextureLayer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT,
                            shadow_texture_, 0, 0);
  glDrawBuffer(GL_NONE);
  glReadBuffer(GL_NONE);
  if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
    glDeleteFramebuffers(1, &shadow_frame_buffer_);
    shadow_frame_buffer_ = 0;
    glDeleteTextures(1, &shadow_texture_);
    shadow_texture_ = 0;
    throw std::runtime_error("Shadow-map framebuffer creation failed.");
  }
}

std::vector<Matrix4f> RenderEngineGl::RenderShadowMaps(
    const ColorRenderCamera& camera) const {
  std::vector<Matrix4f> T_DlightWs;
  const std::vector<int>& shadow_light_indices = this->shadow_light_indices();
  if (shadow_light_indices.empty()) return T_DlightWs;

  const Matrix4f X_WC = X_CW_.inverse().GetAsMatrix4().cast<float>();
  const CameraFrustum frustum_W(camera, X_WC);
  std::vector<ShadowInstanceBounds> instance_bounds;
  instance_bounds.reserve(visuals_.size());
  for (const auto& [_, prop] : visuals_) {
    for (const OpenGlInstance& instance : prop.instances) {
      const OpenGlGeometry& geometry = geometries_[instance.geometry];
      instance_bounds.emplace_back(geometry.p_N_min, geometry.p_N_max,
                                   instance.T_WN, instance.receives_shadows,
                                   instance.casts_shadows, frustum_W);
    }
  }

  glBindFramebuffer(GL_FRAMEBUFFER, shadow_frame_buffer_);
  glViewport(0, 0, parameters_.shadow_map_size, parameters_.shadow_map_size);
  glDisable(GL_BLEND);
  // Perception meshes are two-sided shadow casters. Keep color rendering's
  // back-face culling policy independent from the shadow silhouette so that
  // open meshes cast the same shadow regardless of triangle winding.
  glDisable(GL_CULL_FACE);
  glEnable(GL_POLYGON_OFFSET_FILL);
  glPolygonOffset(2.0f, 4.0f);
  shadow_shader_->Use();

  for (int layer = 0; layer < ssize(shadow_light_indices); ++layer) {
    const LightParameter& light = active_lights()[shadow_light_indices[layer]];
    const render::LightType type = render::light_type_from_string(light.type);
    const std::optional<ShadowCameraTransforms> maybe_transforms =
        type == render::LightType::kSpot
            ? CalcSpotShadowCameraTransforms(light, frustum_W, X_WC,
                                             instance_bounds)
            : CalcDirectionalShadowCameraTransforms(light, frustum_W, X_WC,
                                                    parameters_.shadow_map_size,
                                                    instance_bounds);

    glFramebufferTextureLayer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT,
                              shadow_texture_, 0, layer);
    glClear(GL_DEPTH_BUFFER_BIT);
    if (!maybe_transforms.has_value()) {
      // Nothing visible can receive this light's shadows, so we skip drawing
      // the casters. The cleared layer holds the far depth everywhere, so any
      // lookup into it reports "lit". The layer still needs a transform; any
      // finite matrix serves (the identity is the simplest).
      T_DlightWs.push_back(Matrix4f::Identity());
      continue;
    }
    const ShadowCameraTransforms& transforms = *maybe_transforms;
    T_DlightWs.push_back(transforms.T_DlightW);
    shadow_shader_->SetProjectionMatrix(transforms.T_DlightLgl);
    for (const auto& [_, prop] : visuals_) {
      for (const OpenGlInstance& instance : prop.instances) {
        if (!instance.casts_shadows) continue;
        const OpenGlGeometry& geometry = geometries_[instance.geometry];
        glBindVertexArray(geometry.vertex_array);
        shadow_shader_->SetModelViewMatrix(transforms.X_LphysicalW,
                                           instance.T_WN, instance.N_WN);
        glDrawElements(geometry.mode, geometry.index_count, geometry.type, 0);
      }
    }
  }

  glBindVertexArray(0);
  shadow_shader_->Unuse();
  glDisable(GL_POLYGON_OFFSET_FILL);
  glEnable(GL_CULL_FACE);
  return T_DlightWs;
}

void RenderEngineGl::DoRenderColorImage(const ColorRenderCamera& camera,
                                        ImageRgba8U* color_image_out) const {
  opengl_context_->MakeCurrent();
  // TODO(SeanCurtis-TRI): For transparency to work properly, I need to
  //  segregate objects with transparency from those without. The transparent
  //  geometries then need to be sorted from farthest to nearest the camera and
  //  rendered in that order. This may lead to shader thrashing. Without this
  //  ordering, I may not necessarily see objects through transparent surfaces.
  //  Confirm that VTK handles transparency correctly and do the same.

  const std::vector<Matrix4f> shadow_matrices = RenderShadowMaps(camera);

  const RenderTarget render_target =
      GetRenderTarget(camera.core(), RenderType::kColor);
  const Vector4<float> clear_color =
      parameters_.default_clear_color.rgba().cast<float>();
  glClearNamedFramebufferfv(render_target.frame_buffer, GL_COLOR, 0,
                            clear_color.data());
  glClear(GL_DEPTH_BUFFER_BIT);
  // We only want blending for color; not for label or depth.
  glEnable(GL_BLEND);

  // Matrix mapping a geometry vertex from the camera frame C to the device
  // frame D.
  const Matrix4f T_DcameraC =
      camera.core().CalcProjectionMatrix().cast<float>();

  for (const auto& [_, shader_program] : shader_programs_[RenderType::kColor]) {
    shader_program->Use();
    shader_program->SetProjectionMatrix(T_DcameraC);
    if (!shadow_matrices.empty()) {
      const auto* lighting_program =
          dynamic_pointer_cast_or_throw<const LightingShader>(
              shader_program.get());
      lighting_program->SetShadowMaps(shadow_texture_, shadow_matrices);
    }
    RenderAt(*shader_program, RenderType::kColor);
    shader_program->Unuse();
  }
  glDisable(GL_BLEND);

  // Note: SetWindowVisibility must be called *after* the rendering; setting the
  // visibility is responsible for taking the target buffer and bringing it to
  // the front buffer; reversing the order means the image we've just rendered
  // wouldn't be visible.
  SetWindowVisibility(camera.core(), camera.show_window(), render_target);
  glReadBuffer(GL_COLOR_ATTACHMENT0);
  glPixelStorei(GL_PACK_ALIGNMENT, 1);
  glPixelStorei(GL_PACK_ROW_LENGTH, 0);
  glReadPixels(0, 0, color_image_out->width(), color_image_out->height(),
               GL_RGBA, GL_UNSIGNED_BYTE, color_image_out->at(0, 0));
}

void RenderEngineGl::DoRenderDepthImage(const DepthRenderCamera& camera,
                                        ImageDepth32F* depth_image_out) const {
  opengl_context_->MakeCurrent();

  const RenderTarget render_target =
      GetRenderTarget(camera.core(), RenderType::kDepth);

  // We initialize the color buffer to be all "too far" values. This is the
  // pixel value if nothing draws there -- i.e., nothing there implies that
  // whatever *might* be there is "too far" beyond the depth range.
  glClearNamedFramebufferfv(render_target.frame_buffer, GL_COLOR, 0,
                            &ImageTraits<PixelType::kDepth32F>::kTooFar);
  glClear(GL_DEPTH_BUFFER_BIT);

  // Matrix mapping a geometry vertex from the camera frame C to the device
  // frame D.
  const Matrix4f T_DcameraC =
      camera.core().CalcProjectionMatrix().cast<float>();

  for (const auto& [_, shader_ptr] : shader_programs_[RenderType::kDepth]) {
    const ShaderProgram& shader_program = *shader_ptr;
    shader_program.Use();

    shader_program.SetProjectionMatrix(T_DcameraC);
    shader_program.SetDepthCameraParameters(camera);
    RenderAt(shader_program, RenderType::kDepth);

    shader_program.Unuse();
  }

  glReadBuffer(GL_COLOR_ATTACHMENT0);
  glPixelStorei(GL_PACK_ALIGNMENT, 1);
  glPixelStorei(GL_PACK_ROW_LENGTH, 0);
  glReadPixels(0, 0, depth_image_out->width(), depth_image_out->height(),
               GL_RED, GL_FLOAT, depth_image_out->at(0, 0));
}

void RenderEngineGl::DoRenderLabelImage(const ColorRenderCamera& camera,
                                        ImageLabel16I* label_image_out) const {
  opengl_context_->MakeCurrent();

  const RenderTarget render_target =
      GetRenderTarget(camera.core(), RenderType::kLabel);
  const GLint empty_label = static_cast<GLint>(
      static_cast<RenderLabel::ValueType>(RenderLabel::kEmpty));
  glClearNamedFramebufferiv(render_target.frame_buffer, GL_COLOR, 0,
                            &empty_label);
  glClear(GL_DEPTH_BUFFER_BIT);

  // Matrix mapping a geometry vertex from the camera frame C to the device
  // frame D.
  const Matrix4f T_DcameraC =
      camera.core().CalcProjectionMatrix().cast<float>();

  for (const auto& [_, shader_ptr] : shader_programs_[RenderType::kLabel]) {
    const ShaderProgram& shader_program = *shader_ptr;
    shader_program.Use();

    shader_program.SetProjectionMatrix(T_DcameraC);
    RenderAt(shader_program, RenderType::kLabel);

    shader_program.Unuse();
  }

  glReadBuffer(GL_COLOR_ATTACHMENT0);
  glPixelStorei(GL_PACK_ALIGNMENT, 1);
  glPixelStorei(GL_PACK_ROW_LENGTH, 0);
  glReadPixels(0, 0, label_image_out->width(), label_image_out->height(),
               GL_RED_INTEGER, GL_SHORT, label_image_out->at(0, 0));

  // Label images render into an integer color buffer, which can't be blitted
  // to the default RGBA window buffer. For show_window only, colorize the
  // already-read labels with the human-readable palette.
  if (camera.show_window()) {
    ImageRgba8U display_image(label_image_out->width(),
                              label_image_out->height());
    render::ColorizeLabelImage(*label_image_out, &display_image);

    const RenderTarget display_target =
        GetRenderTarget(camera.core(), RenderType::kColor);
    glBindTexture(GL_TEXTURE_2D, display_target.value_texture);
    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, display_image.width(),
                    display_image.height(), GL_RGBA, GL_UNSIGNED_BYTE,
                    display_image.at(0, 0));
    glBindTexture(GL_TEXTURE_2D, 0);
    SetWindowVisibility(camera.core(), true, display_target);
  } else {
    opengl_context_->HideWindow();
  }
}

std::string RenderEngineGl::DoGetParameterYaml() const {
  return yaml::SaveYamlString(parameters_, "RenderEngineGlParams");
}

void RenderEngineGl::AddPrimitiveInstance(int geometry_index, void* user_data,
                                          const Vector3d& scale) {
  const RegistrationData& data = *static_cast<RegistrationData*>(user_data);
  AddGeometryInstance(geometry_index, user_data, scale,
                      DefineMaterial(data.properties, data.default_diffuse));
}

void RenderEngineGl::AddGeometryInstance(int geometry_index, void* user_data,
                                         const Vector3d& scale,
                                         const RenderMaterial& material) {
  const RegistrationData& data = *static_cast<RegistrationData*>(user_data);

  // The shaders and the shadow flags below all derive the instance's
  // appearance from the same material.
  std::optional<ShaderProgramData> color_data =
      GetShaderProgram(data.properties, material, RenderType::kColor);
  std::optional<ShaderProgramData> depth_data =
      GetShaderProgram(data.properties, material, RenderType::kDepth);
  std::optional<ShaderProgramData> label_data =
      GetShaderProgram(data.properties, material, RenderType::kLabel);
  DRAKE_DEMAND(color_data.has_value() && depth_data.has_value() &&
               label_data.has_value());

  const double alpha = material.diffuse.a();
  const bool receives_shadows = alpha > 0.0;
  const bool casts_shadows = alpha >= 1.0;

  visuals_[data.id].instances.push_back(
      {geometry_index, scale.cast<float>(), geometries_.at(geometry_index),
       *color_data, *depth_data, *label_data, receives_shadows, casts_shadows});

  // For anchored geometry, we need to make sure the instance's values for
  // T_WN and N_WN are initialized based on the initial pose, X_WG.
  DoUpdateVisualPose(data.id, data.X_WG);

  shader_families_[RenderType::kColor][color_data->shader_id()].insert(data.id);
  shader_families_[RenderType::kDepth][depth_data->shader_id()].insert(data.id);
  shader_families_[RenderType::kLabel][label_data->shader_id()].insert(data.id);
}

int RenderEngineGl::GetSphere() {
  if (sphere_ < 0) {
    const int kLatitudeBands = 50;
    const int kLongitudeBands = 50;

    RenderMesh render_mesh =
        MakeLongLatUnitSphere(kLongitudeBands, kLatitudeBands);

    sphere_ = CreateGlGeometry(render_mesh);
  }

  return sphere_;
}

int RenderEngineGl::GetCylinder() {
  if (cylinder_ < 0) {
    const int kLongitudeBands = 50;

    // For long skinny cylinders, it would be better to offer some subdivisions
    // along the length. For now, we'll simply save the triangles.
    RenderMesh render_mesh = MakeUnitCylinder(kLongitudeBands, 1);
    cylinder_ = CreateGlGeometry(render_mesh);
  }

  return cylinder_;
}

int RenderEngineGl::GetHalfSpace() {
  if (half_space_ < 0) {
    // This matches the RenderEngineVtk half space size. Keep them matching
    // so that the common "horizon" unit test passes.
    const GLfloat kMeasure = 100.f;
    // TODO(SeanCurtis-TRI): For vertex-lighting (as opposed to fragment
    //  lighting), this will render better with tighter resolution. Consider
    //  making this configurable.
    RenderMesh render_mesh = MakeSquarePatch(kMeasure, 1);
    half_space_ = CreateGlGeometry(render_mesh);
  }

  return half_space_;
}

int RenderEngineGl::GetBox() {
  if (box_ < 0) {
    RenderMesh render_mesh = MakeUnitBox();
    box_ = CreateGlGeometry(render_mesh);
  }

  return box_;
}

void RenderEngineGl::CacheConvexHullMesh(const Convex& convex,
                                         const RegistrationData& data) {
  const std::string file_key = convex.source().GetCacheKey(/*is_convex=*/true);

  if (!meshes_.contains(file_key)) {
    const bool unscaled = (convex.scale3().array() == 1.0).all();
    // We store a hull of the mesh's *unscaled* vertices (applying a particular
    // instance's scale when rendering that instance).
    const TriangleSurfaceMesh<double> tri_hull =
        geometry::internal::MakeTriangleFromPolygonMesh(
            unscaled ? convex.GetConvexHull()
                     : Convex(convex.source()).GetConvexHull());
    RenderMesh render_mesh =
        geometry::internal::MakeFacetedRenderMeshFromTriangleSurfaceMesh(
            tri_hull, data.properties);
    // Fall back to the default diffuse material if and only if no material has
    // been assigned.
    if (!render_mesh.material.has_value()) {
      render_mesh.material = MakeDiffuseMaterial(parameters_.default_diffuse);
    }
    const int mesh_index = CreateGlGeometry(render_mesh);
    DRAKE_DEMAND(mesh_index >= 0);
    // Note: the material is left as std::nullopt, so that the instance of this
    // geometry must define its own material.
    meshes_[file_key] = vector<RenderGlMesh>{
        {.mesh_index = mesh_index, .uv_state = render_mesh.uv_state}};
  }
}

namespace {

/* Creates and configures the vertex array object for the given vertex data
 specification, assigning the resulting object to the given `geometry`.

 Note: if geometry->spec->uvs.components_per_element == 0, then the texture
 shader should never be assigned to the resulting OpenGlGeometry.

 @pre There is a valid OpenGL context bound.
 @pre geometry->vertex_buffer and geometry->index_buffer are names of valid
 buffers.
 @pre geometry->spec is properly configured. */
void CreateVertexArray(OpenGlGeometry* geometry) {
  glCreateVertexArrays(1, &geometry->vertex_array);

  auto init_array = [&g = *geometry](const VertexAttrib& props) {
    glVertexArrayVertexBuffer(g.vertex_array, props.attribute_index,
                              g.vertex_buffer, props.byte_offset, props.stride);
    glVertexArrayAttribFormat(g.vertex_array, props.attribute_index,
                              props.components_per_element, props.numeric_type,
                              GL_FALSE, 0);
    glEnableVertexArrayAttrib(g.vertex_array, props.attribute_index);
  };
  init_array(geometry->spec.positions);
  init_array(geometry->spec.normals);
  if (geometry->spec.uvs.components_per_element > 0) {
    init_array(geometry->spec.uvs);
  }

  // Bind index buffer object (IBO) with the vertex array object (VAO).
  glVertexArrayElementBuffer(geometry->vertex_array, geometry->index_buffer);
}

}  // namespace

/* Extracts mesh primitives from a glTF file. It places OpenGlGeometries in the
 provided mesh cache, registers any embedded textures into the given texture
 library, and, ultimately, produces RenderGlMeshes from the glTF contents.

 It is designed to be instantiated for each glTF file and all of the extracted
 contents should be associated with a single GeometryId. */
class RenderEngineGl::GltfMeshExtractor {
 public:
  /* Constructs the mesh extractor. During the extraction process, glTF
  primitives are turned into OpenGlGeometry instances, placed into the given
  `geometries`. Any embedded textures will be registered with the given
  `texture_library`. As such, both must remain alive and valid for the lifespan
  of the mesh extractor.

  The extractor does *not* automatically register the final RenderGlMesh
  instances. Those are created by calling ExtractMeshes() and the caller is
  responsible for taking ownership. */
  GltfMeshExtractor(const MeshSource* mesh_source, RenderEngineGl* engine,
                    TextureLibrary* texture_library)
      : mesh_source_(DRAKE_DEREF(mesh_source)),
        description_(mesh_source_.is_path()
                         ? fmt::format("the on-disk glTF file: '{}'",
                                       mesh_source_.description())
                         : fmt::format("the in-memory glTF file: '{}'",
                                       mesh_source_.description())),
        engine_(*engine),
        texture_library_(*texture_library) {
    DRAKE_DEMAND(mesh_source != nullptr);
    DRAKE_DEMAND(engine != nullptr);
    DRAKE_DEMAND(texture_library != nullptr);
  }

  /* Extracts the geometry data (meshes and accompanying data) from the named
   glTF file. While OpenGlGeometries and texture images will be automatically
   registered with the containers passed into the constructor, the caller is
   responsible for taking ownership of the collection of RenderGlMesh
   instances returned. */
  vector<RenderGlMesh> ExtractMeshes(const RegistrationData& data) {
    std::string embedded_prefix;
    if (mesh_source_.is_path()) {
      embedded_prefix = mesh_source_.path().lexically_normal().string();
    } else {
      DRAKE_DEMAND(mesh_source_.is_in_memory());
      // TODO(SeanCurtis-TRI): If the same image is embedded in multiple glTF
      // files, this will redundantly create them in the texture library.
      // It would probably be better to create the sha of the texture contents
      // instead.
      embedded_prefix = mesh_source_.in_memory().mesh_file.sha256().to_string();
    }

    tinygltf::TinyGLTF loader;
    string error;
    string warn;

    tinygltf::Model model;
    bool valid_parse = false;
    string_map<string> all_embedded_images;

    /* Drake's internal tinygltf has been configured to skip all external
     images. The mesh extractor handles those images later. This callback is
     designed to handle *embedded* images only.

     When encountering an image that is defined with a data URI, tinygltf will
     decode the bytes (from base64) and pass it to this callback. We'll take
     the bytes and store them for later reference, updating the image so that
     it has a URI indicating an in-memory image. */
    auto load_image_callback =
        [&all_embedded_images, this, &embedded_prefix](
            tinygltf::Image* image, const int image_index, std::string* /*err*/,
            std::string* /*warn*/, int /*req_width*/, int /*req_height*/,
            const unsigned char* bytes, int size, void* /*user_data*/) -> bool {
      /* Per glTF, an empty image URI implies an image contained in a buffer;
       that is, by definition, an "embedded image". */
      if (image->uri.empty()) {
        /* Update the image->uri to use the name we'll use in the texture
         library so that when we extract the material, the uri matches. */
        image->uri = GetEmbeddedImageName(embedded_prefix, image_index);
        /* tinygltf provides the image file's bits transiently; we need to copy
         them if they are to persist beyond this call. */
        all_embedded_images.insert(
            {image->uri, std::string(bytes, bytes + size)});
      }
      return true;
    };
    loader.SetImageLoader(load_image_callback, nullptr);

    if (mesh_source_.is_path()) {
      valid_parse = loader.LoadASCIIFromFile(&model, &error, &warn,
                                             mesh_source_.path().string());
    } else {
      DRAKE_DEMAND(mesh_source_.is_in_memory());

      loader.SetFsCallbacks(tinygltf::FsCallbacks{
          .FileExists =
              [this](const std::string& abs_filename, void*) {
                return TinyGltfInMemoryCallbackFileExists(abs_filename);
              },
          .ExpandFilePath = tinygltf::ExpandFilePath,
          .ReadWholeFile =
              [this](std::vector<unsigned char>* out, std::string* err,
                     const std::string& filepath, void*) {
                return TinyGltfInMemoryCallbackReadWholeFile(out, err,
                                                             filepath);
              },
          .WriteWholeFile = tinygltf::WriteWholeFile,
          .GetFileSizeInBytes =
              [this](size_t* filesize_out, std::string* err,
                     const std::string& filepath, void*) {
                return TinyGltfInMemoryCallbackGetFileSizeInBytes(
                    filesize_out, err, filepath);
              }});

      const std::string& gltf = mesh_source_.in_memory().mesh_file.contents();
      const std::string kEmptyBaseDir;
      valid_parse = loader.LoadASCIIFromString(
          &model, &error, &warn, gltf.c_str(), ssize(gltf), kEmptyBaseDir);
    }

    if (!valid_parse) {
      policy_.Error(fmt::format("Failed parsing {}: {}", description_, error));
    }

    /* We better not get any errors if we have a valid parse. */
    DRAKE_DEMAND(error.empty());
    if (!warn.empty()) {
      policy_.Warning(warn);
    }

    /* The root nodes of all the hierarchies that will be instantiated (by
     index). */
    vector<int> root_indices = FindTargetRootNodes(model);

    vector<RenderGlMesh> meshes =
        BuildGeometriesFromRootNodes(root_indices, model, data);

    /* Identify which embedded textures are actually referenced by materials
     and load them into the texture library. */
    string_map<string> used_embedded_images;
    for (const auto& mesh : meshes) {
      if (!mesh.mesh_material.has_value()) continue;
      /* Currently, we only support diffuse maps. */
      const auto* key_ptr =
          std::get_if<TextureKey>(&mesh.mesh_material->diffuse_map);
      if (key_ptr != nullptr) {
        // Note: we only have to worry about diffuse_maps that encode as keys.
        const std::string& diffuse_map = key_ptr->value;
        if (used_embedded_images.contains(diffuse_map)) continue;
        if (diffuse_map.starts_with(TextureLibrary::InMemoryPrefix())) {
          used_embedded_images[diffuse_map] =
              std::move(all_embedded_images[diffuse_map]);
          all_embedded_images.erase(diffuse_map);
        }
      }
    }
    texture_library_.AddInMemoryImages(used_embedded_images);
    return meshes;
  }

 private:
  /* Describes the data associated with a primitive's indices: the OpenGl
   index buffer object in which it is stored (with a zero offset), the number
   of indices, and the numerical type that represents the indices. */
  struct IndexBuffer {
    std::shared_ptr<const GlBuffer> buffer;
    int count{};
    GLenum type{};
  };

  /* Creates a unique image URI for an indexed image in a glTF file. The URI
   will be compatible with TextureLibrary's documented needs for adding
   in-memory images.

   @param gltf_id      A name associated with the glTF file. For example, if the
                       glTF came from on-disk, it could be the lexically normal
                       path to the file. If in-memory, a hash value associated
                       with the glTF file. Its purpose is to prevent accidental
                       collisions with embedded images from other glTF files.
   @param image_index  The index of the embedded image in the scope of the glTF
                       file. */
  string GetEmbeddedImageName(std::string_view gltf_id, int image_index) const {
    /* Make sure we use TextureLibrary's required prefix. We also append a
     suffix that further reduces accidentally interpreting the string as a valid
     file path. */
    return fmt::format("{}{}?image={}", TextureLibrary::InMemoryPrefix(),
                       gltf_id, image_index);
  }

  /* Returns the indices of all glTF nodes that have no parents (i.e., are root
   nodes). It searches *all* the nodes, unconstrained by what may or may not be
   indicated by the model's scenes. */
  static vector<int> FindAllRootNodes(const tinygltf::Model& model) {
    vector<bool> has_parent(model.nodes.size(), false);
    for (const tinygltf::Node& node : model.nodes) {
      for (int child_index : node.children) {
        has_parent[child_index] = true;
      }
    }
    vector<int> roots;
    for (int n = 0; n < ssize(has_parent); ++n) {
      if (!has_parent[n]) {
        roots.push_back(n);
      }
    }
    return roots;
  }

  /* Identifies a source scene from the glTF file and returns the indices of
   that scene's root nodes. If no default scene can be identified, then
   all root nodes in the file are returned. As documented in
   geometry_file_formats_doxygen.h, the only promise we make is that if the
   default scene is specified, we'll respect it. Otherwise, we get to use voodoo
   in picking the nodes from the glTF file. */
  vector<int> FindTargetRootNodes(const tinygltf::Model& model) const {
    /* The root nodes of all the hierarchies that will be instantiated (by
     index). */
    vector<int> root_indices;
    if (model.scenes.size() > 0) {
      if (model.defaultScene >= ssize(model.scenes)) {
        policy_.Error(fmt::format(
            "Error parsing a glTF file; it defines {} scenes but has an "
            "invalid value for the \"glTF.scene\" property: {}. In {}. No "
            "geometry will be added.",
            model.scenes.size(), model.defaultScene, description_));
        return root_indices;
      }

      /* Arbitrarily picking the zeroth scene *seems* consistent with glTF's
       spec: See:
       https://registry.khronos.org/glTF/specs/2.0/glTF-2.0.html#scenes

       It's unclear if the spec allows, requires, or forbids such a warning.
       We're providing the warning as the documented recommendation is that the
       user always have a default scene. */

      /* tinygltf initializes defaultScene to -1 to indicate "undefined". */
      if (model.defaultScene < 0 && ssize(model.scenes) > 1) {
        policy_.Warning(fmt::format(
            "Parsing a glTF file with multiple scene and no explicit "
            "default scene; using the zeroth scene: In {}.",
            description_));
      }
      const int scene_index = std::max(model.defaultScene, 0);
      root_indices = model.scenes[scene_index].nodes;
      /* Note: glTF doesn't require that a scene actually contain any nodes:
       https://registry.khronos.org/glTF/specs/2.0/glTF-2.0.html#reference-scene.
       */
      if (root_indices.empty()) {
        policy_.Error(fmt::format(
            "Error parsing a glTF file; scene {} has no root nodes. In {}.",
            scene_index, description_));
      }
    } else {
      if (model.nodes.size() == 0) {
        policy_.Error(fmt::format(
            "Error parsing a glTF file; it has no scenes and no nodes. In {}.",
            description_));
      }
      root_indices = FindAllRootNodes(model);
      if (root_indices.empty() && model.nodes.size() > 0) {
        policy_.Error(
            fmt::format("Error parsing a glTF file; none of its {} nodes are "
                        "root nodes. In {}.",
                        model.nodes.size(), description_));
      }
    }
    return root_indices;
  }

  /* Given a set of glTF root nodes (indicated by index), returns a collection
   of RenderGlMesh instances that represent the collection of objects.

   @pre There is an active OpenGl context. */
  vector<RenderGlMesh> BuildGeometriesFromRootNodes(
      const vector<int>& root_indices, const tinygltf::Model& model,
      const RegistrationData& data) {
    vector<RenderGlMesh> result;
    /* glTF is y-up, Drake's models are z-up. So, we'll start with a rotation
     around the x-axis. */
    const Matrix4d X_MGltf =
        RigidTransformd(
            RotationMatrixd::MakeFromOrthonormalColumns(
                Vector3d{1, 0, 0}, Vector3d{0, 0, 1}, Vector3d{0, -1, 0}))
            .GetAsMatrix4();
    for (int root_index : root_indices) {
      WalkNodeTree(root_index, model, X_MGltf, data, &result);
    }
    return result;
  }

  /* Given the name of the glTF mesh.primitive attribute, reports the attribute
   index that needs to be used to match the data to the shader definitions. */
  static int GetAttributeIndex(std::string_view attr_name) {
    if (attr_name == "POSITION") {
      return 0;
    } else if (attr_name == "NORMAL") {
      return 1;
    } else if (attr_name == "TEXCOORD_0") {
      return 2;
    }
    DRAKE_UNREACHABLE();
  }

  /* Creates the description of the named attribute (and the glTF buffer in
   which the attribute data lives).

   @returns  A pair consisting of the attribute specification and the index of
             the glTF buffer in which the data is stored. If undefined, the
             buffer will be -1.
   @throws std::exception if the requested attribute is missing (unless it is
                          "TEXCOORD_0"). */
  std::pair<VertexAttrib, int> GetAttribute(
      const std::string& attr_name, const tinygltf::Primitive& prim,
      const tinygltf::Model& model) const {
    const auto iter = prim.attributes.find(attr_name);
    VertexAttrib attribute;
    int buffer_index{-1};
    if (iter != prim.attributes.end()) {
      const int accessor_index = iter->second;
      const tinygltf::Accessor& accessor = model.accessors.at(accessor_index);
      const tinygltf::BufferView& buffer_view =
          model.bufferViews.at(accessor.bufferView);

      attribute.attribute_index = GetAttributeIndex(attr_name);
      attribute.components_per_element =
          tinygltf::GetNumComponentsInType(accessor.type);
      attribute.byte_offset = accessor.byteOffset + buffer_view.byteOffset;
      attribute.stride = accessor.ByteStride(buffer_view);
      attribute.numeric_type = accessor.componentType;

      buffer_index = buffer_view.buffer;
    } else if (attr_name != "TEXCOORD_0") {
      policy_.Error(fmt::format(
          "RenderEngineGl has limited support for glTF files. Primitives must "
          "define both 'POSITION' and 'NORMAL' attributes. A primitive is "
          "missing the attribute '{}' in {}.",
          attr_name, description_));
    }
    return {attribute, buffer_index};
  }

  /* Walks the node tree rooted at the node indicated by `node_index`. The mesh
   nodes are processed and added to `result` (with additional changes made to
   the engine's geometries_ as needed).

   @param node_index       The index of the node to process.
   @param model            The full model (used to resolve the quantities
                           referenced by the node and its child structures)
   @param T_FP             The pose of the node's parent frame in the file's
                           frame. In the parlance of OpenGlGeometry's frame
                           taxonomy, the file frame F is the model frame M
                           (i.e., we may still need to apply Drake-specified
                           scaling to put it in the geometry frame G).
   @param data             Drake's registration data associated with the file.
   @param[out] result      Newly instantiated RenderGlMesh instances will be
                           appended. For a single node, zero or more
                           RenderGlMesh instances will be added. */
  void WalkNodeTree(int node_index, const tinygltf::Model& model,
                    const Matrix4d& T_FP, const RegistrationData& data,
                    vector<RenderGlMesh>* result) {
    DRAKE_DEMAND(result != nullptr);
    const tinygltf::Node& node = model.nodes.at(node_index);

    const Matrix4d T_PN = EigenMatrixFromNode(node);
    const Matrix4d T_FN = T_FP * T_PN;
    if (node.mesh >= 0) {
      const Matrix4f T_FN_float = T_FN.cast<float>();
      InstantiateMesh(node.mesh, model, T_FN_float, data, result);
    }
    for (int child_index : node.children) {
      WalkNodeTree(child_index, model, T_FN, data, result);
    }
  }

  /* Instantiates zero or more OpenGlInstances from the glTF mesh indicated by
   `mesh_index`. Each of the primitives shares a common in-file transform
   T_MN (where the file frame is also the "model" frame M -- as documented for
   OpenGlGeometry). New RenderGlMesh instances (one per OpenGlGeometry) are
   appended to the provided `result` container.*/
  void InstantiateMesh(int mesh_index, const tinygltf::Model& model,
                       const Matrix4f& T_MN, const RegistrationData& data,
                       vector<RenderGlMesh>* result) {
    DRAKE_DEMAND(result != nullptr);
    const tinygltf::Mesh& mesh = model.meshes.at(mesh_index);
    for (int prim_i = 0; prim_i < ssize(mesh.primitives); ++prim_i) {
      const tinygltf::Primitive& prim = mesh.primitives[prim_i];
      /* Note *_buffer are indices into glTF buffers and *not* OpenGl ids. */
      const auto [p_attr, p_buffer] = GetAttribute("POSITION", prim, model);
      const auto [n_attr, n_buffer] = GetAttribute("NORMAL", prim, model);
      const auto [uv_attr, uv_buffer] = GetAttribute("TEXCOORD_0", prim, model);

      if (p_buffer != n_buffer || (uv_buffer != -1 && uv_buffer != p_buffer)) {
        policy_.Error(fmt::format(
            "RenderEngineGl has limited support for glTF files. All attributes "
            "of a primitive must ultimately reference the same buffer. A "
            "primitive {} in mesh {} has attributes referencing multiple "
            "buffers. In {}.",
            prim_i, mesh_index, description_));
      }

      OpenGlGeometry geometry;

      /* Set the transforms relating node (N) to model (M) frames. */
      geometry.T_MN = T_MN;
      /* Reference internal_opengl_geometry.h for the explanations of N_, S_,
       etc. Just extracting the upper 3x3 block does not give us N_MN. As
       documented in internal_opengl_geometry.h, N_MN = R_MN * S⁻¹_MN. The
       upper block is R_MN * S_MN. The scale factors are simply the magnitudes
       of the block's columns and we can find N_MN as follows:

           N_MN = R_MN * S⁻¹_MN
           N_MN = R_MN * S_MN * S⁻¹_MN * S⁻¹_MN
           N_MN = block * S⁻¹_MN * S⁻¹_MN          */
      geometry.N_MN = T_MN.block<3, 3>(0, 0);
      const Vector3f inv_scale_squared(
          1.0 / geometry.N_MN.col(0).squaredNorm(),
          1.0 / geometry.N_MN.col(1).squaredNorm(),
          1.0 / geometry.N_MN.col(2).squaredNorm());
      geometry.N_MN.col(0) *= inv_scale_squared.x();
      geometry.N_MN.col(1) *= inv_scale_squared.y();
      geometry.N_MN.col(2) *= inv_scale_squared.z();

      /* Set the geometry's vertex and index buffers. */
      GlGeometryBuffers buffers{.vertex = GetOpenGlBuffer(p_buffer, model)};
      geometry.vertex_buffer = buffers.vertex->name();
      buffers.index = ConfigureIndexBuffer(prim, model, mesh_index, &geometry);
      const tinygltf::Accessor& position_accessor =
          model.accessors.at(prim.attributes.at("POSITION"));
      DRAKE_DEMAND(position_accessor.minValues.size() == 3);
      DRAKE_DEMAND(position_accessor.maxValues.size() == 3);
      for (int i = 0; i < 3; ++i) {
        geometry.p_N_min(i) = position_accessor.minValues[i];
        geometry.p_N_max(i) = position_accessor.maxValues[i];
      }

      /* Now initialize the vertex arrays for the geometry. */
      geometry.spec =
          VertexSpec{.positions = p_attr, .normals = n_attr, .uvs = uv_attr};
      CreateVertexArray(&geometry);

      const int g_index = engine_.AddGlGeometry(geometry, std::move(buffers));

      result->push_back(
          MakeRenderGlMesh(g_index, mesh_index, prim, model, data));
    }
  }

  /* Creates the RenderGlMesh associated with the OpenGlGeometry. */
  RenderGlMesh MakeRenderGlMesh(int geometry_index, int mesh_index,
                                const tinygltf::Primitive& prim,
                                const tinygltf::Model& model,
                                const RegistrationData& data) {
    RenderGlMesh gl_mesh{.mesh_index = geometry_index};

    const OpenGlGeometry& geometry = engine_.geometries_.at(geometry_index);
    gl_mesh.uv_state = geometry.spec.uvs.components_per_element == 0
                           ? UvState::kNone
                           : UvState::kFull;

    gl_mesh.mesh_material =
        MakePrimitiveMaterial(prim, model, gl_mesh, mesh_index, data);
    return gl_mesh;
  }

  /* Makes the RenderMaterial for the material associated with the primitive,
   if it exists. Otherwise, returns a fallback material. */
  RenderMaterial MakePrimitiveMaterial(const tinygltf::Primitive& prim,
                                       const tinygltf::Model& model,
                                       const RenderGlMesh& render_mesh,
                                       int gltf_mesh_index,
                                       const RegistrationData& data) {
    if (prim.material < 0 || prim.material >= ssize(model.materials)) {
      if (prim.material >= ssize(model.materials)) {
        policy_.Warning(fmt::format(
            "A primitive from mesh {} has invalid material index {}; there are "
            "only {} materials in the glTF file '{}'.",
            gltf_mesh_index, prim.material, ssize(model.materials),
            description_));
      }
      // An empty file path (for in-memory meshes) will short-circuit the
      // texture logic and not look for a texture at that path.
      const fs::path& file_path =
          mesh_source_.is_path() ? mesh_source_.path() : fs::path();
      return *MaybeMakeMeshFallbackMaterial(data.properties, file_path,
                                            data.default_diffuse, policy_,
                                            render_mesh.uv_state);
    }

    RenderMaterial material;

    const tinygltf::Material& gltf_mat = model.materials.at(prim.material);
    const tinygltf::PbrMetallicRoughness& gltf_pbr =
        gltf_mat.pbrMetallicRoughness;

    /* Not required in the glTF, but defaults to [1, 1, 1, 1], as per spec. */
    const vector<double>& gltf_rgba = gltf_pbr.baseColorFactor;
    material.diffuse =
        Rgba(gltf_rgba[0], gltf_rgba[1], gltf_rgba[2], gltf_rgba[3]);

    if (gltf_pbr.baseColorTexture.index < 0 ||
        render_mesh.uv_state == UvState::kNone) {
      /* There is no diffuse texture or no UVs for it. */
      return material;
    }

    if (gltf_pbr.baseColorTexture.texCoord > 0) {
      // TODO(SeanCurtis-TRI) Would this be better as a one-time warning?
      policy_.Warning(fmt::format(
          "Drake's support for glTF files only includes the \"TEXCOORD_0\" set "
          "of texture coordinates. Material {} specifies a baseColorTexture "
          "that references texture coordinate set {}. That texture will be "
          "ignored. In {}.",
          prim.material, gltf_pbr.baseColorTexture.texCoord, description_));
      return material;
    }
    const tinygltf::Texture& texture =
        model.textures.at(gltf_pbr.baseColorTexture.index);
    const tinygltf::Image& image = model.images.at(texture.source);
    /* We don't worry about whether the image format is supported here. It'll
     be reported downstream in the TextureLibrary. */
    /* When glTF references external images, they need to be flipped vertically
     (to accommodate the discrepancy between glTF and OpenGL image conventions).
     When *properly* embedded, they should be pre-flipped.
      - glTF image origin: top left corner.
        https://registry.khronos.org/glTF/specs/2.0/glTF-2.0.html#images
      - OpenGL image origin: bottom left corner.
        https://community.khronos.org/t/origin-of-texture-image-data/38792/2 */
    if (image.uri.starts_with(TextureLibrary::InMemoryPrefix())) {
      material.diffuse_map = TextureKey{image.uri};
      material.flip_y = false;
    } else {
      material.flip_y = true;
      if (mesh_source_.is_path()) {
        fs::path image_path = mesh_source_.path().parent_path() / image.uri;
        material.diffuse_map = image_path.lexically_normal();
      } else {
        DRAKE_DEMAND(mesh_source_.is_in_memory());
        const InMemoryMesh& mesh = mesh_source_.in_memory();
        const auto image_source_iter = mesh.supporting_files.find(image.uri);
        if (image_source_iter == mesh.supporting_files.end()) {
          policy_.Warning(fmt::format(
              "An in-memory glTF file referenced a texture as a URI ('{}') but "
              "that wasn't available in the mesh's supporting files.",
              image.uri));
          material.diffuse_map = std::monostate{};
        } else {
          material.diffuse_map = std::visit<TextureSource>(
              overloaded{[](const fs::path& path) {
                           return TextureSource(path.lexically_normal());
                         },
                         [&library = texture_library_](const MemoryFile& file) {
                           // In-memory images need to be loaded into the
                           // library directly.
                           const std::string image_key = fmt::format(
                               "{}{}", TextureLibrary::InMemoryPrefix(),
                               file.sha256().to_string());
                           // Note: if multiple materials reference the
                           // same in-memory image, it will still only be
                           // added to the texture library once.
                           library.AddInMemoryImage(image_key, file.contents());
                           return TextureSource(image_key);
                         }},
              image_source_iter->second);
        }
      }
    }

    return material;
  }

  /* Returns the OpenGL buffer that contains the data in the glTF buffer
   indicated by `buffer_index` (creating the OpenGL object as needed).

   Note: the buffer is created in the current active context and deleted when
   no geometry of the engine or its clones uses it anymore (see
   RenderEngineGl::geometry_buffers_). */
  std::shared_ptr<const GlBuffer> GetOpenGlBuffer(
      int buffer_index, const tinygltf::Model& model) {
    if (buffers_.contains(buffer_index)) {
      return buffers_.at(buffer_index);
    }
    const tinygltf::Buffer& buffer = model.buffers.at(buffer_index);
    auto gl_buffer = std::make_shared<const GlBuffer>();
    glNamedBufferStorage(gl_buffer->name(), ssize(buffer.data),
                         buffer.data.data(), 0);
    buffers_[buffer_index] = gl_buffer;
    return gl_buffer;
  }

  /* Configures the given `geometry` with the appropriate index data as
   extracted from the given primitive (`prim`). This may include creating a new
   buffer object for the primitive *indices*. Upon successful completion, the
   `geometry` will have its index_buffer, index_count, type, and mode
   configured, and the index buffer is returned.

   @pre `prim.indices` names an accessor that can be interpreted as element
        indices.

   Note: the buffer is created in the current active context and deleted when
   no geometry of the engine or its clones uses it anymore (see
   RenderEngineGl::geometry_buffers_). */
  std::shared_ptr<const GlBuffer> ConfigureIndexBuffer(
      const tinygltf::Primitive& prim, const tinygltf::Model& model,
      int mesh_index, OpenGlGeometry* geometry) {
    DRAKE_DEMAND(geometry != nullptr);
    if (prim.indices == -1) {
      policy_.Error(fmt::format(
          "RenderEngineGl has limited support for glTF files. All meshes "
          "must be indexed. A primitive in mesh {} has no 'indices'.",
          mesh_index));
    }
    if (!index_buffers_.contains(prim.indices)) {
      const tinygltf::Accessor& accessor = model.accessors.at(prim.indices);
      if (accessor.type != TINYGLTF_TYPE_SCALAR) {
        /* Note: printing the glTF-defined string value associated with
         TINYGLTF_TYPE_SCALAR is more work than it's worth. */
        policy_.Error(fmt::format(
            "glTF requires the type of an accessor for mesh indices to be "
            "'SCALAR'. Accessor {} has the wrong type.",
            prim.indices));
      }
      const tinygltf::BufferView& buffer_view =
          model.bufferViews.at(accessor.bufferView);
      if (buffer_view.byteStride != 0) {
        policy_.Error(fmt::format(
            "RenderEngineGl has limited support for glTF files. Primitive "
            "indices must be compactly stored in a buffer. The buffer view {} "
            "(referenced by mesh {}) has non-zero stride length: {}.",
            accessor.bufferView, mesh_index, buffer_view.byteStride));
      }
      const int offset = accessor.byteOffset + buffer_view.byteOffset;
      const tinygltf::Buffer& buffer = model.buffers.at(buffer_view.buffer);

      /* We have probably already loaded the whole glTF buffer into buffers_.
       The glTF buffer typically includes vertex attribute *and* primitive index
       data. However, the indices should be contained in their *own* buffer.
       (See
       https://registry.khronos.org/OpenGL/extensions/ARB/ARB_vertex_buffer_object.txt).
       This creates that separate (but redundant) buffer. In the future, we
       may choose to eliminate the redundancy by eliminating the index data from
       the vertex data buffer. */
      auto gl_buffer = std::make_shared<const GlBuffer>();
      glNamedBufferStorage(gl_buffer->name(), buffer_view.byteLength,
                           buffer.data.data() + offset, 0);
      index_buffers_[prim.indices] = {
          .buffer = std::move(gl_buffer),
          .count = static_cast<int>(accessor.count),
          .type = static_cast<GLenum>(accessor.componentType)};
    }
    const IndexBuffer& indices = index_buffers_.at(prim.indices);
    geometry->index_buffer = indices.buffer->name();
    geometry->index_count = indices.count;
    geometry->type = indices.type;
    /* Values of gltf.mesh.primitive.mode map to the corresponding gl values. */
    geometry->mode = static_cast<GLenum>(prim.mode);
    return indices.buffer;
  }

  /* Creates a transform from the given `node` data. */
  static Matrix4d EigenMatrixFromNode(const tinygltf::Node& node) {
    Matrix4d T;
    if (node.matrix.size() == 16) {
      // For glTF, transform matrix is a *column-major* matrix.
      int i = -1;
      for (int c = 0; c < 4; ++c) {
        for (int r = 0; r < 4; ++r) {
          T(r, c) = node.matrix.at(++i);
        }
      }
    } else {
      T = Matrix4d::Identity();
      if (node.translation.size() > 0) {
        DRAKE_DEMAND(node.translation.size() == 3);
        const Vector3d p(node.translation.at(0), node.translation.at(1),
                         node.translation.at(2));
        T.block<3, 1>(0, 3) = p.transpose();
      }
      if (node.rotation.size() > 0) {
        DRAKE_DEMAND(node.rotation.size() == 4);
        const Quaternion<double> quat(node.rotation[3], node.rotation[0],
                                      node.rotation[1], node.rotation[2]);
        T.block<3, 3>(0, 0) = math::RotationMatrixd(quat).matrix();
      }
      if (node.scale.size() > 0) {
        DRAKE_DEMAND(node.scale.size() == 3);
        for (int i = 0; i < 3; ++i) {
          T.block<3, 1>(0, i) *= node.scale.at(i);
        }
      }
    }
    return T;
  }

  // During ExtractMeshes when reading an InMemoryMesh, tinygltf uses this
  // callback to check if a file exists.
  bool TinyGltfInMemoryCallbackFileExists(const std::string& abs_filename) {
    const InMemoryMesh& mesh = mesh_source_.in_memory();
    return mesh.supporting_files.contains(abs_filename);
  }

  // During ExtractMeshes when reading an InMemoryMesh, tinygltf uses this
  // callback to check a file size.
  bool TinyGltfInMemoryCallbackGetFileSizeInBytes(size_t* filesize_out,
                                                  std::string* err,
                                                  const std::string& filepath) {
    DRAKE_DEMAND(filesize_out != nullptr);
    const InMemoryMesh& mesh = mesh_source_.in_memory();
    const auto file_source_iter = mesh.supporting_files.find(filepath);
    if (file_source_iter == mesh.supporting_files.end()) {
      if (err) {
        *err += fmt::format(
            "In-memory glTF referenced a URI that is not part of its "
            "supporting files: '{}'\n",
            filepath);
      }
      return false;
    }
    return std::visit(overloaded{[filesize_out, err](const fs::path& path) {
                                   return tinygltf::GetFileSizeInBytes(
                                       filesize_out, err, path.string(),
                                       nullptr);
                                 },
                                 [filesize_out](const MemoryFile& file) {
                                   *filesize_out = file.contents().size();
                                   return true;
                                 }},
                      file_source_iter->second);
  }

  // During ExtractMeshes when reading an InMemoryMesh, tinygltf uses this
  // callback to read a file.
  bool TinyGltfInMemoryCallbackReadWholeFile(std::vector<unsigned char>* out,
                                             std::string* err,
                                             const std::string& filepath) {
    DRAKE_DEMAND(out != nullptr);
    const InMemoryMesh& mesh = mesh_source_.in_memory();
    const auto file_source_iter = mesh.supporting_files.find(filepath);
    if (file_source_iter == mesh.supporting_files.end()) {
      if (err != nullptr) {
        *err += fmt::format(
            "In-memory glTF referenced a URI that is not part of its "
            "supporting files: '{}'\n",
            filepath);
      }
      return false;
    }
    return std::visit(  // BR
        overloaded{[out, err](const fs::path& path) {
                     return tinygltf::ReadWholeFile(out, err, path.string(),
                                                    nullptr);
                   },
                   [out](const MemoryFile& file) {
                     const std::string& contents = file.contents();
                     *out = std::vector<unsigned char>(contents.begin(),
                                                       contents.end());
                     return true;
                   }},
        file_source_iter->second);
  }

  const MeshSource& mesh_source_;

  /* A description to use for warnings and error messages. If the mesh source
   is a file, it includes the file name, otherwise it uses the MemoryFile
   filename hint. This value will always be non-empty, at least communicating
   the source of the glTF file. */
  const std::string description_;

  /* We load an entire glTF buffer into an OpenGl buffer object. This maps the
   glTF buffer (named by its index) to its OpenGl object. */
  map<int, std::shared_ptr<const GlBuffer>> buffers_;

  // Note: this class has been written with the expectation that this policy
  // *throws* on invocation of Error(). Overriding the default throwing
  // behavior with non-throwing behavior can lead to undefined behavior.
  drake::internal::DiagnosticPolicy policy_;

  /* A map from a glTF accessor (named by its index) used as a primitive indices
   to the corresponding OpenGL index buffer. */
  map<int, IndexBuffer> index_buffers_;

  /* The engine that stores newly created OpenGlGeometry instances (see
   RenderEngineGl::AddGlGeometry()). */
  RenderEngineGl& engine_;

  /* The texture library for registering embedded textures in the glTF file. */
  TextureLibrary& texture_library_;
};

void RenderEngineGl::CacheFileMeshesMaybe(const MeshSource& mesh_source,
                                          RegistrationData* data) {
  DRAKE_DEMAND(opengl_context_->IsCurrent());
  const std::string& extension = mesh_source.extension();
  if (!(extension == ".obj" || extension == ".gltf")) {
    static const logging::Warn one_time(
        "RenderEngineGl only supports Mesh specifications which use "
        ".obj or .gltf files. Mesh specifications using other mesh types "
        "(e.g., .stl, .dae, etc.) will be ignored.");
    data->accepted = false;
    return;
  }

  const std::string file_key = mesh_source.GetCacheKey(/*is_convex=*/false);

  if (!meshes_.contains(file_key)) {
    vector<RenderGlMesh> file_meshes;
    if (extension == ".obj") {
      // Note: either the mesh has defined its own material or it hasn't. If it
      // has, that material will be defined in the RenderMesh and that material
      // will be saved in the cache, forcing every instance to use that
      // material. If it hasn't defined its own material, then every instance
      // must define its own material. Either way, we don't require whatever
      // properties were available when we triggered this cache update. That's
      // why we simply pass a set of empty properties -- to emphasize its
      // independence.
      vector<RenderMesh> meshes = LoadRenderMeshesFromObj(
          mesh_source, PerceptionProperties(), parameters_.default_diffuse,
          drake::internal::DiagnosticPolicy());

      for (const auto& render_mesh : meshes) {
        int mesh_index = CreateGlGeometry(render_mesh);
        DRAKE_DEMAND(mesh_index >= 0);

        file_meshes.push_back(
            {.mesh_index = mesh_index, .uv_state = render_mesh.uv_state});

        DRAKE_DEMAND(render_mesh.material.has_value());
        const RenderMaterial& material = *render_mesh.material;
        // Only store materials defined by the mesh file; otherwise let
        // instances define their own (see ImplementMeshesForSource()).
        if (material.from_mesh_file) {
          file_meshes.back().mesh_material = material;
          // The material may have an in-memory diffuse texture. We need to
          // make sure it gets registered with the texture library and the
          // materials re-expressed to access them. This needs to happen before
          // we finish reifying in the call to ImplementMeshesForSource().
          // The input render meshes read from an .obj should either have no
          // diffuse map, a file path, or an in-memory image.
          DRAKE_DEMAND(
              !std::holds_alternative<TextureKey>(material.diffuse_map));
          const auto* memory_file_ptr =
              std::get_if<MemoryFile>(&material.diffuse_map);
          if (memory_file_ptr != nullptr) {
            // In-memory images need to be loaded into the library directly.
            const std::string image_key =
                fmt::format("{}{}", TextureLibrary::InMemoryPrefix(),
                            memory_file_ptr->sha256().to_string());
            // Note: if multiple materials reference the same in-memory image,
            // it will still only be added to the texture library once.
            texture_library_->AddInMemoryImage(image_key,
                                               memory_file_ptr->contents());
            file_meshes.back().mesh_material->diffuse_map = image_key;
            file_meshes.back().mesh_material->flip_y = true;
          }
        }
      }
    } else {
      file_meshes =
          GltfMeshExtractor(&mesh_source, this, texture_library_.get())
              .ExtractMeshes(*data);
    }
    meshes_[file_key] = std::move(file_meshes);
  }
}

std::tuple<GLint, GLenum, GLenum> RenderEngineGl::get_texture_format(
    RenderType render_type) {
  switch (render_type) {
    case RenderType::kColor:
      return std::make_tuple(GL_RGBA8, GL_RGBA, GL_UNSIGNED_BYTE);
    case RenderType::kLabel:
      return std::make_tuple(GL_R16I, GL_RED_INTEGER, GL_SHORT);
    case RenderType::kDepth:
      return std::make_tuple(GL_R32F, GL_RED, GL_FLOAT);
    case RenderType::kTypeCount:
      // Not an actionable type; merely included for enum completeness.
      break;
  }
  DRAKE_UNREACHABLE();
}

RenderTarget RenderEngineGl::CreateRenderTarget(const RenderCameraCore& camera,
                                                RenderType render_type) {
  // Create a framebuffer object (FBO).
  RenderTarget target;
  glCreateFramebuffers(1, &target.frame_buffer);

  // Create the texture object that will store the rendered result.
  const int width = camera.intrinsics().width();
  const int height = camera.intrinsics().height();
  glGenTextures(1, &target.value_texture);
  glBindTexture(GL_TEXTURE_2D, target.value_texture);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
  auto [internal_format, format, pixel_type] = get_texture_format(render_type);
  glTexImage2D(GL_TEXTURE_2D, 0, internal_format, width, height, 0, format,
               pixel_type, 0);
  glBindTexture(GL_TEXTURE_2D, 0);

  // TODO(SeanCurtis-TRI): This (and all glNamed*() methods we're using) might
  //  be a problem in CI. This function is only available for OpenGL >= 4.5.
  //  We're limiting ourselves to 3.3.
  //  For details on limiting OpenGl version:
  //  https://github.com/RobotLocomotion/drake/issues/12868
  //  If it's a problem, back this off to the glFramebufferTexture API (which
  //  is _a lot_ more painful to use).
  glNamedFramebufferTexture(target.frame_buffer, GL_COLOR_ATTACHMENT0,
                            target.value_texture, 0);

  // Create the render buffer object (RBO), acting as the z buffer.
  glCreateRenderbuffers(1, &target.z_buffer);
  glNamedRenderbufferStorage(target.z_buffer, GL_DEPTH_COMPONENT, width,
                             height);
  // Attach the RBO to FBO's depth attachment point.
  glNamedFramebufferRenderbuffer(target.frame_buffer, GL_DEPTH_ATTACHMENT,
                                 GL_RENDERBUFFER, target.z_buffer);

  // Check FBO status.
  GLenum status =
      glCheckNamedFramebufferStatus(target.frame_buffer, GL_FRAMEBUFFER);
  if (status != GL_FRAMEBUFFER_COMPLETE) {
    throw std::runtime_error("FBO creation failed.");
  }

  // Specify which buffer to be associated with the fragment shader output.
  GLenum buffer = GL_COLOR_ATTACHMENT0;
  glNamedFramebufferDrawBuffers(target.frame_buffer, 1, &buffer);

  return target;
}

RenderTarget RenderEngineGl::GetRenderTarget(const RenderCameraCore& camera,
                                             RenderType render_type) const {
  const auto& intrinsics = camera.intrinsics();
  const BufferDim dim{intrinsics.width(), intrinsics.height()};
  RenderTarget target;
  std::unordered_map<BufferDim, RenderTarget>& frame_buffers =
      frame_buffers_[render_type];
  auto iter = frame_buffers.find(dim);
  if (iter == frame_buffers.end()) {
    target = CreateRenderTarget(camera, render_type);
    frame_buffers.insert({dim, target});
  } else {
    target = iter->second;
  }
  DRAKE_ASSERT(glIsFramebuffer(target.frame_buffer));
  glBindFramebuffer(GL_FRAMEBUFFER, target.frame_buffer);
  glViewport(0, 0, intrinsics.width(), intrinsics.height());
  return target;
}

int RenderEngineGl::CreateGlGeometry(const RenderMesh& render_mesh,
                                     bool is_deformable) {
  // Confirm that the context is allocated.
  DRAKE_ASSERT(opengl_context_->IsCurrent());

  const int v_count = render_mesh.positions.rows();
  OpenGlGeometry geometry{
      .v_count = v_count, .type = GL_UNSIGNED_INT, .mode = GL_TRIANGLES};
  geometry.p_N_min =
      render_mesh.positions.colwise().minCoeff().cast<float>().transpose();
  geometry.p_N_max =
      render_mesh.positions.colwise().maxCoeff().cast<float>().transpose();

  // Create the vertex buffer object (VBO).
  GlGeometryBuffers buffers{.vertex = std::make_shared<const GlBuffer>(),
                            .index = std::make_shared<const GlBuffer>()};
  geometry.vertex_buffer = buffers.vertex->name();

  // We're representing the vertex data as a concatenation of positions,
  // normals, and texture coordinates (i.e., (VVVNNNUU)). There should be an
  // equal number of vertices, normals, and texture coordinates.
  DRAKE_DEMAND(render_mesh.positions.rows() == render_mesh.normals.rows());
  DRAKE_DEMAND(render_mesh.positions.rows() == render_mesh.uvs.rows());
  vector<GLfloat> vertex_data;
  // 3 floats each for position and normal, 2 for texture coordinates.
  const int kFloatsPerPosition = 3;
  const int kFloatsPerNormal = 3;
  const int kFloatsPerUv = 2;
  vertex_data.reserve(v_count *
                      (kFloatsPerPosition + kFloatsPerNormal + kFloatsPerUv));
  // N.B. we are implicitly converting from double to float by inserting them
  // into the vector.
  vertex_data.insert(
      vertex_data.end(), render_mesh.positions.data(),
      render_mesh.positions.data() + v_count * kFloatsPerPosition);
  vertex_data.insert(vertex_data.end(), render_mesh.normals.data(),
                     render_mesh.normals.data() + v_count * kFloatsPerNormal);
  vertex_data.insert(vertex_data.end(), render_mesh.uvs.data(),
                     render_mesh.uvs.data() + v_count * kFloatsPerUv);
  // For deformable meshes, we set the dynamic storage bit to allow modification
  // to the vertex position data.
  glNamedBufferStorage(geometry.vertex_buffer,
                       vertex_data.size() * sizeof(GLfloat), vertex_data.data(),
                       is_deformable ? GL_DYNAMIC_STORAGE_BIT : 0);

  // Create the index buffer object (IBO).
  using indices_uint_t = decltype(render_mesh.indices)::Scalar;
  static_assert(sizeof(GLuint) == sizeof(indices_uint_t),
                "If this fails, cast from unsigned int to GLuint");
  geometry.index_buffer = buffers.index->name();
  // The connectivity is always NOT modifiable.
  glNamedBufferStorage(geometry.index_buffer,
                       render_mesh.indices.size() * sizeof(GLuint),
                       render_mesh.indices.data(), 0);

  geometry.index_count = render_mesh.indices.size();

  geometry.v_count = v_count;
  // Now configure the vertex array object with vertex attributes.
  const int p_offset = 0;
  const int n_offset = v_count * kFloatsPerPosition * sizeof(GLfloat);
  const int uv_offset =
      v_count * (kFloatsPerPosition + kFloatsPerNormal) * sizeof(GLfloat);
  // clang-format off
  geometry.spec = VertexSpec{
      .positions = {.attribute_index = 0,
                    .components_per_element = kFloatsPerPosition,
                    .byte_offset = p_offset,
                    .stride = kFloatsPerPosition * sizeof(GLfloat),
                    .numeric_type = GL_FLOAT},
      .normals =   {.attribute_index = 1,
                    .components_per_element = kFloatsPerNormal,
                    .byte_offset = n_offset,
                    .stride = kFloatsPerNormal * sizeof(GLfloat),
                    .numeric_type = GL_FLOAT},
      .uvs =       {.attribute_index = 2,
                    .components_per_element = kFloatsPerUv,
                    .byte_offset = uv_offset,
                    .stride = kFloatsPerUv * sizeof(GLfloat),
                    .numeric_type = GL_FLOAT}};
  // clang-format on
  CreateVertexArray(&geometry);

  return AddGlGeometry(geometry, std::move(buffers));
}

int RenderEngineGl::AddGlGeometry(const OpenGlGeometry& geometry,
                                  GlGeometryBuffers buffers) {
  geometry.throw_if_undefined(
      "RenderEngineGl: OpenGL geometry has some invalid objects");
  DRAKE_DEMAND(buffers.vertex != nullptr && buffers.index != nullptr);
  DRAKE_DEMAND(buffers.vertex->name() == geometry.vertex_buffer);
  DRAKE_DEMAND(buffers.index->name() == geometry.index_buffer);
  if (!free_geometry_indices_.empty()) {
    const int index = free_geometry_indices_.back();
    free_geometry_indices_.pop_back();
    geometries_[index] = geometry;
    geometry_buffers_[index] = std::move(buffers);
    return index;
  }
  const int index = ssize(geometries_);
  geometries_.push_back(geometry);
  geometry_buffers_.push_back(std::move(buffers));
  return index;
}

void RenderEngineGl::ReleaseGlGeometry(int index) {
  DRAKE_ASSERT(opengl_context_->IsCurrent());
  OpenGlGeometry& geometry = geometries_.at(index);
  DRAKE_DEMAND(geometry.is_defined());
  glDeleteVertexArrays(1, &geometry.vertex_array);
  geometry_buffers_.at(index) = {};
  geometry = OpenGlGeometry{};
  free_geometry_indices_.push_back(index);
}

void RenderEngineGl::EvictCachedMeshes(const std::string& key) {
  // TODO(ntfshard): Textures registered with texture_library_ for the
  // evicted meshes (in-memory images, including those embedded in glTF files)
  // are not released.
  auto iter = meshes_.find(key);
  DRAKE_DEMAND(iter != meshes_.end());
  DRAKE_DEMAND(mesh_key_uses_.at(key) == 0);
  for (const RenderGlMesh& mesh : iter->second) {
    ReleaseGlGeometry(mesh.mesh_index);
  }
  meshes_.erase(iter);
  mesh_key_uses_.erase(key);
}

void RenderEngineGl::UpdateVertexArrays() {
  DRAKE_ASSERT(opengl_context_->IsCurrent());
  // Creating the vertex arrays requires the context to be bound.
  for (auto& geometry : geometries_) {
    // Slots freed by ReleaseGlGeometry() are undefined; skip them.
    if (!geometry.is_defined()) continue;
    CreateVertexArray(&geometry);
  }
}

void RenderEngineGl::SetWindowVisibility(const RenderCameraCore& camera,
                                         bool show_window,
                                         const RenderTarget& target) const {
  if (show_window) {
    const auto& intrinsics = camera.intrinsics();
    // Use the render target buffer as the read buffer and the default buffer
    // (0) as the draw buffer for displaying in the window. We transfer the full
    // image from source to destination. The semantics of glBlitNamedFrameBuffer
    // are inclusive of the "minimum" pixel (0, 0) and exclusive of the
    // "maximum" pixel (width, height).
    opengl_context_->DisplayWindow(intrinsics.width(), intrinsics.height());
    glBlitNamedFramebuffer(target.frame_buffer, 0,
                           // Src bounds.
                           0, 0, intrinsics.width(), intrinsics.height(),
                           // Dest bounds. The render target uses upper-left
                           // image coordinates, while the native window's
                           // default framebuffer is presented bottom-up.
                           0, intrinsics.height(), intrinsics.width(), 0,
                           GL_COLOR_BUFFER_BIT, GL_NEAREST);
    opengl_context_->UpdateWindow();
  } else {
    opengl_context_->HideWindow();
  }
}

ShaderId RenderEngineGl::AddShader(std::unique_ptr<ShaderProgram> program,
                                   RenderType render_type) {
  const ShaderId shader_id = program->shader_id();
  shader_families_[render_type].insert({shader_id, set<GeometryId>()});
  shader_programs_[render_type][shader_id] = std::move(program);
  return shader_id;
}

ShaderProgramData RenderEngineGl::GetShaderProgram(
    const PerceptionProperties& properties, const RenderMaterial& material,
    RenderType render_type) const {
  std::optional<ShaderProgramData> data{std::nullopt};
  for (const auto& id_shader_pair : shader_programs_[render_type]) {
    const ShaderProgram& program = *(id_shader_pair.second);

    // We prioritize the shader by id; higher ids will always win.
    if (data.has_value() && program.shader_id() < data->shader_id()) continue;

    std::optional<ShaderProgramData> candidate_data =
        program.CreateProgramData(properties, material);
    if (candidate_data.has_value()) {
      data = std::move(candidate_data);
    }
  }
  // There should always be, at least, the default shader that accepts the
  // geometry.
  DRAKE_DEMAND(data.has_value());
  return *data;
}

void RenderEngineGl::RestoreLightingUniforms() {
  const std::vector<int>& shadow_indices = shadow_light_indices();
  for (const auto& [_, shader_ptr] : shader_programs_[RenderType::kColor]) {
    // All color image shaders should inherit form LightingShader.
    const auto* lighting_program =
        dynamic_pointer_cast_or_throw<const LightingShader>(shader_ptr.get());
    DRAKE_DEMAND(lighting_program->shadow_light_indices() == shadow_indices);
    lighting_program->SetAllLights(active_lights());
  }
  MaybeAllocateShadowMapResources();
}

const std::vector<int>& RenderEngineGl::shadow_light_indices() const {
  const auto& color_shaders = shader_programs_[RenderType::kColor];
  // We should always have the default color shaders defined.
  DRAKE_DEMAND(!color_shaders.empty());
  const auto* lighting_program =
      dynamic_pointer_cast_or_throw<const LightingShader>(
          color_shaders.begin()->second.get());
  return lighting_program->shadow_light_indices();
}

}  // namespace internal
}  // namespace render_gl
}  // namespace geometry
}  // namespace drake
