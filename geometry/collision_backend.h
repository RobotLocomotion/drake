#pragma once

namespace drake {
namespace geometry {

/** The collision library used to answer SceneGraph proximity queries. */
enum class CollisionBackend {
  /** The Flexible Collision Library. */
  kFcl,
};

}  // namespace geometry
}  // namespace drake
