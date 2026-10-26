#pragma once

namespace drake {
namespace geometry {

/** The collision library used to answer SceneGraph proximity queries. */
enum class CollisionBackend {
  /** The Flexible Collision Library. */
  kFcl,
  /** The Coal collision library. */
  kCoal,
};

}  // namespace geometry
}  // namespace drake
