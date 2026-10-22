#pragma once

#include <string_view>

#include "drake/common/drake_assert.h"
#include "drake/common/drake_export.h"

namespace drake {
namespace geometry {
namespace internal DRAKE_NO_EXPORT {

/* The geometry kinds Drake registers with a proximity backend, plus a catch-
 all for everything else the backend's library can represent.

 This exists because the collision libraries' NODE_TYPE enumerations do not
 agree -- see fcl_backend.h (D6). Code shared across backends switches on
 ShapeKind, which is exhaustive and stable; each backend policy owns the
 exhaustive switch that maps its own NODE_TYPE onto this. */
enum class ShapeKind {
  kBox,
  kCapsule,
  kConvex,
  kCylinder,
  kEllipsoid,
  kHalfspace,
  kSphere,
  /* A geometry the backend's library can represent but Drake never registers.
   */
  kUnsupported
};

/* Returns the name Drake uses for the given shape kind. */
constexpr std::string_view to_string(ShapeKind kind) {
  switch (kind) {
    case ShapeKind::kBox:
      return "Box";
    case ShapeKind::kCapsule:
      return "Capsule";
    case ShapeKind::kConvex:
      return "Convex";
    case ShapeKind::kCylinder:
      return "Cylinder";
    case ShapeKind::kEllipsoid:
      return "Ellipsoid";
    case ShapeKind::kHalfspace:
      return "Halfspace";
    case ShapeKind::kSphere:
      return "Sphere";
    case ShapeKind::kUnsupported:
      return "Unsupported";
  }
  DRAKE_UNREACHABLE();
}

// clang-format off
}  // namespace internal
// clang-format on
}  // namespace geometry
}  // namespace drake
