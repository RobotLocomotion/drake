#include "drake/geometry/proximity/shape_kind.h"

#include "drake/common/drake_assert.h"

namespace drake {
namespace geometry {
namespace internal {

std::string_view to_string(ShapeKind kind) {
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

}  // namespace internal
}  // namespace geometry
}  // namespace drake
