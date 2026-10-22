#include "drake/geometry/proximity/fcl_backend.h"

#include <iterator>
#include <map>
#include <memory>
#include <vector>

#include <fcl/fcl.h>
#include <fmt/format.h>
#include <gtest/gtest.h>

namespace drake {
namespace geometry {
namespace internal {
namespace {

// Every enumerator in fcl::NODE_TYPE has an explicit expectation: the seven
// geometry types Drake registers map to their ShapeKind, and everything else
// is kUnsupported.
GTEST_TEST(FclBackendTest, Classify) {
  const std::map<fcl::NODE_TYPE, ShapeKind> supported{
      {fcl::GEOM_BOX, ShapeKind::kBox},
      {fcl::GEOM_CAPSULE, ShapeKind::kCapsule},
      {fcl::GEOM_CONVEX, ShapeKind::kConvex},
      {fcl::GEOM_CYLINDER, ShapeKind::kCylinder},
      {fcl::GEOM_ELLIPSOID, ShapeKind::kEllipsoid},
      {fcl::GEOM_HALFSPACE, ShapeKind::kHalfspace},
      {fcl::GEOM_SPHERE, ShapeKind::kSphere},
  };

  int supported_count = 0;
  // NODE_COUNT is FCL's sentinel; it is included to show that it, too, is
  // handled.
  for (int i = fcl::BV_UNKNOWN; i <= fcl::NODE_COUNT; ++i) {
    SCOPED_TRACE(fmt::format("node type {}", i));
    const auto node_type = static_cast<fcl::NODE_TYPE>(i);
    const ShapeKind kind = FclBackend::Classify(node_type);
    const auto iter = supported.find(node_type);
    if (iter != supported.end()) {
      EXPECT_EQ(kind, iter->second);
      ++supported_count;
    } else {
      EXPECT_EQ(kind, ShapeKind::kUnsupported);
    }
  }
  EXPECT_EQ(supported_count, ssize(supported));
}

// MakeConvex() derives FCL's polygon count from Drake's flat face encoding.
// Mixed polygon sizes confirm the walk honors each face's own count.
GTEST_TEST(FclBackendTest, MakeConvex) {
  // A square pyramid: one quad base and four triangular sides.
  auto vertices = std::make_shared<std::vector<Vector3<double>>>(
      std::vector<Vector3<double>>{
          {-1, -1, 0}, {1, -1, 0}, {1, 1, 0}, {-1, 1, 0}, {0, 0, 1}});
  // clang-format off
  const std::vector<int> face_data{
      4, 0, 3, 2, 1,
      3, 0, 1, 4,
      3, 1, 2, 4,
      3, 2, 3, 4,
      3, 3, 0, 4};
  // clang-format on
  auto faces =
      std::make_shared<FclBackend::FaceData>(FclBackend::MakeFaces(face_data));
  const std::shared_ptr<FclBackend::Convex> convex =
      FclBackend::MakeConvex(vertices, faces);
  ASSERT_NE(convex, nullptr);
  EXPECT_EQ(convex->getFaceCount(), 5);
  EXPECT_EQ(std::ssize(convex->getVertices()), 5);
  EXPECT_EQ(convex->getFaces(), face_data);
}

}  // namespace
}  // namespace internal
}  // namespace geometry
}  // namespace drake
