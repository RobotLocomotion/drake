#include "drake/geometry/proximity/collisions_exist_callback.h"

#include <memory>
#include <unordered_set>

#include <fcl/fcl.h>
#include <fmt/format.h>
#include <gtest/gtest.h>

#include "drake/geometry/proximity/coal_backend.h"
#include "drake/geometry/proximity/fcl_backend.h"
#include "drake/geometry/proximity/proximity_utilities.h"
#include "drake/geometry/proximity/test/backend_utilities.h"
#include "drake/geometry/shape_specification.h"
#include "drake/math/rigid_transform.h"

namespace drake {
namespace geometry {
namespace internal {
namespace has_collisions {
namespace {

using std::make_shared;

/* These tests exercise bookkeeping -- the collision filter and the
 "did anything touch" flag -- not numerics, so both backends must agree
 exactly. */
template <typename Backend>
class CollisionsExistCallbackTest : public ::testing::Test {};
using Backends = ::testing::Types<FclBackend, CoalBackend>;
TYPED_TEST_SUITE(CollisionsExistCallbackTest, Backends);

// TODO(tehbelinda - #10227): Add a test to ensure broad-phase culling exits
// early after finding the first contact. Ideally there's a nice way to
// mock/fake the callback and check it only gets called once despite multiple
// collisions.

// The callback data configures its request for a yes/no answer -- at most one
// contact and no contact data -- using libccd's GJK at the tolerance Drake has
// historically required of it.
GTEST_TEST(CollisionsExistCallback, RequestConfiguration) {
  const CollisionFilter collision_filter;
  const CallbackData<FclBackend> data(&collision_filter);
  EXPECT_EQ(data.request.num_max_contacts, 1);
  EXPECT_FALSE(data.request.enable_contact);
  EXPECT_EQ(data.request.gjk_tolerance, 2e-12);
  EXPECT_EQ(data.request.gjk_solver_type, fcl::GJKSolverType::GST_LIBCCD);
  EXPECT_FALSE(data.collisions_exist);
}

// Coal's request asks for the same yes/no answer at the same GJK tolerance. It
// must also zero Coal's collision distance threshold; Coal's default would
// report pairs separated by a small positive distance as colliding.
GTEST_TEST(CollisionsExistCallback, CoalRequestConfiguration) {
  const CollisionFilter collision_filter;
  const CallbackData<CoalBackend> data(&collision_filter);
  EXPECT_EQ(data.request.num_max_contacts, 1u);
  EXPECT_FALSE(data.request.enable_contact);
  EXPECT_EQ(data.request.gjk_tolerance, 2e-12);
  EXPECT_EQ(data.request.collision_distance_threshold, 0.0);
  EXPECT_FALSE(data.collisions_exist);
}

// This test confirms that the callback correctly returns whether collisions
// exist. The pair of geometries (A, B) are created such that they collide.
// Geometry C is created like geometry B but translated beyond any of the
// existing box dimensions such that the pair (A, C) do not collide.
//
// Simplified 2D representation:
//
//          A
//    ┏━━━┓
//    ┃   ┃
// ┌──╂───╂──┐ B
// │  ┃   ┃  │
// │  ┃   ┃  │
// └──╂───╂──┘
//    ┃   ┃
//    ┗━━━┛
//                  ┌┄┄┄┄┄┄┄┄┐ C
//                  ┆        ┆
//                  ┆        ┆
//                  └┄┄┄┄┄┄┄┄┘
//
TYPED_TEST(CollisionsExistCallbackTest, Exist) {
  using Backend = TypeParam;
  CollisionFilter collision_filter;

  const EncodedData data_A(GeometryId::get_new_id(), true);
  const EncodedData data_B(GeometryId::get_new_id(), true);
  const EncodedData data_C(GeometryId::get_new_id(), true);
  collision_filter.AddGeometry(data_A.id(), /* is_anchored = */ false);
  collision_filter.AddGeometry(data_B.id(), /* is_anchored = */ false);
  collision_filter.AddGeometry(data_C.id(), /* is_anchored = */ false);

  typename Backend::Object box_A(
      make_shared<typename Backend::Box>(0.25, 0.3, 0.4));
  data_A.write_to<Backend>(&box_A);
  typename Backend::Object box_B(
      make_shared<typename Backend::Box>(0.4, 0.3, 0.2));
  data_B.write_to<Backend>(&box_B);
  typename Backend::Object box_C(
      make_shared<typename Backend::Box>(0.4, 0.3, 0.2));
  box_C.setTranslation(Vector3<double>(1., 1., 1.));
  data_C.write_to<Backend>(&box_C);

  CallbackData<Backend> data(&collision_filter);
  Callback<Backend>(&box_A, &box_B, &data);
  EXPECT_TRUE(data.collisions_exist);

  Callback<Backend>(&box_A, &box_C, &data);
  EXPECT_FALSE(data.collisions_exist);
}

// This test verifies that the broad-phase callback respects filtering by
// creating a pair of geometries (A, B) that are in collision, then checking
// that they no longer collide once filtered out.
//
// Simplified 2D representation:
//
//          A
//    ┏━━━┓
//    ┃   ┃
// ┌──╂───╂──┐ B
// │  ┃   ┃  │
// │  ┃   ┃  │
// └──╂───╂──┘
//    ┃   ┃
//    ┗━━━┛
//
TYPED_TEST(CollisionsExistCallbackTest, RespectsCollisionFilter) {
  using Backend = TypeParam;
  CollisionFilter collision_filter;

  EncodedData data_A(GeometryId::get_new_id(), true);
  EncodedData data_B(GeometryId::get_new_id(), true);
  collision_filter.AddGeometry(data_A.id(), /* is_anchored = */ false);
  collision_filter.AddGeometry(data_B.id(), /* is_anchored = */ false);

  typename Backend::Object box_A(
      make_shared<typename Backend::Box>(0.25, 0.3, 0.4));
  data_A.write_to<Backend>(&box_A);
  typename Backend::Object box_B(
      make_shared<typename Backend::Box>(0.4, 0.3, 0.2));
  data_B.write_to<Backend>(&box_B);

  // Make sure the pair collide.
  CallbackData<Backend> data_before(&collision_filter);
  Callback<Backend>(&box_A, &box_B, &data_before);
  EXPECT_TRUE(data_before.collisions_exist);

  // Filter the pair (A, B); we'll put the ids in a set and simply return that
  // set for the extract ids function.
  std::unordered_set<GeometryId> ids{data_A.id(), data_B.id()};
  CollisionFilter::ExtractIds extract = [&ids](const GeometrySet&,
                                               CollisionFilterScope) {
    return ids;
  };
  collision_filter.Apply(CollisionFilterDeclaration().ExcludeWithin(
                             GeometrySet{data_A.id(), data_B.id()}),
                         extract, false /* is_invariant */);

  // Make sure the pair no longer collides.
  CallbackData<Backend> data_after(&collision_filter);
  Callback<Backend>(&box_A, &box_B, &data_after);
  EXPECT_FALSE(data_after.collisions_exist);
}

// Regression test for #25411: far from the origin, the result must match the
// result near the origin.
TYPED_TEST(CollisionsExistCallbackTest, FarFromOrigin) {
  using Backend = TypeParam;
  const math::RotationMatrixd R_WA(
      Eigen::AngleAxisd(M_PI / 5, Eigen::Vector3d(1, 2, 3).normalized()));
  const math::RotationMatrixd R_WB(
      Eigen::AngleAxisd(M_PI / 3, Eigen::Vector3d(-2, 1, 1).normalized()));
  const Ellipsoid ellipsoid(0.05, 0.08, 0.03);
  auto collides = [&](const Eigen::Vector3d& p_WAo,
                      const Eigen::Vector3d& p_AoBo_W) {
    const GeometryId id_A = GeometryId::get_new_id();
    const GeometryId id_B = GeometryId::get_new_id();
    CollisionFilter collision_filter;
    collision_filter.AddGeometry(id_A, /* is_anchored = */ false);
    collision_filter.AddGeometry(id_B, /* is_anchored = */ false);
    const std::unique_ptr<typename Backend::Object> obj_A =
        MakeBackendObject<Backend>(ellipsoid, id_A, /* is_dynamic= */ true,
                                   math::RigidTransformd(R_WA, p_WAo));
    const std::unique_ptr<typename Backend::Object> obj_B =
        MakeBackendObject<Backend>(
            ellipsoid, id_B, /* is_dynamic= */ true,
            math::RigidTransformd(R_WB, p_WAo + p_AoBo_W));
    CallbackData<Backend> data(&collision_filter);
    Callback<Backend>(obj_A.get(), obj_B.get(), &data);
    return data.collisions_exist;
  };
  const Eigen::Vector3d p_WAo_far(43153267287168.49, 88179500725778.06,
                                  -33953729409742.08);
  // B is offset by amounts that are exactly representable at p_WAo_far. They
  // range from overlapping to separated, with many pairs close to touching.
  const int kNumSteps = 8;
  int num_collisions = 0;
  for (int i = 0; i < kNumSteps; ++i) {
    for (int j = 0; j < kNumSteps; ++j) {
      const Eigen::Vector3d p_AoBo_W(i / 64.0, j / 64.0, 0);
      SCOPED_TRACE(fmt::format("i = {}, j = {}", i, j));
      const bool at_origin = collides(Eigen::Vector3d::Zero(), p_AoBo_W);
      EXPECT_EQ(collides(p_WAo_far, p_AoBo_W), at_origin);
      num_collisions += at_origin;
    }
  }
  EXPECT_GT(num_collisions, 0);
  EXPECT_LT(num_collisions, kNumSteps * kNumSteps);
}

}  // namespace
}  // namespace has_collisions
}  // namespace internal
}  // namespace geometry
}  // namespace drake
