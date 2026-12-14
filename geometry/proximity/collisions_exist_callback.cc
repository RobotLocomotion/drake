#include "drake/geometry/proximity/collisions_exist_callback.h"

#include "drake/common/drake_assert.h"
#include "drake/geometry/proximity/fcl_backend.h"
#include "drake/geometry/proximity/proximity_utilities.h"

namespace drake {
namespace geometry {
namespace internal {
namespace has_collisions {

CallbackData::CallbackData(const CollisionFilter* collision_filter_in)
    : collision_filter(*collision_filter_in) {
  DRAKE_DEMAND(collision_filter_in != nullptr);
  request.num_max_contacts = 1;
  request.enable_contact = false;
  // NOTE: As of 5/1/2018 the GJK implementation of Libccd appears to be
  // superior to FCL's "independent" implementation. Furthermore, libccd
  // appears to behave badly if its gjk tolerance is much tighter than
  // 2e-12. Until this changes, we explicitly specify these parameters rather
  // than relying on FCL's defaults.
  request.gjk_tolerance = 2e-12;
  request.gjk_solver_type = fcl::GJKSolverType::GST_LIBCCD;
}

bool Callback(fcl::CollisionObjectd* object_A_ptr,
              fcl::CollisionObjectd* object_B_ptr, void* callback_data) {
  auto& data = *static_cast<CallbackData*>(callback_data);

  const auto encoding_a = EncodedData::read_from<FclBackend>(*object_A_ptr);
  const auto encoding_b = EncodedData::read_from<FclBackend>(*object_B_ptr);

  const bool can_collide =
      data.collision_filter.CanCollideWith(encoding_a.id(), encoding_b.id());
  if (!can_collide) return false;

  // Unpack the callback data.
  const fcl::CollisionRequestd& request = data.request;

  // This callback only works for a single contact, this confirms a request
  // hasn't been made for more contacts.
  DRAKE_ASSERT(request.num_max_contacts == 1);

  // Frame S is W shifted to Ao. For nearby shapes far from Wo, this keeps
  // FCL's coordinates small (#25411). We edit FCL's transforms directly, since
  // converting to RigidTransform and back is slow compared to this query.
  const fcl::Transform3d& X_WA = object_A_ptr->getTransform();
  const fcl::Transform3d& X_WB = object_B_ptr->getTransform();
  fcl::Transform3d X_SA = X_WA;
  X_SA.translation().setZero();
  fcl::Transform3d X_SB = X_WB;
  X_SB.translation() -= X_WA.translation();
  fcl::CollisionResultd result;

  // Perform nearphase collision detection.
  fcl::collide(object_A_ptr->collisionGeometry().get(), X_SA,
               object_B_ptr->collisionGeometry().get(), X_SB, request, result);

  data.collisions_exist = result.isCollision();
  return data.collisions_exist;
}

}  // namespace has_collisions
}  // namespace internal
}  // namespace geometry
}  // namespace drake
