#pragma once

#include "drake/common/drake_export.h"
#include "drake/geometry/geometry_ids.h"
#include "drake/geometry/proximity/collision_filter.h"

namespace drake {
namespace geometry {
namespace internal {
namespace has_collisions DRAKE_NO_EXPORT {

/* Supporting data for the collisions exist callback (see Callback below).
   It includes:
    - A collision filter instance.
    - A boolean of whether any collisions exist.
 */
template <typename Backend>
struct CallbackData {
  /* Constructs the fully-specified callback data. The values are as described
   in the class documentation. The parameters are all aliased in the data and
   must remain valid at least as long as the CallbackData instance.

   @param collision_filter_in     The collision filter system. Aliased.  */
  explicit CallbackData(const CollisionFilter* collision_filter_in);

  /* The collision filter system.  */
  const CollisionFilter& collision_filter;

  /* The parameters for the backend's object-object collision function.  */
  typename Backend::CollisionRequest request;

  /* The result of the collisions exist query.  */
  bool collisions_exist{false};
};

/* The callback function for computing if there is a collision.

 @param object_A_ptr    Pointer to the first object in the pair (the order has
                        no significance).
 @param object_B_ptr    Pointer to the second object in the pair (the order has
                        no significance).
 @param callback_data   Supporting data for whether collisions exist.
 @returns true if there is a collision so that the broadphase can terminate its
          process early.

 Backend appears only in a non-deduced context, so callers must name it
 explicitly, e.g., `Callback<FclBackend>`.  */
template <typename Backend>
bool Callback(typename Backend::Object* object_A_ptr,
              typename Backend::Object* object_B_ptr, void* callback_data);

// clang-format off
}  // namespace has_collisions
// clang-format on
}  // namespace internal
}  // namespace geometry
}  // namespace drake
