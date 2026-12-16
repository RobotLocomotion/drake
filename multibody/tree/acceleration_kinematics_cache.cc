#include "drake/multibody/tree/acceleration_kinematics_cache.h"

#include <limits>

namespace drake {
namespace multibody {
namespace internal {

template <typename T>
AccelerationKinematicsCache<T>::AccelerationKinematicsCache(
    const SpanningForest& forest) {
  Allocate(forest);

  // Anchored Mobods (World and every Mobod welded to it, directly or
  // indirectly) and all the Links that follow them have zero acceleration
  // forever. That includes every Link that is welded to World, whether or not
  // it was fused. The anchored Mobods are the 0th WeldedMobods group.
  const std::vector<MobodIndex>& anchored_mobods =
      forest.welded_mobods(WeldedMobodsIndex(0));
  DRAKE_DEMAND(anchored_mobods[0] == world_mobod_index());
  for (MobodIndex mobod_index : anchored_mobods) {
    A_WB_pool_[mobod_index].SetZero();
    for (LinkOrdinal link_ordinal :
         forest.mobods(mobod_index).follower_link_ordinals()) {
      A_WL_pool_[link_ordinal].SetZero();
    }
  }
}

template <typename T>
void AccelerationKinematicsCache<T>::SetToZero() {
  for (SpatialAcceleration<T>& acc : A_WB_pool_) acc.SetZero();
  for (SpatialAcceleration<T>& acc : A_WL_pool_) acc.SetZero();
  vdot_.setZero();
}

template <typename T>
void AccelerationKinematicsCache<T>::Allocate(const SpanningForest& forest) {
  A_WB_pool_.resize(forest.num_mobods(), SpatialAcceleration<T>::NaN());
  A_WL_pool_.resize(forest.num_links(), SpatialAcceleration<T>::NaN());
  vdot_ = VectorX<T>::Constant(forest.num_velocities(),
                               std::numeric_limits<double>::quiet_NaN());
}

}  // namespace internal
}  // namespace multibody
}  // namespace drake

DRAKE_DEFINE_CLASS_TEMPLATE_INSTANTIATIONS_ON_DEFAULT_SCALARS(
    class ::drake::multibody::internal::AccelerationKinematicsCache);
