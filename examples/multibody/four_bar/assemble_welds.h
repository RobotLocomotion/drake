#pragma once

#include "drake/multibody/plant/multibody_plant.h"
#include "drake/solvers/mathematical_program_result.h"
#include "drake/systems/framework/context.h"

namespace drake {
namespace examples {
namespace multibody {
namespace four_bar {

/** Assembles a model whose weld constraints may not yet be satisfied, by moving
the generalized positions q in `plant_context` to a configuration at which every
active weld constraint in `plant` is satisfied and every joint is within its
position limits. That includes the welds that Finalize() adds to close
kinematic loops, as well as any you added yourself.

@warning Only weld constraints are satisfied. Active constraints of any other
kind (coupler, distance, ball, or tendon) are ignored, with a logged warning, so
the assembled configuration may violate them.

Any joint that starts outside its limits is first moved to the limit it
violates, and any quaternion is normalized. From there, this finds the nearest
configuration (the smallest sum of squared changes to q) that satisfies the
welds, with locked joints held where they are, the other joints kept within
their limits, and quaternions kept unit length.

A mechanism with kinematic loops can usually be assembled in more than one way.
This function finds the way nearest the starting configuration, so describe
your model so that it starts near the configuration you intend. It searches
from there with IPOPT, always, because from a start far from assembled,
different solvers can find different assemblies.

Each weld is imposed by holding three points fixed to one of its frames within
`tolerance` meters, in each coordinate, of where they belong on the other
frame. Points elsewhere on the welded links, such as a joint at the far end of
one, can be off by a few times `tolerance`. Also, a solver reports success once
it meets its constraints to within its own feasibility tolerance, so a
`tolerance` much tighter than the solver's may not be met.

Returns the solver's result. On success, `plant_context` holds the assembled
configuration; on failure, its positions are left as they were.

Nothing here is specific to the four-bar linkage, so you can adapt this function
for your own models. If they need other kinds of constraint satisfied, you can
add those to the optimization in the same way that it adds the welds. Be aware
that it uses MultibodyPlant::get_weld_constraint_specs() and
MultibodyPlant::graph(), which are marked "(Internal use only)" and so can
change without deprecation.

@throws std::exception unless `tolerance` is positive.
@throws std::exception if Drake was built without IPOPT. */
solvers::MathematicalProgramResult AssembleWelds(
    const drake::multibody::MultibodyPlant<double>& plant,
    systems::Context<double>* plant_context, double tolerance = 1.0e-6);

}  // namespace four_bar
}  // namespace multibody
}  // namespace examples
}  // namespace drake
