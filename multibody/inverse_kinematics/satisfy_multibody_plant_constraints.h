#pragma once

#include "drake/multibody/plant/multibody_plant.h"
#include "drake/solvers/mathematical_program_result.h"
#include "drake/solvers/solver_interface.h"
#include "drake/solvers/solver_options.h"
#include "drake/systems/framework/context.h"

namespace drake {
namespace multibody {

/** Performs "assembly" by finding joint coordinates that satisfy every
kinematic constraint that AddMultibodyPlantConstraints() imposes. That includes
the weld constraints that MultibodyPlant::Finalize() adds to close kinematic
loops, so a model can be defined unassembled and then assembled this way before
it is simulated.

We look for the nearest feasible configuration from the starting configuration
in the given `plant_context`. ("Nearest" is in a least-squares sense over
the joint coordinates q.) There are two adjustments: an unlocked joint that is
outside its position limits counts as starting at the limit it violates, and
each quaternion is normalized (or replaced by the identity if it is zero).
Locked joints are held as AddMultibodyPlantConstraints() describes.

The search is local. A mechanism with kinematic loops can usually be assembled
in more than one way. From a far-away start, the solver may
find one that isn't the nearest. Which one it finds can then depend on the
solver, and different builds of Drake may have different default solvers.
To get the same assembly in every build of Drake, specify `solver`.
A solver reports success once it meets the constraints to within its own
feasibility tolerance, which you can change with `solver_options`. Weld and
ball constraints are imposed to within the default tolerances of
AddMultibodyPlantConstraints(), 1e-8 meters and 1e-8 radians. Those are smaller
than the default feasibility tolerances of the solvers that can impose them, so
with those solvers' default settings, it is their tolerance that decides how
closely these constraints are met.

If the solver fails, `plant_context` is left holding the configuration at which
the solver stopped, when possible (see `plant_context` below). Visualizing
that configuration can help you debug a model that won't assemble, because it
often shows which constraints couldn't be satisfied; typically some of them
conflict with each other, or with a locked joint or a joint limit. You may find
it helpful to perform a difficult assembly in stages, first with some joints
locked or constraints disabled.

@param[in] plant The plant to be assembled.
@param[in,out] plant_context On entry, the starting configuration, along with
  which joints are locked and which constraints are active. On return, it
  holds the assembled configuration on success. On failure, it holds either
  the configuration at which the solver stopped (when the solver reports a
  usable one; see solvers::MathematicalProgramResult::GetSolution()) or the
  starting configuration.
@param[in] solver The solver to use. If null, Drake chooses one, as
  solvers::Solve() does.
@param[in] solver_options Options for the solver, or null to use its defaults.
@returns The solver's result.

@throws std::exception if `plant` is not finalized.
@throws std::exception if `plant_context` is null or is not a context for
  `plant`.
@throws std::exception if `plant` has constraints that
  AddMultibodyPlantConstraints() does not support.
@throws std::exception if `solver` is unavailable or cannot solve this kind of
  program.

@see AddMultibodyPlantConstraints(), Joint::Lock()
@see MultibodyPlant::SetConstraintActiveStatus()

@ingroup planning_kinematics */
solvers::MathematicalProgramResult SatisfyMultibodyPlantConstraints(
    const MultibodyPlant<double>& plant,
    systems::Context<double>* plant_context,
    const solvers::SolverInterface* solver = nullptr,
    const solvers::SolverOptions* solver_options = nullptr);

}  // namespace multibody
}  // namespace drake
