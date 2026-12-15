#pragma once

#include <memory>
#include <optional>
#include <vector>

#include "drake/multibody/plant/multibody_plant.h"
#include "drake/solvers/mathematical_program.h"

namespace drake {
namespace multibody {

/** For all kinematic constraints associated with `plant`, adds a corresponding
solver::Constraint to `prog`, using decision variables `q` to represent the
generalized positions of the plant.

Adds joint limits constraints, unit quaternion constraints, and constraints for
any locked joints (via Joint::Lock()). Note that you must pass a valid
`plant_context` to use joint locking. A locked joint is held at its position in
`plant_context`, even if that is outside its limits, except that a quaternion is
held at its normalized value. This also sets the initial guess in `prog` for the
positions of each locked joint, and for each quaternion (to the normalized
quaternion in `plant_context`, or to the identity if there is no
`plant_context` or that quaternion is zero).

Adds constraints for coupler, distance, ball, weld, and tendon constraints. For
a distance or tendon constraint with infinite stiffness, it is implemented here
as a hard kinematic constraint; if the constraint has a finite stiffness, then
no kinematic constraint is imposed based on it. A constraint that is inactive in
`plant_context` (see MultibodyPlant::SetConstraintActiveStatus()) is not
imposed. Without a `plant_context`, every constraint counts as active, but
ball, weld, and distance constraints can't be imposed at all.

Weld and ball constraints are imposed within a small tolerance rather than
exactly. Translations are kept to ±`position_tolerance` meters and orientation
angles kept to ±`angle_tolerance` radians. If `angle_tolerance` is not given,
it is the same number as `position_tolerance` (you can think of that as
treating 1 meter as the characteristic length of the model, as is reasonable
for robots.) The default tolerance is smaller than
the default feasibility tolerances of IPOPT, NLopt, and SNOPT, so the
constraints are still met as well as those solvers promise, though a solver may
meet an exact equality more precisely. Zero tolerances impose these
constraints exactly. Distance constraints are always imposed exactly.

To move the positions in a context to the nearest configuration that satisfies
all of these constraints, for example to assemble a model with kinematic loops
before simulating it, you can use SatisfyMultibodyPlantConstraints(), which
sets up and solves that program for you.

@see AddUnitQuaternionConstraintOnPlant() for the unit quaternion constraints.
@see SatisfyMultibodyPlantConstraints() to assemble a plant.

@pre plant.is_finalized() == true.
@throws std::exception if `plant` has constraints registered that are not yet
supported by this method.
@throws std::exception if `prog` is nullptr.
@throws std::exception if `plant_context` is nullptr and one of the
MultibodyPlant constraints requires it. (unit quaternion, coupler, and tendon
constraints do not).
@throws std::exception if `position_tolerance` or `angle_tolerance` is negative
or NaN.

@ingroup planning_kinematics */
std::vector<solvers::Binding<solvers::Constraint>> AddMultibodyPlantConstraints(
    const std::shared_ptr<const MultibodyPlant<double>>& plant,
    const solvers::VectorXDecisionVariable& q,
    solvers::MathematicalProgram* prog,
    systems::Context<double>* plant_context = nullptr,
    double position_tolerance = 1e-8,
    std::optional<double> angle_tolerance = std::nullopt);

}  // namespace multibody
}  // namespace drake
