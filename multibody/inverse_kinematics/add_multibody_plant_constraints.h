#pragma once

#include <memory>
#include <optional>
#include <vector>

#include "drake/multibody/plant/multibody_plant.h"
#include "drake/solvers/mathematical_program.h"

namespace drake {
namespace multibody {

/** For all kinematic constraints associated with `plant` adds a corresponding
solver::Constraint to `prog`, using decision variables `q` to represent the
generalized positions of the plant.

Adds joint limits constraints, unit quaternion constraints, and constraints for
any locked joints (via Joint::Lock()). Note that you must pass a valid
`plant_context` to use joint locking. A locked joint is held at its position in
`plant_context`, even if that is outside its limits. This also sets the initial
guess in `prog` for the positions of each locked joint, and for each unlocked
quaternion (to the normalized quaternion in `plant_context`, or to the identity
if there is no `plant_context`).

Adds constraints for coupler, distance, ball, weld, and tendon constraints. For
a distance or tendon constraint with infinite stiffness, it is implemented here
as a hard kinematic constraint (i.e., d(q) == d₀, or lₗ ≤ aᵀq + offset ≤ lᵤ for
a tendon; see MultibodyPlant::AddTendonConstraint()), instead of a soft
"spring" force; if the constraint has a finite stiffness, then no kinematic
constraint is imposed based on it. Each weld constraint is imposed as a
PositionConstraint plus an OrientationVectorConstraint, which together require
the two welded frames to coincide. A constraint that is inactive in
`plant_context` (see MultibodyPlant::SetConstraintActiveStatus()) is not
imposed. Without a `plant_context`, every constraint counts as active, but
ball, weld, and distance constraints can't be imposed at all (see the @throws
below).

Weld and ball constraints are imposed within a small tolerance rather than
exactly. A weld holds frame P on body A coincident with frame Q on body B. Each
coordinate of the position of Q relative to P is kept within
±`position_tolerance` meters, along P's axes for a weld and along A's axes for
a ball (whose P has no orientation of its own). Each component of a weld's
orientation error, the Euler vector of R_PQ (see OrientationVectorConstraint),
is kept within ±`angle_tolerance` radians; it has the same components along
P's axes as along Q's. If `angle_tolerance` is not given, it is the same number
as `position_tolerance`, which treats 1 meter as the characteristic length of
the model, as is reasonable for robots. Some of these equations are always
redundant (for example, a weld that closes a planar loop imposes at most three
independent conditions, not six), and solvers handle redundant inequalities
much better than redundant equalities; IPOPT, for one, refuses any problem with
more equality constraints than unknowns. The default tolerance is smaller than
the default feasibility tolerances of IPOPT, NLopt, and SNOPT, so the
constraints are still met as well as those solvers promise, though a solver may
meet an exact equality more precisely. Zero tolerances impose these
constraints exactly.

Distance constraints are always imposed exactly. PointToPointDistanceConstraint
bounds the squared distance, and with a tolerance band on it, IPOPT's own
relaxation of inequality bounds loosens a short distance badly: a 1 mm distance
was met only to 5e-6 m.

@see AddUnitQuaternionConstraintOnPlant() for the unit quaternion constraints.

@pre plant.is_finalized() == true.
@throws std::exception if `plant` has constraints registered that are not yet
supported by this method.
@throws std::exception if `prog` is nullptr.
@throws std::exception if `plant_context` is nullptr and one of the
MultibodyPlant constraints requires it. (unit quaternion, coupler, and tendon
constraints do not).
@throws std::exception if `position_tolerance` or `angle_tolerance` is negative
or NaN.
*/
std::vector<solvers::Binding<solvers::Constraint>> AddMultibodyPlantConstraints(
    const std::shared_ptr<const MultibodyPlant<double>>& plant,
    const solvers::VectorXDecisionVariable& q,
    solvers::MathematicalProgram* prog,
    systems::Context<double>* plant_context = nullptr,
    double position_tolerance = 1e-8,
    std::optional<double> angle_tolerance = std::nullopt);

}  // namespace multibody
}  // namespace drake
