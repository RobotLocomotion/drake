#include "drake/multibody/inverse_kinematics/satisfy_multibody_plant_constraints.h"

#include <memory>
#include <optional>

#include "drake/common/drake_throw.h"
#include "drake/multibody/inverse_kinematics/add_multibody_plant_constraints.h"
#include "drake/multibody/tree/quaternion_floating_joint.h"
#include "drake/solvers/mathematical_program.h"
#include "drake/solvers/solve.h"

namespace drake {
namespace multibody {

using Eigen::Vector4d;
using Eigen::VectorXd;
using solvers::MathematicalProgram;
using solvers::MathematicalProgramResult;
using solvers::SolverOptions;
using solvers::VectorXDecisionVariable;

MathematicalProgramResult SatisfyMultibodyPlantConstraints(
    const MultibodyPlant<double>& plant,
    systems::Context<double>* plant_context,
    const solvers::SolverInterface* solver,
    const SolverOptions* solver_options) {
  DRAKE_THROW_UNLESS(plant_context != nullptr);
  plant.ValidateContext(*plant_context);
  const VectorXd q_start = plant.GetPositions(*plant_context);

  // Measure from q_start with every joint moved within its limits and every
  // quaternion normalized. Moving a locked joint changes nothing, because it
  // is held where it is, so its term in the cost is constant.
  VectorXd q_from = q_start.cwiseMax(plant.GetPositionLowerLimits())
                        .cwiseMin(plant.GetPositionUpperLimits());
  for (JointIndex index : plant.GetJointIndices()) {
    const Joint<double>& joint = plant.get_joint(index);
    if (joint.type_name() == QuaternionFloatingJoint<double>::kTypeName) {
      auto quaternion = q_from.segment<4>(joint.position_start());
      // Unlike normalized(), stableNormalized() also works for a quaternion
      // whose squared norm would overflow or underflow.
      quaternion = quaternion.cwiseAbs().maxCoeff() > 0
                       ? quaternion.stableNormalized()
                       : Vector4d(1, 0, 0, 0);  // Drake's order, not Eigen's.
    }
  }

  MathematicalProgram prog;
  const VectorXDecisionVariable q =
      prog.NewContinuousVariables(plant.num_positions(), "q");
  // Start the search at q_from. AddMultibodyPlantConstraints() then sets the
  // initial guess for each locked joint to where it is held.
  prog.SetInitialGuess(q, q_from);
  // The program doesn't outlive this function, so it need not share ownership
  // of the plant.
  AddMultibodyPlantConstraints(
      std::shared_ptr<const MultibodyPlant<double>>(
          /* managed object = */ std::shared_ptr<void>{},
          /* stored pointer = */ &plant),
      q, &prog, plant_context);
  prog.AddQuadraticErrorCost(1.0, q_from, q);

  std::optional<SolverOptions> options;
  if (solver_options != nullptr) {
    options = *solver_options;
  }
  MathematicalProgramResult result;
  if (solver != nullptr) {
    solver->Solve(prog, std::nullopt, options, &result);
  } else {
    result = solvers::Solve(prog, std::nullopt, options);
  }
  // The constraints are evaluated using `plant_context`, so it holds whatever
  // positions the solver tried last. Set it to where the solver finished, even
  // if it failed, since that can show which constraints couldn't be satisfied.
  // A solver that gives up without reporting any positions reports NaN, though,
  // and then the starting positions are restored.
  const VectorXd q_end = result.GetSolution(q);
  plant.SetPositions(plant_context, q_end.allFinite() ? q_end : q_start);
  return result;
}

}  // namespace multibody
}  // namespace drake
