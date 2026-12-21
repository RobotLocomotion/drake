#include "drake/multibody/inverse_kinematics/satisfy_multibody_plant_constraints.h"

#include <memory>
#include <optional>

#include "drake/common/drake_assert.h"
#include "drake/multibody/inverse_kinematics/add_multibody_plant_constraints.h"
#include "drake/solvers/get_program_type.h"
#include "drake/solvers/mathematical_program.h"
#include "drake/solvers/solve.h"

namespace drake {
namespace multibody {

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
  DRAKE_THROW_UNLESS(plant.is_finalized());
  DRAKE_THROW_UNLESS(plant_context != nullptr);
  plant.ValidateContext(*plant_context);
  const VectorXd q_start = plant.GetPositions(*plant_context);

  MathematicalProgram prog;
  const VectorXDecisionVariable q =
      prog.NewContinuousVariables(plant.num_positions(), "q");
  // Start the search at q_start with every joint moved within its limits.
  // AddMultibodyPlantConstraints() then changes the initial guess for each
  // locked joint to where it is held, and for each quaternion to its normalized
  // value.
  prog.SetInitialGuess(q, q_start.cwiseMax(plant.GetPositionLowerLimits())
                              .cwiseMin(plant.GetPositionUpperLimits()));
  // The program doesn't outlive this function, so it need not share ownership
  // of the plant.
  AddMultibodyPlantConstraints(
      std::shared_ptr<const MultibodyPlant<double>>(
          /* managed object = */ std::shared_ptr<void>{},
          /* stored pointer = */ &plant),
      q, &prog, plant_context);
  // Measure nearness from that initial guess. A locked joint can't move, so its
  // term in the cost is constant.
  const VectorXd q_from = prog.GetInitialGuess(q);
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
  // But if every constraint is linear, the program is convex, and a solver for
  // that reports no such positions on failure (it may report a certificate of
  // infeasibility, or a placeholder), and a solver that gives up without
  // reporting any positions reports NaN. In those cases, restore q_start.
  const VectorXd q_end = result.GetSolution(q);
  const bool keep_q_end =
      result.is_success() ||
      (solvers::GetProgramType(prog) == solvers::ProgramType::kNLP &&
       q_end.allFinite());
  plant.SetPositions(plant_context, keep_q_end ? q_end : q_start);
  return result;
}

}  // namespace multibody
}  // namespace drake
