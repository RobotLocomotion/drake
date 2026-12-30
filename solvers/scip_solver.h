#pragma once

#include <string>

#include "drake/common/drake_copyable.h"
#include "drake/solvers/solver_base.h"

namespace drake {
namespace solvers {

/** Statistics available via MathematicalProgramResult::get_solver_details()
after ScipSolver::Solve(). */
struct ScipSolverDetails {
  /** SCIP's termination status name. */
  std::string status;
  /** Time spent solving, in seconds. */
  double solve_time{};
  /** Best lower bound on the objective at termination. */
  double objective_bound{};
};

/** An interface to [SCIP](https://www.scipopt.org/) for mixed-integer convex
optimization. Supports binary and continuous variables, linear and convex
quadratic costs and constraints, L2 norm costs, Lorentz and rotated Lorentz
cones, positive semidefinite constraints and linear matrix inequalities.
Dual solutions and variable scaling are unsupported.

For semidefinite constraints Drake uses
[SCIP-SDP](https://github.com/scipopt/SCIP-SDP) with LP outer approximation. The
plugin adds cutting planes that separate violated semidefinite constraints. SDP
relaxations are disabled.

SCIP is built with SoPlex for LP relaxations. To disable it, use the Bazel flag
`--//tools/flags:with_scip=false` or the CMake option `-DWITH_SCIP=OFF`.

Use SCIP parameter names in SolverOptions, e.g., `limits/time` (double,
seconds) or `limits/nodes` (int). Pass Boolean values as 0 or 1 and character
values as single-character strings. Reaching a time, node, primal, or dual
limit returns SolutionResult::kIterationLimit and the best feasible solution,
if any.
Reaching a requested gap tolerance counts as SolutionResult::kSolutionFound.
*/
class ScipSolver final : public SolverBase {
 public:
  DRAKE_NO_COPY_NO_MOVE_NO_ASSIGN(ScipSolver);

  using Details = ScipSolverDetails;

  ScipSolver();
  ~ScipSolver() final;

  /** @name Static versions of the instance methods with similar names. */
  //@{
  static SolverId id();
  static bool is_available();
  static bool is_enabled();
  static bool ProgramAttributesSatisfied(const MathematicalProgram&);
  static std::string UnsatisfiedProgramAttributes(const MathematicalProgram&);
  //@}

  using SolverBase::Solve;

 private:
  void DoSolve2(const MathematicalProgram&, const Eigen::VectorXd&,
                internal::SpecificOptions*,
                MathematicalProgramResult*) const final;
};

}  // namespace solvers
}  // namespace drake
