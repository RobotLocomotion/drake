/* clang-format off to disable clang-format-includes */
#include "drake/solvers/scip_solver.h"
/* clang-format on */

#include <stdexcept>

namespace drake {
namespace solvers {

bool ScipSolver::is_available() {
  return false;
}

void ScipSolver::DoSolve2(const MathematicalProgram&, const Eigen::VectorXd&,
                          internal::SpecificOptions*,
                          MathematicalProgramResult*) const {
  throw std::runtime_error(
      "The SCIP bindings were not compiled.  You'll need to use a different "
      "solver.");
}

}  // namespace solvers
}  // namespace drake
