/* clang-format off to disable clang-format-includes */
#include "drake/solvers/mosek_solver.h"
/* clang-format on */

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <string>

#include "drake/common/never_destroyed.h"
#include "drake/solvers/aggregate_costs_constraints.h"
#include "drake/solvers/mathematical_program.h"

namespace drake {
namespace solvers {

MosekSolver::MosekSolver()
    : SolverBase(id(), &is_available, &is_enabled, &ProgramAttributesSatisfied,
                 &UnsatisfiedProgramAttributes) {}

MosekSolver::~MosekSolver() = default;

SolverId MosekSolver::id() {
  static const never_destroyed<SolverId> singleton{"MOSEK"};
  return singleton.access();
}

bool MosekSolver::has_license_file() {
  const char* moseklm_license_file = std::getenv("MOSEKLM_LICENSE_FILE");
  return ((moseklm_license_file != nullptr) &&
          (std::strlen(moseklm_license_file) > 0));
}

namespace {
// If the program is compatible with this solver, returns true and clears the
// explanation.  Otherwise, returns false and sets the explanation.  In either
// case, the explanation can be nullptr in which case it is ignored.
bool CheckAttributes(const MathematicalProgram& prog,
                     std::string* explanation) {
  // MOSEK cannot combine integer and semidefinite variables. Drake lowers
  // 1x1 and 2x2 blocks to linear and rotated cone constraints, respectively.
  if (prog.required_capabilities().contains(
          ProgramAttribute::kBinaryVariable)) {
    const auto needs_sdp = [](const auto& binding) {
      return binding.evaluator()->matrix_rows() > 2;
    };
    const auto& psd = prog.positive_semidefinite_constraints();
    const auto& lmi = prog.linear_matrix_inequality_constraints();
    if (std::any_of(psd.begin(), psd.end(), needs_sdp) ||
        std::any_of(lmi.begin(), lmi.end(), needs_sdp)) {
      if (explanation != nullptr) {
        *explanation =
            "Mosek does not support mixed-integer semidefinite programs.";
      }
      return false;
    }
  }
  static const never_destroyed<ProgramAttributes> solver_capabilities(
      std::initializer_list<ProgramAttribute>{
          ProgramAttribute::kLinearEqualityConstraint,
          ProgramAttribute::kLinearConstraint,
          ProgramAttribute::kQuadraticConstraint,
          ProgramAttribute::kLorentzConeConstraint,
          ProgramAttribute::kRotatedLorentzConeConstraint,
          ProgramAttribute::kPositiveSemidefiniteConstraint,
          ProgramAttribute::kExponentialConeConstraint,
          ProgramAttribute::kLinearCost, ProgramAttribute::kQuadraticCost,
          ProgramAttribute::kL2NormCost, ProgramAttribute::kBinaryVariable});
  return internal::CheckConvexSolverAttributes(
      prog, solver_capabilities.access(), "MosekSolver", explanation);
}
}  // namespace

bool MosekSolver::ProgramAttributesSatisfied(const MathematicalProgram& prog) {
  return CheckAttributes(prog, nullptr);
}

std::string MosekSolver::UnsatisfiedProgramAttributes(
    const MathematicalProgram& prog) {
  std::string explanation;
  CheckAttributes(prog, &explanation);
  return explanation;
}

}  // namespace solvers
}  // namespace drake
