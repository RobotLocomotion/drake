#include "drake/bindings/generated_docstrings/solvers.h"
#include "drake/bindings/pydrake/common/value_pybind.h"
#include "drake/bindings/pydrake/pydrake_pybind.h"
#include "drake/bindings/pydrake/solvers/solvers_py.h"
#include "drake/solvers/scip_solver.h"

namespace drake {
namespace pydrake {
namespace internal {

void DefineSolversScip(py::module_ m) {
  // NOLINTNEXTLINE(build/namespaces): Emulate placement in namespace.
  using namespace drake::solvers;
  constexpr auto& doc = pydrake_doc_solvers.drake.solvers;

  class_<ScipSolver, SolverInterface>(m, "ScipSolver", doc.ScipSolver.doc)
      .def(py::init<>(), doc.ScipSolver.ctor.doc)
      .def_static("id", &ScipSolver::id, doc.ScipSolver.id.doc);

  class_<ScipSolverDetails>(m, "ScipSolverDetails", doc.ScipSolverDetails.doc)
      .def_ro("status", &ScipSolverDetails::status,
          doc.ScipSolverDetails.status.doc)
      .def_ro("solve_time", &ScipSolverDetails::solve_time,
          doc.ScipSolverDetails.solve_time.doc)
      .def_ro("objective_bound", &ScipSolverDetails::objective_bound,
          doc.ScipSolverDetails.objective_bound.doc)
      .def_ro("clarabel_solves", &ScipSolverDetails::clarabel_solves,
          doc.ScipSolverDetails.clarabel_solves.doc)
      .def_ro("clarabel_cuts", &ScipSolverDetails::clarabel_cuts,
          doc.ScipSolverDetails.clarabel_cuts.doc);
  AddValueInstantiation<ScipSolverDetails>(m);
}

}  // namespace internal
}  // namespace pydrake
}  // namespace drake
