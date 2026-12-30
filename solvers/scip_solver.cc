#include "drake/solvers/scip_solver.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include <fmt/format.h>
#include <scip/scip.h>
#include <scip/scipdefplugins.h>

#include "drake/common/drake_copyable.h"
#include "drake/common/scope_exit.h"
#include "drake/common/text_logging.h"
#include "drake/solvers/aggregate_costs_constraints.h"
#include "drake/solvers/mathematical_program.h"
#include "drake/solvers/mathematical_program_result.h"
#include "drake/solvers/specific_options.h"

namespace drake {
namespace solvers {
namespace {

void Check(SCIP_RETCODE code) {
  if (code != SCIP_OKAY) {
    throw std::runtime_error(
        fmt::format("SCIP returned error code {}", static_cast<int>(code)));
  }
}

void SetOptions(SCIP* scip, internal::SpecificOptions* options) {
  // Don't install process-wide signal handlers during a solve.
  Check(SCIPsetBoolParam(scip, "misc/catchctrlc", false));
  options->Respell([&](const auto& common, auto*) {
    SCIPsetMessagehdlrQuiet(scip, !common.print_to_console);
    if (!common.print_file_name.empty()) {
      SCIPsetMessagehdlrLogfile(scip, common.print_file_name.c_str());
    }
  });
  auto type = [scip](const std::string& key) {
    SCIP_PARAM* param = SCIPgetParam(scip, key.c_str());
    if (param == nullptr) {
      throw std::invalid_argument("Unknown SCIP parameter: " + key);
    }
    return SCIPparamGetType(param);
  };
  auto check = [](const std::string& key, SCIP_RETCODE code) {
    if (code != SCIP_OKAY) {
      throw std::invalid_argument("Invalid value for SCIP parameter: " + key);
    }
  };
  options->CopyToCallbacks(
      [&](const std::string& key, double value) {
        check(key, type(key) == SCIP_PARAMTYPE_REAL
                       ? SCIPsetRealParam(scip, key.c_str(), value)
                       : SCIP_PARAMETERWRONGTYPE);
      },
      [&](const std::string& key, int value) {
        switch (type(key)) {
          case SCIP_PARAMTYPE_BOOL:
            check(key, (value == 0 || value == 1)
                           ? SCIPsetBoolParam(scip, key.c_str(), value)
                           : SCIP_PARAMETERWRONGVAL);
            break;
          case SCIP_PARAMTYPE_LONGINT:
            check(key, SCIPsetLongintParam(scip, key.c_str(), value));
            break;
          case SCIP_PARAMTYPE_INT:
            check(key, SCIPsetIntParam(scip, key.c_str(), value));
            break;
          default:
            check(key, SCIP_PARAMETERWRONGTYPE);
        }
      },
      [&](const std::string& key, const std::string& value) {
        if (type(key) == SCIP_PARAMTYPE_CHAR && value.size() == 1) {
          check(key, SCIPsetCharParam(scip, key.c_str(), value[0]));
        } else if (type(key) == SCIP_PARAMTYPE_STRING) {
          check(key, SCIPsetStringParam(scip, key.c_str(), value.c_str()));
        } else {
          check(key, SCIP_PARAMETERWRONGTYPE);
        }
      });
}

// SCIP owns the added variables and constraints. Release our reference once
// added, keeping borrowed pointers to variables in Drake decision order.
SCIP_VAR* AddVariable(SCIP* scip, double lb, double ub, double cost,
                      SCIP_VARTYPE type = SCIP_VARTYPE_CONTINUOUS) {
  SCIP_VAR* var{};
  const std::string name = fmt::format("x{}", SCIPgetNOrigVars(scip));
  Check(SCIPcreateVarBasic(scip, &var, name.c_str(), lb, ub, cost, type));
  ScopeExit release([&] {
    SCIPreleaseVar(scip, &var);
  });
  Check(SCIPaddVar(scip, var));
  return var;
}

void AddConstraint(SCIP* scip, SCIP_CONS* cons) {
  ScopeExit release([&] {
    SCIPreleaseCons(scip, &cons);
  });
  Check(SCIPaddCons(scip, cons));
}

double ToScipBound(SCIP* scip, double value) {
  return std::isinf(value) ? std::copysign(SCIPinfinity(scip), value) : value;
}

double FromScipBound(SCIP* scip, double value) {
  return SCIPisInfinity(scip, std::abs(value))
             ? std::copysign(std::numeric_limits<double>::infinity(), value)
             : value;
}

// Add lb <= A*x <= ub, or lb <= A*x - z <= ub when z is supplied.
void AddRows(SCIP* scip, const std::vector<SCIP_VAR*>& x,
             const std::vector<int>& indices,
             const Eigen::SparseMatrix<double>& A, const Eigen::VectorXd& lb,
             const Eigen::VectorXd& ub, const std::vector<SCIP_VAR*>& z = {}) {
  // SCIP takes one linear constraint at a time. Convert the column-major A
  // once so that each InnerIterator visits the nonzeros of one row.
  using Rows = Eigen::SparseMatrix<double, Eigen::RowMajor>;
  const Rows rows = A;
  std::vector<SCIP_VAR*> vars;
  std::vector<double> coeffs;
  for (int i = 0; i < rows.rows(); ++i) {
    vars.clear();
    coeffs.clear();
    for (Rows::InnerIterator it(rows, i); it; ++it) {
      vars.push_back(x[indices[it.col()]]);
      coeffs.push_back(it.value());
    }
    if (!z.empty()) {
      vars.push_back(z[i]);
      coeffs.push_back(-1);
    }
    SCIP_CONS* cons{};
    Check(SCIPcreateConsBasicLinear(scip, &cons, "", vars.size(), vars.data(),
                                    coeffs.data(), ToScipBound(scip, lb[i]),
                                    ToScipBound(scip, ub[i])));
    AddConstraint(scip, cons);
  }
}

// Keep the parallel arrays required by SCIP's quadratic API in sync.
class QuadraticTerms {
 public:
  DRAKE_NO_COPY_NO_MOVE_NO_ASSIGN(QuadraticTerms);
  QuadraticTerms() = default;

  void AddLinear(SCIP_VAR* var, double coefficient) {
    if (coefficient == 0) return;
    linear_.push_back(var);
    weights_.push_back(coefficient);
  }

  void AddQuadratic(SCIP_VAR* u, SCIP_VAR* v, double coefficient) {
    if (coefficient == 0) return;
    first_.push_back(u);
    second_.push_back(v);
    coefficients_.push_back(coefficient);
  }

  void AddConstraintTo(SCIP* scip, double lb, double ub) {
    SCIP_CONS* cons{};
    Check(SCIPcreateConsBasicQuadraticNonlinear(
        scip, &cons, "", linear_.size(), linear_.data(), weights_.data(),
        first_.size(), first_.data(), second_.data(), coefficients_.data(),
        ToScipBound(scip, lb), ToScipBound(scip, ub)));
    AddConstraint(scip, cons);
  }

 private:
  std::vector<SCIP_VAR*> linear_;
  std::vector<double> weights_;
  std::vector<SCIP_VAR*> first_;
  std::vector<SCIP_VAR*> second_;
  std::vector<double> coefficients_;
};

enum class Cone { kLorentz, kRotated, kNormCost };

// Introduce z = A*x + b. For a norm cost, introduce a separate epigraph
// variable t. For a cone constraint the leading entry (or pair) of z plays
// this role. The rotated cone requires both leading entries to be nonnegative.
void AddCone(SCIP* scip, const std::vector<SCIP_VAR*>& x,
             const std::vector<int>& indices,
             const Eigen::SparseMatrix<double>& A, const Eigen::VectorXd& b,
             Cone cone) {
  const double inf = SCIPinfinity(scip);
  const int head =
      cone == Cone::kNormCost ? 0 : (cone == Cone::kRotated ? 2 : 1);
  std::vector<SCIP_VAR*> z;
  for (int i = 0; i < A.rows(); ++i) {
    z.push_back(AddVariable(scip, i < head ? 0 : -inf, inf, 0));
    // Substituting a sum of other variables for z[i] can prevent SCIP
    // from recognizing the cone and generating its supporting hyperplanes.
    Check(SCIPmarkDoNotMultaggrVar(scip, z.back()));
  }
  const Eigen::VectorXd rhs = -b;
  AddRows(scip, x, indices, A, rhs, rhs, z);
  if (cone == Cone::kRotated) {
    // Drake uses z₀ z₁ >= ||z_tail||², with no factor of two.
    QuadraticTerms terms;
    terms.AddQuadratic(z[0], z[1], -1);
    for (int i = head; i < A.rows(); ++i) {
      terms.AddQuadratic(z[i], z[i], 1);
    }
    terms.AddConstraintTo(scip, -inf, 0);
  } else {
    // Keep the norm convex and avoid squaring the feasibility tolerance
    // near the apex of the cone.
    SCIP_VAR* t = head == 0 ? AddVariable(scip, 0, inf, 1) : z[0];
    SCIP_CONS* cons{};
    Check(SCIPcreateConsBasicSOCNonlinear(scip, &cons, "", A.rows() - head,
                                          z.data() + head, nullptr, nullptr, 0,
                                          t, 1, 0));
    AddConstraint(scip, cons);
  }
}

void AddConstraints(SCIP* scip, const MathematicalProgram& prog,
                    const std::vector<SCIP_VAR*>& x) {
  for (const auto& binding : prog.GetAllLinearConstraints()) {
    const auto& c = *binding.evaluator();
    AddRows(scip, x, prog.FindDecisionVariableIndices(binding.variables()),
            c.get_sparse_A(), c.lower_bound(), c.upper_bound());
  }
  for (const auto& binding : prog.quadratic_constraints()) {
    const auto& c = *binding.evaluator();
    const auto indices = prog.FindDecisionVariableIndices(binding.variables());
    QuadraticTerms terms;
    for (int i = 0; i < c.Q().rows(); ++i) {
      SCIP_VAR* v = x[indices[i]];
      terms.AddLinear(v, c.b()[i]);
      for (int j = 0; j <= i; ++j) {
        terms.AddQuadratic(v, x[indices[j]], (i == j ? 0.5 : 1) * c.Q()(i, j));
      }
    }
    terms.AddConstraintTo(scip, c.lower_bound()[0], c.upper_bound()[0]);
  }
  for (const auto& binding : prog.lorentz_cone_constraints()) {
    const auto& c = *binding.evaluator();
    AddCone(scip, x, prog.FindDecisionVariableIndices(binding.variables()),
            c.A(), c.b(), Cone::kLorentz);
  }
  for (const auto& binding : prog.rotated_lorentz_cone_constraints()) {
    const auto& c = *binding.evaluator();
    AddCone(scip, x, prog.FindDecisionVariableIndices(binding.variables()),
            c.A(), c.b(), Cone::kRotated);
  }
  for (const auto& binding : prog.l2norm_costs()) {
    const auto& c = *binding.evaluator();
    AddCone(scip, x, prog.FindDecisionVariableIndices(binding.variables()),
            c.get_sparse_A(), c.b(), Cone::kNormCost);
  }
}

void AddInitialGuess(SCIP* scip, const std::vector<SCIP_VAR*>& x,
                     const Eigen::VectorXd& guess) {
  if (!guess.array().isFinite().any()) {
    return;
  }
  SCIP_SOL* sol{};
  if (guess.allFinite() && guess.size() == SCIPgetNOrigVars(scip)) {
    Check(SCIPcreateOrigSol(scip, &sol, nullptr));
  } else {
    Check(SCIPcreatePartialSol(scip, &sol, nullptr));
  }
  ScopeExit release([&] {
    SCIPfreeSol(scip, &sol);
  });
  for (int i = 0; i < guess.size(); ++i) {
    if (std::isfinite(guess[i])) {
      Check(SCIPsetSolVal(scip, sol, x[i], guess[i]));
    }
  }
  SCIP_Bool stored{};
  Check(SCIPaddSol(scip, sol, &stored));
}

SolutionResult ConvertStatus(SCIP_STATUS status) {
  switch (status) {
    case SCIP_STATUS_OPTIMAL:
    case SCIP_STATUS_GAPLIMIT:
      return SolutionResult::kSolutionFound;
    case SCIP_STATUS_INFEASIBLE:
      return SolutionResult::kInfeasibleConstraints;
    case SCIP_STATUS_UNBOUNDED:
      return SolutionResult::kUnbounded;
    case SCIP_STATUS_INFORUNBD:
      return SolutionResult::kInfeasibleOrUnbounded;
    case SCIP_STATUS_NODELIMIT:
    case SCIP_STATUS_TOTALNODELIMIT:
    case SCIP_STATUS_STALLNODELIMIT:
    case SCIP_STATUS_TIMELIMIT:
    case SCIP_STATUS_PRIMALLIMIT:
    case SCIP_STATUS_DUALLIMIT:
    case SCIP_STATUS_SOLLIMIT:
    case SCIP_STATUS_BESTSOLLIMIT:
    case SCIP_STATUS_RESTARTLIMIT:
      return SolutionResult::kIterationLimit;
    default:
      return SolutionResult::kSolverSpecificError;
  }
}

}  // namespace

bool ScipSolver::is_available() {
  return true;
}

void ScipSolver::DoSolve2(const MathematicalProgram& prog,
                          const Eigen::VectorXd& initial_guess,
                          internal::SpecificOptions* options,
                          MathematicalProgramResult* result) const {
  if (!prog.GetVariableScaling().empty()) {
    static const logging::Warn log_once(
        "ScipSolver doesn't support variable scaling.");
  }
  SCIP* scip{};
  Check(SCIPcreate(&scip));
  ScopeExit cleanup([&] {
    SCIPfree(&scip);
  });
  Check(SCIPincludeDefaultPlugins(scip));
  SetOptions(scip, options);
  Check(SCIPcreateProbBasic(scip, "Drake"));
  auto& details = result->SetSolverDetailsType<ScipSolverDetails>();

  std::vector<double> cost(prog.num_vars(), 0);
  std::vector<Eigen::Triplet<double>> Q;
  double constant = 0;
  internal::ParseLinearCosts(prog, &cost, &constant);
  internal::ParseQuadraticCosts(prog, &Q, &cost, &constant);
  Check(SCIPaddOrigObjoffset(scip, constant));

  std::vector<double> lb, ub;
  AggregateBoundingBoxConstraints(prog, &lb, &ub);
  std::vector<SCIP_VAR*> x;
  for (int i = 0; i < prog.num_vars(); ++i) {
    const bool binary = prog.decision_variable(i).get_type() ==
                        MathematicalProgram::VarType::BINARY;
    if (binary) {
      lb[i] = std::max(0.0, std::ceil(lb[i]));
      ub[i] = std::min(1.0, std::floor(ub[i]));
    }
    if (lb[i] > ub[i]) {
      result->set_solution_result(SolutionResult::kInfeasibleConstraints);
      result->set_optimal_cost(MathematicalProgram::kGlobalInfeasibleCost);
      details.status = "inconsistent variable bounds";
      details.objective_bound = MathematicalProgram::kGlobalInfeasibleCost;
      return;
    }
    x.push_back(AddVariable(
        scip, ToScipBound(scip, lb[i]), ToScipBound(scip, ub[i]), cost[i],
        binary ? SCIP_VARTYPE_BINARY : SCIP_VARTYPE_CONTINUOUS));
  }

  // SCIP has a linear objective. Minimize t subject to ½ xᵀQx <= t.
  if (!Q.empty()) {
    QuadraticTerms terms;
    for (const auto& entry : Q) {
      terms.AddQuadratic(
          x[entry.row()], x[entry.col()],
          (entry.row() == entry.col() ? 0.5 : 1) * entry.value());
    }
    SCIP_VAR* t = AddVariable(scip, 0, SCIPinfinity(scip), 1);
    terms.AddLinear(t, -1);
    terms.AddConstraintTo(scip, -SCIPinfinity(scip), 0);
  }
  AddConstraints(scip, prog, x);
  AddInitialGuess(scip, x, initial_guess);
  Check(SCIPsolve(scip));

  const SCIP_STATUS status = SCIPgetStatus(scip);
  details.status = SCIPstatusName(status);
  details.solve_time = SCIPgetSolvingTime(scip);
  details.objective_bound = FromScipBound(scip, SCIPgetDualbound(scip));
  result->set_solution_result(ConvertStatus(status));
  if (status == SCIP_STATUS_UNBOUNDED) {
    result->set_optimal_cost(MathematicalProgram::kUnboundedCost);
  } else if (status == SCIP_STATUS_INFEASIBLE) {
    result->set_optimal_cost(MathematicalProgram::kGlobalInfeasibleCost);
  } else if (SCIP_SOL* sol = SCIPgetBestSol(scip)) {
    Eigen::VectorXd values(prog.num_vars());
    Check(SCIPgetSolVals(scip, sol, prog.num_vars(), x.data(), values.data()));
    result->set_x_val(values);
    result->set_optimal_cost(SCIPgetSolOrigObj(scip, sol));
  }
}

}  // namespace solvers
}  // namespace drake
