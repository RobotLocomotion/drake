#include "drake/solvers/scip_solver.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <fmt/format.h>
#include <scip/scip.h>
#include <scip/scipdefplugins.h>
#include <scipsdp/cons_sdp.h>
#include <scipsdp/scipsdpdefplugins.h>

#include "drake/common/drake_copyable.h"
#include "drake/common/scope_exit.h"
#include "drake/common/text_logging.h"
#include "drake/solvers/aggregate_costs_constraints.h"
#include "drake/solvers/clarabel_solver.h"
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

// An optional SCIP relaxator. Reuse a continuous copy of the lifted MISOCP
// throughout the tree. Only its variable bounds change at each node.
// TODO(Alexandre.Amice): Build the relaxation from Drake's linear rows and
// lifted cones in one step, then attach the fully initialized callback to SCIP.
class ClarabelRelaxation {
 public:
  DRAKE_NO_COPY_NO_MOVE_NO_ASSIGN(ClarabelRelaxation);
  ClarabelRelaxation() = default;

  // Register the native frequency and priority parameters before SetOptions.
  // Defer allocating the model until we know that it will be used.
  static SCIP_RELAX* Register(SCIP* scip) {
    if (!ClarabelSolver::is_available() || !ClarabelSolver::is_enabled()) {
      return nullptr;
    }
    SCIP_RELAX* plugin{};
    Check(SCIPincludeRelaxBasic(
        scip, &plugin, "clarabel", "Clarabel conic relaxation",
        /*priority=*/10, /*freq=*/-1, Execute, nullptr));
    return plugin;
  }

  static std::unique_ptr<ClarabelRelaxation> MakeIfEnabled(
      SCIP* scip, SCIP_RELAX* plugin, const MathematicalProgram& prog) {
    if (!plugin || SCIPrelaxGetFreq(plugin) < 0 ||
        SCIPgetNOrigBinVars(scip) == 0 ||
        (prog.lorentz_cone_constraints().empty() &&
         prog.rotated_lorentz_cone_constraints().empty() &&
         prog.l2norm_costs().empty()) ||
        !prog.quadratic_costs().empty() ||
        !prog.quadratic_constraints().empty() ||
        !prog.positive_semidefinite_constraints().empty() ||
        !prog.linear_matrix_inequality_constraints().empty()) {
      return nullptr;
    }
    auto relaxation = std::make_unique<ClarabelRelaxation>();
    SCIPrelaxSetData(plugin,
                     reinterpret_cast<SCIP_RELAXDATA*>(relaxation.get()));
    return relaxation;
  }

  // Capture the cone coordinates before SCIP presolves the problem.
  void RecordCone(const std::vector<SCIP_VAR*>& vars, Cone kind) {
    cones_.push_back({vars, kind, std::nullopt});
  }

  void Initialize(SCIP* scip, ScipSolverDetails* details) {
    details_ = details;
    const int n = SCIPgetNOrigVars(scip);
    vars_.assign(SCIPgetOrigVars(scip), SCIPgetOrigVars(scip) + n);
    const auto x = program_.NewContinuousVariables(n);
    Eigen::VectorXd cost(n);
    for (int i = 0; i < n; ++i) {
      cost[i] = SCIPvarGetObj(vars_[i]);
    }
    program_.AddLinearCost(cost, SCIPgetOrigObjoffset(scip), x);

    // Include the linking equations z = A*x + b and all other linear rows.
    // The nonlinear constraints are exactly the cones recorded by AddCone.
    SCIP_CONSHDLR* linear = SCIPfindConshdlr(scip, "linear");
    for (int i = 0; i < SCIPgetNOrigConss(scip); ++i) {
      SCIP_CONS* cons = SCIPgetOrigConss(scip)[i];
      if (SCIPconsGetHdlr(cons) != linear) {
        continue;
      }
      const int size = SCIPgetNVarsLinear(scip, cons);
      if (size == 0) continue;
      VectorXDecisionVariable columns(size);
      for (int j = 0; j < size; ++j) {
        columns[j] = x[SCIPvarGetProbindex(SCIPgetVarsLinear(scip, cons)[j])];
      }
      const Eigen::Map<const Eigen::RowVectorXd> row(
          SCIPgetValsLinear(scip, cons), size);
      const double lb = FromScipBound(scip, SCIPgetLhsLinear(scip, cons));
      const double ub = FromScipBound(scip, SCIPgetRhsLinear(scip, cons));
      if (lb == ub) {
        program_.AddLinearEqualityConstraint(row, lb, columns);
      } else {
        program_.AddLinearConstraint(row, lb, ub, columns);
      }
    }
    for (auto& cone : cones_) {
      VectorXDecisionVariable z(cone.vars.size());
      for (int i = 0; i < z.size(); ++i) {
        z[i] = x[SCIPvarGetProbindex(cone.vars[i])];
      }
      if (cone.kind == Cone::kRotated) {
        cone.binding = program_.AddRotatedLorentzConeConstraint(z);
      } else {
        cone.binding = program_.AddLorentzConeConstraint(z);
      }
    }
    bounds_ = program_.AddBoundingBoxConstraint(0, 0, x).evaluator();
  }

 private:
  struct ConeData {
    std::vector<SCIP_VAR*> vars;
    Cone kind{Cone::kLorentz};
    std::optional<Binding<Constraint>> binding;
  };

  // Dual multipliers need only give us a direction. Repair each one to lie
  // in the dual cone before adding the globally valid inequality yᵀz >= 0.
  // Thus SCIP's LP establishes the bound, even when Clarabel's answer is
  // approximate or presolve has rescaled the objective.
  static SCIP_RETCODE AddCut(SCIP* scip, ConeData* cone, Eigen::VectorXd y,
                             SCIP_RESULT* result, int* count) {
    const bool rotated = cone->kind == Cone::kRotated;
    const int head = rotated ? 2 : 1;
    if (!y.allFinite() || y.head(head).minCoeff() <= SCIPepsilon(scip)) {
      return SCIP_OKAY;
    }
    y /= y.head(head).maxCoeff();
    if (SCIPisZero(scip, y.head(head).minCoeff())) return SCIP_OKAY;
    // For z₀ z₁ >= ||z_tail||² the dual has 4 y₀ y₁ >= ||y_tail||².
    const double radius = rotated ? 2 * std::sqrt(y[0] * y[1]) : 1;
    auto tail = y.tail(y.size() - head);
    const double norm = tail.stableNorm();
    if (!std::isfinite(norm) || SCIPisZero(scip, norm)) return SCIP_OKAY;
    tail *= std::min(1., radius * (1 - SCIPepsilon(scip)) / norm);
    SCIP_ROW* row{};
    SCIP_CALL(SCIPcreateEmptyRowUnspec(scip, &row, "clarabel", 0,
                                       SCIPinfinity(scip), false, false, true));
    ScopeExit release([&] {
      SCIPreleaseRow(scip, &row);
    });
    SCIP_CALL(
        SCIPaddVarsToRow(scip, row, y.size(), cone->vars.data(), y.data()));
    if (SCIPisCutApplicable(scip, row)) {
      SCIP_Bool infeasible{};
      SCIP_CALL(SCIPaddRow(scip, row, true, &infeasible));
      ++*count;
      *result = infeasible ? SCIP_CUTOFF : SCIP_SEPARATED;
    }
    return SCIP_OKAY;
  }

  SCIP_RETCODE Solve(SCIP* scip, SCIP_RESULT* result) {
    const int n = vars_.size();
    Eigen::VectorXd lb(n), ub(n);
    for (int i = 0; i < n; ++i) {
      SCIP_VAR* var = SCIPvarGetTransVar(vars_[i]);
      if (var == nullptr) return SCIP_OKAY;
      lb[i] = FromScipBound(scip, SCIPcomputeVarLbLocal(scip, var));
      ub[i] = FromScipBound(scip, SCIPcomputeVarUbLocal(scip, var));
      if (lb[i] > ub[i]) return SCIP_OKAY;
    }
    bounds_->set_bounds(lb, ub);
    SolverOptions options;
    options.SetOption(CommonSolverOption::kMaxThreads, 1);
    double limit{};
    SCIP_CALL(SCIPgetRealParam(scip, "limits/time", &limit));
    if (!SCIPisInfinity(scip, limit)) {
      const double remaining = limit - SCIPgetSolvingTime(scip);
      if (remaining <= 0) return SCIP_OKAY;
      options.SetOption(ClarabelSolver::id(), "time_limit", remaining);
    }
    ++details_->clarabel_solves;
    const auto solution = solver_.Solve(program_, {}, options);
    if (!solution.is_success() || !solution.get_x_val().allFinite()) {
      // A failed or infeasible relaxation is not a certificate of cutoff.
      return SCIP_OKAY;
    }
    *result = SCIP_SUCCESS;
    for (auto& cone : cones_) {
      SCIP_CALL(AddCut(scip, &cone, solution.GetDualSolution(*cone.binding),
                       result, &details_->clarabel_cuts));
      if (*result == SCIP_CUTOFF) return SCIP_OKAY;
    }

    // Let SCIP validate integrality and feasibility in the original model
    // before accepting an incumbent (including all auxiliary variables).
    // SCIPgetOrigVars lists the binary variables first.
    const int num_binary = SCIPgetNOrigBinVars(scip);
    for (int i = 0; i < num_binary; ++i) {
      if (!SCIPisFeasIntegral(scip, solution.get_x_val()[i])) return SCIP_OKAY;
    }
    SCIP_SOL* candidate{};
    SCIP_CALL(SCIPcreateOrigSol(scip, &candidate, nullptr));
    ScopeExit release([&] {
      SCIPfreeSol(scip, &candidate);
    });
    for (int i = 0; i < n; ++i) {
      SCIP_CALL(
          SCIPsetSolVal(scip, candidate, vars_[i], solution.get_x_val()[i]));
    }
    SCIP_Bool stored{};
    SCIP_CALL(
        SCIPtrySol(scip, candidate, false, false, true, true, true, &stored));
    return SCIP_OKAY;
  }

  static SCIP_DECL_RELAXEXEC(Execute) {
    *result = SCIP_DIDNOTRUN;
    // The approximate primal objective is unsafe for pruning. Convey
    // the dual information through valid cuts for SCIP to price in its LP.
    *lowerbound = -SCIPinfinity(scip);
    auto* self = reinterpret_cast<ClarabelRelaxation*>(SCIPrelaxGetData(relax));
    if (!self || SCIPinProbing(scip) || SCIPinDive(scip)) {
      return SCIP_OKAY;
    }
    // Adding a row can cause SCIP to call us again at the same node.
    // Our model omits LP cuts, so solving it again could repeat forever.
    const SCIP_Longint node = SCIPgetNTotalNodes(scip);
    if (self->last_node_ == node || SCIPisStopped(scip)) return SCIP_OKAY;
    self->last_node_ = node;
    try {
      return self->Solve(scip, result);
    } catch (const std::exception& e) {
      log()->error("SCIP Clarabel relaxation failed: {}", e.what());
      return SCIP_ERROR;
    }
  }

  SCIP_Longint last_node_{-1};
  ScipSolverDetails* details_{};
  MathematicalProgram program_;
  const ClarabelSolver solver_;
  std::vector<SCIP_VAR*> vars_;
  std::vector<ConeData> cones_;
  std::shared_ptr<BoundingBoxConstraint> bounds_;
};

// Introduce z = A*x + b. For a norm cost, introduce a separate epigraph
// variable t. For a cone constraint the leading entry (or pair) of z plays
// this role. The rotated cone requires both leading entries to be nonnegative.
void AddCone(SCIP* scip, const std::vector<SCIP_VAR*>& x,
             const std::vector<int>& indices,
             const Eigen::SparseMatrix<double>& A, const Eigen::VectorXd& b,
             Cone cone, ClarabelRelaxation* relaxation) {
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
    if (relaxation && head == 0) z.insert(z.begin(), t);
  }
  if (relaxation) relaxation->RecordCone(z, cone);
}

// SCIP-SDP represents sum_i x_i A_i - A_0 ⪰ 0 using the nonzero
// lower-triangular entries of each symmetric matrix.
class SdpMatrix {
 public:
  DRAKE_NO_COPY_NO_MOVE_NO_ASSIGN(SdpMatrix);
  SdpMatrix() = default;

  void Add(int row, int col, double value) {
    if (value == 0) return;
    rows_.push_back(row);
    cols_.push_back(col);
    values_.push_back(value);
  }

  int size() const { return static_cast<int>(values_.size()); }

  // SCIPcreateConsSdp requires mutable pointers.
  int* mutable_rows() { return rows_.data(); }
  int* mutable_cols() { return cols_.data(); }
  double* mutable_values() { return values_.data(); }

 private:
  std::vector<int> rows_;
  std::vector<int> cols_;
  std::vector<double> values_;
};

struct SdpBlock {
  // Keyed by Drake decision variable index, even for repeated variables.
  std::map<int, SdpMatrix> coefficients;
  SdpMatrix constant;

  void AddTo(SCIP* scip, const std::vector<SCIP_VAR*>& x, int size) {
    std::vector<SCIP_VAR*> vars;
    std::vector<int> counts;
    std::vector<int*> rows, cols;
    std::vector<double*> values;
    int total = 0;
    for (auto& [index, matrix] : coefficients) {
      vars.push_back(x[index]);
      counts.push_back(matrix.size());
      total += counts.back();
      rows.push_back(matrix.mutable_rows());
      cols.push_back(matrix.mutable_cols());
      values.push_back(matrix.mutable_values());
    }
    SCIP_CONS* cons{};
    Check(SCIPcreateConsSdp(scip, &cons, "", vars.size(), total, size,
                            counts.data(), cols.data(), rows.data(),
                            values.data(), vars.data(), constant.size(),
                            constant.mutable_cols(), constant.mutable_rows(),
                            constant.mutable_values(), false));
    AddConstraint(scip, cons);
  }
};

void AddSemidefiniteConstraints(SCIP* scip, const MathematicalProgram& prog,
                                const std::vector<SCIP_VAR*>& x) {
  for (const auto& binding : prog.positive_semidefinite_constraints()) {
    const int n = binding.evaluator()->matrix_rows();
    const auto indices = prog.FindDecisionVariableIndices(binding.variables());
    SdpBlock block;
    for (int i = 0; i < n; ++i) {
      for (int j = 0; j <= i; ++j) {
        block.coefficients[indices[i + n * j]].Add(i, j, 1);
      }
    }
    block.AddTo(scip, x, n);
  }
  for (const auto& binding : prog.linear_matrix_inequality_constraints()) {
    const int n = binding.evaluator()->matrix_rows();
    const auto& F = binding.evaluator()->F();
    const auto indices = prog.FindDecisionVariableIndices(binding.variables());
    SdpBlock block;
    for (int i = 0; i < n; ++i) {
      for (int j = 0; j <= i; ++j) {
        // Drake uses F₀ + ∑ xₖ Fₖ ⪰ 0. Combine repeated variables before
        // handing the entry to SCIP-SDP, which requires unique coordinates.
        block.constant.Add(i, j, -F[0](i, j));
        std::map<int, double> entry;
        for (int k = 0; k < binding.variables().size(); ++k) {
          if (F[k + 1](i, j) != 0) {
            entry[indices[k]] += F[k + 1](i, j);
          }
        }
        for (const auto& [index, value] : entry) {
          if (value != 0) {
            block.coefficients[index].Add(i, j, value);
          }
        }
      }
    }
    block.AddTo(scip, x, n);
  }
}

void AddConstraints(SCIP* scip, const MathematicalProgram& prog,
                    const std::vector<SCIP_VAR*>& x,
                    ClarabelRelaxation* relaxation) {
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
            c.A(), c.b(), Cone::kLorentz, relaxation);
  }
  for (const auto& binding : prog.rotated_lorentz_cone_constraints()) {
    const auto& c = *binding.evaluator();
    AddCone(scip, x, prog.FindDecisionVariableIndices(binding.variables()),
            c.A(), c.b(), Cone::kRotated, relaxation);
  }
  for (const auto& binding : prog.l2norm_costs()) {
    const auto& c = *binding.evaluator();
    AddCone(scip, x, prog.FindDecisionVariableIndices(binding.variables()),
            c.get_sparse_A(), c.b(), Cone::kNormCost, relaxation);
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
  // The plugin borrows the relaxation until SCIPfree.
  std::unique_ptr<ClarabelRelaxation> relaxation;
  SCIP* scip{};
  Check(SCIPcreate(&scip));
  ScopeExit cleanup([&] {
    SCIPfree(&scip);
  });
  const bool use_sdp = !prog.positive_semidefinite_constraints().empty() ||
                       !prog.linear_matrix_inequality_constraints().empty();
  if (use_sdp) {
    // SCIP-SDP includes SCIP's default plugins. Use LP outer approximation
    // because Drake builds the plugin without a separate SDP solver.
    SCIPsetMessagehdlrQuiet(scip, true);
    Check(SCIPSDPincludeDefaultPlugins(scip));
    Check(SCIPsetIntParam(scip, "misc/solvesdps", 0));
    Check(SCIPfixParam(scip, "misc/solvesdps"));
    Check(SCIPfixParam(scip, "relaxing/SDP/freq"));
  } else {
    Check(SCIPincludeDefaultPlugins(scip));
  }
  SCIP_RELAX* plugin = ClarabelRelaxation::Register(scip);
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
  relaxation = ClarabelRelaxation::MakeIfEnabled(scip, plugin, prog);
  AddConstraints(scip, prog, x, relaxation.get());
  if (relaxation) relaxation->Initialize(scip, &details);
  AddSemidefiniteConstraints(scip, prog, x);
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
