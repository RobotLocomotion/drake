#include "drake/solvers/nlopt_solver.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <list>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>

#include <fmt/ranges.h>
#include <nlopt.hpp>

#include "drake/common/autodiff.h"
#include "drake/common/drake_assert.h"
#include "drake/common/extract_double.h"
#include "drake/common/never_destroyed.h"
#include "drake/common/string_map.h"
#include "drake/common/text_logging.h"
#include "drake/common/unused.h"
#include "drake/math/autodiff.h"
#include "drake/solvers/mathematical_program.h"

namespace drake {
namespace solvers {

namespace {
Eigen::VectorXd MakeEigenVector(const std::vector<double>& x) {
  Eigen::VectorXd xvec(x.size());
  for (size_t i = 0; i < x.size(); i++) {
    xvec[i] = x[i];
  }
  return xvec;
}

// Returns the elements of `x`, which has a value for each of prog's decision
// variables, that correspond to `vars`.
template <typename T>
VectorX<T> SelectVariables(const MathematicalProgram& prog, const VectorX<T>& x,
                           const VectorXDecisionVariable& vars) {
  const int num_vars = vars.rows();
  VectorX<T> result(num_vars);
  for (int i = 0; i < num_vars; ++i) {
    result(i) = x(prog.FindDecisionVariableIndex(vars(i)));
  }
  return result;
}

// The point where a function was last evaluated. NLopt often asks for the same
// point several times in a row, so we keep the results to reuse them.
class LastPoint {
 public:
  // Returns true if the results at `x` are known, including the gradient if
  // `need_gradient` is true.
  bool Matches(const Eigen::VectorXd& x, bool need_gradient) const {
    return valid_ && (has_gradient_ || !need_gradient) && x_ == x;
  }

  // Call this once the results at `x` are complete.
  void Set(const Eigen::VectorXd& x, bool has_gradient) {
    x_ = x;
    has_gradient_ = has_gradient;
    valid_ = true;
  }

 private:
  bool valid_{false};
  bool has_gradient_{false};
  Eigen::VectorXd x_;
};

// Records exceptions thrown by Drake's cost and constraint evaluators. We
// can't let them propagate directly to NLopt because they will be swallowed.
// DoSolve2 owns the sink and rethrows the saved message after NLopt has
// returned; the callback data structs below refer to it by pointer.
class ErrorSink {
 public:
  // Records `e` and stops NLopt.
  [[noreturn]] void Record(const std::exception& e) {
    message_ = fmt::format(
        "Exception while evaluating NLopt costs and constraints: '{}'",
        e.what());
    throw nlopt::forced_stop();
  }

  // Empty until Record() has been called; the recorded message always carries
  // the prefix above, so a non-empty message means "an evaluation threw".
  const std::string& message() const { return message_; }

 private:
  std::string message_;
};

// The data passed to EvaluateCosts.
struct CostData {
  const MathematicalProgram* prog{};
  // Where to report an exception thrown while evaluating a cost.
  ErrorSink* error_sink{};
  // The total cost at last_point, and its gradient if that was requested.
  LastPoint last_point;
  double cost{};
  std::vector<double> gradient;
};

// Returns the sum of prog's costs at `x`. When T is AutoDiffXd, also sets
// `gradient` to the sum's gradient.
template <typename T>
double SumCosts(const MathematicalProgram& prog, const VectorX<T>& x,
                std::vector<double>* gradient) {
  double cost = 0;
  VectorX<T> y(1);
  if constexpr (std::is_same_v<T, AutoDiffXd>) {
    gradient->assign(x.size(), 0);
  }
  for (const auto& binding : prog.GetAllCosts()) {
    const VectorXDecisionVariable& vars = binding.variables();
    binding.evaluator()->Eval(SelectVariables<T>(prog, x, vars), &y);
    cost += ExtractDoubleOrThrow(y(0));
    if constexpr (std::is_same_v<T, AutoDiffXd>) {
      if (y(0).derivatives().size() > 0) {
        for (int j = 0; j < vars.rows(); ++j) {
          const int vj_index = prog.FindDecisionVariableIndex(vars(j));
          (*gradient)[vj_index] += y(0).derivatives()(vj_index);
        }
      }
    }
  }
  return cost;
}

// NLopt passes an empty `grad` when it doesn't need the gradient.
double DoEvaluateCosts(const std::vector<double>& x, std::vector<double>* grad,
                       CostData* data) {
  DRAKE_DEMAND(grad != nullptr);
  const MathematicalProgram& prog = *data->prog;
  const Eigen::VectorXd xvec = MakeEigenVector(x);

  prog.EvalVisualizationCallbacks(xvec);

  const bool need_gradient = !grad->empty();
  if (!data->last_point.Matches(xvec, need_gradient)) {
    if (need_gradient) {
      data->cost =
          SumCosts<AutoDiffXd>(prog, math::InitializeAutoDiff(xvec), grad);
      data->gradient = *grad;
    } else {
      data->cost = SumCosts<double>(prog, xvec, nullptr);
    }
    data->last_point.Set(xvec, need_gradient);
  } else if (need_gradient) {
    *grad = data->gradient;
  }
  return data->cost;
}

// This function meets the signature requirements for nlopt::vfunc as
// described in
// http://ab-initio.mit.edu/wiki/index.php/NLopt_C-plus-plus_Reference#Objective_function
// Note : NLopt uses the term "Objective" which corresponds to the Drake usage
// of "Cost".
// TODO(#2274) Fix NOLINTNEXTLINE(runtime/references).
double EvaluateCosts(const std::vector<double>& x, std::vector<double>& grad,
                     void* f_data) {
  CostData* data = reinterpret_cast<CostData*>(f_data);
  try {
    return DoEvaluateCosts(x, &grad, data);
  } catch (const std::exception& e) {
    DRAKE_DEMAND(data->error_sink != nullptr);
    data->error_sink->Record(e);
  }
}

// A constraint's values at last_point. If the gradient was requested there,
// `ty` has the values and the gradient.
struct ConstraintEvaluation {
  LastPoint last_point;
  Eigen::VectorXd y;
  AutoDiffVecXd ty;
};

/// Structure to marshall data into the NLopt callback functions,
/// which take only a single pointer argument.
struct WrappedConstraint {
  WrappedConstraint(const Constraint* constraint_in,
                    const VectorXDecisionVariable* vars_in,
                    const MathematicalProgram* prog_in,
                    ErrorSink* error_sink_in,
                    std::shared_ptr<ConstraintEvaluation> evaluation_in)
      : constraint(constraint_in),
        vars(vars_in),
        prog(prog_in),
        error_sink(error_sink_in),
        evaluation(std::move(evaluation_in)),
        force_bounds(false),
        force_upper(false) {}

  const Constraint* constraint;
  const VectorXDecisionVariable* vars;
  const MathematicalProgram* prog;
  // Where to report an exception thrown while evaluating this constraint.
  ErrorSink* error_sink;
  // Shared by every WrappedConstraint for the same binding.
  std::shared_ptr<ConstraintEvaluation> evaluation;
  bool force_bounds;  ///< force usage of only upper or lower bounds
  bool force_upper;   ///< Only used if force_bounds is set.  Selects
                      ///< which bounds are being tested (lower bound
                      ///< vs. upper bound).
  std::set<size_t> active_constraints;
};

double ApplyConstraintBounds(double result, double lb, double ub) {
  // Our (Drake's) constraints are expressed in the form lb <= f(x) <=
  // ub.  NLopt always wants the value of a constraint expressed as
  // f(x) <= 0.
  //
  // For upper bounds rewrite as: f(x) - ub <= 0
  // For lower bounds rewrite as: -f(x) + lb <= 0
  //
  // If both upper and lower bounds are set, default to evaluating the
  // upper bound, and switch to the lower bound only if it's being
  // exceeded.
  //
  // See
  // http://ab-initio.mit.edu/wiki/index.php/NLopt_Reference#Nonlinear_constraints
  // for more detail on how NLopt interprets return values.

  if ((ub != std::numeric_limits<double>::infinity()) &&
      ((result >= lb) || (lb == ub))) {
    result -= ub;
  } else {
    if (lb == -std::numeric_limits<double>::infinity()) {
      throw std::runtime_error("Unable to handle constraint with no bounds.");
    }
    result *= -1;
    result += lb;
  }
  return result;
}

void DoEvaluateVectorConstraint(unsigned m, double* result, unsigned n,
                                const double* x, double* grad,
                                const WrappedConstraint* wrapped) {
  const Eigen::VectorXd xvec = Eigen::Map<const Eigen::VectorXd>(x, n);

  // http://ab-initio.mit.edu/wiki/index.php/NLopt_Reference#Vector-valued_constraints
  // explicitly tells us that it's allocated m * n array elements
  // before invoking this function.  It does not seem to have been
  // zeroed, and not all constraints will store gradients for all
  // decision variables (so don't leave junk in the other array
  // elements).
  if (grad) {
    memset(grad, 0, sizeof(double) * m * n);
  }

  const Constraint* c = wrapped->constraint;
  const int num_constraints = c->num_constraints();
  DRAKE_ASSERT(num_constraints >= static_cast<int>(m));
  DRAKE_ASSERT(wrapped->active_constraints.size() == m);

  ConstraintEvaluation& evaluation = *wrapped->evaluation;
  const bool need_gradient = grad != nullptr;
  if (!evaluation.last_point.Matches(xvec, need_gradient)) {
    if (need_gradient) {
      AutoDiffVecXd new_ty(num_constraints);
      c->Eval(
          SelectVariables<AutoDiffXd>(
              *wrapped->prog, math::InitializeAutoDiff(xvec), *wrapped->vars),
          &new_ty);
      evaluation.y = math::ExtractValue(new_ty);
      evaluation.ty = std::move(new_ty);
    } else {
      Eigen::VectorXd new_y(num_constraints);
      c->Eval(SelectVariables<double>(*wrapped->prog, xvec, *wrapped->vars),
              &new_y);
      evaluation.y = std::move(new_y);
    }
    evaluation.last_point.Set(xvec, need_gradient);
  }
  const Eigen::VectorXd& y = evaluation.y;
  const AutoDiffVecXd& ty = evaluation.ty;

  const Eigen::VectorXd& lower_bound = c->lower_bound();
  const Eigen::VectorXd& upper_bound = c->upper_bound();
  size_t result_idx = 0;
  for (int i = 0; i < num_constraints; i++) {
    if (!wrapped->active_constraints.contains(i)) {
      continue;
    }
    if (wrapped->force_bounds && wrapped->force_upper &&
        (upper_bound(i) != std::numeric_limits<double>::infinity())) {
      result[result_idx] = ApplyConstraintBounds(
          y(i), -std::numeric_limits<double>::infinity(), upper_bound(i));
    } else if (wrapped->force_bounds && !wrapped->force_upper &&
               (lower_bound(i) != -std::numeric_limits<double>::infinity())) {
      result[result_idx] = ApplyConstraintBounds(
          y(i), lower_bound(i), std::numeric_limits<double>::infinity());
    } else {
      result[result_idx] =
          ApplyConstraintBounds(y(i), lower_bound(i), upper_bound(i));
    }
    result_idx++;
    DRAKE_ASSERT(result_idx <= m);
  }

  if (grad) {
    result_idx = 0;
    const int num_v_variable = wrapped->vars->rows();
    std::vector<size_t> v_index(num_v_variable);
    for (int i = 0; i < num_v_variable; ++i) {
      v_index[i] =
          wrapped->prog->FindDecisionVariableIndex((*wrapped->vars)(i));
    }
    for (int i = 0; i < num_constraints; i++) {
      if (!wrapped->active_constraints.contains(i)) {
        continue;
      }
      double grad_sign = 1;
      if (c->upper_bound()(i) == std::numeric_limits<double>::infinity()) {
        grad_sign = -1;
      } else if (wrapped->force_bounds && !wrapped->force_upper) {
        grad_sign = -1;
      }
      DRAKE_ASSERT(wrapped->vars->cols() == 1);
      if (ty(i).derivatives().size() > 0) {
        for (int j = 0; j < wrapped->vars->rows(); ++j) {
          grad[(result_idx * n) + v_index[j]] =
              ty(i).derivatives()(v_index[j]) * grad_sign;
        }
      }
      result_idx++;
      DRAKE_ASSERT(result_idx <= m);
    }
    DRAKE_ASSERT(result_idx == m);
  }
}

// This function meets the signature of nlopt_mfunc as described in
// http://ab-initio.mit.edu/wiki/index.php/NLopt_Reference#Vector-valued_constraints
void EvaluateVectorConstraint(unsigned m, double* result, unsigned n,
                              const double* x, double* grad, void* f_data) {
  const WrappedConstraint* wrapped =
      reinterpret_cast<WrappedConstraint*>(f_data);
  try {
    DoEvaluateVectorConstraint(m, result, n, x, grad, wrapped);
  } catch (const std::exception& e) {
    DRAKE_DEMAND(wrapped->error_sink != nullptr);
    wrapped->error_sink->Record(e);
  }
}

template <typename C>
void WrapConstraint(const MathematicalProgram& prog, const Binding<C>& binding,
                    double constraint_tol, ErrorSink* error_sink,
                    nlopt::opt* opt,
                    std::list<WrappedConstraint>* wrapped_list) {
  const auto evaluation = std::make_shared<ConstraintEvaluation>();

  // Version of the wrapped constraint which refers only to equality
  // constraints (if any), and will be used with
  // add_equality_mconstraint.
  WrappedConstraint wrapped_eq(binding.evaluator().get(), &binding.variables(),
                               &prog, error_sink, evaluation);

  // Version of the wrapped constraint which refers only to inequality
  // constraints (if any), and will be used with
  // add_equality_mconstraint.
  WrappedConstraint wrapped_in(binding.evaluator().get(), &binding.variables(),
                               &prog, error_sink, evaluation);

  bool is_pure_inequality = true;
  // The inequality rows that have a finite upper bound, and those that have a
  // finite lower bound.  A two-sided row is in both.
  std::set<size_t> upper_rows;
  std::set<size_t> lower_rows;
  const Eigen::VectorXd& lower_bound = binding.evaluator()->lower_bound();
  const Eigen::VectorXd& upper_bound = binding.evaluator()->upper_bound();
  DRAKE_ASSERT(lower_bound.size() == upper_bound.size());
  for (size_t i = 0; i < static_cast<size_t>(lower_bound.size()); i++) {
    if ((lower_bound(i) == -std::numeric_limits<double>::infinity()) &&
        (upper_bound(i) == std::numeric_limits<double>::infinity())) {
      // NLopt has no way to express vacuous constraints (#24960), so skip it.
      continue;
    }
    if (lower_bound(i) == upper_bound(i)) {
      wrapped_eq.active_constraints.insert(i);
    } else {
      const bool has_lower =
          lower_bound(i) != -std::numeric_limits<double>::infinity();
      const bool has_upper =
          upper_bound(i) != std::numeric_limits<double>::infinity();
      if (has_lower && has_upper) {
        is_pure_inequality = false;
      }
      if (has_upper) {
        upper_rows.insert(i);
      }
      if (has_lower) {
        lower_rows.insert(i);
      }
      wrapped_in.active_constraints.insert(i);
    }
  }

  if (wrapped_eq.active_constraints.size()) {
    wrapped_list->push_back(wrapped_eq);
    std::vector<double> tol(wrapped_eq.active_constraints.size(),
                            constraint_tol);
    opt->add_equality_mconstraint(EvaluateVectorConstraint,
                                  &wrapped_list->back(), tol);
  }

  if (wrapped_in.active_constraints.size()) {
    std::vector<double> tol(wrapped_in.active_constraints.size(),
                            constraint_tol);
    wrapped_list->push_back(wrapped_in);
    if (is_pure_inequality) {
      opt->add_inequality_mconstraint(EvaluateVectorConstraint,
                                      &wrapped_list->back(), tol);
    } else {
      wrapped_list->back().force_bounds = true;
      wrapped_list->back().force_upper = true;
      wrapped_list->back().active_constraints = upper_rows;
      tol.assign(upper_rows.size(), constraint_tol);
      opt->add_inequality_mconstraint(EvaluateVectorConstraint,
                                      &wrapped_list->back(), tol);

      wrapped_list->push_back(wrapped_in);
      wrapped_list->back().force_bounds = true;
      wrapped_list->back().force_upper = false;
      wrapped_list->back().active_constraints = lower_rows;
      tol.assign(lower_rows.size(), constraint_tol);
      opt->add_inequality_mconstraint(EvaluateVectorConstraint,
                                      &wrapped_list->back(), tol);
    }
  }
}

template <typename Binding>
bool IsVectorOfConstraintsSatisfiedAtSolution(
    const MathematicalProgram& prog, const std::vector<Binding>& bindings,
    const Eigen::Ref<const Eigen::VectorXd>& decision_variable_values,
    double tol) {
  for (const auto& binding : bindings) {
    const Eigen::VectorXd constraint_val =
        prog.EvalBinding(binding, decision_variable_values);
    const int num_constraint = constraint_val.rows();
    if (((constraint_val - binding.evaluator()->lower_bound()).array() <
         -Eigen::ArrayXd::Constant(num_constraint, tol))
            .any() ||
        ((constraint_val - binding.evaluator()->upper_bound()).array() >
         Eigen::ArrayXd::Constant(num_constraint, tol))
            .any()) {
      return false;
    }
  }
  return true;
}

template <typename T>
T GetOptionValueWithDefault(const std::unordered_map<std::string, T>& options,
                            const std::string& key, const T& default_value) {
  auto it = options.find(key);
  if (it == options.end()) {
    return default_value;
  }
  return it->second;
}

nlopt::algorithm ParseNloptAlgorithm(const std::string& algorithm_string) {
  // Fast path for our default value.
  if (algorithm_string == "LD_SLSQP") {
    return nlopt::algorithm::LD_SLSQP;
  }

  // Otherwise, scan for a match.
  for (int i = 0; i < nlopt::algorithm::NUM_ALGORITHMS; ++i) {
    auto c_enum = static_cast<nlopt_algorithm>(i);
    auto cxx_enum = static_cast<nlopt::algorithm>(i);
    if (algorithm_string == nlopt_algorithm_to_string(c_enum)) {
      return cxx_enum;
    }
  }

  // No match; throw a nice error message.
  std::vector<std::string> known;
  for (int i = 0; i < nlopt::algorithm::NUM_ALGORITHMS; ++i) {
    auto c_enum = static_cast<nlopt_algorithm>(i);
    known.push_back(nlopt_algorithm_to_string(c_enum));
  }
  throw std::logic_error(
      fmt::format("Unknown NLopt algorithm {}; valid choices are: {}",
                  algorithm_string, fmt::join(known, ", ")));
}

struct KnownOptions {
  std::string algorithm{"LD_SLSQP"};
  double constraint_tol{1e-6};
  double xtol_rel{1e-6};
  double xtol_abs{1e-6};
  // Zero disables an objective-value criterion, and a target of negative
  // infinity never triggers, so by default none of these three take effect.
  double ftol_rel{0.0};
  double ftol_abs{0.0};
  double stopval{-std::numeric_limits<double>::infinity()};
  int max_eval{1000};
  double max_time{0.0};
  // An empty local_optimizer_algorithm means "do not call
  // set_local_optimizer at all", which leaves NLopt's own defaulting in
  // place. Once the user does name a local optimizer, we configure it
  // entirely from the options below, whose defaults are Drake's own choices
  // and mirror the outer optimizer's defaults; we never rely on how NLopt
  // would have configured a local optimizer it created for itself. There is
  // deliberately no local stopval; see the comment in the set_local_optimizer
  // block below for why one would not work.
  std::string local_optimizer_algorithm;
  double local_optimizer_xtol_rel{1e-6};
  double local_optimizer_xtol_abs{1e-6};
  double local_optimizer_ftol_rel{0.0};
  double local_optimizer_ftol_abs{0.0};
  int local_optimizer_max_eval{0};
  double local_optimizer_max_time{0.0};

  // The fields below are NOT known options and do not appear in Serialize().
  // They hold NLopt's algorithm-specific parameters, which the user sets with
  // options named NloptSolver::ParamPrefix() + "<name>" (outer optimizer) or
  // NloptSolver::LocalOptimizerParamPrefix() + "<name>" (local optimizer).
  // ParseOptions() pops those options and stores each value under <name>
  // (e.g., "dual_maxeval"), to be passed to nlopt_set_param(<name>, value).
  string_map<double> params;
  string_map<double> local_optimizer_params;
};

void Serialize(internal::SpecificOptions* archive,
               // NOLINTNEXTLINE(runtime/references) to match Serialize concept.
               KnownOptions& options) {
  archive->Visit(MakeNameValue(NloptSolver::AlgorithmName().c_str(),  // BR
                               &options.algorithm));
  archive->Visit(MakeNameValue(NloptSolver::ConstraintToleranceName().c_str(),
                               &options.constraint_tol));
  archive->Visit(MakeNameValue(NloptSolver::XRelativeToleranceName().c_str(),
                               &options.xtol_rel));
  archive->Visit(MakeNameValue(NloptSolver::XAbsoluteToleranceName().c_str(),
                               &options.xtol_abs));
  archive->Visit(MakeNameValue(NloptSolver::FRelativeToleranceName().c_str(),
                               &options.ftol_rel));
  archive->Visit(MakeNameValue(NloptSolver::FAbsoluteToleranceName().c_str(),
                               &options.ftol_abs));
  archive->Visit(MakeNameValue(NloptSolver::MaxEvalName().c_str(),  // BR
                               &options.max_eval));
  archive->Visit(MakeNameValue(NloptSolver::MaxTimeName().c_str(),  // BR
                               &options.max_time));
  archive->Visit(MakeNameValue(NloptSolver::StopValName().c_str(),  // BR
                               &options.stopval));
  archive->Visit(
      MakeNameValue(NloptSolver::LocalOptimizerAlgorithmName().c_str(),
                    &options.local_optimizer_algorithm));
  archive->Visit(
      MakeNameValue(NloptSolver::LocalOptimizerXRelativeToleranceName().c_str(),
                    &options.local_optimizer_xtol_rel));
  archive->Visit(
      MakeNameValue(NloptSolver::LocalOptimizerXAbsoluteToleranceName().c_str(),
                    &options.local_optimizer_xtol_abs));
  archive->Visit(
      MakeNameValue(NloptSolver::LocalOptimizerFRelativeToleranceName().c_str(),
                    &options.local_optimizer_ftol_rel));
  archive->Visit(
      MakeNameValue(NloptSolver::LocalOptimizerFAbsoluteToleranceName().c_str(),
                    &options.local_optimizer_ftol_abs));
  archive->Visit(MakeNameValue(NloptSolver::LocalOptimizerMaxEvalName().c_str(),
                               &options.local_optimizer_max_eval));
  archive->Visit(MakeNameValue(NloptSolver::LocalOptimizerMaxTimeName().c_str(),
                               &options.local_optimizer_max_time));
}

string_map<double> PopParams(internal::SpecificOptions* options,
                             const std::string& prefix) {
  string_map<double> result;
  for (const auto& [key, boxed_value] : options->PopAllWithPrefix(prefix)) {
    double value{};
    if (std::holds_alternative<double>(boxed_value)) {
      value = std::get<double>(boxed_value);
    } else if (std::holds_alternative<int>(boxed_value)) {
      value = std::get<int>(boxed_value);
    } else {
      throw std::logic_error(fmt::format(
          "{}: Expected a floating-point or integer value for option {}={}",
          NloptSolver::id().name(), key,
          internal::OptionValueToString(boxed_value)));
    }
    result.emplace(key.substr(prefix.size()), value);
  }
  return result;
}

KnownOptions ParseOptions(internal::SpecificOptions* options) {
  KnownOptions result;
  result.params = PopParams(options, NloptSolver::ParamPrefix());
  result.local_optimizer_params =
      PopParams(options, NloptSolver::LocalOptimizerParamPrefix());
  options->CopyToSerializableStruct(&result);
  return result;
}

}  // namespace

bool NloptSolver::is_available() {
  return true;
}

void NloptSolver::DoSolve2(const MathematicalProgram& prog,
                           const Eigen::VectorXd& initial_guess,
                           internal::SpecificOptions* options,
                           MathematicalProgramResult* result) const {
  if (!prog.GetVariableScaling().empty()) {
    static const logging::Warn log_once(
        "NloptSolver doesn't support the feature of variable scaling.");
  }
  const KnownOptions parsed_options = ParseOptions(options);
  const double constraint_tol = parsed_options.constraint_tol;

  const int nx = prog.num_vars();

  // Load the algo to use and the size.
  nlopt::opt opt(ParseNloptAlgorithm(parsed_options.algorithm), nx);

  std::vector<double> x(initial_guess.size());
  for (size_t i = 0; i < x.size(); i++) {
    if (!std::isnan(initial_guess[i])) {
      x[i] = initial_guess[i];
    } else {
      x[i] = 0.0;
    }
  }

  std::vector<double> xlow(nx, -std::numeric_limits<double>::infinity());
  std::vector<double> xupp(nx, std::numeric_limits<double>::infinity());

  for (auto const& binding : prog.bounding_box_constraints()) {
    const auto& c = binding.evaluator();
    const auto& lower_bound = c->lower_bound();
    const auto& upper_bound = c->upper_bound();

    for (int k = 0; k < static_cast<int>(binding.GetNumElements()); ++k) {
      const size_t idx = prog.FindDecisionVariableIndex(binding.variables()(k));
      xlow[idx] = std::max(lower_bound(k), xlow[idx]);
      xupp[idx] = std::min(upper_bound(k), xupp[idx]);
      if (x[idx] < xlow[idx]) {
        x[idx] = xlow[idx];
      }
      if (x[idx] > xupp[idx]) {
        x[idx] = xupp[idx];
      }
    }
  }

  opt.set_lower_bounds(xlow);
  opt.set_upper_bounds(xupp);

  // If any cost or constraint evaluation throws an exception, we need to
  // intervene to capture the message, otherwise NLopt will simply swallow it.
  // The sink records the message and stops NLopt; we rethrow any recorded
  // message after calling optimize().
  ErrorSink error_sink;

  CostData cost_data{.prog = &prog, .error_sink = &error_sink};
  opt.set_min_objective(EvaluateCosts, &cost_data);

  std::list<WrappedConstraint> wrapped_vector;

  for (const auto& c : prog.generic_constraints()) {
    WrapConstraint(prog, c, constraint_tol, &error_sink, &opt, &wrapped_vector);
  }

  for (const auto& c : prog.quadratic_constraints()) {
    WrapConstraint(prog, c, constraint_tol, &error_sink, &opt, &wrapped_vector);
  }

  for (const auto& c : prog.lorentz_cone_constraints()) {
    WrapConstraint(prog, c, constraint_tol, &error_sink, &opt, &wrapped_vector);
  }

  for (const auto& c : prog.rotated_lorentz_cone_constraints()) {
    WrapConstraint(prog, c, constraint_tol, &error_sink, &opt, &wrapped_vector);
  }

  for (const auto& c : prog.linear_equality_constraints()) {
    WrapConstraint(prog, c, constraint_tol, &error_sink, &opt, &wrapped_vector);
  }

  for (const auto& c : prog.linear_constraints()) {
    WrapConstraint(prog, c, constraint_tol, &error_sink, &opt, &wrapped_vector);
  }

  opt.set_xtol_rel(parsed_options.xtol_rel);
  opt.set_xtol_abs(parsed_options.xtol_abs);
  opt.set_ftol_rel(parsed_options.ftol_rel);
  opt.set_ftol_abs(parsed_options.ftol_abs);
  opt.set_maxeval(parsed_options.max_eval);
  opt.set_maxtime(parsed_options.max_time);
  opt.set_stopval(parsed_options.stopval);
  for (const auto& [name, value] : parsed_options.params) {
    opt.set_param(name.c_str(), value);
  }

  // Algorithms such as the augmented Lagrangian family delegate each
  // subproblem to a "local" optimizer. When the user has not named one, we
  // leave it unset so that NLopt applies its own defaults, preserving the
  // historical behavior of this wrapper exactly. Note that this must come
  // after the set_lower_bounds/set_upper_bounds calls above, because
  // set_local_optimizer copies the outer bounds into the local optimizer at
  // the time it is called.
  if (!parsed_options.local_optimizer_algorithm.empty()) {
    nlopt::opt local_opt(
        ParseNloptAlgorithm(parsed_options.local_optimizer_algorithm), nx);
    local_opt.set_xtol_rel(parsed_options.local_optimizer_xtol_rel);
    local_opt.set_xtol_abs(parsed_options.local_optimizer_xtol_abs);
    local_opt.set_ftol_rel(parsed_options.local_optimizer_ftol_rel);
    local_opt.set_ftol_abs(parsed_options.local_optimizer_ftol_abs);
    local_opt.set_maxeval(parsed_options.local_optimizer_max_eval);
    local_opt.set_maxtime(parsed_options.local_optimizer_max_time);
    for (const auto& [name, value] : parsed_options.local_optimizer_params) {
      local_opt.set_param(name.c_str(), value);
    }
    // Deliberately no local_opt.set_stopval() here, and deliberately no
    // option for one. Both families that consult a local optimizer reset its
    // stopval just before running it, from the outer stopval: see
    // nlopt_set_stopval() in src/algs/auglag/auglag.c (augmented Lagrangian)
    // and in src/algs/mlsl/mlsl.c (multi-level single-linkage). Any value set
    // here would be accepted and then silently discarded, so the outer
    // StopValName() option is the only meaningful way to set it.
    opt.set_local_optimizer(local_opt);
  }

  result->set_solution_result(SolutionResult::kSolutionFound);

  NloptSolverDetails& solver_details =
      result->SetSolverDetailsType<NloptSolverDetails>();

  double minf = 0;
  const double kUnboundedTol = -1E30;
  // Every return code reaches the switch below, including the negative ones
  // that NLopt's C++ wrapper would otherwise turn into exceptions.
  opt.set_exceptions_enabled(false);
  const nlopt::result nlopt_result = opt.optimize(x, minf);
  if (!error_sink.message().empty()) {
    throw std::runtime_error(error_sink.message());
  }
  solver_details.status = nlopt_result;
  // On these two codes NLopt may not have written a point.
  if (nlopt_result != nlopt::INVALID_ARGS &&
      nlopt_result != nlopt::OUT_OF_MEMORY) {
    result->set_x_val(Eigen::Map<Eigen::VectorXd>(x.data(), nx));
  }
  switch (nlopt_result) {
    case nlopt::SUCCESS: {
      result->set_solution_result(SolutionResult::kSolutionFound);
      break;
    }
    case nlopt::STOPVAL_REACHED:
    case nlopt::FTOL_REACHED:
    case nlopt::XTOL_REACHED: {
      // All three of these can stop before the solver has converged, so
      // re-check the constraints. NLopt's constraint-aware algorithms
      // currently gate their stopval test on feasibility, so in practice
      // STOPVAL_REACHED is not expected to arrive here with a violated
      // constraint; it shares this check rather than relying on that
      // remaining true.
      bool all_constraints_satisfied = true;
      auto constraint_test = [&prog, constraint_tol, &all_constraints_satisfied,
                              result](auto constraints) {
        all_constraints_satisfied &= IsVectorOfConstraintsSatisfiedAtSolution(
            prog, constraints, result->get_x_val(), constraint_tol);
      };
      constraint_test(prog.generic_constraints());
      constraint_test(prog.bounding_box_constraints());
      constraint_test(prog.linear_constraints());
      constraint_test(prog.linear_equality_constraints());
      constraint_test(prog.quadratic_constraints());
      constraint_test(prog.lorentz_cone_constraints());
      constraint_test(prog.rotated_lorentz_cone_constraints());

      if (!all_constraints_satisfied) {
        result->set_solution_result(SolutionResult::kInfeasibleConstraints);
      }
      break;
    }
    case nlopt::MAXTIME_REACHED:
    case nlopt::MAXEVAL_REACHED: {
      result->set_solution_result(SolutionResult::kIterationLimit);
      break;
    }
    case nlopt::INVALID_ARGS: {
      result->set_solution_result(SolutionResult::kInvalidInput);
      break;
    }
    case nlopt::ROUNDOFF_LIMITED: {
      if (minf < kUnboundedTol) {
        result->set_solution_result(SolutionResult::kUnbounded);
        minf = MathematicalProgram::kUnboundedCost;
      } else {
        result->set_solution_result(SolutionResult::kSolverSpecificError);
      }
      break;
    }
    default: {
      result->set_solution_result(SolutionResult::kSolverSpecificError);
    }
  }
  // NLopt can report success with a NaN solution (#24995).
  if (result->get_solution_result() == SolutionResult::kSolutionFound &&
      result->get_x_val().array().isNaN().any()) {
    result->set_solution_result(SolutionResult::kSolverSpecificError);
  }

  result->set_optimal_cost(minf);
}

}  // namespace solvers
}  // namespace drake
