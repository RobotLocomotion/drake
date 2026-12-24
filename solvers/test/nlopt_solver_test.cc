#include "drake/solvers/nlopt_solver.h"

#include <iterator>
#include <limits>
#include <memory>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include <fmt/format.h>
#include <gtest/gtest.h>

#include "drake/common/test_utilities/eigen_matrix_compare.h"
#include "drake/common/test_utilities/expect_throws_message.h"
#include "drake/math/autodiff.h"
#include "drake/solvers/mathematical_program.h"
#include "drake/solvers/test/linear_program_examples.h"
#include "drake/solvers/test/mathematical_program_test_util.h"
#include "drake/solvers/test/quadratic_program_examples.h"

namespace drake {
namespace solvers {
namespace test {
TEST_F(UnboundedLinearProgramTest0, TestNlopt) {
  prog_->SetInitialGuessForAllVariables(Eigen::Vector2d::Zero());
  NloptSolver solver;
  MathematicalProgramResult result;
  solver.Solve(*prog_, {}, {}, &result);
  EXPECT_FALSE(result.is_success());
  EXPECT_EQ(result.get_solution_result(), SolutionResult::kUnbounded);
  const int NLOPT_ROUNDOFF_LIMITED = -4;
  EXPECT_EQ(result.get_solver_details<NloptSolver>().status,
            NLOPT_ROUNDOFF_LIMITED);
  EXPECT_EQ(result.get_optimal_cost(),
            -std::numeric_limits<double>::infinity());

  const int NLOPT_MAXEVAL_REACHED = 5;
  SolverOptions solver_options1;
  solver_options1.SetOption(solver.solver_id(), NloptSolver::MaxEvalName(), 1);
  solver.Solve(*prog_, {}, solver_options1, &result);
  EXPECT_EQ(result.get_solver_details<NloptSolver>().status,
            NLOPT_MAXEVAL_REACHED);
  EXPECT_EQ(result.get_solution_result(), SolutionResult::kIterationLimit);
  EXPECT_TRUE(result.get_x_val().allFinite());

  const int NLOPT_MAXTIME_REACHED = 6;
  SolverOptions solver_options2;
  solver_options2.SetOption(solver.solver_id(), NloptSolver::MaxTimeName(),
                            1e-10);
  solver.Solve(*prog_, {}, solver_options2, &result);
  EXPECT_EQ(result.get_solver_details<NloptSolver>().status,
            NLOPT_MAXTIME_REACHED);

  // The cost is unbounded below, so any finite stopval is reached.
  const int NLOPT_STOPVAL_REACHED = 2;
  SolverOptions solver_options3;
  solver_options3.SetOption(solver.solver_id(), NloptSolver::StopValName(),
                            -100.0);
  solver.Solve(*prog_, {}, solver_options3, &result);
  EXPECT_EQ(result.get_solver_details<NloptSolver>().status,
            NLOPT_STOPVAL_REACHED);
  EXPECT_LE(result.get_optimal_cost(), -100.0);
  // The point NLopt stopped at is feasible here, so the feasibility
  // re-check leaves the result as a success.
  EXPECT_TRUE(
      prog_->CheckSatisfied(prog_->GetAllConstraints(), result.get_x_val()));
  EXPECT_TRUE(result.is_success());
  EXPECT_EQ(result.get_solution_result(), SolutionResult::kSolutionFound);
}

// Regression test for issue #24960: a constraint row with vacuous bounds
// (-inf, inf) should be ignored, not cause a solver error.
GTEST_TEST(NloptSolverTest, VacuousConstraintRow) {
  MathematicalProgram prog;
  auto x = prog.NewContinuousVariables<2>();
  prog.AddCost(x.cast<symbolic::Expression>().dot(x));
  const double kInf = std::numeric_limits<double>::infinity();
  Eigen::Matrix<double, 2, 2> A;
  A << 1, 1, 1, -1;
  Eigen::Vector2d lb(1.0, -kInf);
  Eigen::Vector2d ub(1.0, kInf);
  prog.AddLinearConstraint(A, lb, ub, x);
  prog.SetInitialGuess(x, Eigen::Vector2d::Zero());
  NloptSolver solver;
  const auto result = solver.Solve(prog);
  EXPECT_TRUE(result.is_success());
  EXPECT_NEAR(result.GetSolution(x)(0) + result.GetSolution(x)(1), 1.0, 1e-6);
}

// Solves `prog` from `initial_guess` with several gradient-based algorithms,
// and checks that each one finds `x_expected`.
void CheckGradientBasedAlgorithms(
    const MathematicalProgram& prog,
    const Eigen::Ref<const Eigen::VectorXd>& initial_guess,
    const Eigen::Ref<const Eigen::VectorXd>& x_expected) {
  // Pairs of an algorithm and its local algorithm, if it takes one.
  for (const auto& [algorithm, local_algorithm] :
       std::vector<std::pair<std::string, std::string>>{
           {"LD_SLSQP", ""},
           {"LD_AUGLAG", "LD_SLSQP"},
           {"LD_AUGLAG_EQ", "LD_SLSQP"}}) {
    SCOPED_TRACE(fmt::format("{} {}", algorithm, local_algorithm));
    NloptSolver solver;
    SolverOptions options;
    options.SetOption(solver.id(), NloptSolver::AlgorithmName(), algorithm);
    if (!local_algorithm.empty()) {
      options.SetOption(solver.id(), NloptSolver::LocalOptimizerAlgorithmName(),
                        local_algorithm);
    }
    MathematicalProgramResult result;
    ASSERT_NO_THROW(result = solver.Solve(prog, initial_guess, options));
    EXPECT_TRUE(result.is_success());
    EXPECT_TRUE(CompareMatrices(result.get_x_val(), x_expected, 1e-3));
  }
}

// Regression test: in a constraint that also has a row with two finite bounds,
// a row with only an upper bound was passed to NLopt a second time, with the
// wrong sign on its gradient. The gradient-based algorithms then failed.
GTEST_TEST(NloptSolverTest, TwoSidedAndOneSidedRows) {
  const double kInf = std::numeric_limits<double>::infinity();
  // The second row says x(0) <= x(1), as an upper or as a lower bound.
  for (const bool use_upper : {true, false}) {
    SCOPED_TRACE(fmt::format("use_upper={}", use_upper));
    MathematicalProgram prog;
    auto x = prog.NewContinuousVariables<2>();
    const Eigen::Vector2d x_target(2, 0);
    prog.AddQuadraticErrorCost(1.0, x_target, x);
    Eigen::Matrix2d A;
    A << 1, 1, (use_upper ? 1 : -1), (use_upper ? -1 : 1);
    prog.AddLinearConstraint(A, Eigen::Vector2d(-10, use_upper ? -kInf : 0),
                             Eigen::Vector2d(10, use_upper ? 0 : kInf), x);
    // Start from the unconstrained minimum, which violates the second row.
    CheckGradientBasedAlgorithms(prog, x_target, Eigen::Vector2d(1, 1));
  }
}

// Like TwoSidedAndOneSidedRows, but for a generic nonlinear constraint.
GTEST_TEST(NloptSolverTest, TwoSidedAndOneSidedRowsNonlinear) {
  const double kInf = std::numeric_limits<double>::infinity();
  MathematicalProgram prog;
  auto x = prog.NewContinuousVariables<2>();
  const Eigen::Vector2d x_target(2, 0);
  prog.AddQuadraticErrorCost(1.0, x_target, x);
  // For x(0) + x(1) > -1, the second row says x(0) <= x(1).
  const Vector2<symbolic::Expression> g(x(0) + x(1),
                                        (x(0) - x(1)) * (x(0) + x(1) + 1));
  prog.AddConstraint(g, Eigen::Vector2d(-10, -kInf), Eigen::Vector2d(10, 0));
  ASSERT_EQ(prog.generic_constraints().size(), 1);
  CheckGradientBasedAlgorithms(prog, x_target, Eigen::Vector2d(1, 1));
}

// One constraint with every kind of row: two-sided, upper-only, lower-only,
// vacuous, and equality. Row i bounds y(i), where y = Rx and R is orthogonal.
// So the y nearest to y_target is found by clamping y_target to the bounds.
GTEST_TEST(NloptSolverTest, AllKindsOfRows) {
  const double kInf = std::numeric_limits<double>::infinity();
  using Vector5d = Eigen::Matrix<double, 5, 1>;
  Vector5d lb, ub;
  lb << -1, -kInf, -1, -kInf, 0.5;
  ub << 1, 1, kInf, kInf, 0.5;
  const Vector5d v = Vector5d(1, 2, 3, 4, 5).normalized();
  const Eigen::Matrix<double, 5, 5> R =
      Eigen::Matrix<double, 5, 5>::Identity() - 2 * v * v.transpose();
  const std::vector<Vector5d> y_targets{
      // Violates the upper bound of row 0, row 1, and row 2.
      Vector5d(3, 3, -3, 3, 3),
      // Violates the lower bound of row 0.
      Vector5d(-3, -3, 3, -3, -3),
      // Violates nothing.
      Vector5d(0.1, -0.2, 0.3, -0.4, 0.5)};
  for (const Vector5d& y_target : y_targets) {
    SCOPED_TRACE(fmt::format("y_target(0)={}", y_target(0)));
    const Vector5d y_expected = y_target.cwiseMax(lb).cwiseMin(ub);
    const Vector5d x_target = R.transpose() * y_target;
    MathematicalProgram prog;
    auto x = prog.NewContinuousVariables<5>();
    prog.AddQuadraticErrorCost(1.0, x_target, x);
    prog.AddLinearConstraint(R, lb, ub, x);
    CheckGradientBasedAlgorithms(prog, x_target, R.transpose() * y_expected);
  }
}

// One evaluation of a cost or constraint.
struct EvalRecord {
  bool is_autodiff{};
  Eigen::VectorXd x;
};

// The function |x - (2, 0, 0)|², which records each evaluation in `log`.
struct RecordingCost {
  static size_t numInputs() { return 3; }
  static size_t numOutputs() { return 1; }

  template <typename T>
  void eval(const Eigen::Ref<const VectorX<T>>& x, VectorX<T>* y) const {
    log->push_back({std::is_same_v<T, AutoDiffXd>, math::DiscardGradient(x)});
    (*y)(0) = (x(0) - 2.0) * (x(0) - 2.0) + x(1) * x(1) + x(2) * x(2);
  }

  std::vector<EvalRecord>* log{};
};

// The function (x(0) + x(1), x(0) - x(1), x(2)), which records each evaluation
// in `log`.
struct RecordingConstraint {
  static size_t numInputs() { return 3; }
  static size_t numOutputs() { return 3; }

  template <typename T>
  void eval(const Eigen::Ref<const VectorX<T>>& x, VectorX<T>* y) const {
    log->push_back({std::is_same_v<T, AutoDiffXd>, math::DiscardGradient(x)});
    (*y)(0) = x(0) + x(1);
    (*y)(1) = x(0) - x(1);
    (*y)(2) = x(2);
  }

  std::vector<EvalRecord>* log{};
};

// Checks that each evaluation in `log` was needed.
void CheckEvaluations(const std::vector<EvalRecord>& log,
                      bool algorithm_uses_gradients) {
  ASSERT_FALSE(log.empty());
  int num_autodiff = 0;
  for (int i = 0; i < std::ssize(log); ++i) {
    num_autodiff += log[i].is_autodiff;
    if (i > 0 && log[i].x == log[i - 1].x) {
      // The only reason to repeat a point is to get its gradient.
      EXPECT_FALSE(log[i - 1].is_autodiff) << fmt::format("i={}", i);
      EXPECT_TRUE(log[i].is_autodiff) << fmt::format("i={}", i);
    }
  }
  EXPECT_EQ(num_autodiff > 0, algorithm_uses_gradients);
}

// Costs and constraints are evaluated with AutoDiffXd only when NLopt asks for
// a gradient, and are not evaluated again at a point whose results are known.
GTEST_TEST(NloptSolverTest, AvoidsUnneededEvaluations) {
  const double kInf = std::numeric_limits<double>::infinity();
  for (const std::string algorithm : {"LD_SLSQP", "LD_AUGLAG", "LN_COBYLA"}) {
    SCOPED_TRACE(algorithm);
    std::vector<EvalRecord> cost_log;
    std::vector<EvalRecord> constraint_log;
    MathematicalProgram prog;
    auto x = prog.NewContinuousVariables<3>();
    prog.AddCost(MakeFunctionCost(RecordingCost{&cost_log}), x);
    // This has a two-sided row, an upper-only row, and an equality row, so
    // NloptSolver passes it to NLopt as three constraints.
    prog.AddConstraint(
        std::make_shared<EvaluatorConstraint<>>(
            MakeFunctionEvaluator(RecordingConstraint{&constraint_log}),
            Eigen::Vector3d(-10, -kInf, 1), Eigen::Vector3d(10, 0, 1)),
        x);
    NloptSolver solver;
    SolverOptions options;
    options.SetOption(solver.id(), NloptSolver::AlgorithmName(), algorithm);
    // Only LD_AUGLAG uses this.
    options.SetOption(solver.id(), NloptSolver::LocalOptimizerAlgorithmName(),
                      "LD_SLSQP");
    const MathematicalProgramResult result =
        solver.Solve(prog, Eigen::Vector3d(2, 0, 0), options);
    EXPECT_TRUE(result.is_success());
    EXPECT_TRUE(
        CompareMatrices(result.get_x_val(), Eigen::Vector3d(1, 1, 1), 1e-3));

    // Ignore the last evaluation of the constraint. It may be NloptSolver's own
    // check that the solution is feasible.
    ASSERT_FALSE(constraint_log.empty());
    constraint_log.pop_back();

    const bool uses_gradients = algorithm != "LN_COBYLA";
    CheckEvaluations(cost_log, uses_gradients);
    CheckEvaluations(constraint_log, uses_gradients);
  }
}

// Constraint x >= 1 whose gradient is NaN for 0.4 < x < 0.6.
class NanGradientConstraint final : public Constraint {
 public:
  DRAKE_NO_COPY_NO_MOVE_NO_ASSIGN(NanGradientConstraint);

  NanGradientConstraint()
      : Constraint(1, 1, Vector1d(1.0),
                   Vector1d(std::numeric_limits<double>::infinity())) {}

 private:
  void DoEval(const Eigen::Ref<const Eigen::VectorXd>& x,
              Eigen::VectorXd* y) const final {
    *y = x;
  }

  void DoEval(const Eigen::Ref<const AutoDiffVecXd>& x,
              AutoDiffVecXd* y) const final {
    *y = x;
    if (0.4 < x(0).value() && x(0).value() < 0.6) {
      (*y)(0).derivatives().setConstant(
          std::numeric_limits<double>::quiet_NaN());
    }
  }

  void DoEval(const Eigen::Ref<const VectorX<symbolic::Variable>>& x,
              VectorX<symbolic::Expression>* y) const final {
    *y = x.cast<symbolic::Expression>();
  }
};

// Regression test for issue #24995: NLopt can terminate with a NaN solution,
// which must not be reported as a success.
GTEST_TEST(NloptSolverTest, NanSolutionIsNotSuccess) {
  MathematicalProgram prog;
  auto x = prog.NewContinuousVariables<1>();
  prog.AddQuadraticCost(pow(x(0) - 2.0, 2));
  prog.AddConstraint(std::make_shared<NanGradientConstraint>(), x);
  NloptSolver solver;
  SolverOptions options;
  options.SetOption(solver.id(), NloptSolver::AlgorithmName(), "LD_AUGLAG_EQ");
  // Keeps the test fast; NLopt still stops on XTOL_REACHED at NaN.
  options.SetOption(solver.id(), NloptSolver::MaxEvalName(), 10);
  const auto result = solver.Solve(prog, Vector1d(0.5), options);
  EXPECT_FALSE(result.is_success());
  EXPECT_EQ(result.get_solution_result(), SolutionResult::kSolverSpecificError);
}

// On a negative return code, the result still carries NLopt's status and the
// point it returned.
GTEST_TEST(NloptSolverTest, RoundoffLimitedKeepsPoint) {
  MathematicalProgram prog;
  auto x = prog.NewContinuousVariables<2>();
  prog.AddQuadraticCost(pow(x(0) - 1, 2) + pow(x(1) - 2, 2));
  // A repeated equality constraint is rank deficient; the default LD_SLSQP
  // stops on it with NLOPT_ROUNDOFF_LIMITED.
  prog.AddLinearEqualityConstraint(x(0) + x(1) == 1);
  prog.AddLinearEqualityConstraint(x(0) + x(1) == 1);
  NloptSolver solver;
  const auto result = solver.Solve(prog, Eigen::Vector2d(0.3, 0.4));
  const int NLOPT_ROUNDOFF_LIMITED = -4;
  EXPECT_FALSE(result.is_success());
  EXPECT_EQ(result.get_solution_result(), SolutionResult::kSolverSpecificError);
  EXPECT_EQ(result.get_solver_details<NloptSolver>().status,
            NLOPT_ROUNDOFF_LIMITED);
  EXPECT_EQ(result.get_x_val().size(), 2);
  EXPECT_TRUE(result.get_x_val().allFinite());
}

// NLopt rejects these arguments before optimizing, so there is no point.
// This also covers OUT_OF_MEMORY, which is handled the same way but is
// impractical to trigger.
GTEST_TEST(NloptSolverTest, InvalidArgsHasNoPoint) {
  MathematicalProgram prog;
  auto x = prog.NewContinuousVariables<2>();
  prog.AddQuadraticCost(x.cast<symbolic::Expression>().dot(x));
  NloptSolver solver;
  SolverOptions options;
  // A global algorithm requires finite bounds on every variable.
  options.SetOption(solver.id(), NloptSolver::AlgorithmName(), "GN_DIRECT");
  const auto result = solver.Solve(prog, Eigen::Vector2d(0.3, 0.4), options);
  const int NLOPT_INVALID_ARGS = -2;
  EXPECT_FALSE(result.is_success());
  EXPECT_EQ(result.get_solution_result(), SolutionResult::kInvalidInput);
  EXPECT_EQ(result.get_solver_details<NloptSolver>().status,
            NLOPT_INVALID_ARGS);
  EXPECT_TRUE(result.get_x_val().array().isNaN().all());
}

class ThrowCost final : public Cost {
 public:
  ThrowCost() : Cost(1, "ThrowCost") {}

 private:
  void DoEval(const Eigen::Ref<const Eigen::VectorXd>& x,
              Eigen::VectorXd* y) const final {
    EvalGeneric();
  }

  void DoEval(const Eigen::Ref<const AutoDiffVecXd>& x,
              AutoDiffVecXd* y) const final {
    EvalGeneric();
  }

  void DoEval(const Eigen::Ref<const VectorX<symbolic::Variable>>& x,
              VectorX<symbolic::Expression>* y) const final {
    EvalGeneric();
  }

  void EvalGeneric() const {
    throw std::runtime_error("ThrowCost::EvalGeneric");
  }
};

class ThrowConstraint final : public Constraint {
 public:
  ThrowConstraint()
      : Constraint(1, 1, Vector1d(0.0), Vector1d(1.0), "ThrowConstraint") {}

 private:
  void DoEval(const Eigen::Ref<const Eigen::VectorXd>& x,
              Eigen::VectorXd* y) const final {
    EvalGeneric();
  }

  void DoEval(const Eigen::Ref<const AutoDiffVecXd>& x,
              AutoDiffVecXd* y) const final {
    EvalGeneric();
  }

  void DoEval(const Eigen::Ref<const VectorX<symbolic::Variable>>& x,
              VectorX<symbolic::Expression>* y) const final {
    EvalGeneric();
  }

  void EvalGeneric() const {
    throw std::runtime_error("ThrowConstraint::EvalGeneric");
  }
};

GTEST_TEST(NloptSolverTest, TestCostExceptionHandling) {
  MathematicalProgram prog;
  const auto x = prog.NewContinuousVariables<1>();
  prog.AddCost(std::make_shared<ThrowCost>(), x);
  NloptSolver solver;
  DRAKE_EXPECT_THROWS_MESSAGE(solver.Solve(prog),
                              "Exception.*NLopt.*ThrowCost.*");
}

GTEST_TEST(NloptSolverTest, TestConstraintExceptionHandling) {
  MathematicalProgram prog;
  const auto x = prog.NewContinuousVariables<1>();
  prog.AddQuadraticCost(x(0) * x(0));
  prog.AddConstraint(std::make_shared<ThrowConstraint>(), x);
  NloptSolver solver;
  DRAKE_EXPECT_THROWS_MESSAGE(solver.Solve(prog),
                              "Exception.*NLopt.*ThrowConstraint.*");
}

GTEST_TEST(QPtest, TestUnitBallExample) {
  NloptSolver solver;
  TestQPonUnitBallExample(solver);
}

GTEST_TEST(NloptSolverTest, TestNonconvexQP) {
  NloptSolver solver;
  TestNonconvexQP(solver, false);
}

GTEST_TEST(NloptSolverTest, SetAlgorithm) {
  MathematicalProgram prog;
  auto x = prog.NewContinuousVariables<2>();
  prog.AddQuadraticCost(Eigen::Matrix2d::Identity(), Eigen::Vector2d::Ones(), x,
                        true /*is_convex */);
  prog.AddBoundingBoxConstraint(1, 2, x);
  NloptSolver solver;
  SolverOptions solver_options;
  solver_options.SetOption(solver.id(), NloptSolver::AlgorithmName(),
                           "LD_CCSAQ");
  const auto result =
      solver.Solve(prog, Eigen::VectorXd::Ones(2), solver_options);
  ASSERT_TRUE(result.is_success());

  solver_options.SetOption(solver.id(), NloptSolver::AlgorithmName(),
                           "FOO_BAR");
  DRAKE_EXPECT_THROWS_MESSAGE(
      solver.Solve(prog, Eigen::VectorXd::Ones(2), solver_options),
      ".*Unknown.*algorithm.*");
}

const Eigen::Vector2d kLocalOptimizerInitialGuess(0.5, 0.8);

// By default the f tolerances are disabled and NLopt stops on XTOL. Each f
// tolerance below is wide enough that the very first step satisfies it, so it
// must take over as the reason NLopt stops.
TEST_F(QuadraticEqualityConstrainedProgram1, FTolerances) {
  NloptSolver solver;
  const int NLOPT_FTOL_REACHED = 3;
  const int NLOPT_XTOL_REACHED = 4;
  const auto baseline = solver.Solve(*prog_, kLocalOptimizerInitialGuess, {});
  ASSERT_TRUE(baseline.is_success());
  EXPECT_EQ(baseline.get_solver_details<NloptSolver>().status,
            NLOPT_XTOL_REACHED);

  SolverOptions ftol_rel_options;
  ftol_rel_options.SetOption(solver.id(), NloptSolver::FRelativeToleranceName(),
                             1e3);
  const auto ftol_rel_result =
      solver.Solve(*prog_, kLocalOptimizerInitialGuess, ftol_rel_options);
  EXPECT_EQ(ftol_rel_result.get_solver_details<NloptSolver>().status,
            NLOPT_FTOL_REACHED);

  SolverOptions ftol_abs_options;
  ftol_abs_options.SetOption(solver.id(), NloptSolver::FAbsoluteToleranceName(),
                             1e3);
  const auto ftol_abs_result =
      solver.Solve(*prog_, kLocalOptimizerInitialGuess, ftol_abs_options);
  EXPECT_EQ(ftol_abs_result.get_solver_details<NloptSolver>().status,
            NLOPT_FTOL_REACHED);
}

TEST_F(QuadraticEqualityConstrainedProgram1, LocalOptimizerDefaults) {
  NloptSolver solver;
  // With no local optimizer named, NLopt defaults it to LD_MMA with the
  // outer x tolerances and no evaluation cap, so naming LD_MMA explicitly
  // must change nothing.
  SolverOptions implicit_options;
  implicit_options.SetOption(solver.id(), NloptSolver::AlgorithmName(),
                             "LD_AUGLAG_EQ");
  const auto implicit_result =
      solver.Solve(*prog_, kLocalOptimizerInitialGuess, implicit_options);

  SolverOptions explicit_options = implicit_options;
  explicit_options.SetOption(
      solver.id(), NloptSolver::LocalOptimizerAlgorithmName(), "LD_MMA");
  const auto explicit_result =
      solver.Solve(*prog_, kLocalOptimizerInitialGuess, explicit_options);

  EXPECT_EQ(implicit_result.get_solution_result(),
            explicit_result.get_solution_result());
  EXPECT_TRUE(CompareMatrices(implicit_result.GetSolution(x_),
                              explicit_result.GetSolution(x_), 1e-12));
}

TEST_F(QuadraticEqualityConstrainedProgram1, LocalOptimizerMaxEval) {
  NloptSolver solver;
  SolverOptions options;
  options.SetOption(solver.id(), NloptSolver::AlgorithmName(), "LD_AUGLAG_EQ");
  options.SetOption(solver.id(), NloptSolver::LocalOptimizerAlgorithmName(),
                    "LD_MMA");
  options.SetOption(solver.id(), NloptSolver::MaxEvalName(), 50);
  const auto uncapped =
      solver.Solve(*prog_, kLocalOptimizerInitialGuess, options);

  // Truncating each subproblem to a single evaluation changes the iterates.
  options.SetOption(solver.id(), NloptSolver::LocalOptimizerMaxEvalName(), 1);
  const auto capped =
      solver.Solve(*prog_, kLocalOptimizerInitialGuess, options);

  EXPECT_FALSE(
      CompareMatrices(uncapped.GetSolution(x_), capped.GetSolution(x_), 1e-12));
}

TEST_F(QuadraticEqualityConstrainedProgram1, LocalOptimizerFTolerance) {
  NloptSolver solver;
  SolverOptions options;
  options.SetOption(solver.id(), NloptSolver::AlgorithmName(), "LD_AUGLAG_EQ");
  options.SetOption(solver.id(), NloptSolver::LocalOptimizerAlgorithmName(),
                    "LD_MMA");
  options.SetOption(solver.id(), NloptSolver::MaxEvalName(), 50);
  const auto uncapped =
      solver.Solve(*prog_, kLocalOptimizerInitialGuess, options);

  // A wide enough f tolerance stops each subproblem almost immediately, so
  // the outer algorithm follows a different path and lands elsewhere.
  options.SetOption(solver.id(),
                    NloptSolver::LocalOptimizerFAbsoluteToleranceName(), 1e3);
  const auto capped =
      solver.Solve(*prog_, kLocalOptimizerInitialGuess, options);

  EXPECT_FALSE(
      CompareMatrices(uncapped.GetSolution(x_), capped.GetSolution(x_), 1e-12));
}

TEST_F(QuadraticEqualityConstrainedProgram1, LocalOptimizerAlgorithm) {
  NloptSolver solver;
  // Drake's NLopt build omits src/algs/luksan/**, so the derivative-based
  // local algorithms are LD_MMA, LD_CCSAQ and LD_SLSQP.
  SolverOptions options;
  options.SetOption(solver.id(), NloptSolver::AlgorithmName(), "LD_AUGLAG_EQ");
  options.SetOption(solver.id(), NloptSolver::LocalOptimizerAlgorithmName(),
                    "LD_SLSQP");
  CheckSolution(solver, kLocalOptimizerInitialGuess, options, 1E-4,
                false /* check dual */);
}

TEST_F(QuadraticEqualityConstrainedProgram1, LocalOptimizerUnknownAlgorithm) {
  NloptSolver solver;
  SolverOptions options;
  options.SetOption(solver.id(), NloptSolver::AlgorithmName(), "LD_AUGLAG_EQ");
  options.SetOption(solver.id(), NloptSolver::LocalOptimizerAlgorithmName(),
                    "FOO_BAR");
  DRAKE_EXPECT_THROWS_MESSAGE(
      solver.Solve(*prog_, kLocalOptimizerInitialGuess, options),
      ".*Unknown.*algorithm.*");
}

TEST_F(QuadraticEqualityConstrainedProgram1, LocalOptimizerUnused) {
  NloptSolver solver;
  // The default LD_SLSQP has no local optimizer, so the options are ignored.
  const auto plain = solver.Solve(*prog_, kLocalOptimizerInitialGuess, {});

  SolverOptions options;
  options.SetOption(solver.id(), NloptSolver::LocalOptimizerAlgorithmName(),
                    "LD_SLSQP");
  options.SetOption(solver.id(), NloptSolver::LocalOptimizerMaxEvalName(), 3);
  options.SetOption(solver.id(),
                    NloptSolver::LocalOptimizerFRelativeToleranceName(), 1e3);
  options.SetOption(solver.id(),
                    NloptSolver::LocalOptimizerFAbsoluteToleranceName(), 1e3);
  const auto unused =
      solver.Solve(*prog_, kLocalOptimizerInitialGuess, options);

  ASSERT_TRUE(unused.is_success());
  EXPECT_TRUE(
      CompareMatrices(plain.GetSolution(x_), unused.GetSolution(x_), 1e-12));
}

// LD_MMA rejects a negative rho_init, which shows the value reaches NLopt.
TEST_F(QuadraticEqualityConstrainedProgram1, LocalOptimizerParamPrefix) {
  NloptSolver solver;
  SolverOptions options;
  options.SetOption(solver.id(), NloptSolver::AlgorithmName(), "LD_AUGLAG_EQ");
  options.SetOption(solver.id(), NloptSolver::LocalOptimizerAlgorithmName(),
                    "LD_MMA");
  const auto plain = solver.Solve(*prog_, kLocalOptimizerInitialGuess, options);
  EXPECT_TRUE(plain.is_success());

  options.SetOption(
      solver.id(), NloptSolver::LocalOptimizerParamPrefix() + "rho_init", -1.0);
  const auto with_param =
      solver.Solve(*prog_, kLocalOptimizerInitialGuess, options);
  EXPECT_EQ(with_param.get_solution_result(), SolutionResult::kInvalidInput);
}

// Without a local optimizer algorithm, the local params are ignored rather
// than applied to NLopt's default local optimizer (LD_MMA) or rejected.
TEST_F(QuadraticEqualityConstrainedProgram1,
       LocalOptimizerParamPrefixWithoutAlgorithm) {
  NloptSolver solver;
  SolverOptions options;
  options.SetOption(solver.id(), NloptSolver::AlgorithmName(), "LD_AUGLAG_EQ");
  options.SetOption(
      solver.id(), NloptSolver::LocalOptimizerParamPrefix() + "rho_init", -1.0);
  const auto result =
      solver.Solve(*prog_, kLocalOptimizerInitialGuess, options);
  EXPECT_TRUE(result.is_success());
}

// LD_MMA rejects a negative rho_init, which shows the value reaches NLopt.
GTEST_TEST(NloptSolverTest, ParamPrefix) {
  MathematicalProgram prog;
  auto x = prog.NewContinuousVariables<2>();
  prog.AddLinearConstraint(x(0) >= 1);
  prog.AddQuadraticCost(Eigen::Matrix2d::Identity(), Eigen::Vector2d::Zero(),
                        x);
  const Eigen::Vector2d initial_guess(2.0, 2.0);
  NloptSolver solver;
  SolverOptions options;
  options.SetOption(solver.id(), NloptSolver::AlgorithmName(), "LD_MMA");
  const auto plain = solver.Solve(prog, initial_guess, options);
  EXPECT_TRUE(plain.is_success());

  options.SetOption(solver.id(), NloptSolver::ParamPrefix() + "rho_init", -1.0);
  const auto with_param = solver.Solve(prog, initial_guess, options);
  EXPECT_EQ(with_param.get_solution_result(), SolutionResult::kInvalidInput);
}

// An integer dual_maxeval reaches LD_MMA's dual subproblem; a single
// evaluation there leaves the linear constraint violated.
GTEST_TEST(NloptSolverTest, ParamPrefixIntToDouble) {
  MathematicalProgram prog;
  auto x = prog.NewContinuousVariables<2>();
  // Not a bounding box, so that MMA has a dual subproblem.
  prog.AddLinearConstraint(x(0) + x(1) >= 1);
  prog.AddQuadraticCost(Eigen::Matrix2d::Identity(), Eigen::Vector2d::Zero(),
                        x);
  const Eigen::Vector2d initial_guess(2.0, 2.0);
  const std::string dual_maxeval = NloptSolver::ParamPrefix() + "dual_maxeval";
  NloptSolver solver;
  SolverOptions options;
  options.SetOption(solver.id(), NloptSolver::AlgorithmName(), "LD_MMA");

  options.SetOption(solver.id(), dual_maxeval, 1000);
  const auto large = solver.Solve(prog, initial_guess, options);
  EXPECT_TRUE(large.is_success());
  EXPECT_TRUE(
      CompareMatrices(large.GetSolution(x), Eigen::Vector2d(0.5, 0.5), 1e-6));

  options.SetOption(solver.id(), dual_maxeval, 1);
  const auto small = solver.Solve(prog, initial_guess, options);
  EXPECT_EQ(small.get_solution_result(),
            SolutionResult::kInfeasibleConstraints);
}

// A prefixed param must be numeric, and the prefixes do not relax the
// rejection of unrecognized option names.
GTEST_TEST(NloptSolverTest, ParamPrefixErrors) {
  MathematicalProgram prog;
  auto x = prog.NewContinuousVariables<2>();
  prog.AddQuadraticCost(Eigen::Matrix2d::Identity(), Eigen::Vector2d::Zero(),
                        x);
  NloptSolver solver;

  SolverOptions string_options;
  string_options.SetOption(
      solver.id(), NloptSolver::ParamPrefix() + "dual_ftol_rel", "1e-3");
  DRAKE_EXPECT_THROWS_MESSAGE(solver.Solve(prog, {}, string_options),
                              ".*floating-point or integer.*dual_ftol_rel.*");

  SolverOptions unknown_options;
  unknown_options.SetOption(solver.id(), "bad_unrecognized", 1);
  DRAKE_EXPECT_THROWS_MESSAGE(solver.Solve(prog, {}, unknown_options),
                              ".*not recognized.*bad_unrecognized.*");
}

TEST_F(QuadraticEqualityConstrainedProgram1, Test) {
  NloptSolver solver;
  CheckSolution(solver, Eigen::Vector2d(0.5, 0.8), std::nullopt, 1E-4,
                false /* check dual */);
}

GTEST_TEST(NloptSolverTest, TestL2NormCost) {
  NloptSolver solver;
  TestL2NormCost(solver, 1e-6);
}
}  // namespace test
}  // namespace solvers
}  // namespace drake
