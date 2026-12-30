#include "drake/solvers/scip_solver.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "drake/common/test_utilities/expect_throws_message.h"
#include "drake/solvers/choose_best_solver.h"
#include "drake/solvers/clarabel_solver.h"
#include "drake/solvers/mathematical_program.h"

namespace drake {
namespace solvers {
namespace {

using symbolic::Expression;
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kTol = 1e-5;

GTEST_TEST(ScipSolverTest, MixedIntegerLinear) {
  MathematicalProgram prog;
  const auto b = prog.NewBinaryVariables<2>();
  const auto x = prog.NewContinuousVariables<1>()[0];
  prog.AddLinearEqualityConstraint(x == b[0] + 2 * b[1]);
  prog.AddLinearConstraint(2 * b[0] + 2 * b[1] >= 3);
  prog.AddBoundingBoxConstraint(-1, 4, x);
  prog.AddLinearCost(x + 2);
  prog.SetInitialGuess(b, Eigen::Vector2d::Ones());
  const ScipSolver solver;
  const auto result = solver.Solve(prog);
  ASSERT_TRUE(result.is_success());
  EXPECT_EQ(result.get_solver_id(), ScipSolver::id());
  EXPECT_NEAR(result.GetSolution(x), 3, kTol);
  EXPECT_NEAR(result.get_optimal_cost(), 5, kTol);
  const auto& details = result.get_solver_details<ScipSolver>();
  EXPECT_NEAR(details.objective_bound, 5, kTol);
  EXPECT_GE(details.solve_time, 0);
  EXPECT_EQ(details.status, "optimal solution found");
}

GTEST_TEST(ScipSolverTest, MixedIntegerQuadratic) {
  MathematicalProgram prog;
  const auto b = prog.NewBinaryVariables<1>()[0];
  const auto x = prog.NewContinuousVariables<1>()[0];
  prog.AddLinearConstraint(x == 1);
  prog.AddQuadraticCost(pow(2 * b + x - 2.5, 2) + 3);
  prog.AddLinearCost(-0.25 * b);
  const auto result = ScipSolver().Solve(prog);
  ASSERT_TRUE(result.is_success());
  EXPECT_NEAR(result.GetSolution(b), 1, kTol);
  EXPECT_NEAR(result.get_optimal_cost(), 3, kTol);
}

GTEST_TEST(ScipSolverTest, LorentzCone) {
  MathematicalProgram prog;
  const auto b = prog.NewBinaryVariables<1>()[0];
  const auto t = prog.NewContinuousVariables<1>()[0];
  const auto x = prog.NewContinuousVariables<1>()[0];
  // Pay 1.25 to enable motion along a segment, then minimize distance to
  // (3, 2). Staying put costs sqrt(13). Moving to x = 2 costs 1.25 + sqrt(5).
  prog.AddBoundingBoxConstraint(0, kInf, x);
  prog.AddLinearConstraint(x <= 2 * b);
  prog.AddLorentzConeConstraint(Vector3<Expression>(t, x - 3, 2));
  prog.AddLinearCost(t + 1.25 * b);
  prog.SetInitialGuess(b, 0);
  const auto result = ScipSolver().Solve(prog);
  ASSERT_TRUE(result.is_success());
  EXPECT_NEAR(result.GetSolution(b), 1, kTol);
  EXPECT_NEAR(result.GetSolution(x), 2, kTol);
  EXPECT_NEAR(result.GetSolution(t), std::sqrt(5), kTol);
  EXPECT_NEAR(result.get_optimal_cost(), 1.25 + std::sqrt(5), kTol);
  EXPECT_TRUE(
      prog.CheckSatisfied(prog.GetAllConstraints(), result.get_x_val(), kTol));
}

GTEST_TEST(ScipSolverTest, RotatedLorentzCone) {
  MathematicalProgram prog;
  const auto b = prog.NewBinaryVariables<1>()[0];
  const auto t = prog.NewContinuousVariables<1>()[0];
  prog.AddRotatedLorentzConeConstraint(Vector3<Expression>(t, 2, b + 1));
  prog.AddLinearCost(t - 2 * b);
  const auto result = ScipSolver().Solve(prog);
  ASSERT_TRUE(result.is_success());
  EXPECT_NEAR(result.GetSolution(b), 1, kTol);
  EXPECT_NEAR(result.GetSolution(t), 2, kTol);
  EXPECT_NEAR(result.get_optimal_cost(), 0, kTol);
}

GTEST_TEST(ScipSolverTest, ClarabelRelaxation) {
  MathematicalProgram prog;
  // Mix the variable order and include an objective offset. The optimum of
  // the relaxation is fractional, so SCIP still needs to enforce integrality.
  const auto x = prog.NewContinuousVariables<1>()[0];
  const auto b = prog.NewBinaryVariables<1>()[0];
  const auto t = prog.NewContinuousVariables<1>()[0];
  prog.AddBoundingBoxConstraint(-2, 2, x);
  prog.AddLinearEqualityConstraint(x == 2 * b - 0.75);
  prog.AddLorentzConeConstraint(Vector3<Expression>(t, x, 1));
  prog.AddLinearCost(2 * t - 5);
  const ScipSolver solver;
  SolverOptions options;
  options.SetOption(solver.id(), "presolving/maxrounds", 0);
  options.SetOption(solver.id(), "presolving/maxrestarts", 0);
  options.SetOption(solver.id(), "relaxing/clarabel/freq", 1);
  options.SetOption(solver.id(), "limits/time", 10.);
  if (!ClarabelSolver::is_available()) {
    DRAKE_EXPECT_THROWS_MESSAGE(
        solver.Solve(prog, {}, options),
        "Unknown SCIP parameter: relaxing/clarabel/freq");
    return;
  }
  const auto result = solver.Solve(prog, {}, options);
  ASSERT_TRUE(result.is_success());
  EXPECT_NEAR(result.get_optimal_cost(), -2.5, kTol);
  EXPECT_NEAR(result.GetSolution(b), 0, kTol);
  const auto& details = result.get_solver_details<ScipSolver>();
  EXPECT_GT(details.clarabel_solves, 0);
  EXPECT_GT(details.clarabel_cuts, 0);
  EXPECT_NEAR(details.objective_bound, -2.5, kTol);
  EXPECT_EQ(solver.Solve(prog).get_solver_details<ScipSolver>().clarabel_solves,
            0);
}

GTEST_TEST(ScipSolverTest, ClarabelRotatedAndNormCost) {
  if (!ClarabelSolver::is_available()) GTEST_SKIP();
  MathematicalProgram prog;
  const auto b = prog.NewBinaryVariables<1>();
  const auto t = prog.NewContinuousVariables<1>()[0];
  prog.AddRotatedLorentzConeConstraint(Vector3<Expression>(t, 2, b[0] + 1));
  prog.AddLinearCost(t - 2 * b[0]);
  prog.AddL2NormCost(Eigen::Vector2d(1, 0), Eigen::Vector2d(-0.75, 1), b);
  SolverOptions options;
  options.SetOption(ScipSolver::id(), "presolving/maxrounds", 0);
  options.SetOption(ScipSolver::id(), "relaxing/clarabel/freq", 0);
  options.SetOption(ScipSolver::id(), "heuristics/locks/freq", -1);
  const auto result = ScipSolver().Solve(prog, {}, options);
  ASSERT_TRUE(result.is_success());
  EXPECT_NEAR(result.GetSolution(b)[0], 1, kTol);
  EXPECT_NEAR(result.get_optimal_cost(), std::sqrt(1.0625), kTol);
  EXPECT_GE(result.get_solver_details<ScipSolver>().clarabel_cuts, 2);

  // Quadratic terms disable this optional relaxation.
  prog.AddQuadraticCost(pow(b[0] - 1, 2));
  const auto quadratic = ScipSolver().Solve(prog, {}, options);
  ASSERT_TRUE(quadratic.is_success());
  EXPECT_NEAR(quadratic.get_optimal_cost(), std::sqrt(1.0625), kTol);
  EXPECT_EQ(quadratic.get_solver_details<ScipSolver>().clarabel_solves, 0);
}

GTEST_TEST(ScipSolverTest, ClarabelNodeFrequency) {
  if (!ClarabelSolver::is_available()) GTEST_SKIP();
  // A vertex cover of a five-cycle needs at least three selected vertices.
  // The minimum norm is sqrt(1 + 3(0.6)^2 + 2(0.4)^2).
  MathematicalProgram prog;
  const auto b = prog.NewBinaryVariables<5>();
  const auto t = prog.NewContinuousVariables<1>()[0];
  VectorX<Expression> z(7);
  z[0] = t;
  z[1] = 1;
  for (int i = 0; i < b.size(); ++i) {
    prog.AddLinearConstraint(b[i] + b[(i + 1) % b.size()] >= 1);
    z[i + 2] = b[i] - 0.4;
  }
  prog.AddLorentzConeConstraint(z);
  prog.AddLinearCost(t);
  // Keep the root relaxation fractional and avoid restarts.
  SolverOptions options;
  const ScipSolver solver;
  options.SetOption(solver.id(), "presolving/maxrounds", 0);
  options.SetOption(solver.id(), "presolving/maxrestarts", 0);
  options.SetOption(solver.id(), "separating/maxroundsroot", 0);
  options.SetOption(solver.id(), "separating/maxrounds", 0);
  for (int freq : {0, 1}) {
    options.SetOption(solver.id(), "relaxing/clarabel/freq", freq);
    const auto result = solver.Solve(prog, {}, options);
    ASSERT_TRUE(result.is_success());
    EXPECT_NEAR(result.get_optimal_cost(), std::sqrt(2.4), kTol);
    const auto& details = result.get_solver_details<ScipSolver>();
    if (freq == 0) {
      EXPECT_EQ(details.clarabel_solves, 1);
    } else {
      EXPECT_GT(details.clarabel_solves, 1);
    }
  }
}

GTEST_TEST(ScipSolverTest, MixedIntegerSemidefinite) {
  MathematicalProgram prog;
  const auto b = prog.NewBinaryVariables<2>();
  const auto X = prog.NewSymmetricContinuousVariables<3>();
  prog.AddPositiveSemidefiniteConstraint(X);
  for (int i = 0; i < 3; ++i) {
    prog.AddLinearEqualityConstraint(X(i, i) == 1);
  }
  prog.AddLinearEqualityConstraint(X(0, 1) == 0.8 * b[0]);
  prog.AddLinearEqualityConstraint(X(0, 2) == 0.8 * b[1]);
  prog.AddLinearEqualityConstraint(X(1, 2) == 0);
  prog.AddLinearCost(-2 * b[0] - b[1]);
  // Both binaries being one satisfies every 2x2 minor, but det(X) < 0.
  EXPECT_EQ(ChooseBestSolver(prog), ScipSolver::id());
  const ScipSolver solver;
  const auto result = solver.Solve(prog);
  ASSERT_TRUE(result.is_success());
  EXPECT_NEAR(result.get_optimal_cost(), -2, kTol);
  EXPECT_NEAR(result.GetSolution(b[0]), 1, kTol);
  EXPECT_NEAR(result.GetSolution(b[1]), 0, kTol);
  EXPECT_TRUE(
      prog.CheckSatisfied(prog.GetAllConstraints(), result.get_x_val(), kTol));
  prog.AddLinearConstraint(b[0] + b[1] >= 2);
  EXPECT_EQ(solver.Solve(prog).get_solution_result(),
            SolutionResult::kInfeasibleConstraints);
}

GTEST_TEST(ScipSolverTest, LinearMatrixInequality) {
  MathematicalProgram prog;
  const auto b = prog.NewBinaryVariables<1>();
  const auto t = prog.NewContinuousVariables<1>();
  prog.AddBoundingBoxConstraint(0, 10, t);
  // By the Schur complement, t >= (1 + b)^2 + 1. Split b across two
  // entries of the binding to exercise repeated variables.
  Eigen::Matrix3d F0;
  F0 << 0, 1, 1, 1, 1, 0, 1, 0, 1;
  Eigen::Matrix3d Ft = Eigen::Matrix3d::Zero();
  Ft(0, 0) = 1;
  Eigen::Matrix3d Fb = Eigen::Matrix3d::Zero();
  Fb(0, 1) = Fb(1, 0) = 1;
  prog.AddLinearMatrixInequalityConstraint({F0, 0.25 * Fb, Ft, 0.75 * Fb},
                                           {b, t, b});
  prog.AddLinearCost(t[0] - 4 * b[0]);
  const auto result = ScipSolver().Solve(prog);
  ASSERT_TRUE(result.is_success());
  EXPECT_NEAR(result.GetSolution(b[0]), 1, kTol);
  EXPECT_NEAR(result.GetSolution(t[0]), 5, kTol);
  EXPECT_NEAR(result.get_optimal_cost(), 1, kTol);
  EXPECT_TRUE(
      prog.CheckSatisfied(prog.GetAllConstraints(), result.get_x_val(), kTol));
}

GTEST_TEST(ScipSolverTest, NormCostAndQuadraticConstraint) {
  MathematicalProgram prog;
  const auto x = prog.NewContinuousVariables<1>();
  prog.AddQuadraticConstraint(x[0] * x[0] + 2 * x[0], -kInf, 3);
  prog.AddL2NormCost(Vector1d(2), Vector1d(-4), x);
  const auto result = ScipSolver().Solve(prog);
  ASSERT_TRUE(result.is_success());
  EXPECT_NEAR(result.GetSolution(x[0]), 1, kTol);
  EXPECT_NEAR(result.get_optimal_cost(), 2, kTol);
}

GTEST_TEST(ScipSolverTest, InfeasibleAndUnbounded) {
  MathematicalProgram prog;
  const auto x = prog.NewContinuousVariables<1>()[0];
  prog.AddLinearCost(x);
  const ScipSolver solver;
  const auto unbounded = solver.Solve(prog);
  EXPECT_EQ(unbounded.get_solution_result(), SolutionResult::kUnbounded);
  EXPECT_EQ(unbounded.get_optimal_cost(), MathematicalProgram::kUnboundedCost);
  EXPECT_EQ(unbounded.get_solver_details<ScipSolver>().objective_bound, -kInf);
  prog.AddLorentzConeConstraint(Vector2<Expression>(-1, x));
  const auto infeasible = solver.Solve(prog);
  EXPECT_EQ(infeasible.get_solution_result(),
            SolutionResult::kInfeasibleConstraints);
  EXPECT_EQ(infeasible.get_optimal_cost(),
            MathematicalProgram::kGlobalInfeasibleCost);
  EXPECT_EQ(infeasible.get_solver_details<ScipSolver>().objective_bound, kInf);
  const auto b = prog.NewBinaryVariables<1>()[0];
  prog.AddBoundingBoxConstraint(0.25, 0.75, b);
  EXPECT_EQ(solver.Solve(prog).get_solution_result(),
            SolutionResult::kInfeasibleConstraints);
}

GTEST_TEST(ScipSolverTest, OptionsAndInitialGuess) {
  MathematicalProgram prog;
  const auto b = prog.NewBinaryVariables<2>();
  prog.AddLinearConstraint(b[0] + b[1] >= 0.5);
  prog.AddLinearCost(b[0] + 2 * b[1]);
  SolverOptions options;
  const ScipSolver solver;
  options.SetOption(solver.id(), "presolving/maxrounds", 0);
  options.SetOption(solver.id(), "limits/nodes", 0);
  options.SetOption(solver.id(), "limits/time", 10.0);
  options.SetOption(solver.id(), "misc/catchctrlc", 0);
  const auto result = solver.Solve(prog, Eigen::Vector2d::Ones(), options);
  EXPECT_EQ(result.get_solution_result(), SolutionResult::kIterationLimit);
  EXPECT_EQ(result.get_solver_details<ScipSolver>().status,
            "node limit reached");
  EXPECT_TRUE(std::isfinite(result.get_optimal_cost()));
  EXPECT_TRUE(
      prog.CheckSatisfied(prog.GetAllConstraints(), result.get_x_val()));
  options.SetOption(solver.id(), "unknown/parameter", 1);
  DRAKE_EXPECT_THROWS_MESSAGE(solver.Solve(prog, {}, options),
                              "Unknown SCIP parameter: unknown/parameter");
}

GTEST_TEST(ScipSolverTest, EarlyTermination) {
  MathematicalProgram prog;
  const auto b = prog.NewBinaryVariables<2>();
  prog.AddLinearConstraint(b[0] + b[1] >= 0.5);
  prog.AddLinearCost(b[0] + 2 * b[1]);
  const ScipSolver solver;
  SolverOptions options;
  options.SetOption(solver.id(), "limits/time", 0.0);
  const auto stopped = solver.Solve(prog, {}, options);
  EXPECT_EQ(stopped.get_solution_result(), SolutionResult::kIterationLimit);
  EXPECT_EQ(stopped.get_solver_details<ScipSolver>().objective_bound, -kInf);

  // The initial incumbent meets the primal limit. The variable bounds
  // establish the dual limit before SCIP has to prove optimality.
  const auto check_limit = [&](const char* parameter, double threshold,
                               const char* expected_status) {
    SolverOptions limits;
    limits.SetOption(solver.id(), "presolving/maxrounds", 0);
    limits.SetOption(solver.id(), parameter, threshold);
    const auto result = solver.Solve(prog, Eigen::Vector2d::Ones(), limits);
    EXPECT_EQ(result.get_solution_result(), SolutionResult::kIterationLimit);
    EXPECT_EQ(result.get_solver_details<ScipSolver>().status, expected_status);
    EXPECT_TRUE(
        prog.CheckSatisfied(prog.GetAllConstraints(), result.get_x_val()));
  };
  check_limit("limits/primal", 3.0, "primal limit reached");
  check_limit("limits/dual", 0.0, "dual limit reached");
}

GTEST_TEST(ScipSolverTest, InvalidParameterTypes) {
  MathematicalProgram prog;
  const auto x = prog.NewBinaryVariables<1>()[0];
  prog.AddLinearCost(x);
  const ScipSolver solver;
  SolverOptions options;
  options.SetOption(solver.id(), "misc/catchctrlc", 2);
  DRAKE_EXPECT_THROWS_MESSAGE(
      solver.Solve(prog, {}, options),
      "Invalid value for SCIP parameter: misc/catchctrlc");
  options.SetOption(solver.id(), "misc/catchctrlc", 0);
  options.SetOption(solver.id(), "limits/nodes", 2.5);
  DRAKE_EXPECT_THROWS_MESSAGE(solver.Solve(prog, {}, options),
                              "Invalid value for SCIP parameter: limits/nodes");
}

GTEST_TEST(ScipSolverTest, RejectNonconvex) {
  MathematicalProgram prog;
  const auto x = prog.NewContinuousVariables<1>()[0];
  prog.AddQuadraticCost(-x * x);
  EXPECT_FALSE(ScipSolver::ProgramAttributesSatisfied(prog));
  DRAKE_EXPECT_THROWS_MESSAGE(ScipSolver().Solve(prog), ".*non-convex.*");
}

GTEST_TEST(ScipSolverTest, AvailableSolvers) {
  for (auto type : {ProgramType::kMILP, ProgramType::kMIQP,
                    ProgramType::kMISOCP, ProgramType::kMISDP}) {
    const auto solvers = GetAvailableSolvers(type);
    EXPECT_NE(std::find(solvers.begin(), solvers.end(), ScipSolver::id()),
              solvers.end());
  }
}

}  // namespace
}  // namespace solvers
}  // namespace drake
