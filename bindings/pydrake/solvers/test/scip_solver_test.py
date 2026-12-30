import unittest

from pydrake.solvers import (
    MathematicalProgram,
    ScipSolver,
    ScipSolverDetails,
    SolverOptions,
)


class TestScipSolver(unittest.TestCase):
    def test_solve(self):
        solver = ScipSolver()
        self.assertTrue(solver.available())
        self.assertTrue(solver.enabled())
        self.assertEqual(solver.solver_id(), ScipSolver.id())
        self.assertEqual(solver.SolverName(), "SCIP")
        prog = MathematicalProgram()
        b = prog.NewBinaryVariables(1)[0]
        t = prog.NewContinuousVariables(1)[0]
        prog.AddLorentzConeConstraint([t, b - 0.75, 1.0])
        prog.AddLinearCost(t)
        options = SolverOptions()
        options.SetOption(ScipSolver.id(), "limits/time", 10.0)
        result = solver.Solve(prog, None, options)
        self.assertTrue(result.is_success())
        self.assertAlmostEqual(result.GetSolution(b), 1.0)
        self.assertAlmostEqual(result.GetSolution(t), 1.0625**0.5, places=5)
        details = result.get_solver_details()
        self.assertIsInstance(details, ScipSolverDetails)
        self.assertEqual(details.status, "optimal solution found")
        self.assertGreaterEqual(details.solve_time, 0)
        self.assertAlmostEqual(
            details.objective_bound, result.get_optimal_cost(), places=5
        )

    def unavailable(self):
        self.assertFalse(ScipSolver().available())
