import unittest

from pydrake.solvers import (
    ClarabelSolver,
    MathematicalProgram,
    ScipSolver,
    ScipSolverDetails,
    Solve,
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
        self.assertEqual(details.clarabel_solves, 0)
        self.assertEqual(details.clarabel_cuts, 0)

    @unittest.skipUnless(ClarabelSolver().available(), "Requires Clarabel")
    def test_clarabel_relaxation(self):
        prog = MathematicalProgram()
        b = prog.NewBinaryVariables(1)[0]
        t = prog.NewContinuousVariables(1)[0]
        prog.AddLorentzConeConstraint([t, 2 * b - 0.75, 1.0])
        prog.AddLinearCost(t)
        options = SolverOptions()
        options.SetOption(ScipSolver.id(), "presolving/maxrounds", 0)
        options.SetOption(ScipSolver.id(), "presolving/maxrestarts", 0)
        options.SetOption(ScipSolver.id(), "relaxing/clarabel/freq", 0)
        result = ScipSolver().Solve(prog, None, options)
        self.assertTrue(result.is_success())
        self.assertAlmostEqual(result.get_optimal_cost(), 1.25, places=5)
        details = result.get_solver_details()
        self.assertEqual(details.clarabel_solves, 1)
        self.assertGreater(details.clarabel_cuts, 0)

    def test_misdp(self):
        prog = MathematicalProgram()
        b = prog.NewBinaryVariables(1)[0]
        # A 2x2 block could be reformulated as a rotated cone for MOSEK.
        prog.AddLinearMatrixInequalityConstraint(
            X=[[1, b, b], [b, 1, 0], [b, 0, 1]]
        )
        prog.AddLinearCost(-b)
        result = Solve(prog)
        self.assertTrue(result.is_success())
        self.assertEqual(result.get_solver_id(), ScipSolver.id())
        self.assertAlmostEqual(result.GetSolution(b), 0.0)

    def unavailable(self):
        self.assertFalse(ScipSolver().available())
