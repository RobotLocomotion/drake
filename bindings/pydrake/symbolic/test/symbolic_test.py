import copy
import itertools
import operator
import pickle
import unittest
import warnings

import numpy as np

from pydrake.autodiffutils import InitializeAutoDiff
import pydrake.common
from pydrake.common import _binder
from pydrake.common._symbolic_array import SymbolicArray
from pydrake.common.containers import EqualToDict
from pydrake.common.deprecation import install_numpy_warning_filters
from pydrake.common.test_utilities import numpy_compare
from pydrake.common.test_utilities.algebra_test_util import (
    ScalarAlgebra,
    VectorizedAlgebra,
)
from pydrake.common.test_utilities.pickle_compare import assert_pickle
import pydrake.math as drake_math
import pydrake.symbolic as sym

# TODO(eric.cousineau): Replace usages of `sym` math functions with the
# overloads from `pydrake.math`.

# Define global variables to make the tests less verbose.
dummy = sym.Variable()
x = sym.Variable("x")
y = sym.Variable("y")
z = sym.Variable("z")
w = sym.Variable("w")
a = sym.Variable("a")
b = sym.Variable("b")
c = sym.Variable("c")
e_x = sym.Expression(x)
e_y = sym.Expression(y)
p_x = sym.Polynomial(x)
m_x = sym.Monomial(x)
boolean = sym.Variable(name="boolean", type=sym.Variable.Type.BOOLEAN)


class TestSymbolicVariable(unittest.TestCase):
    def test_is_dummy(self):
        self.assertTrue(dummy.is_dummy())
        self.assertFalse(a.is_dummy())

    def test_id(self):
        self.assertEqual(dummy.get_id(), 0)
        self.assertNotEqual(a.get_id(), 0)

    def test_get_name(self):
        self.assertEqual(a.get_name(), "a")
        self.assertEqual(b.get_name(), "b")
        self.assertEqual(c.get_name(), "c")

    def test_addition(self):
        numpy_compare.assert_equal(x + y, "(x + y)")
        numpy_compare.assert_equal(x + 1, "(1 + x)")
        numpy_compare.assert_equal(1 + x, "(1 + x)")

    def test_subtraction(self):
        numpy_compare.assert_equal(x - y, "(x - y)")
        numpy_compare.assert_equal(x - 1, "(-1 + x)")
        numpy_compare.assert_equal(1 - x, "(1 - x)")

    def test_multiplication(self):
        numpy_compare.assert_equal(x * y, "(x * y)")
        numpy_compare.assert_equal(x * 1, "x")
        numpy_compare.assert_equal(1 * x, "x")

    def test_division(self):
        numpy_compare.assert_equal(x / y, "(x / y)")
        numpy_compare.assert_equal(x / 1, "x")
        numpy_compare.assert_equal(1 / x, "(1 / x)")

    def test_unary_operators(self):
        numpy_compare.assert_equal(+x, "x")
        numpy_compare.assert_equal(-x, "(-1 * x)")

    def test_relational_operators(self):
        # Variable rop float
        numpy_compare.assert_equal(x >= 1, "(x >= 1)")
        numpy_compare.assert_equal(x > 1, "(x > 1)")
        numpy_compare.assert_equal(x <= 1, "(x <= 1)")
        numpy_compare.assert_equal(x < 1, "(x < 1)")
        numpy_compare.assert_equal(x == 1, "(x == 1)")
        numpy_compare.assert_equal(x != 1, "(x != 1)")

        # float rop Variable
        numpy_compare.assert_equal(1 < y, "(y > 1)")
        numpy_compare.assert_equal(1 <= y, "(y >= 1)")
        numpy_compare.assert_equal(1 > y, "(y < 1)")
        numpy_compare.assert_equal(1 >= y, "(y <= 1)")
        numpy_compare.assert_equal(1 == y, "(y == 1)")
        numpy_compare.assert_equal(1 != y, "(y != 1)")

        # Variable rop Variable
        numpy_compare.assert_equal(x < y, "(x < y)")
        numpy_compare.assert_equal(x <= y, "(x <= y)")
        numpy_compare.assert_equal(x > y, "(x > y)")
        numpy_compare.assert_equal(x >= y, "(x >= y)")
        numpy_compare.assert_equal(x == y, "(x == y)")
        numpy_compare.assert_equal(x != y, "(x != y)")

    def test_get_type(self):
        i = sym.Variable("i", sym.Variable.Type.INTEGER)
        self.assertEqual(i.get_type(), sym.Variable.Type.INTEGER)
        g = sym.Variable("g", sym.Variable.Type.RANDOM_GAUSSIAN)
        self.assertEqual(g.get_type(), sym.Variable.Type.RANDOM_GAUSSIAN)

    def test_repr(self):
        self.assertEqual(repr(x), "Variable('x', Continuous)")

    def test_simplify(self):
        numpy_compare.assert_equal(0 * (x + y), "0")
        numpy_compare.assert_equal(x + y - x - y, "0")
        numpy_compare.assert_equal(x / x - 1, "0")
        numpy_compare.assert_equal(x / x, "1")

    def test_expand(self):
        ex = 2 * (x + y)
        numpy_compare.assert_equal(ex, "(2 * (x + y))")
        numpy_compare.assert_equal(ex.Expand(), "(2 * x + 2 * y)")

    def test_pow(self):
        numpy_compare.assert_equal(x**2, "pow(x, 2)")
        numpy_compare.assert_equal(x**y, "pow(x, y)")
        numpy_compare.assert_equal((x + 1) ** (y - 1), "pow((1 + x), (-1 + y))")

    def test_neg(self):
        numpy_compare.assert_equal(-(x + 1), "(-1 - x)")

    def test_equalto(self):
        self.assertTrue(x.EqualTo(x))
        self.assertFalse(x.EqualTo(y))

    def test_is_polynomial(self):
        self.assertTrue((x * y).is_polynomial())
        self.assertFalse((x / y).is_polynomial())

    def test_logical(self):
        numpy_compare.assert_equal(sym.logical_not(x == 0), "!((x == 0))")

        # Test single-operand logical statements
        numpy_compare.assert_equal(sym.logical_and(x >= 1), "(x >= 1)")
        numpy_compare.assert_equal(sym.logical_or(x >= 1), "(x >= 1)")
        # Test binary operand logical statements
        numpy_compare.assert_equal(
            sym.logical_and(x >= 1, x <= 2), "((x >= 1) and (x <= 2))"
        )
        numpy_compare.assert_equal(
            sym.logical_or(x <= 1, x >= 2), "((x >= 2) or (x <= 1))"
        )
        # Test multiple operand logical statements
        numpy_compare.assert_equal(
            sym.logical_and(x >= 1, x <= 2, y == 2),
            "((y == 2) and (x >= 1) and (x <= 2))",
        )
        numpy_compare.assert_equal(
            sym.logical_or(x >= 1, x <= 2, y == 2),
            "((y == 2) or (x >= 1) or (x <= 2))",
        )

    def test_functions_with_variable(self):
        numpy_compare.assert_equal(sym.abs(x), "abs(x)")
        numpy_compare.assert_equal(sym.exp(x), "exp(x)")
        numpy_compare.assert_equal(np.exp(x), "exp(x)")
        numpy_compare.assert_equal(sym.sqrt(x), "sqrt(x)")
        numpy_compare.assert_equal(np.sqrt(x), "sqrt(x)")
        numpy_compare.assert_equal(sym.pow(x, y), "pow(x, y)")
        numpy_compare.assert_equal(sym.sin(x), "sin(x)")
        numpy_compare.assert_equal(np.sin(x), "sin(x)")
        numpy_compare.assert_equal(sym.cos(x), "cos(x)")
        numpy_compare.assert_equal(np.cos(x), "cos(x)")
        numpy_compare.assert_equal(sym.tan(x), "tan(x)")
        numpy_compare.assert_equal(np.tan(x), "tan(x)")
        numpy_compare.assert_equal(sym.asin(x), "asin(x)")
        numpy_compare.assert_equal(np.arcsin(x), "asin(x)")
        numpy_compare.assert_equal(sym.acos(x), "acos(x)")
        numpy_compare.assert_equal(np.arccos(x), "acos(x)")
        numpy_compare.assert_equal(sym.atan(x), "atan(x)")
        numpy_compare.assert_equal(np.arctan(x), "atan(x)")
        numpy_compare.assert_equal(sym.atan2(x, y), "atan2(x, y)")
        numpy_compare.assert_equal(sym.sinh(x), "sinh(x)")
        numpy_compare.assert_equal(np.sinh(x), "sinh(x)")
        numpy_compare.assert_equal(sym.cosh(x), "cosh(x)")
        numpy_compare.assert_equal(np.cosh(x), "cosh(x)")
        numpy_compare.assert_equal(sym.tanh(x), "tanh(x)")
        numpy_compare.assert_equal(np.tanh(x), "tanh(x)")
        numpy_compare.assert_equal(sym.min(x, y), "min(x, y)")
        numpy_compare.assert_equal(sym.max(x, y), "max(x, y)")
        numpy_compare.assert_equal(sym.ceil(x), "ceil(x)")
        numpy_compare.assert_equal(sym.floor(x), "floor(x)")
        numpy_compare.assert_equal(
            sym.if_then_else(x > y, x, y), "(if (x > y) then x else y)"
        )
        numpy_compare.assert_equal(
            sym.if_then_else(f_cond=x > y, e_then=x, e_else=y),
            "(if (x > y) then x else y)",
        )
        numpy_compare.assert_equal(
            sym.uninterpreted_function(name="func_name", arguments=[e_x, e_y]),
            "func_name(x, y)",
        )

    def test_array_str(self):
        # Addresses #8729.
        value = str(np.array([x, y]))
        self.assertIn("Variable('x', Continuous)", value)
        self.assertIn("Variable('y', Continuous)", value)

    def test_pickle(self):
        def fully_describe(v: sym.Variable):
            return f"{v.get_name()!r} {v.get_type()!r} {v.get_id()!r}"

        # Saving and re-loading a variable comes back exactly the same.
        assert_pickle(self, x, fully_describe)
        assert_pickle(self, boolean, fully_describe)

        # Saving a copy is the same as saving the original.
        original = pickle.dumps(x)
        self.assertEqual(pickle.dumps(copy.copy(x)), original)


class TestMakeMatrixVariable(unittest.TestCase):
    # Test both MakeMatrixVariable and MakeVectorVariable (and the variations)
    def test_make_matrix_variable(self):
        # Call MakeMatrixVariable with default variable type.
        A = sym.MakeMatrixVariable(3, 2, "A")
        self.assertEqual(A.shape, (3, 2))
        for i in range(3):
            for j in range(2):
                self.assertEqual(
                    repr(A[i, j]), f"Variable('A({i}, {j})', Continuous)"
                )

        # Call MakeMatrixVariable with specified variable type.
        A = sym.MakeMatrixVariable(3, 2, "A", sym.Variable.Type.BINARY)
        self.assertEqual(A.shape, (3, 2))
        for i in range(3):
            for j in range(2):
                self.assertEqual(
                    repr(A[i, j]), f"Variable('A({i}, {j})', Binary)"
                )

    def test_make_matrix_continuous_variable(self):
        A = sym.MakeMatrixContinuousVariable(3, 2, "A")
        self.assertEqual(A.shape, (3, 2))
        for i in range(3):
            for j in range(2):
                self.assertEqual(
                    repr(A[i, j]), f"Variable('A({i}, {j})', Continuous)"
                )

    def test_make_matrix_binary_variable(self):
        A = sym.MakeMatrixBinaryVariable(3, 2, "A")
        self.assertEqual(A.shape, (3, 2))
        for i in range(3):
            for j in range(2):
                self.assertEqual(
                    repr(A[i, j]), f"Variable('A({i}, {j})', Binary)"
                )

    def test_make_matrix_boolean_variable(self):
        A = sym.MakeMatrixBooleanVariable(3, 2, "A")
        self.assertEqual(A.shape, (3, 2))
        for i in range(3):
            for j in range(2):
                self.assertEqual(
                    repr(A[i, j]), f"Variable('A({i}, {j})', Boolean)"
                )

    def test_make_vector_variable(self):
        # Call MakeVectorVariable with default variable type.
        a = sym.MakeVectorVariable(3, "a")
        self.assertEqual(a.shape, (3,))
        for i in range(3):
            self.assertEqual(repr(a[i]), f"Variable('a({i})', Continuous)")

        # Call MakeVectorVariable with specified type.
        a = sym.MakeVectorVariable(3, "a", sym.Variable.Type.BINARY)
        self.assertEqual(a.shape, (3,))
        for i in range(3):
            self.assertEqual(repr(a[i]), f"Variable('a({i})', Binary)")

    def test_make_vector_continuous_variable(self):
        a = sym.MakeVectorContinuousVariable(3, "a")
        self.assertEqual(a.shape, (3,))
        for i in range(3):
            self.assertEqual(repr(a[i]), f"Variable('a({i})', Continuous)")

    def test_make_vector_binary_variable(self):
        a = sym.MakeVectorBinaryVariable(3, "a")
        self.assertEqual(a.shape, (3,))
        for i in range(3):
            self.assertEqual(repr(a[i]), f"Variable('a({i})', Binary)")

    def test_make_vector_boolean_variable(self):
        a = sym.MakeVectorBooleanVariable(3, "a")
        self.assertEqual(a.shape, (3,))
        for i in range(3):
            self.assertEqual(repr(a[i]), f"Variable('a({i})', Boolean)")


def _make_array(scalar):
    # N.B. As the right operand of a Variable or Expression, an array of one
    # float (e.g., [1.0]) is converted to a scalar by the bindings, so we use
    # two elements.
    return np.array([scalar, scalar], dtype=object).view(SymbolicArray)


def _compare(op, a, b):
    """Returns op(a, b), or else the exception that was raised."""
    try:
        return op(a, b)
    except Exception as e:
        return e


@unittest.skipUnless(
    _binder == "nanobind",
    "Arrays of symbolic scalars are only specialized with nanobind.",
)
class TestSymbolicArray(unittest.TestCase):
    """Tests the comparison operators on arrays of symbolic scalars that are
    returned by the bindings (see #8315)."""

    def _strs(self, array):
        return [str(item) for item in array.flat]

    def test_comparisons(self):
        v = sym.MakeVectorContinuousVariable(2, "v")
        panel = [
            (v == np.zeros(2), ["(v(0) == 0)", "(v(1) == 0)"]),
            (v != 1, ["(v(0) != 1)", "(v(1) != 1)"]),
            (v < 2, ["(v(0) < 2)", "(v(1) < 2)"]),
            (v <= v, ["True", "True"]),
            (v > [3, 4], ["(v(0) > 3)", "(v(1) > 4)"]),
            (3 >= v, ["(v(0) <= 3)", "(v(1) <= 3)"]),
        ]
        for result, expected_strs in panel:
            with self.subTest(expected=expected_strs):
                self.assertEqual(self._strs(result), expected_strs)
                self.assertEqual(result.dtype, object)
                self.assertIsInstance(result[0], sym.Formula)

    def test_two_dimensional(self):
        m = sym.MakeMatrixContinuousVariable(2, 2, "m")
        result = m == 0
        self.assertEqual(result.shape, (2, 2))
        self.assertIsInstance(result[1, 0], sym.Formula)

    def test_derived_arrays(self):
        v = sym.MakeVectorContinuousVariable(2, "v")
        # Arithmetic and views of the array keep the behavior.
        for derived in [v * 2, v + np.ones(2), v[:1], v.reshape(2, 1), -v]:
            result = derived <= 1
            self.assertIsInstance(result.flat[0], sym.Formula)
        # So do NumPy functions of the array.
        A = np.eye(2)
        for derived in [
            np.dot(A, v),
            np.concatenate([v, v]),
            np.where([True, False], v, v),
            np.hstack([v, v]),
            np.cumsum(v),
            np.tile(v, 2),
        ]:
            result = derived <= 1
            self.assertIsInstance(result.flat[0], sym.Formula)
        # Elements and reductions are the usual scalars.
        self.assertIsInstance(v[0], sym.Variable)
        self.assertIsInstance(v.sum(), sym.Expression)
        self.assertIsInstance(v @ np.ones(2), sym.Expression)

    def test_polynomial_arrays(self):
        p = sym.Polynomial(x * x + y)
        q = sym.Polynomial(x)
        arr = sym.Jacobian(np.array([p, q]), np.array([x, y]))
        self.assertEqual(arr.dtype, object)
        result = arr == arr
        self.assertIsInstance(result.flat[0], sym.Formula)
        self.assertEqual(result.shape, arr.shape)
        self.assertIsInstance((arr != arr).flat[0], sym.Formula)

    def test_repr(self):
        v = sym.MakeVectorContinuousVariable(2, "v")
        self.assertTrue(repr(v).startswith("array("), msg=repr(v))

    def test_pickle_round_trip(self):
        v = sym.MakeVectorContinuousVariable(2, "v")
        copied = pickle.loads(pickle.dumps(v))
        self.assertEqual(type(copied), type(v))
        self.assertTrue(all(a.EqualTo(b) for a, b in zip(v, copied)))

    def test_pickle_golden(self):
        # Unpickling must keep working after any refactoring of the class.
        # These bytes were made by pickle.dumps(v, protocol=2) for
        # v = MakeVectorContinuousVariable(2, "v").
        golden = b"\x80\x02cnumpy.core.multiarray\n_reconstruct\nq\x00cpydrake.common._symbolic_array\nSymbolicArray\nq\x01K\x00\x85q\x02c_codecs\nencode\nq\x03X\x01\x00\x00\x00bq\x04X\x06\x00\x00\x00latin1q\x05\x86q\x06Rq\x07\x87q\x08Rq\t(K\x01K\x02\x85q\ncnumpy\ndtype\nq\x0bX\x02\x00\x00\x00O8q\x0c\x89\x88\x87q\rRq\x0e(K\x03X\x01\x00\x00\x00|q\x0fNNNJ\xff\xff\xff\xffJ\xff\xff\xff\xffK?tq\x10b\x89]q\x11(cpydrake.symbolic\nVariable\nq\x12)\x81q\x13\x8a\x10t\x00\x00\x00\x94+\x95\xe8\x00a\xc4\xea\xda\xff\xc0sX\x04\x00\x00\x00v(0)q\x14\x86q\x15bh\x12)\x81q\x16\x8a\x10u\x00\x00\x00\x94+\x95\xe8\x00a\xc4\xea\xda\xff\xc0sX\x04\x00\x00\x00v(1)q\x17\x86q\x18betq\x19b."  # noqa: E501
        loaded = pickle.loads(golden)
        self.assertEqual(self._strs(loaded), ["v(0)", "v(1)"])
        self.assertEqual(
            self._strs(loaded == 0), ["(v(0) == 0)", "(v(1) == 0)"]
        )

    def test_copy(self):
        v = sym.MakeVectorContinuousVariable(2, "v")
        for copied in [copy.copy(v), copy.deepcopy(v)]:
            self.assertEqual(type(copied), type(v))
            self.assertEqual(
                self._strs(copied == 0), ["(v(0) == 0)", "(v(1) == 0)"]
            )

    def test_as_symbolic_array(self):
        plain = np.array([x, y])
        self.assertEqual(type(plain), np.ndarray)
        wrapped = sym.as_symbolic_array(plain)
        self.assertEqual(type(wrapped), type(sym.MakeVectorVariable(2, "a")))
        self.assertEqual(self._strs(wrapped == 0), ["(x == 0)", "(y == 0)"])
        # It is a view, not a copy, and the original array keeps its type.
        self.assertEqual(type(plain), np.ndarray)
        plain[0] = z
        self.assertEqual(self._strs(wrapped), ["z", "y"])
        # It also works for arrays of other symbolic types, and for arrays that
        # are already wrapped.
        expression_array = np.array([x + 1, y])
        self.assertEqual(
            self._strs(sym.as_symbolic_array(expression_array) == 0),
            ["((1 + x) == 0)", "(y == 0)"],
        )
        self.assertEqual(type(sym.as_symbolic_array(wrapped)), type(wrapped))
        # It works even when the bindings return plain arrays.
        self.addCleanup(sym.set_symbolic_array_subclass_enabled, True)
        sym.set_symbolic_array_subclass_enabled(False)
        self.assertEqual(type(sym.as_symbolic_array(plain)), type(wrapped))

    def test_as_symbolic_array_errors(self):
        with self.assertRaisesRegex(TypeError, "ndarray.*got list"):
            sym.as_symbolic_array([x, y])
        with self.assertRaisesRegex(TypeError, "dtype=float64"):
            sym.as_symbolic_array(np.zeros(2))
        with self.assertRaisesRegex(TypeError, "found 'a' of type str"):
            sym.as_symbolic_array(np.array([x, "a"], dtype=object))

    def test_as_symbolic_array_numbers(self):
        # Plain numbers are fine, even if every element is one.
        mixed = sym.as_symbolic_array(np.array([x, 1.5, 2], dtype=object))
        self.assertEqual(self._strs(mixed == 0), ["(x == 0)", "False", "False"])
        numbers_only = sym.as_symbolic_array(np.array([1.5, 2], dtype=object))
        self.assertEqual(numbers_only.dtype, object)

    def test_as_symbolic_array_empty(self):
        empty = sym.as_symbolic_array(np.empty(0, dtype=object))
        self.assertEqual(empty.shape, (0,))
        self.assertEqual(type(empty), type(sym.MakeVectorVariable(2, "a")))

    def test_comparison_result_types(self):
        # For every pair of scalar types, comparing arrays of them gives the
        # type that comparing the scalars gives (skipping the pairs that
        # cannot be compared). This covers array vs. array and array vs.
        # scalar in both orders.
        poly = sym.Polynomial(x)
        scalars = [
            1.0,
            x,
            sym.Expression(x),
            sym.Formula.True_(),
            sym.Monomial(x),
            poly,
            sym.RationalFunction(poly),
        ]

        def check(expected, actual):
            if isinstance(expected, bool):
                self.assertEqual(actual.dtype, bool)
            else:
                self.assertEqual(actual.dtype, object)
                self.assertEqual(
                    {type(item) for item in actual}, {type(expected)}
                )

        operators = [
            operator.eq,
            operator.ne,
            operator.lt,
            operator.le,
            operator.gt,
            operator.ge,
        ]

        tested = set()
        for a, b in itertools.product(scalars, repeat=2):
            if {type(a), type(b)} == {sym.Variable, sym.Formula}:
                # Comparing these raises TypeError, and nanobind prints a
                # diagnostic to stderr while attempting the conversion.
                continue
            for op in operators:
                expected = _compare(op, a, b)
                if isinstance(expected, Exception):
                    continue
                description = (
                    f"{type(a).__name__} {op.__name__} {type(b).__name__}"
                )
                with self.subTest(description):
                    check(expected, op(_make_array(a), _make_array(b)))
                    check(expected, op(_make_array(a), b))
                    # A Formula cannot be compared to any array on its right,
                    # even a plain one.
                    plain = _compare(op, a, np.array([b, b], dtype=object))
                    if not isinstance(plain, TypeError):
                        check(expected, op(a, _make_array(b)))
                    tested.add((type(a), type(b)))
        for T in [sym.Variable, sym.Expression, sym.Polynomial]:
            self.assertIn((T, T), tested)
        self.assertIn((sym.RationalFunction, sym.RationalFunction), tested)
        self.assertIn((sym.Variable, float), tested)

    def test_expression_arrays(self):
        # Matrices of Expression from the bindings behave the same way.
        v = sym.MakeVectorContinuousVariable(2, "v")
        e = sym.Jacobian(np.array([v[0] * v[0], v[1] * 3]), v)
        self.assertEqual(e.dtype, object)
        result = e <= 1
        self.assertIsInstance(result.flat[0], sym.Formula)

    def test_zero_dimensional(self):
        # Squeezing a 1-element vector (e.g., a single-actuator input) yields a
        # 0-D array, which should still compare correctly.
        u = sym.MakeVectorContinuousVariable(1, "u")
        u_squeezed = u.squeeze()
        self.assertEqual(u_squeezed.ndim, 0)
        formula = u_squeezed <= 1
        self.assertIsInstance(formula, sym.Formula)
        self.assertEqual(str(formula), "(u(0) <= 1)")

        # Non-symbolic 0-D comparisons still produce booleans.
        zero_0d = np.zeros_like(u).squeeze()
        self.assertIs(bool(zero_0d == 0), True)

    def test_masked_array_interop(self):
        # A masked array operand must keep its mask. Evaluating a polynomial at
        # a masked point must give a masked result, and averaging that must
        # ignore the masked point.
        coeffs = sym.MakeVectorContinuousVariable(2, "c")
        x_vals = np.ma.masked_array([3.0, np.nan], mask=[False, True])
        y_vals = np.polyval(coeffs, x_vals)
        self.assertIsInstance(y_vals, np.ma.MaskedArray)
        expression = y_vals.mean()
        self.assertTrue(
            expression.EqualTo(coeffs[0] * 3.0 + coeffs[1]),
            msg=repr(expression),
        )

    def test_masks_are_bool_arrays(self):
        # When nothing symbolic comes out of a comparison, we get the bool
        # arrays that NumPy users expect (e.g., for indexing).
        v = sym.MakeVectorContinuousVariable(2, "v")
        formulas = v == 0
        mask = formulas == formulas
        self.assertEqual(mask.dtype, bool)
        self.assertEqual(len(formulas[mask]), 2)
        # An object array of plain numbers is also not symbolic.
        zeros = np.zeros_like(v)
        self.assertEqual((zeros == 0).dtype, bool)
        self.assertEqual(len(v[zeros == 0]), 2)

    def test_ufunc_keywords(self):
        v = sym.MakeVectorContinuousVariable(2, "v")
        # NumPy dispatches on `where` too, so a SymbolicArray mask must work.
        mask = np.ones(2, dtype=bool).view(type(v))
        out = np.empty(2, dtype=object)
        result = np.add(v, 1, out=out, where=mask)
        self.assertIs(result, out)
        self.assertEqual(self._strs(out), ["(1 + v(0))", "(1 + v(1))"])
        # An `out` of object dtype receives the Formulas.
        buf = np.empty(2, dtype=object)
        self.assertIs(np.equal(v, 0, out=buf), buf)
        self.assertEqual(self._strs(buf), ["(v(0) == 0)", "(v(1) == 0)"])
        # Passing None for dtype or signature is the same as omitting it.
        for keyword in ["dtype", "signature", "sig"]:
            result = np.equal(v, 0, **{keyword: None})
            self.assertIsInstance(result[0], sym.Formula)
        # A caller-chosen signature is respected.
        result = np.equal(v, 0, signature="OO->O")
        self.assertIsInstance(result[0], sym.Formula)
        # A float array that is a SymbolicArray still compares against a
        # symbolic scalar to give Formulas.
        floats = np.zeros(2).view(type(v))
        self.assertIsInstance((floats <= v[0])[0], sym.Formula)

    def test_array_function_out_is_returned(self):
        v = sym.MakeVectorContinuousVariable(3, "v")
        buf = np.empty(3, dtype=object)
        self.assertIs(np.dot(np.eye(3), v, out=buf), buf)
        self.assertEqual(self._strs(buf)[0], "v(0)")
        buf2 = np.empty(6, dtype=object)
        self.assertIs(np.concatenate([v, v], out=buf2), buf2)
        self.assertEqual(self._strs(buf2)[3], "v(0)")

    def test_opt_out(self):
        self.addCleanup(sym.set_symbolic_array_subclass_enabled, True)
        sym.set_symbolic_array_subclass_enabled(False)
        v = sym.MakeVectorContinuousVariable(2, "v")
        self.assertEqual(type(v), np.ndarray)
        with self.assertRaisesRegex(RuntimeError, "__nonzero__"):
            v == 0  # noqa: B015
        sym.set_symbolic_array_subclass_enabled(True)
        v = sym.MakeVectorContinuousVariable(2, "v")
        self.assertNotEqual(type(v), np.ndarray)
        self.assertIsInstance((v == 0)[0], sym.Formula)

    def test_other_arrays_are_unchanged(self):
        v = sym.MakeVectorContinuousVariable(2, "v")
        # Arrays made by NumPy are plain, so comparisons still raise.
        plain = np.array([v[0], v[1]])
        self.assertEqual(type(plain), np.ndarray)
        with self.assertRaisesRegex(RuntimeError, "__nonzero__"):
            plain == 0  # noqa: B015
        # Comparisons for the vectorized helpers still work on either kind.
        self.assertEqual(
            self._strs(drake_math.eq(plain, 0)), ["(v(0) == 0)", "(v(1) == 0)"]
        )
        # Arrays of non-object dtype (which can result from NumPy functions
        # that preserve subclasses) compare as usual.
        floats = np.array([1.0, 2.0]).view(type(v))
        self.assertEqual(list(floats < 1.5), [True, False])
        # Arrays of other scalar types are not specialized.
        ad = InitializeAutoDiff(np.array([1.0, 2.0]))
        self.assertEqual(type(ad), np.ndarray)
        self.assertEqual(list(ad < 1.5), [True, False])

    def test_empty_arrays(self):
        # With nothing to compare, NumPy gives an empty bool array.
        empty = sym.MakeVectorVariable(0, "e")
        self.assertEqual(empty.shape, (0,))
        self.assertEqual(type(empty), type(sym.MakeVectorVariable(2, "v")))
        for result in [empty == 0, empty < empty, empty != np.zeros(0)]:
            self.assertEqual(result.dtype, bool)
            self.assertEqual(result.shape, (0,))
        # Non-vector shapes work too.
        empty_matrix = sym.MakeMatrixVariable(0, 2, "m")
        self.assertEqual((empty_matrix == 0).shape, (0, 2))


class TestSymbolicVariables(unittest.TestCase):
    def test_default_constructor(self):
        vars = sym.Variables()
        self.assertEqual(vars.size(), 0)
        self.assertTrue(vars.empty())

    def test_constructor_list(self):
        vars = sym.Variables([x, y, z])
        self.assertEqual(vars.size(), 3)
        self.assertEqual(len(vars), 3)

    def test_to_string_1(self):
        vars = sym.Variables([x, y, z])
        self.assertEqual(vars.to_string(), "{x, y, z}")
        self.assertEqual(f"{vars}", "{x, y, z}")

    def test_repr(self):
        vars = sym.Variables([x, y, z])
        self.assertEqual(repr(vars), '<Variables "{x, y, z}">')

    def test_insert1(self):
        vars = sym.Variables()
        vars.insert(x)
        self.assertEqual(vars.size(), 1)
        vars.insert(var=y)
        self.assertEqual(vars.size(), 2)

    def test_insert2(self):
        vars = sym.Variables([x])
        vars.insert(sym.Variables([y, z]))
        self.assertEqual(vars.size(), 3)
        vars.insert(vars=sym.Variables([a, b, c]))
        self.assertEqual(vars.size(), 6)

    def test_erase1(self):
        vars = sym.Variables([x, y, z])
        count = vars.erase(x)
        self.assertEqual(count, 1)
        self.assertEqual(vars.size(), 2)
        count = vars.erase(key=y)
        self.assertEqual(count, 1)
        self.assertEqual(vars.size(), 1)

    def test_erase2(self):
        vars1 = sym.Variables([x, y, z])
        vars2 = sym.Variables([w, z])
        count = vars1.erase(vars2)
        self.assertEqual(count, 1)
        self.assertEqual(vars1.size(), 2)

    def test_erase2_kwarg(self):
        vars1 = sym.Variables([x, y, z])
        vars2 = sym.Variables([x, y])
        count = vars1.erase(vars=vars2)
        self.assertEqual(count, 2)
        self.assertEqual(vars1.size(), 1)

    def test_include(self):
        vars = sym.Variables([x, y, z])
        self.assertTrue(vars.include(y))
        self.assertTrue(vars.include(key=x))
        self.assertTrue(z in vars)

    def test_equalto(self):
        vars1 = sym.Variables([x, y, z])
        vars2 = sym.Variables([y, z])
        vars3 = sym.Variables([x, y, z])
        self.assertTrue(vars1.EqualTo(vars3))
        self.assertFalse(vars1.EqualTo(vars2))

    def test_to_string_2(self):
        vars = sym.Variables()
        vars.insert(x)
        vars.insert(y)
        vars.insert(z)
        self.assertEqual(vars.to_string(), "{x, y, z}")

    def test_subset_properties(self):
        vars1 = sym.Variables([x, y, z])
        vars2 = sym.Variables([x, y])
        self.assertFalse(vars1.IsSubsetOf(vars2))
        self.assertFalse(vars1.IsSubsetOf(vars=vars2))
        self.assertFalse(vars1.IsStrictSubsetOf(vars2))
        self.assertFalse(vars1.IsStrictSubsetOf(vars=vars2))
        self.assertTrue(vars1.IsSupersetOf(vars2))
        self.assertTrue(vars1.IsSupersetOf(vars=vars2))
        self.assertTrue(vars1.IsStrictSupersetOf(vars2))
        self.assertTrue(vars1.IsStrictSupersetOf(vars=vars2))

    def test_eq(self):
        vars1 = sym.Variables([x, y, z])
        vars2 = sym.Variables([x, y])
        self.assertFalse(vars1 == vars2)

    def test_lt(self):
        vars1 = sym.Variables([x, y])
        vars2 = sym.Variables([x, y, z])
        self.assertTrue(vars1 < vars2)

    def test_add(self):
        vars1 = sym.Variables([x, y])
        vars2 = sym.Variables([y, z])
        vars3 = vars1 + vars2  # [x, y, z]
        self.assertEqual(vars3.size(), 3)
        vars4 = vars1 + z  # [x, y, z]
        self.assertEqual(vars4.size(), 3)
        vars5 = x + vars1  # [x, y]
        self.assertEqual(vars5.size(), 2)

    def test_add_assignment(self):
        vars = sym.Variables([x])
        vars += y
        self.assertEqual(vars.size(), 2)
        vars += sym.Variables([x, z])
        self.assertEqual(vars.size(), 3)

    def test_sub(self):
        vars1 = sym.Variables([x, y])
        vars2 = sym.Variables([y, z])
        vars3 = vars1 - vars2  # [x]
        self.assertEqual(vars3, sym.Variables([x]))
        vars4 = vars1 - y  # [x]
        self.assertEqual(vars4, sym.Variables([x]))

    def test_sub_assignment(self):
        vars = sym.Variables([x, y, z])
        vars -= y  # = [x, z]
        self.assertEqual(vars, sym.Variables([x, z]))
        vars -= sym.Variables([x])  # = [z]
        self.assertEqual(vars, sym.Variables([z]))

    def test_intersect(self):
        vars1 = sym.Variables([x, y, z])
        vars2 = sym.Variables([y, w])
        vars3 = sym.intersect(vars1, vars2)  # = [y]
        self.assertEqual(vars3, sym.Variables([y]))
        vars4 = sym.intersect(vars1=vars1, vars2=vars2)
        self.assertEqual(vars4, sym.Variables([y]))

    def test_iterable(self):
        vars = sym.Variables([x, y, z])
        count = 0
        for var in vars:
            self.assertTrue(var in vars)
            count = count + 1
        self.assertEqual(count, 3)


class TestSymbolicExpression(unittest.TestCase):
    def setUp(self):
        unittest.TestCase.setUp(self)
        # For some reason, something in how `unittest` tries to scope warnings
        # causes the previous filters to be lost. Re-install here.
        install_numpy_warning_filters(force=True)

    def test_numpy_does_not_report_invalid_value(self):
        # Symbolic arithmetic must not leave the floating-point "invalid" flag
        # set, which NumPy would report as a spurious error.
        v = sym.MakeVectorVariable(2, "v")
        with np.errstate(invalid="raise"):
            np.eye(2) @ v
            np.array([1.0, 2.0]) - v
            np.sin(v)

    def test_constructor(self):
        sym.Expression(z)
        sym.Expression(var=z)
        sym.Expression(2.2)
        sym.Expression(constant=2.2)

    def _check_algebra(self, algebra):
        xv = algebra.to_algebra(x)
        yv = algebra.to_algebra(y)
        zv = algebra.to_algebra(z)
        algebra.to_algebra(w)
        algebra.to_algebra(a)
        algebra.to_algebra(b)
        algebra.to_algebra(c)
        e_xv = algebra.to_algebra(e_x)
        e_yv = algebra.to_algebra(e_y)

        # Addition.
        numpy_compare.assert_equal(e_xv + e_yv, "(x + y)")
        numpy_compare.assert_equal(e_xv + yv, "(x + y)")
        numpy_compare.assert_equal(e_xv + 1, "(1 + x)")
        numpy_compare.assert_equal(xv + e_yv, "(x + y)")
        numpy_compare.assert_equal(1 + e_xv, "(1 + x)")

        # - In place.
        e = copy.copy(xv)
        e += e_yv
        numpy_compare.assert_equal(e, "(x + y)")
        e += zv
        numpy_compare.assert_equal(e, "(x + y + z)")
        e += 1
        numpy_compare.assert_equal(e, "(1 + x + y + z)")

        # Subtraction.
        numpy_compare.assert_equal(e_xv - e_yv, "(x - y)")
        numpy_compare.assert_equal(e_xv - yv, "(x - y)")
        numpy_compare.assert_equal(e_xv - 1, "(-1 + x)")
        numpy_compare.assert_equal(xv - e_yv, "(x - y)")
        numpy_compare.assert_equal(1 - e_xv, "(1 - x)")

        # - In place.
        e = copy.copy(xv)
        e -= e_yv
        numpy_compare.assert_equal(e, (x - y))
        e -= zv
        numpy_compare.assert_equal(e, (x - y - z))
        e -= 1
        numpy_compare.assert_equal(e, (x - y - z - 1))

        # Multiplication.
        numpy_compare.assert_equal(e_xv * e_yv, "(x * y)")
        numpy_compare.assert_equal(e_xv * yv, "(x * y)")
        numpy_compare.assert_equal(e_xv * 1, "x")
        numpy_compare.assert_equal(xv * e_yv, "(x * y)")
        numpy_compare.assert_equal(1 * e_xv, "x")

        # - In place.
        e = copy.copy(xv)
        e *= e_yv
        numpy_compare.assert_equal(e, "(x * y)")
        e *= zv
        numpy_compare.assert_equal(e, "(x * y * z)")
        e *= 1
        numpy_compare.assert_equal(e, "(x * y * z)")

        # Division
        numpy_compare.assert_equal(e_xv / e_yv, (x / y))
        numpy_compare.assert_equal(e_xv / yv, (x / y))
        numpy_compare.assert_equal(e_xv / 1, "x")
        numpy_compare.assert_equal(xv / e_yv, (x / y))
        numpy_compare.assert_equal(1 / e_xv, (1 / x))

        # - In place.
        e = copy.copy(xv)
        e /= e_yv
        numpy_compare.assert_equal(e, (x / y))
        e /= zv
        numpy_compare.assert_equal(e, (x / y / z))
        e /= 1
        numpy_compare.assert_equal(e, ((x / y) / z))

        # Unary
        numpy_compare.assert_equal(+e_xv, "x")
        numpy_compare.assert_equal(-e_xv, "(-1 * x)")

        # Comparison. For `VectorizedAlgebra`, uses `np.vectorize` workaround
        # for #8315.
        # TODO(eric.cousineau): `BaseAlgebra.check_logical` is designed for
        # AutoDiffXd (float-convertible), not for symbolic (not always
        # float-convertible).
        numpy_compare.assert_equal(algebra.lt(e_xv, e_yv), "(x < y)")
        numpy_compare.assert_equal(algebra.le(e_xv, e_yv), "(x <= y)")
        numpy_compare.assert_equal(algebra.eq(e_xv, e_yv), "(x == y)")
        numpy_compare.assert_equal(algebra.ne(e_xv, e_yv), "(x != y)")
        numpy_compare.assert_equal(algebra.ge(e_xv, e_yv), "(x >= y)")
        numpy_compare.assert_equal(algebra.gt(e_xv, e_yv), "(x > y)")

        # Math functions.
        numpy_compare.assert_equal(algebra.abs(e_xv), "abs(x)")
        numpy_compare.assert_equal(algebra.exp(e_xv), "exp(x)")
        numpy_compare.assert_equal(algebra.sqrt(e_xv), "sqrt(x)")
        numpy_compare.assert_equal(algebra.pow(e_xv, e_yv), "pow(x, y)")
        numpy_compare.assert_equal(algebra.sin(e_xv), "sin(x)")
        numpy_compare.assert_equal(algebra.cos(e_xv), "cos(x)")
        numpy_compare.assert_equal(algebra.tan(e_xv), "tan(x)")
        numpy_compare.assert_equal(algebra.arcsin(e_xv), "asin(x)")
        numpy_compare.assert_equal(algebra.arccos(e_xv), "acos(x)")
        numpy_compare.assert_equal(algebra.arctan2(e_xv, e_yv), "atan2(x, y)")
        numpy_compare.assert_equal(algebra.sinh(e_xv), "sinh(x)")
        numpy_compare.assert_equal(algebra.cosh(e_xv), "cosh(x)")
        numpy_compare.assert_equal(algebra.tanh(e_xv), "tanh(x)")
        numpy_compare.assert_equal(algebra.ceil(e_xv), "ceil(x)")
        numpy_compare.assert_equal(algebra.floor(e_xv), "floor(x)")

        if isinstance(algebra, ScalarAlgebra):
            # TODO(eric.cousineau): Uncomment these lines if we can teach numpy
            # that reduction is not just selection.
            numpy_compare.assert_equal(algebra.min(e_xv, e_yv), "min(x, y)")
            numpy_compare.assert_equal(algebra.max(e_xv, e_yv), "max(x, y)")
            # TODO(eric.cousineau): Add broadcasting functions for these
            # operations.
            numpy_compare.assert_equal(sym.atan(e_xv), "atan(x)")
            numpy_compare.assert_equal(
                sym.if_then_else(e_xv > e_yv, e_xv, e_yv),
                "(if (x > y) then x else y)",
            )

        return xv, e_xv

    def test_scalar_algebra(self):
        xv, e_xv = self._check_algebra(ScalarAlgebra())
        self.assertIsInstance(xv, sym.Variable)
        self.assertIsInstance(e_xv, sym.Expression)

    def test_array_algebra(self):
        xv, e_xv = self._check_algebra(VectorizedAlgebra())
        self.assertEqual(xv.shape, (2,))
        self.assertIsInstance(xv[0], sym.Variable)
        self.assertEqual(e_xv.shape, (2,))
        self.assertIsInstance(e_xv[0], sym.Expression)

    def make_matrix_variable(self, rows, cols):
        M = np.zeros((rows, cols), dtype=object)
        for i in range(rows):
            for j in range(cols):
                M[i, j] = sym.Variable(f"m{i}{j}")
        return M

    def check_matrix_inversion(self, N):
        Mvar = self.make_matrix_variable(N, N)
        subst = {}
        for i in range(N * N):
            subst[Mvar.flat[i]] = i ** (N - 1)
        to_expr = np.vectorize(sym.Expression)
        M = to_expr(Mvar)
        Minv = drake_math.inv(M)
        np.testing.assert_allclose(
            sym.Evaluate(Minv, subst),
            np.linalg.inv(sym.Evaluate(M, subst)),
            rtol=0,
            atol=1e-10,
        )

    def test_matrix_inversion(self):
        self.check_matrix_inversion(1)
        self.check_matrix_inversion(2)
        self.check_matrix_inversion(3)
        self.check_matrix_inversion(4)
        with self.assertRaises(RuntimeError) as cm:
            self.check_matrix_inversion(5)
        self.assertIn(
            "does not have an entry for the variable", str(cm.exception)
        )

    def test_vectorized_binary_operator_type_combinatorics(self):
        """
        Tests vectorized binary operator via brute-force combinatorics per
        #15549.

        This complements test with the same name in ``autodiffutils_test.py``.
        """

        def expand_values(value):
            return (
                # Scalar.
                value,
                # Scalar array.
                np.array(value),
                # Size-1 array.
                np.array([value]),
                # Size-2 array.
                np.array([value, value]),
            )

        operators = drake_math._OPERATORS
        operators_reverse = drake_math._OPERATORS_REVERSE

        T_operands_x = (
            # Variable.
            expand_values(x)
            # Expression.
            + expand_values(e_x)
        )
        T_operands_y = (
            # Variable.
            expand_values(y)
            # Expression.
            + expand_values(e_y)
        )
        numeric_operands = (
            # Float.
            # - Native.
            expand_values(1.0)
            # - np.generic
            + expand_values(np.float64(1.0))
            # Int.
            # - Native.
            + expand_values(1)
            # - np.generic
            + expand_values(np.int64(1.0))
        )

        @np.vectorize
        def assert_nontrivial_formula(value):
            self.assertIsInstance(value, sym.Formula)
            self.assertNotEqual(value, sym.Formula.True_())
            self.assertNotEqual(value, sym.Formula.False_())

        def check_operands(op, lhs_operands, rhs_operands):
            operand_combinatorics_iter = itertools.product(
                lhs_operands, rhs_operands
            )
            op_reverse = operators_reverse[op]
            for lhs, rhs in operand_combinatorics_iter:
                hint_for_error = f"{op.__doc__}: {lhs!r}, {rhs!r}"
                with numpy_compare.soft_sub_test(hint_for_error):
                    value = op(lhs, rhs)
                    assert_nontrivial_formula(value)
                    reverse_value = op_reverse(rhs, lhs)
                    assert_nontrivial_formula(reverse_value)
                    numpy_compare.assert_equal(value, reverse_value)

        # Combinations (unordered) that we're interested in.
        operand_combinations = (
            (T_operands_x, T_operands_y),
            (T_operands_x, numeric_operands),
        )
        for op in operators:
            for op_a, op_b in operand_combinations:
                check_operands(op, op_a, op_b)
                check_operands(op, op_b, op_a)

    def test_equalto(self):
        self.assertTrue((x + y).EqualTo(x + y))
        self.assertFalse((x + y).EqualTo(x - y))
        self.assertTrue(sym.Formula(True).EqualTo(True))
        self.assertTrue(sym.Formula(boolean).EqualTo(boolean))

    def test_get_kind(self):
        self.assertEqual((x + y).get_kind(), sym.ExpressionKind.Add)
        self.assertEqual((x * y).get_kind(), sym.ExpressionKind.Mul)

    def test_get_variables(self):
        vars = e_x.GetVariables()
        self.assertEqual(len(vars), 1)
        self.assertTrue(list(vars)[0].EqualTo(x))
        vars2 = e_x.GetFreeVariables()
        self.assertTrue(vars2.EqualTo(vars))

    def test_get_variable_vector(self):
        vars_ = sym.GetVariableVector([e_x, e_y])
        self.assertEqual(len(vars_), 2)
        if vars_[0].get_id() == x.get_id():
            self.assertEqual(vars_[1].get_id(), y.get_id())
        else:
            self.assertEqual(vars_[0].get_id(), y.get_id())
            self.assertEqual(vars_[1].get_id(), x.get_id())

    def test_relational_operators(self):
        # TODO(eric.cousineau): Use `VectorizedAlgebra` overloads once #8315 is
        # resolved.
        # Expression rop Expression
        numpy_compare.assert_equal(e_x < e_y, "(x < y)")
        numpy_compare.assert_equal(e_x <= e_y, "(x <= y)")
        numpy_compare.assert_equal(e_x > e_y, "(x > y)")
        numpy_compare.assert_equal(e_x >= e_y, "(x >= y)")
        numpy_compare.assert_equal(e_x == e_y, "(x == y)")
        numpy_compare.assert_equal(e_x != e_y, "(x != y)")

        # Expression rop Variable
        numpy_compare.assert_equal(e_x < y, "(x < y)")
        numpy_compare.assert_equal(e_x <= y, "(x <= y)")
        numpy_compare.assert_equal(e_x > y, "(x > y)")
        numpy_compare.assert_equal(e_x >= y, "(x >= y)")
        numpy_compare.assert_equal(e_x == y, "(x == y)")
        numpy_compare.assert_equal(e_x != y, "(x != y)")

        # Variable rop Expression
        numpy_compare.assert_equal(x < e_y, "(x < y)")
        numpy_compare.assert_equal(x <= e_y, "(x <= y)")
        numpy_compare.assert_equal(x > e_y, "(x > y)")
        numpy_compare.assert_equal(x >= e_y, "(x >= y)")
        numpy_compare.assert_equal(x == e_y, "(x == y)")
        numpy_compare.assert_equal(x != e_y, "(x != y)")

        # Expression rop float
        numpy_compare.assert_equal(e_x < 1, "(x < 1)")
        numpy_compare.assert_equal(e_x <= 1, "(x <= 1)")
        numpy_compare.assert_equal(e_x > 1, "(x > 1)")
        numpy_compare.assert_equal(e_x >= 1, "(x >= 1)")
        numpy_compare.assert_equal(e_x == 1, "(x == 1)")
        numpy_compare.assert_equal(e_x != 1, "(x != 1)")

        # float rop Expression
        numpy_compare.assert_equal(1 < e_y, "(y > 1)")
        numpy_compare.assert_equal(1 <= e_y, "(y >= 1)")
        numpy_compare.assert_equal(1 > e_y, "(y < 1)")
        numpy_compare.assert_equal(1 >= e_y, "(y <= 1)")
        numpy_compare.assert_equal(1 == e_y, "(y == 1)")
        numpy_compare.assert_equal(1 != e_y, "(y != 1)")

    def test_relational_operators_nonzero(self):
        # For issues #8135 and #8491. See `pydrake.math` for operator overloads
        # that work around this, which are tested in `_check_algebra`.
        # Ensure that we throw on `__nonzero__`.
        with self.assertRaises(RuntimeError) as cm:
            bool(e_x == e_x)
        message = str(cm.exception)
        for name in [
            "__nonzero__",
            "EqualToDict",
            "EqualTo()",
            "pydrake.math",
            "as_symbolic_array",
        ]:
            self.assertIn(name, message)
        # The vectorized comparisons that the message recommends must exist.
        for name in ["eq", "ne", "lt", "le", "gt", "ge"]:
            self.assertRegex(message, rf"\b{name}\b")
            self.assertTrue(hasattr(drake_math, name), name)
        # Ensure that compound formulas fail (#8536).
        with self.assertRaises(RuntimeError):
            (0 < e_y < e_y)  # noqa: B015
        # Indication of #8135. Ideally, these would all be arrays of formulas.
        e_xv = np.array([e_x, e_x])
        e_yv = np.array([e_y, e_y])
        # N.B. In some versions of NumPy, `!=` for dtype=object implies ID
        # comparison (e.g. `is`).
        # - All false.
        with self.assertRaisesRegex(RuntimeError, "__nonzero__.*pydrake.math"):
            (e_xv == e_yv)  # noqa: B015
        # - True + False.
        with self.assertRaisesRegex(RuntimeError, "__nonzero__"):
            e_xyv = np.array([e_x, e_y])
            (e_xv == e_xyv)  # noqa: B015
        # - All true.
        with self.assertRaisesRegex(RuntimeError, "__nonzero__"):
            (e_xv == e_xv)  # noqa: B015

    def test_functions_with_float(self):
        # TODO(eric.cousineau): Use concrete values once vectorized methods are
        # supported.
        v_x = 1.0
        v_y = 1.0
        numpy_compare.assert_equal(sym.abs(v_x), np.abs(v_x))
        numpy_compare.assert_not_equal(sym.abs(v_x), 0.5 * np.abs(v_x))
        numpy_compare.assert_equal(sym.abs(v_x), np.abs(v_x))
        numpy_compare.assert_equal(sym.abs(v_x), np.abs(v_x))
        numpy_compare.assert_equal(sym.exp(v_x), np.exp(v_x))
        numpy_compare.assert_equal(sym.sqrt(v_x), np.sqrt(v_x))
        numpy_compare.assert_equal(sym.pow(v_x, v_y), v_x**v_y)
        numpy_compare.assert_equal(sym.sin(v_x), np.sin(v_x))
        numpy_compare.assert_equal(sym.cos(v_x), np.cos(v_x))
        numpy_compare.assert_float_allclose(sym.tan(v_x), np.tan(v_x))
        numpy_compare.assert_equal(sym.asin(v_x), np.arcsin(v_x))
        numpy_compare.assert_equal(sym.acos(v_x), np.arccos(v_x))
        numpy_compare.assert_equal(sym.atan(v_x), np.arctan(v_x))
        numpy_compare.assert_equal(sym.atan2(v_x, v_y), np.arctan2(v_x, v_y))
        numpy_compare.assert_equal(sym.sinh(v_x), np.sinh(v_x))
        numpy_compare.assert_equal(sym.cosh(v_x), np.cosh(v_x))
        numpy_compare.assert_equal(sym.tanh(v_x), np.tanh(v_x))
        numpy_compare.assert_equal(sym.min(v_x, v_y), min(v_x, v_y))
        numpy_compare.assert_equal(sym.max(v_x, v_y), max(v_x, v_y))
        numpy_compare.assert_equal(sym.ceil(v_x), np.ceil(v_x))
        numpy_compare.assert_equal(sym.floor(v_x), np.floor(v_x))
        numpy_compare.assert_equal(
            sym.if_then_else(
                sym.Expression(v_x) > sym.Expression(v_y), v_x, v_y
            ),
            v_x if v_x > v_y else v_y,  # noqa: FURB136
        )

    def test_non_method_jacobian(self):
        # Jacobian([x * cos(y), x * sin(y), x ** 2], [x, y]) returns
        # the following 3x2 matrix:
        #
        #  = |cos(y)   -x * sin(y)|
        #    |sin(y)    x * cos(y)|
        #    | 2 * x             0|
        def check_jacobian(J):
            numpy_compare.assert_equal(J[0, 0], sym.cos(y))
            numpy_compare.assert_equal(J[1, 0], sym.sin(y))
            numpy_compare.assert_equal(J[2, 0], 2 * x)
            numpy_compare.assert_equal(J[0, 1], -x * sym.sin(y))
            numpy_compare.assert_equal(J[1, 1], x * sym.cos(y))
            numpy_compare.assert_equal(J[2, 1], sym.Expression(0))

        f = [x * sym.cos(y), x * sym.sin(y), x**2]
        vars = [x, y]
        check_jacobian(sym.Jacobian(f, vars))
        check_jacobian(sym.Jacobian(f=f, vars=vars))

    def test_method_jacobian(self):
        # (x * cos(y)).Jacobian([x, y]) returns [cos(y), -x * sin(y)].
        def check_jacobian(J):
            numpy_compare.assert_equal(J[0], sym.cos(y))
            numpy_compare.assert_equal(J[1], -x * sym.sin(y))

        e = x * sym.cos(y)
        vars = [x, y]
        check_jacobian(e.Jacobian(vars))
        check_jacobian(e.Jacobian(vars=vars))

    def test_is_affine(self):
        M = np.array([[a * a * x, 3 * x], [2 * x, 3 * a]])
        vars = sym.Variables([x])
        self.assertTrue(sym.IsAffine(M, vars))
        self.assertTrue(sym.IsAffine(m=M, vars=vars))
        self.assertFalse(sym.IsAffine(M))
        self.assertFalse(sym.IsAffine(m=M))

    def test_differentiate(self):
        e = x * x
        numpy_compare.assert_equal(e.Differentiate(x), 2 * x)
        numpy_compare.assert_equal(e.Differentiate(x=x), 2 * x)

    def test_repr(self):
        self.assertEqual(repr(e_x), '<Expression "x">')

    def test_to_string(self):
        e = x + y
        self.assertEqual(e.to_string(), "(x + y)")
        self.assertEqual(str(e), "(x + y)")

    def test_evaluate(self):
        env = {x: 3.0, y: 4.0}
        self.assertEqual((x + y).Evaluate(env), env[x] + env[y])

    def test_evaluate_with_random_generator(self):
        g = pydrake.common.RandomGenerator()
        uni = sym.Variable("uni", sym.Variable.Type.RANDOM_UNIFORM)
        gau = sym.Variable("gau", sym.Variable.Type.RANDOM_GAUSSIAN)
        exp = sym.Variable("exp", sym.Variable.Type.RANDOM_EXPONENTIAL)
        # Checks if we can evaluate an expression with a random number
        # generator.
        (uni + gau + exp).Evaluate(g)
        (uni + gau + exp).Evaluate(generator=g)

        env = {x: 3.0, y: 4.0}
        # Checks if we can evaluate an expression with an environment and a
        # random number generator.
        (x + y + uni + gau + exp).Evaluate(env, g)
        (x + y + uni + gau + exp).Evaluate(env=env, generator=g)

        # Checks passing nullptr as the generator (and no environment).
        sym.Expression().Evaluate(None)

    def test_evaluate_partial(self):
        env = {x: 3.0, y: 4.0}
        partial_evaluated = (x + y + z).EvaluatePartial(env)
        expected = env[x] + env[y] + z
        self.assertTrue(partial_evaluated.EqualTo(expected))
        partial_evaluated = (x + y + z).EvaluatePartial(env=env)
        self.assertTrue(partial_evaluated.EqualTo(expected))

    def test_evaluate_exception_np_nan(self):
        env = {x: np.nan}
        with self.assertRaises(RuntimeError):
            (x + 1).Evaluate(env)

    def test_evaluate_exception_python_nan(self):
        env = {x: float("nan")}
        with self.assertRaises(RuntimeError):
            (x + 1).Evaluate(env)

    def test_substitute_with_pair(self):
        e = x + y
        numpy_compare.assert_equal(e.Substitute(x, x + 5), x + y + 5)
        numpy_compare.assert_equal(e.Substitute(var=x, e=(x + 5)), x + y + 5)
        numpy_compare.assert_equal(e.Substitute(y, z), x + z)
        numpy_compare.assert_equal(e.Substitute(var=y, e=z), x + z)
        numpy_compare.assert_equal(e.Substitute(y, 3), x + 3)
        numpy_compare.assert_equal(e.Substitute(var=y, e=3), x + 3)

    def test_substitute_with_dict(self):
        e = x + y
        env = {x: x + 2, y: y + 3}
        numpy_compare.assert_equal(e.Substitute(env), x + y + 5)
        numpy_compare.assert_equal(e.Substitute(s=env), x + y + 5)

    def test_copy(self):
        numpy_compare.assert_equal(copy.copy(e_x), e_x)
        numpy_compare.assert_equal(copy.deepcopy(e_x), e_x)

    def test_taylor_expand(self):
        e = sym.sin(x)
        env = {x: 0}
        numpy_compare.assert_equal(
            sym.TaylorExpand(f=e, a=env, order=1), sym.Expression(x)
        )

    # See `math_overloads_test` for more comprehensive checks on math
    # functions.

    def test_pickle_expression_with_evaluation(self):
        test_expr = [
            e_x,
            sym.Expression(5.5),
            sym.Expression(np.nan),
            x + y,
            x + 5,
            5 * x,
            x * x,
            sym.pow(a * (x + y), w + z),
            x / y,
            x - y / z,
            sym.min(y, x + z),
            sym.max(y, x),
            sym.atan2(x, y),
            sym.abs(x),
            sym.acos(x),
            sym.asin(x),
            sym.atan(x / z),
            sym.ceil(x),
            sym.cos(x),
            sym.cosh(x),
            sym.exp(x + y),
            sym.floor(x),
            sym.log(x),
            sym.sin(x),
            sym.sinh(x),
            sym.sqrt(x + y),
            sym.tan((x + y) * a),
            sym.tanh(x + y),
            sym.if_then_else(
                sym.Formula.True_(), x + sym.pow(y, 3), sym.exp(z)
            ),  # evaluates to Expression
            sym.if_then_else(
                sym.Formula.False_(), x + sym.pow(y, 3), sym.exp(z)
            ),  # evaluates to Expression
            sym.if_then_else(x == y, x + sym.pow(y, 3), sym.sqrt(z)),
            sym.if_then_else(x != y, x + sym.pow(y, 3), sym.exp(z)),
            sym.if_then_else(x > y, x + sym.pow(y, 3), sym.sin(z)),
            sym.if_then_else(y > x, x + sym.pow(y, 3), sym.exp(z)),
            sym.if_then_else(x >= y, x + sym.pow(y, 3), sym.cos(z)),
            sym.if_then_else(x < y, x + sym.pow(y, 3), sym.exp(z)),
            sym.if_then_else(x <= y, x + sym.pow(y, 3), sym.tan(z)),
            sym.if_then_else(
                sym.Formula(boolean), x + sym.pow(y, 3), sym.exp(z)
            ),
            sym.if_then_else(
                sym.logical_and(y > x, z > x, z > y), x + y * 3, sym.exp(z)
            ),
            sym.if_then_else(
                sym.logical_or(y > x, z > x, y > z), sym.pow(y, 3), x + y * 3
            ),
            sym.if_then_else(sym.logical_not(boolean), x, y),
            sym.if_then_else(
                sym.logical_not(x < y), x + sym.pow(y, 3), sym.exp(z)
            ),
            sym.if_then_else(sym.isnan(e_x), x, y),
            sym.if_then_else(sym.isnan(e_x), x + sym.pow(y, 3), sym.exp(z)),
            sym.if_then_else(
                sym.forall(
                    sym.Variables(np.array([x, z], dtype=object)), x < z
                ),
                x,
                y,
            ),
            sym.if_then_else(
                sym.forall(
                    sym.Variables(np.array([x, z], dtype=object)), x < z
                ),
                x + sym.pow(y, 3),
                sym.exp(z),
            ),
            sym.if_then_else(
                sym.positive_semidefinite(np.array([[x, y], [y, z]])), x, y
            ),
            sym.uninterpreted_function(
                name="func_name", arguments=[x + sym.pow(y, 3), sym.exp(z)]
            ),
        ]
        for expr in test_expr:
            with self.subTest(expr=expr):
                assert_pickle(
                    test=self, obj=expr, value_to_compare=lambda x: repr(x)
                )

    def test_unpickle_golden_expressions(self):
        # Pickles written by Drake before ExpressionKind was renumbered. They
        # must load indefinitely.
        nan = (
            b"\x80\x04\x95N\x00\x00\x00\x00\x00\x00\x00\x8c\x10pydrake"
            b".symbolic\x94\x8c\nExpression\x94\x93\x94)\x81\x94h\x00"
            b"\x8c\x0eExpressionKind\x94\x93\x94M\xfa\xff\x85\x94R\x94"
            b"G\x7f\xf8\x00\x00\x00\x00\x00\x00\x86\x94b."
        )
        add = (
            b"\x80\x04\x95\xb5\x00\x00\x00\x00\x00\x00\x00\x8c\x10pydr"
            b"ake.symbolic\x94\x8c\nExpression\x94\x93\x94)\x81\x94(h"
            b"\x00\x8c\x0eExpressionKind\x94\x93\x94M\xf2\x7f\x85\x94R"
            b"\x94G\x00\x00\x00\x00\x00\x00\x00\x00h\x02)\x81\x94h\x05"
            b"M\xf1\x7f\x85\x94R\x94h\x00\x8c\x08Variable\x94\x93\x94)"
            b"\x81\x94\x8a\x11\x9c\x00\x00\x00\x9c\xa0\x87\xa1\x00\x1f"
            b"\xb2\xafx\x15)\xf1\x00\x8c\x01x\x94\x86\x94b\x86\x94bh"
            b"\x02)\x81\x94h\nh\x0c)\x81\x94\x8a\x11\x9d\x00\x00\x00"
            b"\x9c\xa0\x87\xa1\x00\x1f\xb2\xafx\x15)\xf1\x00\x8c\x01y"
            b"\x94\x86\x94b\x86\x94bt\x94b."
        )
        atan2 = (
            b"\x80\x04\x95\xab\x00\x00\x00\x00\x00\x00\x00\x8c\x10pydr"
            b"ake.symbolic\x94\x8c\nExpression\x94\x93\x94)\x81\x94h"
            b"\x00\x8c\x0eExpressionKind\x94\x93\x94M\xf1\xff\x85\x94R"
            b"\x94h\x02)\x81\x94h\x05M\xf1\x7f\x85\x94R\x94h\x00\x8c"
            b"\x08Variable\x94\x93\x94)\x81\x94\x8a\x11\x9c\x00\x00"
            b"\x00\x9c\xa0\x87\xa1\x00\x1f\xb2\xafx\x15)\xf1\x00\x8c"
            b"\x01x\x94\x86\x94b\x86\x94bh\x02)\x81\x94h\nh\x0c)\x81"
            b"\x94\x8a\x11\x9d\x00\x00\x00\x9c\xa0\x87\xa1\x00\x1f\xb2"
            b"\xafx\x15)\xf1\x00\x8c\x01y\x94\x86\x94b\x86\x94b\x87"
            b"\x94b."
        )
        self.assertEqual(pickle.loads(nan).get_kind(), sym.ExpressionKind.NaN)
        self.assertEqual(str(pickle.loads(add)), "(x + y)")
        self.assertEqual(str(pickle.loads(atan2)), "atan2(x, y)")

    @unittest.skipIf(_binder == "pybind11", "Enums are not Python enums")
    def test_unpickle_every_legacy_expression_kind(self):
        # Before ExpressionKind was renumbered, the kinds from Var through Atan
        # used the values 0x7FF1 to 0x7FFF, and the kinds from Atan2 through
        # UninterpretedFunction used 0xFFF1 to 0xFFFB.
        legacy_values = [*range(0x7FF1, 0x8000), *range(0xFFF1, 0xFFFC)]
        kinds = set()
        for legacy_value in legacy_values:
            with self.subTest(legacy_value=hex(legacy_value)):
                kind = sym.ExpressionKind(legacy_value)
                self.assertNotEqual(kind, sym.ExpressionKind.Constant)
                kinds.add(kind)
        # Every legacy value maps to a different kind.
        self.assertEqual(len(kinds), len(legacy_values))


class TestSymbolicFormula(unittest.TestCase):
    def test_constructor(self):
        sym.Formula()
        sym.Formula(value=True)
        sym.Formula(var=boolean)

    def test_factory_functions(self):
        f = sym.forall(vars=sym.Variables([x]), f=(x > 0))
        self.assertEqual(f.get_kind(), sym.FormulaKind.Forall)

        f = sym.isnan(e_x)
        self.assertEqual(f.get_kind(), sym.FormulaKind.Isnan)

        f = sym.positive_semidefinite([e_x])
        self.assertEqual(f.get_kind(), sym.FormulaKind.PositiveSemidefinite)

    def test_get_kind(self):
        self.assertEqual((x > y).get_kind(), sym.FormulaKind.Gt)

    def test_get_free_variables(self):
        f = x > y
        self.assertEqual(f.GetFreeVariables(), sym.Variables([x, y]))

    def test_substitute_with_pair(self):
        f = x > y
        self.assertEqual(f.Substitute(y, y + 5), x > y + 5)
        self.assertEqual(f.Substitute(var=y, e=y + 5), x > y + 5)
        self.assertEqual(f.Substitute(y, z), x > z)
        self.assertEqual(f.Substitute(var=y, e=z), x > z)
        self.assertEqual(f.Substitute(y, 3), x > 3)
        self.assertEqual(f.Substitute(var=y, e=3), x > 3)

    def test_substitute_with_dict(self):
        f = x + y > z
        s = {x: x + 2, y: y + 3}
        self.assertEqual(f.Substitute(s), x + y + 5 > z)
        self.assertEqual(f.Substitute(s=s), x + y + 5 > z)

    def test_to_string(self):
        f = x > y
        self.assertEqual(f.to_string(), "(x > y)")
        self.assertEqual(f"{f}", "(x > y)")

    def test_equality_inequality_hash(self):
        f1 = x > y
        f2 = x > y
        f3 = x >= y
        self.assertTrue(f1.EqualTo(f2))
        self.assertEqual(hash(f1), hash(f2))
        self.assertTrue(f1 == f2)
        self.assertFalse(f1.EqualTo(f3))
        self.assertNotEqual(hash(f1), hash(f3))
        self.assertTrue(f1 != f3)

    def test_static_true_false(self):
        tt = sym.Formula.True_()
        ff = sym.Formula.False_()
        self.assertEqual(x == x, tt)
        self.assertEqual(x != x, ff)

    def test_repr(self):
        self.assertEqual(repr(x > y), '<Formula "(x > y)">')

    def test_evaluate(self):
        env = {x: 3.0, y: 4.0}
        self.assertEqual((x > y).Evaluate(env), env[x] > env[y])
        self.assertEqual((x < y).Evaluate(env=env), env[x] < env[y])
        self.assertTrue(sym.Formula.True_().Evaluate())

    def test_evaluate_exception_np_nan(self):
        env = {x: np.nan}
        with self.assertRaises(RuntimeError):
            (x > 1).Evaluate(env)

    def test_evaluate_exception_python_nan(self):
        env = {x: float("nan")}
        with self.assertRaises(RuntimeError):
            (x > 1).Evaluate(env)


class TestSymbolicMonomial(unittest.TestCase):
    def test_constructor_empty(self):
        m = sym.Monomial()  # m = 1
        self.assertEqual(m.GetVariables().size(), 0)
        self.assertEqual(m.total_degree(), 0)

    def test_constructor_variable(self):
        def check_monomial(m):  # m = x¹
            self.assertEqual(m.degree(x), 1)
            self.assertEqual(m.total_degree(), 1)

        check_monomial(sym.Monomial(x))
        check_monomial(sym.Monomial(var=x))

    def test_constructor_variable_int(self):
        def check_monomial(m):  # m = x²
            self.assertEqual(m.degree(x), 2)
            self.assertEqual(m.total_degree(), 2)

        check_monomial(sym.Monomial(x, 2))
        check_monomial(sym.Monomial(var=x, exponent=2))

    def test_constructor_map(self):
        def check_monomial(m):
            powers_out = EqualToDict(m.get_powers())
            self.assertEqual(powers_out[x], 2)
            self.assertEqual(powers_out[y], 3)
            self.assertEqual(powers_out[z], 4)

        powers_in = {x: 2, y: 3, z: 4}
        check_monomial(sym.Monomial(powers_in))
        check_monomial(sym.Monomial(powers=powers_in))

    def test_constructor_vars_exponents(self):
        m = sym.Monomial([x, y], [1, 2])
        powers_out = EqualToDict(m.get_powers())
        self.assertEqual(powers_out[x], 1)
        self.assertEqual(powers_out[y], 2)

    def test_comparison(self):
        # m1 = m2 = x²
        m1 = sym.Monomial(x, 2)
        m2 = sym.Monomial(x, 2)
        m3 = sym.Monomial(x, 1)
        m4 = sym.Monomial(y, 2)
        # Test operator==
        self.assertIsInstance(m1 == m2, bool)
        self.assertTrue(m1 == m2)
        self.assertFalse(m1 == m3)
        self.assertFalse(m1 == m4)
        self.assertFalse(m2 == m3)
        self.assertFalse(m2 == m4)
        self.assertFalse(m3 == m4)
        # Test operator!=
        self.assertIsInstance(m1 != m2, bool)
        self.assertFalse(m1 != m2)
        self.assertTrue(m1 != m3)
        self.assertTrue(m1 != m4)
        self.assertTrue(m2 != m3)
        self.assertTrue(m2 != m4)
        self.assertTrue(m3 != m4)

    def test_equalto(self):
        m1 = sym.Monomial(x, 2)
        m2 = sym.Monomial(x, 1)
        m3 = sym.Monomial(x, 2)
        self.assertTrue(m1.EqualTo(m3))
        self.assertFalse(m1.EqualTo(m2))

    def test_str(self):
        m1 = sym.Monomial(x, 2)
        numpy_compare.assert_equal(m1, "x^2")
        m2 = m1 * sym.Monomial(y)
        numpy_compare.assert_equal(m2, "x^2 * y")

    def test_repr(self):
        m = sym.Monomial(x, 2)
        self.assertEqual(repr(m), '<Monomial "x^2">')

    def test_multiplication1(self):
        m1 = sym.Monomial(x, 2)
        m2 = sym.Monomial(y, 3)
        m3 = m1 * m2
        self.assertEqual(m3.degree(x), 2)
        self.assertEqual(m3.degree(v=y), 3)  # NOTE: tests kwarg v binding.

    def test_multiplication2(self):
        m1 = sym.Monomial(x, 2)
        m2 = m1 * sym.Monomial(y)
        m3 = sym.Monomial(y) * m1
        self.assertEqual(m2.degree(x), 2)
        self.assertEqual(m2.degree(y), 1)
        self.assertEqual(m2, m3)

    def test_multiplication_float(self):
        # Test monomial multiplies with a float. Should return a polynomial.
        m1 = sym.Monomial(x, 2)
        p1 = m1 * 3
        self.assertIsInstance(p1, sym.Polynomial)
        self.assertEqual(len(p1.monomial_to_coefficient_map()), 1)
        numpy_compare.assert_equal(
            p1.monomial_to_coefficient_map()[m1], sym.Expression(3)
        )

        p2 = 3 * m1
        self.assertIsInstance(p2, sym.Polynomial)
        self.assertEqual(len(p2.monomial_to_coefficient_map()), 1)
        numpy_compare.assert_equal(
            p2.monomial_to_coefficient_map()[m1], sym.Expression(3)
        )

    def test_multiplication_expr(self):
        m = sym.Monomial(x, 2)
        e = sym.Expression(y)
        numpy_compare.assert_equal(m * e, sym.Polynomial(m).ToExpression() * e)
        numpy_compare.assert_equal(e * m, e * sym.Polynomial(m).ToExpression())

    def test_addition_expr(self):
        m = sym.Monomial(x, 2)
        e = sym.Expression(y)
        numpy_compare.assert_equal(m + e, sym.Polynomial(m).ToExpression() + e)
        numpy_compare.assert_equal(e + m, e + sym.Polynomial(m).ToExpression())

    def test_subtraction_expr(self):
        m = sym.Monomial(x, 2)
        e = sym.Expression(y)
        numpy_compare.assert_equal(m - e, sym.Polynomial(m).ToExpression() - e)
        numpy_compare.assert_equal(e - m, e - sym.Polynomial(m).ToExpression())

    def test_division_expr(self):
        m = sym.Monomial(x, 2)
        e = sym.Expression(y)
        numpy_compare.assert_equal(m / e, sym.Polynomial(m).ToExpression() / e)
        numpy_compare.assert_equal(e / m, e / sym.Polynomial(m).ToExpression())

    def test_multiplication_assignment1(self):
        m = sym.Monomial(x, 2)
        m *= sym.Monomial(y, 3)
        self.assertEqual(m.degree(x), 2)
        self.assertEqual(m.degree(y), 3)

    def test_multiplication_assignment2(self):
        m = sym.Monomial(x, 2)
        m *= sym.Monomial(y)
        self.assertEqual(m.degree(x), 2)
        self.assertEqual(m.degree(y), 1)

    def test_pow(self):
        m1 = sym.Monomial(x, 2) * sym.Monomial(y)  # m1 = x²y
        m2 = m1**2  # m2 = x⁴y²
        self.assertEqual(m2.degree(x), 4)
        self.assertEqual(m2.degree(y), 2)

    def test_pow_in_place(self):
        m1 = sym.Monomial(x, 2) * sym.Monomial(y)  # m1 = x²y
        m2 = m1.pow_in_place(2)  # m1 = m2 = x⁴y²
        self.assertEqual(m1.degree(x), 4)
        self.assertEqual(m1.degree(y), 2)
        self.assertEqual(m2.degree(x), 4)
        self.assertEqual(m2.degree(y), 2)
        # Test repeated for testing kwarg p=2.
        m3 = m1.pow_in_place(p=2)
        self.assertEqual(m1.degree(x), 8)
        self.assertEqual(m1.degree(y), 4)
        self.assertEqual(m3.degree(x), 8)
        self.assertEqual(m3.degree(y), 4)

    def test_get_powers(self):
        m = sym.Monomial(x, 2) * sym.Monomial(y)  # m = x²y
        powers = EqualToDict(m.get_powers())
        self.assertEqual(powers[x], 2)
        self.assertEqual(powers[y], 1)

    def test_to_expression(self):
        m = sym.Monomial(x, 3) * sym.Monomial(y)  # m = x³y
        e = m.ToExpression()
        numpy_compare.assert_equal(e, "(pow(x, 3) * y)")

    def test_get_variables(self):
        m = sym.Monomial(x, 3) * sym.Monomial(y)  # m = x³y
        vars = m.GetVariables()  # = [x, y]
        self.assertEqual(vars.size(), 2)

    def test_monomial_basis(self):
        vars = sym.Variables([x, y, z])
        basis1 = sym.MonomialBasis(vars, 3)
        basis2 = sym.MonomialBasis(vars=vars, degree=3)
        basis3 = sym.MonomialBasis([x, y, z], 3)
        basis4 = sym.MonomialBasis(vars=[x, y, z], degree=3)
        self.assertEqual(basis1.size, 20)
        self.assertEqual(basis2.size, 20)
        self.assertEqual(basis3.size, 20)
        self.assertEqual(basis4.size, 20)
        basis5 = sym.MonomialBasis(
            vars_degree={sym.Variables([x]): 2, sym.Variables([y]): 1}
        )
        self.assertEqual(basis5.size, 6)  # x²y, x², xy, x, y, 1

    def test_even_degree_monomial_basis(self):
        vars = sym.Variables([x, y])
        basis = sym.EvenDegreeMonomialBasis(vars, 2)
        self.assertEqual(basis.size, 4)

    def test_off_degree_monomial_basis(self):
        vars = sym.Variables([x, y])
        basis = sym.OddDegreeMonomialBasis(vars, 3)
        self.assertEqual(basis.size, 6)

    def test_calc_monomial_basis_order_up_to_one(self):
        basis = sym.CalcMonomialBasisOrderUpToOne(
            x=sym.Variables([x, y, z]), sort_monomial=False
        )
        self.assertEqual(basis.size, 8)

    def test_evaluate(self):
        m = sym.Monomial(x, 3) * sym.Monomial(y)  # m = x³y
        env = {x: 2.0, y: 3.0}
        self.assertEqual(m.Evaluate(env), env[x] ** 3 * env[y])
        self.assertEqual(m.Evaluate(env=env), env[x] ** 3 * env[y])

    def test_evaluate_batch(self):
        m = sym.Monomial(x, 3) * sym.Monomial(y)
        monomial_vals = m.Evaluate(
            vars=[x, y], vars_values=[[1, 2, 3], [4, 5, 6]]
        )
        np.testing.assert_array_equal(monomial_vals, [4, 8 * 5, 27 * 6])

    def test_evaluate_exception_np_nan(self):
        m = sym.Monomial(x, 3)
        env = {x: np.nan}
        with self.assertRaises(RuntimeError):
            m.Evaluate(env)

    def test_evaluate_exception_python_nan(self):
        m = sym.Monomial(x, 3)
        env = {x: float("nan")}
        with self.assertRaises(RuntimeError):
            m.Evaluate(env)

    def test_evaluate_partial(self):
        m = sym.Monomial(x, 3) * sym.Monomial(y, 2)  # m = x³y²
        env = {x: 2.0, y: 3.0}
        d_72, m_1 = m.EvaluatePartial(env)
        self.assertEqual(d_72, 72.0)
        self.assertEqual(m_1, sym.Monomial())  # Monomial{} = 1

        d_8, y_2 = m.EvaluatePartial(env={x: 2.0})
        self.assertEqual(d_8, 8.0)
        self.assertEqual(y_2, sym.Monomial(y, 2))


class TestSymbolicPolynomial(unittest.TestCase):
    def test_default_constructor(self):
        p = sym.Polynomial()
        numpy_compare.assert_equal(p.ToExpression(), sym.Expression())

    def test_constructor_maptype(self):
        m = {
            sym.Monomial(x): sym.Expression(3),
            sym.Monomial(y): sym.Expression(2),
        }  # 3x + 2y
        p1 = sym.Polynomial(m)
        p2 = sym.Polynomial(map=m)
        expected = 3 * x + 2 * y
        numpy_compare.assert_equal(p1.ToExpression(), expected)
        numpy_compare.assert_equal(p2.ToExpression(), expected)

    def test_constructor_monomial(self):
        m = sym.Monomial(x, 2)
        p1 = sym.Polynomial(m)
        p2 = sym.Polynomial(m=m)
        expected = "pow(x, 2)"
        numpy_compare.assert_equal(p1.ToExpression(), expected)
        numpy_compare.assert_equal(p2.ToExpression(), expected)

    def test_constructor_expression(self):
        e = 2 * x + 3 * y
        p1 = sym.Polynomial(e)
        p2 = sym.Polynomial(e=e)
        numpy_compare.assert_equal(p1.ToExpression(), e)
        numpy_compare.assert_equal(p2.ToExpression(), e)

    def test_constructor_expression_indeterminates(self):
        e = a * x + b * y + c * z
        p1 = sym.Polynomial(e, sym.Variables([x, y, z]))
        p2 = sym.Polynomial(e=e, indeterminates=sym.Variables([x, y, z]))
        p3 = sym.Polynomial(e=e, indeterminates=[x, y, z])
        decision_vars = sym.Variables([a, b, c])
        indeterminates = sym.Variables([x, y, z])
        self.assertEqual(p1.indeterminates(), indeterminates)
        self.assertEqual(p1.decision_variables(), decision_vars)
        self.assertEqual(p2.indeterminates(), indeterminates)
        self.assertEqual(p2.decision_variables(), decision_vars)
        self.assertEqual(p3.indeterminates(), indeterminates)
        self.assertEqual(p3.decision_variables(), decision_vars)

    def test_set_indeterminates(self):
        e = a * x * x + b * y + c * z
        indeterminates1 = sym.Variables([x, y, z])
        p = sym.Polynomial(e, indeterminates1)
        self.assertEqual(p.TotalDegree(), 2)

        indeterminates2 = sym.Variables([a, b, c])
        p.SetIndeterminates(indeterminates2)
        self.assertEqual(p.TotalDegree(), 1)

        p.SetIndeterminates(new_indeterminates=indeterminates1)
        self.assertEqual(p.TotalDegree(), 2)

    def test_degree_total_degree(self):
        e = a * (x**2) + b * (y**3) + c * z
        p = sym.Polynomial(e, [x, y, z])
        self.assertEqual(p.Degree(x), 2)
        self.assertEqual(p.Degree(v=y), 3)
        self.assertEqual(p.TotalDegree(), 3)

    def test_monomial_to_coefficient_map(self):
        m = sym.Monomial(x, 2)
        e = a * (x**2)
        p = sym.Polynomial(e, [x])
        the_map = p.monomial_to_coefficient_map()
        numpy_compare.assert_equal(the_map[m], a)

    def test_differentiate(self):
        e = a * (x**2)
        p = sym.Polynomial(e, [x])  # p = ax²
        result = p.Differentiate(x)  # = 2ax
        numpy_compare.assert_equal(result.ToExpression(), 2 * a * x)
        result = p.Differentiate(x=x)
        numpy_compare.assert_equal(result.ToExpression(), 2 * a * x)

    def test_integrate(self):
        e = 3 * a * (x**2)
        p = sym.Polynomial(e, [x])
        result = p.Integrate(x)  # = ax³
        numpy_compare.assert_equal(result.ToExpression(), a * x**3)
        result = p.Integrate(x, -1, 1)  # = 2a
        numpy_compare.assert_equal(result.ToExpression(), 2 * a)
        result = p.Integrate(x=x, a=-1, b=1)
        numpy_compare.assert_equal(result.ToExpression(), 2 * a)

    def test_add_product(self):
        p = sym.Polynomial()
        m = sym.Monomial(x)
        p.AddProduct(sym.Expression(3), m)  # p += 3 * x
        numpy_compare.assert_equal(p.ToExpression(), 3 * x)
        p.AddProduct(coeff=sym.Expression(3), m=m)  # p += 3 * x
        numpy_compare.assert_equal(p.ToExpression(), 6 * x)

    def test_expand(self):
        a = sym.Variable("a")
        x = sym.Variable("x")

        p = sym.Polynomial(
            {
                sym.Monomial(): a**2 - 1 - (a + 1) * (a - 1),
                sym.Monomial(x): a + 2,
            }
        )
        p_expand = p.Expand()
        self.assertEqual(len(p_expand.monomial_to_coefficient_map()), 1)
        self.assertTrue(
            p_expand.monomial_to_coefficient_map()[sym.Monomial(x)].EqualTo(
                a + 2
            )
        )

    def test_substitute_and_expand(self):
        a = sym.Variable("a")
        x = sym.Variable("x")

        x_sub = sym.Polynomial(a**2 - 1)

        p = sym.Polynomial({sym.Monomial(): 1, sym.Monomial({x: 2}): 1})

        indeterminates_sub = {x: x_sub}
        cached_data = sym.SubstituteAndExpandCacheData()

        p_sub1 = p.SubstituteAndExpand(
            indeterminate_substitution=indeterminates_sub
        )
        p_sub2 = p.SubstituteAndExpand(
            indeterminate_substitution=indeterminates_sub,
            substitutions_cached_data=cached_data,
        )
        # Check that the data in cached_data grew
        # (i.e. was modified by SubstituteAndExpand)
        len_data = len(cached_data.get_data())
        self.assertTrue(len_data > 1)
        p_sub3 = p.SubstituteAndExpand(
            indeterminate_substitution=indeterminates_sub,
            substitutions_cached_data=cached_data,
        )
        # Check that the data in cached_data did not grow since we should
        # already have the expansion saved.
        self.assertEqual(len(cached_data.get_data()), len_data)

        p_expected = sym.Polynomial(
            {
                sym.Monomial(): 2,
                sym.Monomial({a: 2}): -2,
                sym.Monomial({a: 4}): 1,
            }
        )

        self.assertTrue(p_expected.EqualTo(p_sub1))
        self.assertTrue(p_expected.EqualTo(p_sub2))
        self.assertTrue(p_expected.EqualTo(p_sub3))

    def test_remove_terms_with_small_coefficients(self):
        e = 3 * x + 1e-12 * y
        p = sym.Polynomial(e, [x, y])
        q = p.RemoveTermsWithSmallCoefficients(1e-6)
        numpy_compare.assert_equal(q.ToExpression(), 3 * x)
        e = 3 * x + 1e-12 * y
        p = sym.Polynomial(e, [x, y])
        q = p.RemoveTermsWithSmallCoefficients(coefficient_tol=1e-6)
        numpy_compare.assert_equal(q.ToExpression(), 3 * x)

    def test_even_odd(self):
        p = sym.Polynomial()
        self.assertTrue(p.IsEven())
        self.assertTrue(p.IsOdd())

    def test_roots(self):
        p = sym.Polynomial(x**4 - 1)
        roots = p.Roots()
        numpy_compare.assert_allclose(
            np.sort_complex(roots), [-1, -1j, 1j, 1], rtol=1e-14, atol=1e-14
        )

    def test_comparison(self):
        p = sym.Polynomial()
        numpy_compare.assert_equal(p, p)
        self.assertIsInstance(p == p, sym.Formula)
        self.assertEqual(p == p, sym.Formula.True_())
        self.assertTrue(p.EqualTo(p))
        q = sym.Polynomial(sym.Expression(10))
        numpy_compare.assert_not_equal(p, q)
        self.assertIsInstance(p != q, sym.Formula)
        self.assertEqual(p != q, sym.Formula.True_())
        self.assertFalse(p.EqualTo(q))
        self.assertTrue(
            p.CoefficientsAlmostEqual(p + sym.Polynomial(1e-7), 1e-6)
        )
        self.assertTrue(
            p.CoefficientsAlmostEqual(p + sym.Polynomial(1e-7 * x), 1e-6)
        )
        self.assertFalse(
            p.CoefficientsAlmostEqual(
                p=(p + sym.Polynomial(2e-6 * x)), tolerance=1e-6
            )
        )

        a = sym.Variable("a")
        p_not_expand = sym.Polynomial(
            {sym.Monomial(): a**2 - 1 - (a - 1) * (a + 1)}
        )
        p_expand = sym.Polynomial({sym.Monomial(): 0})
        self.assertFalse(p_not_expand.EqualTo(p_expand))

    def test_repr(self):
        p = sym.Polynomial()
        self.assertEqual(repr(p), '<Polynomial "0">')

    def test_addition(self):
        p = sym.Polynomial(0.0, [x])
        numpy_compare.assert_equal(p + p, p)
        m = sym.Monomial(x)
        numpy_compare.assert_equal(m + p, sym.Polynomial(1 * x))
        numpy_compare.assert_equal(p + m, sym.Polynomial(1 * x))
        numpy_compare.assert_equal(p + 0, p)
        numpy_compare.assert_equal(0 + p, p)
        numpy_compare.assert_equal(x + p, sym.Polynomial(x) + p)
        numpy_compare.assert_equal(p + x, p + sym.Polynomial(x))
        numpy_compare.assert_equal(p + e_x, p.ToExpression() + e_x)
        numpy_compare.assert_equal(e_x + p, e_x + p.ToExpression())

    def test_subtraction(self):
        p = sym.Polynomial(0.0, [x])
        numpy_compare.assert_equal(p - p, p)
        m = sym.Monomial(x)
        numpy_compare.assert_equal(m - p, sym.Polynomial(1 * x))
        numpy_compare.assert_equal(p - m, sym.Polynomial(-1 * x))
        numpy_compare.assert_equal(p - 0, p)
        numpy_compare.assert_equal(0 - p, -p)
        numpy_compare.assert_equal(x - p, sym.Polynomial(x))
        numpy_compare.assert_equal(p - x, sym.Polynomial(-x))
        numpy_compare.assert_equal(p - e_x, p.ToExpression() - e_x)
        numpy_compare.assert_equal(e_x - p, e_x - p.ToExpression())

    def test_multiplication(self):
        p = sym.Polynomial(0.0, [x])
        numpy_compare.assert_equal(p * p, p)
        m = sym.Monomial(x)
        numpy_compare.assert_equal(m * p, p)
        numpy_compare.assert_equal(p * m, p)
        numpy_compare.assert_equal(p * 0, p)
        numpy_compare.assert_equal(0 * p, p)
        numpy_compare.assert_equal(sym.Polynomial(x) * x, sym.Polynomial(x * x))
        numpy_compare.assert_equal(x * sym.Polynomial(x), sym.Polynomial(x * x))
        numpy_compare.assert_equal(p * e_x, p.ToExpression() * e_x)
        numpy_compare.assert_equal(e_x * p, e_x * p.ToExpression())

    def test_division(self):
        p = sym.Polynomial(x * x + x)
        numpy_compare.assert_equal(
            p / 2, sym.Polynomial(1 / 2 * x * x + 1 / 2 * x)
        )
        numpy_compare.assert_equal(2 / p, 2 / p.ToExpression())
        numpy_compare.assert_equal(p / e_x, p.ToExpression() / e_x)
        numpy_compare.assert_equal(e_x / p, e_x / p.ToExpression())

    def test_addition_assignment(self):
        p = sym.Polynomial()
        p += p
        numpy_compare.assert_equal(p, sym.Polynomial())
        p += sym.Monomial(x)
        numpy_compare.assert_equal(p, sym.Polynomial(1 * x))
        p += 3
        numpy_compare.assert_equal(p, sym.Polynomial(3 + 1 * x))

    def test_subtraction_assignment(self):
        p = sym.Polynomial()
        p -= p
        numpy_compare.assert_equal(p, sym.Polynomial())
        p -= sym.Monomial(x)
        numpy_compare.assert_equal(p, sym.Polynomial(-1 * x))
        p -= 3
        numpy_compare.assert_equal(p, sym.Polynomial(-1 * x - 3))

    def test_multiplication_assignment(self):
        p = sym.Polynomial()
        p *= p
        numpy_compare.assert_equal(p, sym.Polynomial())
        p *= sym.Monomial(x)
        numpy_compare.assert_equal(p, sym.Polynomial())
        p *= 3
        numpy_compare.assert_equal(p, sym.Polynomial())

    def test_pow(self):
        e = a * (x**2)
        p = sym.Polynomial(e, [x])  # p = ax²
        p = pow(p, 2)  # p = a²x⁴
        numpy_compare.assert_equal(p.ToExpression(), (a**2) * (x**4))

    def test_jacobian_vector(self):
        e = 5 * x**2 + 4 * y**2 + 8 * x * y
        p = sym.Polynomial(e, [x, y])  # p = 5x² + 4y² + 8xy
        p_dx = sym.Polynomial(10 * x + 8 * y, [x, y])  # ∂p/∂x = 10x + 8y
        p_dy = sym.Polynomial(8 * y + 8 * x, [x, y])  # ∂p/∂y =  8y + 8x

        def check_jacobian(J):
            numpy_compare.assert_equal(J[0], p_dx)
            numpy_compare.assert_equal(J[1], p_dy)

        vars = [x, y]
        check_jacobian(p.Jacobian(vars))
        check_jacobian(p.Jacobian(vars=vars))

    def test_jacobian_matrix(self):
        p1 = sym.Polynomial(x * x + y, [x, y])  # p1 = x² + y
        p2 = sym.Polynomial(2 * x + y * y, [x, y])  # p2 = 2x + y²
        p1_dx = sym.Polynomial(2 * x, [x, y])  # ∂p1/∂x = 2x
        p1_dy = sym.Polynomial(1.0, [x, y])  # ∂p1/∂y =  1
        p2_dx = sym.Polynomial(2, [x, y])  # ∂p1/∂x = 2
        p2_dy = sym.Polynomial(2 * y, [x, y])  # ∂p1/∂y =  2y

        def check_jacobian(J):
            numpy_compare.assert_equal(J[0, 0], p1_dx)
            numpy_compare.assert_equal(J[0, 1], p1_dy)
            numpy_compare.assert_equal(J[1, 0], p2_dx)
            numpy_compare.assert_equal(J[1, 1], p2_dy)

        f = [p1, p2]
        vars = [x, y]
        check_jacobian(sym.Jacobian(f, vars))
        check_jacobian(sym.Jacobian(f=f, vars=vars))

    def test_evaluate_polynomial_matrix(self):
        p1 = sym.Polynomial(x * x + y, [x, y])  # p1 = x² + y
        p2 = sym.Polynomial(2 * x + y * y, [x, y])  # p2 = 2x + y²
        env = {x: 1.0, y: 2.0}

        result = sym.Evaluate([p1, p2], env)
        numpy_compare.assert_equal(result, [[3.0], [6.0]])

    def test_matrix_substitute_with_substitution(self):
        m = np.array([[x + y, x * y]])
        env = {x: x + 2, y: y + 3}
        substituted = sym.Substitute(m, env)
        numpy_compare.assert_equal(substituted[0, 0], m[0, 0].Substitute(env))
        numpy_compare.assert_equal(substituted[0, 1], m[0, 1].Substitute(env))

    def test_matrix_substitute_with_variable_and_expression(self):
        m = np.array([[x + y, x * y]])
        substituted = sym.Substitute(m, x, 3.0)
        numpy_compare.assert_equal(
            substituted[0, 0], m[0, 0].Substitute(x, 3.0)
        )
        numpy_compare.assert_equal(
            substituted[0, 1], m[0, 1].Substitute(x, 3.0)
        )

    def test_matrix_evaluate_without_env(self):
        m = np.array([[3, 4]])
        evaluated1 = sym.Evaluate(m)
        evaluated2 = sym.Evaluate(m=m)
        evaluated3 = sym.Evaluate(m=m, env={})
        evaluated4 = sym.Evaluate(m=m, generator=None)
        self.assertTrue(np.array_equal(evaluated1, m))
        self.assertTrue(np.array_equal(evaluated2, m))
        self.assertTrue(np.array_equal(evaluated3, m))
        self.assertTrue(np.array_equal(evaluated4, m))

    def test_matrix_evaluate_with_env(self):
        m = np.array([[x + y, x * y]])
        env = {x: 3.0, y: 4.0}
        expected = np.array([[m[0, 0].Evaluate(env), m[0, 1].Evaluate(env)]])
        evaluated1 = sym.Evaluate(m, env)
        evaluated2 = sym.Evaluate(m=m, env=env)
        evaluated3 = sym.Evaluate(m=m, env=env, generator=None)
        self.assertTrue(np.array_equal(evaluated1, expected))
        self.assertTrue(np.array_equal(evaluated2, expected))
        self.assertTrue(np.array_equal(evaluated3, expected))

    def test_matrix_evaluate_with_random_generator(self):
        u = sym.Variable("uni", sym.Variable.Type.RANDOM_UNIFORM)
        m = np.array([[x + u, x - u]])
        env = {x: 3.0}
        g = pydrake.common.RandomGenerator()
        evaluated1 = sym.Evaluate(m, env, g)
        evaluated2 = sym.Evaluate(m=m, env=env, generator=g)
        self.assertEqual(evaluated1[0, 0] + evaluated1[0, 1], 2 * env[x])
        self.assertEqual(evaluated2[0, 0] + evaluated2[0, 1], 2 * env[x])

    def test_hash(self):
        p1 = sym.Polynomial(x * x, [x])
        p2 = sym.Polynomial(x * x, [x])
        numpy_compare.assert_equal(p1, p2)
        self.assertEqual(hash(p1), hash(p2))
        p1 += 1
        numpy_compare.assert_not_equal(p1, p2)
        self.assertNotEqual(hash(p1), hash(p2))

    def test_polynomial_evaluate(self):
        p = sym.Polynomial(a * x * x + b * x + c, [x])
        env = {a: 2.0, b: 3.0, c: 5.0, x: 2.0}
        self.assertEqual(
            p.Evaluate(env), env[a] * env[x] * env[x] + env[b] * env[x] + env[c]
        )
        self.assertEqual(
            p.Evaluate(env=env),
            env[a] * env[x] * env[x] + env[b] * env[x] + env[c],
        )

    def test_evaluate_exception_np_nan(self):
        p = sym.Polynomial(x * x, [x])
        env = {x: np.nan}
        with self.assertRaises(RuntimeError):
            p.Evaluate(env)

    def test_evaluate_exception_python_nan(self):
        p = sym.Polynomial(x * x, [x])
        env = {x: float("nan")}
        with self.assertRaises(RuntimeError):
            p.Evaluate(env)

    def test_polynomial_evaluate_partial(self):
        p = sym.Polynomial(a * x * x + b * x + c, [x])
        env = {a: 2.0, b: 3.0, c: 5.0}
        numpy_compare.assert_equal(
            p.EvaluatePartial(env),
            sym.Polynomial(env[a] * x * x + env[b] * x + env[c], [x]),
        )
        numpy_compare.assert_equal(
            p.EvaluatePartial(env=env),
            sym.Polynomial(env[a] * x * x + env[b] * x + env[c], [x]),
        )
        numpy_compare.assert_equal(
            p.EvaluatePartial(a, 2), sym.Polynomial(2 * x * x + b * x + c, [x])
        )
        numpy_compare.assert_equal(
            p.EvaluatePartial(var=a, c=2),
            sym.Polynomial(2 * x * x + b * x + c, [x]),
        )

    def test_evaluate_indeterminates(self):
        p = sym.Polynomial(2 * x * x, [x])
        p_values = p.EvaluateIndeterminates(
            indeterminates=[x], indeterminates_values=[[1, 2, 3]]
        )
        self.assertEqual(p_values.shape, ((3,)))

    def test_evaluate_w_affine_coefficients(self):
        p = sym.Polynomial(a * x * x + b * x, [x])
        indeterminates_values = np.array([[1.0, 2.0, 3.0]])
        (A_coeff, decision_variables, b_coeff) = (
            p.EvaluateWithAffineCoefficients(
                indeterminates=[x], indeterminates_values=indeterminates_values
            )
        )
        self.assertEqual(A_coeff.shape, (3, 2))
        self.assertEqual(b_coeff.shape, (3,))
        self.assertEqual(decision_variables.shape, (2,))
        for i in range(indeterminates_values.shape[1]):
            self.assertTrue(
                p.ToExpression()
                .EvaluatePartial({x: indeterminates_values[0, i]})
                .Expand()
                .EqualTo(
                    (A_coeff[i].dot(decision_variables) + b_coeff[i]).Expand()
                )
            )

    def test_calc_polynomial_w_gram_lower(self):
        monomial_basis = np.array([sym.Monomial(x, 2), sym.Monomial(x)])
        Q1_lower = np.array([1.0, 2.0, 3.0])
        sym.CalcPolynomialWLowerTriangularPart(
            monomial_basis=monomial_basis, gram_lower=Q1_lower
        )
        Q2_lower = np.array([a, b, c])
        sym.CalcPolynomialWLowerTriangularPart(
            monomial_basis=monomial_basis, gram_lower=Q2_lower
        )
        Q3_lower = np.array([a + b, b, 2 * b])
        sym.CalcPolynomialWLowerTriangularPart(
            monomial_basis=monomial_basis, gram_lower=Q3_lower
        )


class TestSymbolicRationalFunction(unittest.TestCase):
    def test_default_constructor(self):
        r = sym.RationalFunction()
        numpy_compare.assert_equal(r.ToExpression(), sym.Expression())

    def test_polynomial_constructor(self):
        m = {
            sym.Monomial(x): sym.Expression(3),
            sym.Monomial(y): sym.Expression(2),
        }  # 3x + 2y
        p = sym.Polynomial(m)
        r = sym.RationalFunction(p=p)
        expected = 3 * x + 2 * y
        numpy_compare.assert_equal(r.ToExpression(), expected)

    def test_numerator_denominator_constructor(self):
        m1 = {
            sym.Monomial(x): sym.Expression(3),
            sym.Monomial(y): sym.Expression(2),
        }  # 3x + 2y
        p = sym.Polynomial(m1)

        m2 = {sym.Monomial(z): sym.Expression(5)}  # 5z
        q = sym.Polynomial(m2)

        r = sym.RationalFunction(numerator=p, denominator=q)
        expected = (3 * x + 2 * y) / (5 * z)
        numpy_compare.assert_equal(r.ToExpression(), expected)

    def test_monomial_constructor(self):
        r = sym.RationalFunction(m=sym.Monomial(x))
        expected = sym.Expression(x)
        numpy_compare.assert_equal(r.ToExpression(), expected)

    def test_double_constructor(self):
        r = sym.RationalFunction(c=3)
        expected = sym.Expression(3)
        numpy_compare.assert_equal(r.ToExpression(), expected)

    def test_get_numerator_denominator(self):
        m1 = {
            sym.Monomial(x): sym.Expression(3),
            sym.Monomial(y): sym.Expression(2),
        }  # 3x + 2y
        p = sym.Polynomial(m1)

        m2 = {sym.Monomial(z): sym.Expression(5)}  # 5z
        q = sym.Polynomial(m2)

        r = sym.RationalFunction(p, q)
        numpy_compare.assert_equal(
            r.numerator().ToExpression(), p.ToExpression()
        )
        numpy_compare.assert_equal(
            r.denominator().ToExpression(), q.ToExpression()
        )

    def test_set_indeterminates(self):
        e_num = a * x * x + b * y + c * z
        e_den = a * b * x * y * z
        indeterminates1 = sym.Variables([x, y, z])
        p = sym.Polynomial(e_num)
        q = sym.Polynomial(e_den)
        r = sym.RationalFunction(p, q)

        r.SetIndeterminates(new_indeterminates=indeterminates1)
        self.assertEqual(r.numerator().TotalDegree(), 2)
        self.assertEqual(r.denominator().TotalDegree(), 3)

        indeterminates2 = sym.Variables([a, b, c])
        r.SetIndeterminates(indeterminates2)
        self.assertEqual(r.numerator().TotalDegree(), 1)
        self.assertEqual(r.denominator().TotalDegree(), 2)

    def test_repr(self):
        r = sym.RationalFunction()
        self.assertEqual(repr(r), '<RationalFunction "(0) / (1*1)">')

    def test_addition(self):
        r = sym.RationalFunction(sym.Polynomial(0.0, [x]))
        r2 = sym.RationalFunction(sym.Polynomial(1 * x))

        # Test RationalFunction + RationalFunction
        numpy_compare.assert_equal(r + r, r)
        numpy_compare.assert_equal(r2 + r, r)
        numpy_compare.assert_equal(r + r2, r)
        # Test RationalFunction + Polynomial
        numpy_compare.assert_equal(p_x + r, r2)
        numpy_compare.assert_equal(r + p_x, r2)
        # Test RationalFunction + Monomial
        numpy_compare.assert_equal(m_x + r, r2)
        numpy_compare.assert_equal(r + m_x, r2)
        # Test RationalFunction + double
        numpy_compare.assert_equal(r + 0, r)
        numpy_compare.assert_equal(0 + r, r)

    def test_subtraction(self):
        r = sym.RationalFunction(sym.Polynomial(0.0, [x]))
        r2 = sym.RationalFunction(p_x)
        # Test RationalFunction - RationalFunction
        numpy_compare.assert_equal(r - r, r)
        numpy_compare.assert_equal(r2 - r, sym.RationalFunction(p_x))
        numpy_compare.assert_equal(r - r2, sym.RationalFunction(-p_x))
        # Test RationalFunction - Polynomial
        numpy_compare.assert_equal(p_x - r, sym.RationalFunction(p_x))
        numpy_compare.assert_equal(r - p_x, sym.RationalFunction(-p_x))
        # Test RationalFunction - Monomial
        numpy_compare.assert_equal(m_x - r, sym.RationalFunction(m_x))
        numpy_compare.assert_equal(r - m_x, -sym.RationalFunction(m_x))
        # Test RationalFunction - double
        numpy_compare.assert_equal(r - 0, r)
        numpy_compare.assert_equal(0 - r, -r)

    def test_multiplication(self):
        r = sym.RationalFunction(sym.Polynomial(0.0, [x]))
        # Test RationalFunction * RationalFunction
        numpy_compare.assert_equal(r * r, r)
        numpy_compare.assert_equal(
            sym.RationalFunction(p_x) * p_x,
            sym.RationalFunction(sym.Polynomial(x * x)),
        )
        numpy_compare.assert_equal(
            p_x * sym.RationalFunction(p_x),
            sym.RationalFunction(sym.Polynomial(x * x)),
        )
        numpy_compare.assert_equal(
            sym.RationalFunction(p_x) * sym.RationalFunction(p_x),
            sym.RationalFunction(sym.Polynomial(x * x)),
        )
        # Test RationalFunction * Polynomial
        numpy_compare.assert_equal(p_x * r, r)
        numpy_compare.assert_equal(r * p_x, r)
        # Test RationalFunction * Monomial
        numpy_compare.assert_equal(m_x * r, r)
        numpy_compare.assert_equal(r * m_x, r)
        # Test RationalFunction * double
        numpy_compare.assert_equal(r * 0, r)
        numpy_compare.assert_equal(0 * r, r)

    def test_division(self):
        p1 = sym.Polynomial(x * x + x)
        p2 = sym.Polynomial(y)
        r1 = sym.RationalFunction(p1)
        r2 = sym.RationalFunction(p2)
        # Test RationalFunction / RationalFunction
        numpy_compare.assert_equal(r1 / r2, sym.RationalFunction(p1, p2))
        # Test RationalFunction / Polynomial
        numpy_compare.assert_equal(r1 / p2, sym.RationalFunction(p1, p2))
        # Test Polynomial / RationalFunction
        numpy_compare.assert_equal(p2 / r1, sym.RationalFunction(p1, p2))
        # Test RationalFunction / Monomial
        numpy_compare.assert_equal(r2 / m_x, sym.RationalFunction(p2, m_x))
        numpy_compare.assert_equal(m_x / r2, sym.RationalFunction(m_x, p2))
        # Test RationalFunction / double
        numpy_compare.assert_equal(
            r1 / 2, sym.RationalFunction(p1, sym.Polynomial(2))
        )
        numpy_compare.assert_equal(
            2 / r1, sym.RationalFunction(sym.Polynomial(2), p1)
        )

    def test_addition_assignment(self):
        r = sym.RationalFunction()
        r += r
        numpy_compare.assert_equal(r, sym.RationalFunction())

        r += sym.Polynomial(x)
        numpy_compare.assert_equal(
            r, sym.RationalFunction(sym.Polynomial(1 * x))
        )

        r += sym.Monomial(x)
        numpy_compare.assert_equal(r, sym.RationalFunction(sym.Monomial(x)))

        r += 3
        numpy_compare.assert_equal(
            r, sym.RationalFunction(sym.Polynomial(1 * x + 3))
        )

    def test_subtraction_assignment(self):
        r = sym.RationalFunction()
        r -= r
        numpy_compare.assert_equal(r, sym.RationalFunction())

        r -= sym.Polynomial(x)
        numpy_compare.assert_equal(
            r, sym.RationalFunction(sym.Polynomial(-1 * x))
        )
        r -= sym.Monomial(x)
        numpy_compare.assert_equal(r, -sym.RationalFunction(sym.Monomial(x)))
        r -= 3
        numpy_compare.assert_equal(
            r, sym.RationalFunction(sym.Polynomial(-1 * x - 3))
        )

    def test_multiplication_assignment(self):
        r = sym.RationalFunction()
        r *= r
        numpy_compare.assert_equal(r, sym.RationalFunction())
        r *= sym.Monomial(x)
        numpy_compare.assert_equal(r, sym.RationalFunction())
        r *= sym.Polynomial(x)
        numpy_compare.assert_equal(r, sym.RationalFunction())
        r *= 3
        numpy_compare.assert_equal(r, sym.RationalFunction())

    def test_division_assignment(self):
        r = sym.RationalFunction(1)
        r /= sym.RationalFunction(1)
        numpy_compare.assert_equal(r, sym.RationalFunction(1))

        r /= sym.Monomial(x)
        numpy_compare.assert_equal(
            r, sym.RationalFunction(sym.Polynomial(1), sym.Polynomial(x))
        )

        r = sym.RationalFunction(1)
        r /= sym.Polynomial(x)
        numpy_compare.assert_equal(
            r, sym.RationalFunction(sym.Polynomial(1), sym.Polynomial(x))
        )

        r = sym.RationalFunction(1)
        r /= 3
        numpy_compare.assert_equal(r, sym.RationalFunction(1 / 3))

    def test_comparison(self):
        r = sym.RationalFunction()
        numpy_compare.assert_equal(r, r)
        self.assertIsInstance(r == r, sym.Formula)
        self.assertEqual(r == r, sym.Formula.True_())
        self.assertTrue(r.EqualTo(r))

        q = sym.RationalFunction(sym.Polynomial(10))
        numpy_compare.assert_not_equal(r, q)
        self.assertIsInstance(r != q, sym.Formula)
        self.assertEqual(r != q, sym.Formula.True_())
        self.assertFalse(r.EqualTo(q))

    def test_rational_function_evaluate(self):
        p = sym.Polynomial(a * x * x + b * x + c, [x])
        q = sym.Polynomial(b * x * z, [x, z])
        r = sym.RationalFunction(p, q)
        env = {a: 2.0, b: 3.0, c: 5.0, x: 2.0, z: 5.0}
        expected_num = env[a] * env[x] * env[x] + env[b] * env[x] + env[c]
        expected_den = env[b] * env[x] * env[z]
        self.assertEqual(r.Evaluate(env=env), expected_num / expected_den)

    def test_evaluate_exception_np_nan(self):
        r = sym.RationalFunction(sym.Polynomial(x * x, [x]))
        env = {x: np.nan}
        with self.assertRaises(RuntimeError):
            r.Evaluate(env)

    def test_evaluate_exception_python_nan(self):
        r = sym.RationalFunction(sym.Polynomial(x * x, [x]))
        env = {x: float("nan")}
        with self.assertRaises(RuntimeError):
            r.Evaluate(env=env)


class TestExtractVariablesFromExpression(unittest.TestCase):
    def test(self):
        x = sym.Variable("x")
        y = sym.Variable("y")
        e = x + sym.sin(y) + x * y
        variables, map_var_to_index = sym.ExtractVariablesFromExpression(e)
        self.assertEqual(variables.shape, (2,))
        self.assertNotEqual(variables[0].get_id(), variables[1].get_id())
        self.assertEqual(len(map_var_to_index), 2)
        for i in range(2):
            self.assertEqual(map_var_to_index[variables[i].get_id()], i)

        variables, map_var_to_index = sym.ExtractVariablesFromExpression(
            expressions=np.array([x + x * y, y + 1])
        )
        self.assertEqual(variables.shape, (2,))


class TestDecomposeAffineExpression(unittest.TestCase):
    def test_basic(self):
        e = 2 * x + 3 * y + 4
        _variables, map_var_to_index = sym.ExtractVariablesFromExpression(e)
        coeffs, constant_term = sym.DecomposeAffineExpression(
            e, map_var_to_index
        )
        self.assertEqual(constant_term, 4)
        self.assertEqual(coeffs.shape, (2,))
        self.assertEqual(coeffs[map_var_to_index[x.get_id()]], 2)
        self.assertEqual(coeffs[map_var_to_index[y.get_id()]], 3)

    def test_invalid_variable_id(self):
        # For reference, first check a valid call with just a single variable.
        e = sym.Expression(x)
        _, var_to_index = sym.ExtractVariablesFromExpression(e)
        self.assertEqual(len(var_to_index), 1)
        (variable_id,) = var_to_index.keys()
        sym.DecomposeAffineExpression(e, {variable_id: 0})

        # Now corrupt the variable ID to check that it's detected during type-
        # casting. The ID's `type` is stored in bits 64..71 of the 128-bit
        # value, and must be a valid enum in the range [0..7]; adding 8 makes it
        # invalid.
        variable_id += 8 << 64
        with self.assertRaisesRegex(TypeError, "incompatible function arg"):
            sym.DecomposeAffineExpression(e, {variable_id: 0})


class TestDecomposeAffineExpressions(unittest.TestCase):
    def test(self):
        x = sym.Variable("x")
        y = sym.Variable("y")
        e = [2 * x + 3 * y + 4, 4 * x + 2 * y, 3 * x + 5]
        M, v = sym.DecomposeAffineExpressions(e, [x, y])
        np.testing.assert_allclose(
            M, np.array([[2, 3], [4.0, 2.0], [3.0, 0.0]])
        )
        np.testing.assert_allclose(v, np.array([4.0, 0.0, 5.0]))

        A, b, variables = sym.DecomposeAffineExpressions(e)
        self.assertEqual(variables.shape, (2,))
        np.testing.assert_allclose(b, np.array([4.0, 0.0, 5.0]))
        if variables[0].get_id() == x.get_id():
            np.testing.assert_allclose(
                A, np.array([[2.0, 3.0], [4.0, 2.0], [3.0, 0.0]])
            )
            self.assertEqual(variables[1].get_id(), y.get_id())
        else:
            np.testing.assert_allclose(
                A, np.array([[3.0, 2.0], [2.0, 4.0], [0.0, 3.0]])
            )
            self.assertEqual(variables[0].get_id(), y.get_id())
            self.assertEqual(variables[1].get_id(), x.get_id())


class TestDecomposeLinearExpressions(unittest.TestCase):
    def test(self):
        x = sym.Variable("x")
        y = sym.Variable("y")
        e = [2 * x + 3 * y, 4 * x + 2 * y, 3 * x]
        M = sym.DecomposeLinearExpressions(e, [x, y])
        np.testing.assert_array_equal(
            M, np.array([[2, 3], [4.0, 2.0], [3.0, 0.0]])
        )


class TestDecomposeQuadraticPolynomial(unittest.TestCase):
    def test(self):
        x = sym.Variable("x")
        y = sym.Variable("y")
        e = x * x + 2 * y * y + 4 * x * y + 3 * x + 2 * y + 4
        poly = sym.Polynomial(e, [x, y])
        _variables, map_var_to_index = sym.ExtractVariablesFromExpression(e)
        Q, b, c = sym.DecomposeQuadraticPolynomial(poly, map_var_to_index)
        self.assertEqual(c, 4)
        x_idx = map_var_to_index[x.get_id()]
        y_idx = map_var_to_index[y.get_id()]
        self.assertEqual(Q[x_idx, x_idx], 2)
        self.assertEqual(Q[x_idx, y_idx], 4)
        self.assertEqual(Q[y_idx, x_idx], 4)
        self.assertEqual(Q[y_idx, y_idx], 4)
        self.assertEqual(Q.shape, (2, 2))
        self.assertEqual(b[x_idx], 3)
        self.assertEqual(b[y_idx], 2)
        self.assertEqual(b.shape, (2,))


class TestDecomposeLumpedParameters(unittest.TestCase):
    def test(self):
        x = sym.Variable("x")
        a = sym.Variable("a")
        b = sym.Variable("b")

        f = [a + x, a * a * x * x]
        [W, alpha, w0] = sym.DecomposeLumpedParameters(f, [a, b])
        numpy_compare.assert_equal(
            W,
            [
                [sym.Expression(1), sym.Expression(0)],
                [sym.Expression(0), x * x],
            ],
        )
        numpy_compare.assert_equal(alpha, [sym.Expression(a), a * a])
        numpy_compare.assert_equal(w0, [sym.Expression(x), sym.Expression(0)])


class TestDecomposeL2NormExpression(unittest.TestCase):
    def test(self):
        x = sym.MakeVectorVariable(2, "x")
        [is_l2norm, A, b, vars] = sym.DecomposeL2NormExpression(
            e=np.linalg.norm(x), psd_tol=1e-8, coefficient_tol=1e-8
        )
        self.assertTrue(is_l2norm)
        numpy_compare.assert_equal(A, np.eye(2))
        numpy_compare.assert_equal(b, [0, 0])
        numpy_compare.assert_equal(vars, x)


class TestUnapplyExpression(unittest.TestCase):
    def setUp(self):
        # For these kinds of expressions, the unapplied args should only ever
        # be of type Expression or float.
        self._composite_expressions = [
            # Abs
            sym.abs(e_x),
            # Acos
            sym.acos(e_x),
            # Add
            1.0 + (2.0 * x) + (3.0 * y * z),
            # Asin
            sym.asin(e_x),
            # Atan
            sym.atan(e_x),
            # Atan2
            sym.atan2(e_x, e_y),
            # Ceil
            sym.ceil(e_x),
            # Constant
            sym.Expression(1.0),
            # Cos
            sym.cos(e_x),
            # Cosh
            sym.cosh(e_x),
            # Div
            e_x / e_y,
            # Exp
            sym.exp(e_x),
            # Floor
            sym.floor(e_x),
            # Log
            sym.log(e_x),
            # Max
            sym.max(e_x, e_y),
            # Min
            sym.min(e_x, e_y),
            # Mul
            2.0 * x * sym.pow(y, z),
            # NaN
            sym.Expression(np.nan),
            # Pow
            sym.pow(e_x, e_y),
            # Sin
            sym.sin(e_x),
            # Sinh
            sym.sinh(e_x),
            # Sqrt
            sym.sqrt(e_x),
            # Tan
            sym.tan(e_x),
            # Tanh
            sym.tanh(e_x),
        ]
        # For these kinds of expressions, at least one of the unapplied args
        # will not be an Expression nor float.
        self._other_expressions = [
            # IfThenElse
            sym.if_then_else(e_x < e_y, e_x, e_y),
            # UninterpretedFunction
            sym.uninterpreted_function("name", [e_x, e_y]),
            # Var
            e_x,
        ]

    def test_round_trip(self):
        """Focused unit test to check each kind of Expression at least once."""
        for e in self._composite_expressions + self._other_expressions:
            with self.subTest(e=e):
                self._check_one_round_trip(e)

    def _check_one_round_trip(self, e):
        ctor, args = e.Unapply()
        result = ctor(*args)
        self.assertTrue(e.EqualTo(result), msg=repr(result))

    def test_is_composite(self):
        """Confirms that some kinds of expressions have only expressions or
        floats as children.
        """
        for e in self._composite_expressions:
            with self.subTest(e=e):
                self._check_one_composite(e)

    def _check_one_composite(self, e):
        _ctor, args = e.Unapply()
        self.assertGreater(len(args), 0)
        for arg in args:
            self.assertIsInstance(arg, (sym.Expression, float))

    def test_replace(self):
        """Acceptance test that shows how to perform substitutions."""
        e1 = x * sym.sin(y) + 2.0 * sym.exp(sym.sin(y))
        sy = sym.Variable("sy")
        e2 = self._replace(e1, sym.sin(y), sy).Expand()
        self.assertEqual(str(e2), "((x * sy) + 2 * exp(sy))")

    def _replace(self, expr, old_subexpr, new_subexpr):
        if not isinstance(expr, sym.Expression):
            return expr
        if expr.EqualTo(old_subexpr):
            return new_subexpr
        ctor, old_args = expr.Unapply()
        new_args = [
            self._replace(arg, old_subexpr, new_subexpr) for arg in old_args
        ]
        return ctor(*new_args)


class TestUnapplyFormula(unittest.TestCase):
    def setUp(self):
        self._relational_formulas = [
            x == y,
            x != y,
            x > y,
            x >= y,
            x < y,
            x <= y,
        ]
        self._compound_formulas = [
            sym.logical_and((x > y), (x > z)),
            sym.logical_or((x > y), (x > z)),
            sym.logical_not(x < y),
        ]
        self._misc_formulas = [
            sym.Formula.False_(),
            sym.Formula.True_(),
            sym.Formula(boolean),
            sym.forall(vars=sym.Variables([x]), f=(x > 0)),
            sym.isnan(e_x),
            sym.positive_semidefinite([e_x]),
        ]
        self._all_formulas = (
            self._relational_formulas
            + self._compound_formulas
            + self._misc_formulas
        )

    def test_round_trip(self):
        """Focused unit test to check each kind of Formula at least once."""
        for f in self._all_formulas:
            with self.subTest(f=f):
                self._check_one_round_trip(f)

    def _check_one_round_trip(self, f):
        ctor, args = f.Unapply()
        result = ctor(*args)
        self.assertTrue(f.EqualTo(result), msg=repr(result))

    def test_all_relational(self):
        """Relational formulas should have Expression args."""
        for f in self._relational_formulas:
            with self.subTest(f=f):
                self._check_one_relational(f)

    def _check_one_relational(self, f):
        _ctor, args = f.Unapply()
        self.assertEqual(len(args), 2)
        self.assertIsInstance(args[0], sym.Expression)
        self.assertIsInstance(args[1], sym.Expression)

    def test_all_compound(self):
        """Relational formulas should have Formula args."""
        for f in self._compound_formulas:
            with self.subTest(f=f):
                self._check_one_compound(f)

    def _check_one_compound(self, f):
        _ctor, args = f.Unapply()
        self.assertGreaterEqual(len(args), 1)
        for arg in args:
            self.assertIsInstance(arg, sym.Formula)


class TestToLatex(unittest.TestCase):
    def test_basics(self):
        x = sym.Variable("x")
        y = sym.Variable("y")
        b = sym.Variable("b", sym.Variable.Type.BOOLEAN)

        # Expressions
        self.assertEqual(sym.ToLatex(x), "x")
        self.assertEqual(sym.ToLatex(1.0), "1")
        self.assertEqual(sym.ToLatex(1.0, 1), "1")
        self.assertEqual(sym.ToLatex(1.01), "1.010")
        self.assertEqual(sym.ToLatex(1.01, 1), "1.0")
        self.assertEqual(sym.ToLatex(x + y), "(x + y)")
        self.assertEqual(sym.ToLatex(x + 2.3), "(2.300 + x)")
        self.assertEqual(sym.ToLatex(x - y), "(x - y)")
        self.assertEqual(sym.ToLatex(x - 2 * y), "(x - 2y)")
        self.assertEqual(sym.ToLatex(2 * x + 3 * x + 4 * y), "(5x + 4y)")
        self.assertEqual(
            sym.ToLatex(2.1 * x + 3.2 * y * y, 1), "(2.1x + 3.2y^{2})"
        )
        self.assertEqual(sym.ToLatex(x * pow(y, 2)), "x y^{2}")
        self.assertEqual(sym.ToLatex(2 * x * y), "2 x y")
        self.assertEqual(sym.ToLatex(pow(x, 3)), "x^{3}")
        self.assertEqual(sym.ToLatex(pow(x, 3.1)), "x^{3.100}")
        self.assertEqual(sym.ToLatex(x / y), R"\frac{x}{y}")
        self.assertEqual(sym.ToLatex(sym.abs(x)), "|x|")
        self.assertEqual(sym.ToLatex(sym.log(x)), R"\log{x}")
        self.assertEqual(sym.ToLatex(sym.exp(x)), "e^{x}")
        self.assertEqual(sym.ToLatex(sym.sqrt(x)), R"\sqrt{x}")
        self.assertEqual(sym.ToLatex(sym.sin(x)), R"\sin{x}")
        self.assertEqual(sym.ToLatex(sym.cos(x)), R"\cos{x}")
        self.assertEqual(sym.ToLatex(sym.tan(x)), R"\tan{x}")
        self.assertEqual(sym.ToLatex(sym.asin(x)), R"\asin{x}")
        self.assertEqual(sym.ToLatex(sym.acos(x)), R"\acos{x}")
        self.assertEqual(sym.ToLatex(sym.atan(x)), R"\atan{x}")
        self.assertEqual(sym.ToLatex(sym.atan2(y, x)), R"\atan{\frac{y}{x}}")
        self.assertEqual(sym.ToLatex(sym.sinh(x)), R"\sinh{x}")
        self.assertEqual(sym.ToLatex(sym.cosh(x)), R"\cosh{x}")
        self.assertEqual(sym.ToLatex(sym.tanh(x)), R"\tanh{x}")
        self.assertEqual(sym.ToLatex(sym.min(x, y)), R"\min\{x, y\}")
        self.assertEqual(sym.ToLatex(sym.max(x, y)), R"\max\{x, y\}")
        self.assertEqual(sym.ToLatex(sym.ceil(x)), R"\lceil x \rceil")
        self.assertEqual(sym.ToLatex(sym.floor(x)), R"\lfloor x \rfloor")
        self.assertEqual(
            sym.ToLatex(sym.if_then_else(x > y, 2 * x, 3)),
            R"\begin{cases} 2 x & \text{if } x > y, \\"
            R" 3 & \text{otherwise}.\end{cases}",
        )

        # Formulas
        self.assertEqual(sym.ToLatex(sym.Formula.False_()), R"\text{false}")
        self.assertEqual(sym.ToLatex(sym.Formula.True_()), R"\text{true}")
        self.assertEqual(sym.ToLatex(sym.Formula(b)), R"b")
        self.assertEqual(sym.ToLatex(x == y), R"x = y")
        self.assertEqual(sym.ToLatex(2.5 * x == y, 2), R"2.50 x = y")
        self.assertEqual(sym.ToLatex(2 * x != y), R"2 x \neq y")
        self.assertEqual(sym.ToLatex(2 * x > y), R"2 x > y")
        self.assertEqual(sym.ToLatex(2 * x >= y), R"2 x \ge y")
        self.assertEqual(sym.ToLatex(2 * x < y), R"2 x < y")
        self.assertEqual(sym.ToLatex(2 * x <= y), R"2 x \le y")
        self.assertEqual(
            sym.ToLatex(sym.logical_and(x == y, x * y > x)),
            R"x = y \land x y > x",
        )
        self.assertEqual(
            sym.ToLatex(sym.logical_not(sym.logical_and(x == y, x * y > x))),
            R"x \neq y \lor x y \le x",
        )
        self.assertEqual(
            sym.ToLatex(sym.logical_or(x == y, x * y < x)),
            R"x = y \lor x y < x",
        )
        self.assertEqual(
            sym.ToLatex(sym.logical_not(sym.logical_or(x == y, x * y < x))),
            R"x \neq y \land x y \ge x",
        )
        self.assertEqual(sym.ToLatex(sym.logical_not(x == y)), R"x \neq y")
        self.assertEqual(
            sym.ToLatex(sym.forall(sym.Variables([x, y]), x > y)),
            R"\forall x, y: (x > y)",
        )
        self.assertEqual(sym.ToLatex(sym.isnan(x)), R"\text{isnan}(x)")
        self.assertEqual(
            sym.ToLatex(sym.logical_not(sym.isnan(x))), R"\neg \text{isnan}(x)"
        )

        # Matrix<double>
        M = np.array([[1.2, 3], [4.56, 7]])
        self.assertEqual(
            sym.ToLatex(M, 1),
            R"\begin{bmatrix} 1.2 & 3 \\ 4.6 & 7 \end{bmatrix}",
        )

        # Matrix<Expression>
        Me = np.array([[x, 2.3 * y], [2.3 * y, x + y]])
        self.assertEqual(
            sym.ToLatex(Me, 1),
            R"\begin{bmatrix} x & 2.3 y \\ 2.3 y & (x + y) \end{bmatrix}",
        )

        # Formula with a PSD Matrix.
        self.assertEqual(
            sym.ToLatex(sym.positive_semidefinite(Me), 1),
            R"\begin{bmatrix} x & 2.3 y \\ 2.3 y & (x + y) \end{bmatrix}"
            R" \succeq 0",
        )


class TestSinCosSubstitution(unittest.TestCase):
    def test_basics(self):
        x = sym.Variable("x")
        y = sym.Variable("y")
        sx = sym.Variable("sx")
        sy = sym.Variable("sy")
        cx = sym.Variable("cx")
        cy = sym.Variable("cy")
        subs = {x: sym.SinCos(s=sx, c=cx), y: sym.SinCos(s=sy, c=cy)}

        self.assertTrue(
            sym.Substitute(e=np.sin(x + y), subs=subs).EqualTo(
                sx * cy + cx * sy
            )
        )
        m = np.array([np.sin(x), np.cos(y), 1, np.sin(2 * x)])
        me = np.array(
            [
                sym.Expression(sx),
                sym.Expression(cy),
                sym.Expression(1),
                2 * sx * cx,
            ]
        )
        msubs = sym.Substitute(m=m, subs=subs)
        self.assertEqual(msubs.shape, (4, 1))
        for i in range(4):
            self.assertTrue(msubs[i, 0].EqualTo(me[i]))

    def test_halfangle(self):
        x = sym.Variable("x")
        y = sym.Variable("y")
        sx = sym.Variable("sx")
        sy = sym.Variable("sy")
        cx = sym.Variable("cx")
        cy = sym.Variable("cy")
        subs = {
            x: sym.SinCos(
                s=sx, c=cx, type=sym.SinCosSubstitutionType.kHalfAnglePreferSin
            ),
            y: sym.SinCos(
                s=sy, c=cy, type=sym.SinCosSubstitutionType.kHalfAnglePreferCos
            ),
        }

        self.assertTrue(
            sym.Substitute(e=np.sin(x), subs=subs).EqualTo(2 * sx * cx)
        )
        self.assertTrue(
            sym.Substitute(e=np.cos(x), subs=subs).EqualTo(1 - 2 * sx * sx)
        )
        self.assertTrue(
            sym.Substitute(e=np.cos(y), subs=subs).EqualTo(2 * cy * cy - 1)
        )
        m = np.array([np.sin(0.5 * x), np.cos(0.5 * y), 1, np.cos(x)])
        me = np.array([sx, cy, 1, 1 - 2 * sx**2])
        msubs = sym.Substitute(m=m, subs=subs)
        self.assertEqual(msubs.shape, (4, 1))
        for i in range(4):
            self.assertTrue(msubs[i, 0].EqualTo(me[i]))


class TestStereographicSubstitution(unittest.TestCase):
    def test(self):
        sx = sym.Variable("sx")
        sy = sym.Variable("sy")
        cx = sym.Variable("cx")
        cy = sym.Variable("cy")
        tx = sym.Variable("tx")
        ty = sym.Variable("ty")

        p = sym.Polynomial(2 * sx + sy * cx)
        r = sym.SubstituteStereographicProjection(
            e=p,
            sin_cos=[sym.SinCos(s=sx, c=cx), sym.SinCos(s=sy, c=cy)],
            t=[tx, ty],
        )
        self.assertTrue(
            r.numerator()
            .Expand()
            .EqualTo(
                sym.Polynomial(
                    4 * tx * (1 + ty * ty) + 2 * ty * (1 - tx * tx)
                ).Expand()
            )
        )
        self.assertTrue(
            r.denominator()
            .Expand()
            .EqualTo(sym.Polynomial((1 + ty * ty) * (1 + tx * tx)).Expand())
        )

        self.assertTrue(
            r.numerator()
            .Expand()
            .EqualTo(
                sym.Polynomial(
                    4 * tx * (1 + ty * ty) + 2 * ty * (1 - tx * tx)
                ).Expand()
            )
        )
        self.assertTrue(
            r.denominator()
            .Expand()
            .EqualTo(sym.Polynomial((1 + ty * ty) * (1 + tx * tx)).Expand())
        )


class TestReplaceBilinearTerms(unittest.TestCase):
    def test(self):
        x = np.array([sym.Variable("x0"), sym.Variable("x1")])
        y = np.array(
            [sym.Variable("y0"), sym.Variable("y1"), sym.Variable("y2")]
        )
        W = np.empty((2, 3), dtype=object)
        for i in range(2):
            for j in range(3):
                W[i, j] = sym.Variable(f"W({i}, {j})")
        e = x[0] * y[1] * 3 + x[1] * y[2] * 4
        e_replace = sym.ReplaceBilinearTerms(e=e, x=x, y=y, W=W)
        self.assertTrue(e_replace.EqualTo(W[0, 1] * 3 + W[1, 2] * 4))


class TestIssue17898(unittest.TestCase):
    def test_numpy_dtype_object_operations_no_warnings(self):
        """
        Tests that operations like `np.matmul`, `np.sqrt`, etc. do not issue
        warnings when using Drake-specified dtype=object types.

        See #17898 for more context.
        """
        with warnings.catch_warnings(record=True) as w:
            v = sym.MakeVectorVariable(2, "v")
            np.eye(2) @ v
            np.sqrt(v)
            # Ensure no user-visible warnings occur.
            self.assertEqual(len(w), 0)
