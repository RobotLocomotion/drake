# See `ExecuteExtraPythonCode` in `pydrake_pybind.h` for usage details and
# rationale.

# ruff: noqa: F821 (undefined-name). This file is only a fragment.

import functools
import operator
import sys
import typing


def logical_and(*formulas):
    assert len(formulas) >= 1, "Must supply at least one operand"
    return functools.reduce(__logical_and, formulas)


def logical_or(*formulas):
    assert len(formulas) >= 1, "Must supply at least one operand"
    return functools.reduce(__logical_or, formulas)


def _reduce_add(*args):
    return functools.reduce(operator.add, args)


def _reduce_mul(*args):
    return functools.reduce(operator.mul, args)


# Drake's SymPy support is loaded lazily (on demand), so that Drake does not
# directly depend on SymPy. The implementation lives in `_symbolic_sympy.py`.
_symbolic_sympy_defer = None


def to_sympy(
    x: float | int | bool | Variable | Expression | Formula,  # noqa: PYI041
    *,
    memo: dict | None = None,
) -> typing.Union[float, int, bool, "sympy.Expr"]:
    """Converts a pydrake object to the corresponding SymPy Expr.

    Certain expressions are not supported and will raise NotImplementedError.
    (Most acutely, note that `int` is not yet supported.)

    This function aims to support the latest contemporaneous version of SymPy
    as of Drake's release date.

    Args:
        x: The pydrake object to be converted.
        memo: (Optional) Mapping between Drake variables and SymPy variables.
            Converting a ``pydrake.symbolic.Variable`` to SymPy will look up
            the Drake variable's ``v.get_id()`` as a key in this dictionary.
            If a value is found, it will be used as the SymPy atom for that
            Drake variable.  Otherwise, a new SymPy variable will be created
            and used, and both mappings ``{drake_var.get_id(): sympy_var}``
            and ``{sympy_var: drake_var}`` will be inserted into ``memo``.

    See also :meth:`pydrake.symbolic.from_sympy`.
    """
    global _symbolic_sympy_defer
    if _symbolic_sympy_defer is None:
        from pydrake.symbolic import _symbolic_sympy as _symbolic_sympy_defer
    if memo is None:
        memo = dict()
    return _symbolic_sympy_defer._to_sympy(x, memo=memo)


def from_sympy(
    x: typing.Union[float, int, bool, "sympy.Expr"],  # noqa: PYI041
    *,
    memo: dict | None = None,
) -> float | int | bool | Variable | Expression | Formula:
    """Converts a SymPy Expr to the corresponding pydrake object.

    Certain expressions are not supported and will raise NotImplementedError.

    This function aims to support the latest contemporaneous version of SymPy
    as of Drake's release date.

    Args:
        x: The SymPy object to be converted.
        memo: (Optional) Mapping between SymPy variables and Drake variables.
            Converting a SymPy variable to a ``pydrake.symbolic.Variable`` will
            look up the SymPy variable as a key in this dictionary.
            If a value is found, then it will be used as the Drake variable.
            If no value is found, then (for now) raises an exception. In the
            future, we might support automatically creating variables, but
            that is not yet implemented.

    See also :meth:`pydrake.symbolic.to_sympy`.
    """
    global _symbolic_sympy_defer
    if _symbolic_sympy_defer is None:
        from pydrake.symbolic import _symbolic_sympy as _symbolic_sympy_defer
    if memo is None:
        memo = dict()
    return _symbolic_sympy_defer._from_sympy(x, memo=memo)


# We must be able to do `from pydrake.symbolic import _symbolic_sympy` so we
# need `pydrake.symbolic` to be a Python package, not merely a module. (See
# https://docs.python.org/3/tutorial/modules.html for details.) The way to
# designate something as a package is to define its `__path__` attribute.
__path__ = [sys.modules["pydrake"].__path__[0] + "/symbolic"]


# Pickles saved before ExpressionKind was renumbered hold the old values, and
# unpickling calls `ExpressionKind(old_value)`. These are the old values, which
# must keep loading indefinitely.
_LEGACY_EXPRESSION_KINDS = {
    0x7FF1: ExpressionKind.Var,
    0x7FF2: ExpressionKind.Add,
    0x7FF3: ExpressionKind.Mul,
    0x7FF4: ExpressionKind.Div,
    0x7FF5: ExpressionKind.Log,
    0x7FF6: ExpressionKind.Abs,
    0x7FF7: ExpressionKind.Exp,
    0x7FF8: ExpressionKind.Sqrt,
    0x7FF9: ExpressionKind.Pow,
    0x7FFA: ExpressionKind.Sin,
    0x7FFB: ExpressionKind.Cos,
    0x7FFC: ExpressionKind.Tan,
    0x7FFD: ExpressionKind.Asin,
    0x7FFE: ExpressionKind.Acos,
    0x7FFF: ExpressionKind.Atan,
    0xFFF1: ExpressionKind.Atan2,
    0xFFF2: ExpressionKind.Sinh,
    0xFFF3: ExpressionKind.Cosh,
    0xFFF4: ExpressionKind.Tanh,
    0xFFF5: ExpressionKind.Min,
    0xFFF6: ExpressionKind.Max,
    0xFFF7: ExpressionKind.Ceil,
    0xFFF8: ExpressionKind.Floor,
    0xFFF9: ExpressionKind.IfThenElse,
    0xFFFA: ExpressionKind.NaN,
    0xFFFB: ExpressionKind.UninterpretedFunction,
}


def _expression_kind_missing(cls, value):
    return _LEGACY_EXPRESSION_KINDS.get(value)


ExpressionKind._missing_ = classmethod(_expression_kind_missing)
