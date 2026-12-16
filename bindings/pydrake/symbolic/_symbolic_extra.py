# See `ExecuteExtraPythonCode` in `pydrake_pybind.h` for usage details and
# rationale.

# ruff: noqa: F821 (undefined-name). This file is only a fragment.

import functools
import numbers
import operator
import sys
import typing

import numpy as np


def logical_and(*formulas):
    assert len(formulas) >= 1, "Must supply at least one operand"
    return functools.reduce(__logical_and, formulas)


def logical_or(*formulas):
    assert len(formulas) >= 1, "Must supply at least one operand"
    return functools.reduce(__logical_or, formulas)


def as_symbolic_array(x):
    """Returns a view of the given NumPy array of symbolic scalars whose
    comparison operators (e.g., ``a == b``) return arrays of ``Formula``, like
    the arrays that Drake's functions return.

    The array must have ``dtype=object``, and every element must be a
    ``Variable``, ``Expression``, ``Polynomial``, ``RationalFunction`` or a real
    number (e.g., ``np.array([x, 1.5])``); otherwise a ``TypeError`` is raised.
    This works even if ``set_symbolic_array_subclass_enabled(False)`` was
    called.

    Use this on arrays that were not returned by Drake, e.g.,
    ``np.array([x0, x1])``, which is a plain ``numpy.ndarray`` whose
    comparison operators fail.
    """
    from pydrake.common._symbolic_array import (
        SymbolicArray,
        _is_symbolic_scalar,
    )

    if not isinstance(x, np.ndarray) or x.dtype != object:
        dtype_note = (
            f" with dtype={x.dtype}" if isinstance(x, np.ndarray) else ""
        )
        raise TypeError(
            "as_symbolic_array() requires a numpy.ndarray with dtype=object, "
            f"but got {type(x).__name__}{dtype_note}. To compare other arrays, "
            "use pydrake.math.eq() and its siblings."
        )
    for item in x.flat:
        if not (_is_symbolic_scalar(item) or isinstance(item, numbers.Real)):
            raise TypeError(
                "as_symbolic_array() requires every element to be a Variable, "
                "Expression, Polynomial, RationalFunction or real number, but "
                f"found {item!r} of type {type(item).__name__}. To compare "
                "other arrays, use pydrake.math.eq() and its siblings."
            )
    return x.view(SymbolicArray)


def set_symbolic_array_subclass_enabled(enabled: bool):
    """Selects the type of NumPy arrays of ``Variable``, ``Expression``,
    ``Polynomial`` and ``RationalFunction`` that Drake returns (nanobind
    bindings only; this has no effect with pybind11).

    When enabled (the default), the arrays are a subclass of ``numpy.ndarray``
    whose comparison operators (e.g., ``x == y``) return arrays of ``Formula``.
    When disabled, they are plain ``numpy.ndarray`` objects, as in Drake
    v1.60.0 and earlier.

    This is a temporary escape hatch. If enabling the subclass breaks your
    code, please file a Drake issue. This function will be removed no earlier
    than 2027-06-01, once the subclass has had time to prove itself.
    """
    from pydrake.common import _symbolic_array

    _symbolic_array._enabled = bool(enabled)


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
