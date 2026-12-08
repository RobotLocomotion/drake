"""Private support for NumPy arrays of symbolic scalars. See SymbolicArray
below for the problem and the mechanism.

Why not a custom NumPy dtype? A NumPy 2 custom dtype might avoid the subclass,
but it would replace ``dtype=object`` for these arrays, and reopens the design
question of custom dtypes for all of pydrake. Moving all of pydrake to custom
dtypes may well be superior, but is a big project and likely cannot proceed
until pybind11 is removed. See also abandoned issue #8116.
"""

import numpy as np

# When False, the bindings return plain numpy arrays (the historical behavior).
# Set by pydrake.symbolic.set_symbolic_array_subclass_enabled and read by the
# C++ type casters.
_enabled = True

_COMPARISONS = frozenset(
    [
        np.equal,
        np.not_equal,
        np.less,
        np.less_equal,
        np.greater,
        np.greater_equal,
    ]
)


def _as_plain(x):
    return x.view(np.ndarray) if isinstance(x, SymbolicArray) else x


def _as_symbolic(x):
    """Re-wraps an object array result (but not a scalar, nor an array of some
    other dtype, e.g., bool, nor an array of some other ndarray subclass, e.g.,
    a masked array, whose extra state a view would discard)."""
    if (
        type(x) in (np.ndarray, SymbolicArray)
        and x.ndim > 0
        and x.dtype == object
    ):
        return x.view(SymbolicArray)
    return x


def _map_plain(x):
    """Recursively applies _as_plain to x, traversing through lists, tuples, and
    dicts. This matches how NumPy functions like ``concatenate`` work."""
    if type(x) in (list, tuple):
        return type(x)(_map_plain(item) for item in x)
    if type(x) is dict:
        return {k: _map_plain(v) for k, v in x.items()}
    return _as_plain(x)


def _is_symbolic_scalar(x):
    # Imported on demand, since this module is loaded while pydrake.symbolic
    # is being initialized.
    from pydrake.symbolic import (
        Expression,
        Polynomial,
        RationalFunction,
        Variable,
    )

    return isinstance(x, (Expression, Polynomial, RationalFunction, Variable))


class SymbolicArray(np.ndarray):
    """A ``numpy.ndarray`` of symbolic scalars whose elementwise comparison
    operators (e.g., ``x == y``) return arrays of ``Formula``.

    NumPy comparisons of object arrays always try to produce ``bool``, which
    fails for ``Variable``, ``Expression``, etc. Here ``__array_ufunc__``
    instead computes comparisons with ``dtype=object``, so that each element is
    the Formula that Python's comparison of the scalars gives.

    Drake's bindings return this type, instead of a plain ``numpy.ndarray``,
    for matrices of ``Variable``, ``Expression``, ``Polynomial`` and
    ``RationalFunction``. Arithmetic, slicing, and NumPy functions of such an
    array (e.g., ``numpy.dot``, ``numpy.concatenate``) also return a
    SymbolicArray whenever the result is an object array with at least one
    dimension, except that results of other ndarray subclasses (e.g., masked
    arrays) keep their own type. Other results are what NumPy gives, e.g., a
    scalar from ``v.sum()``. In particular, when
    every element of a comparison comes out as a ``bool`` (e.g., a mask made by
    comparing two arrays of ``Formula``, or a comparison of arrays of plain
    numbers), the result is a plain ``bool`` array, so that it still works as
    an index mask.

    A new array built from scratch, e.g., ``numpy.array([x0, x1])``, is a plain
    ``numpy.ndarray``, because NumPy never calls into the subclass. Wrap it
    with ``pydrake.symbolic.as_symbolic_array``, or use ``pydrake.math.eq`` and
    its siblings to compare it.
    """

    def __array_ufunc__(self, ufunc, method, *inputs, **kwargs):
        # N.B. We can't delegate to `super().__array_ufunc__()`, because it
        # returns NotImplemented when any operand overrides this method. We
        # run the ufunc on plain views instead, and re-wrap the results.
        plain_inputs = tuple(_as_plain(x) for x in inputs)
        for name in ("dtype", "signature", "sig"):
            # NumPy rejects a None for one of these alongside a dtype for
            # another, so None must be dropped, not just ignored.
            if name in kwargs and kwargs[name] is None:
                del kwargs[name]
        out = kwargs.get("out")
        if out is not None:
            kwargs["out"] = tuple(_as_plain(x) for x in out)
        if kwargs.get("where") is not None:
            # NumPy also looks for overrides in `where`.
            kwargs["where"] = _as_plain(kwargs["where"])
        compare_as_objects = (
            ufunc in _COMPARISONS
            and method == "__call__"
            and "dtype" not in kwargs
            and "signature" not in kwargs
            and "sig" not in kwargs
            and all(
                x is None or (isinstance(x, np.ndarray) and x.dtype == object)
                for x in (out or ())
            )
            and any(
                (isinstance(x, np.ndarray) and x.dtype == object)
                or _is_symbolic_scalar(x)
                for x in plain_inputs
            )
        )
        if compare_as_objects:
            # Compute with `dtype=object`, which calls the Python comparison on
            # each pair of elements, instead of coercing the result to bool.
            # (Arrays of other dtypes, which can result from NumPy functions
            # that preserve subclasses, compare as usual.)
            kwargs["dtype"] = object
        result = getattr(ufunc, method)(*plain_inputs, **kwargs)
        if out is not None:
            results = result if isinstance(result, tuple) else (result,)
            outputs = tuple(
                given if given is not None else _as_symbolic(item)
                for given, item in zip(out, results)
            )
            return outputs[0] if len(outputs) == 1 else outputs
        if compare_as_objects and all(
            isinstance(item, (bool, np.bool_))
            for item in np.asarray(result, dtype=object).flat
        ):
            # Nothing symbolic came out (e.g., comparing the results of an
            # earlier comparison, or arrays of plain numbers stored as
            # objects). Return the bool array that callers expect for masks.
            # An empty result also lands here, because it has no elements to
            # be Formulas; NumPy gives an empty bool array for that case.
            # A comparison of 0-D arrays gives a scalar, which is already bool.
            if isinstance(result, np.ndarray):
                return result.astype(bool)
            return result
        if isinstance(result, tuple):
            return tuple(_as_symbolic(x) for x in result)
        return _as_symbolic(result)

    def __array_function__(self, func, types, args, kwargs):
        # Run NumPy functions (e.g., ``numpy.dot``, ``numpy.concatenate``) on
        # plain views and re-wrap the object array results, so that the result
        # still compares to Formula arrays.
        for t in types:
            if not issubclass(t, np.ndarray) and hasattr(
                t, "__array_function__"
            ):
                return NotImplemented
        result = func(*_map_plain(args), **_map_plain(kwargs))
        if kwargs.get("out") is not None:
            # NumPy's contract is to return the caller's `out` object itself.
            return kwargs["out"]
        if isinstance(result, tuple):
            return tuple(_as_symbolic(x) for x in result)
        return _as_symbolic(result)

    def __repr__(self):
        # Show the same text as a plain array, which is what users expect.
        return repr(self.view(np.ndarray))
