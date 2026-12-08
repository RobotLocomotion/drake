"""Private support for NumPy arrays of symbolic scalars.

NumPy's comparison functions (``==``, ``<=``, etc.) always return arrays of
``bool`` for object arrays, which is not what we want for arrays of ``Variable``,
``Expression``, etc.: the elementwise result of ``x == y`` should be an array of
``Formula``. The array subclass here fixes that. Drake's bindings return it
(instead of a plain ``numpy.ndarray``) for matrices of ``Variable``,
``Expression``, ``Polynomial``, and ``RationalFunction``.

Temporary opt-out: ``set_enabled(False)`` (exposed publicly as
``pydrake.common.set_symbolic_array_subclass_enabled``) makes the bindings
return plain arrays again. Remove it, along with this note, once users have
had time to report problems.
"""

import numpy as np

# When False, the bindings return plain numpy arrays (the historical behavior).
# Read by the C++ type casters.
_enabled = True


def set_enabled(enabled):
    global _enabled
    _enabled = bool(enabled)


def is_enabled():
    return _enabled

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
    other dtype, e.g., bool)."""
    if isinstance(x, np.ndarray) and x.ndim > 0 and x.dtype == object:
        return x.view(SymbolicArray)
    return x


def _map_plain(x):
    """Replaces any SymbolicArray in x (looking inside lists, tuples, and dicts,
    as NumPy functions like ``concatenate`` accept) with a plain view."""
    if isinstance(x, SymbolicArray):
        return x.view(np.ndarray)
    if isinstance(x, (list, tuple)) and type(x) in (list, tuple):
        return type(x)(_map_plain(item) for item in x)
    if type(x) is dict:
        return {k: _map_plain(v) for k, v in x.items()}
    return x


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


def _is_bool_array(x):
    return all(isinstance(item, (bool, np.bool_)) for item in x.flat)


class SymbolicArray(np.ndarray):
    """A ``numpy.ndarray`` of symbolic scalars (``Variable``, ``Expression``,
    ``Polynomial``, or ``RationalFunction``)
    for which the elementwise comparison operators return arrays of
    ``Formula``, instead of arrays of ``bool``.

    The bindings return this type for matrices of ``Variable``,
    ``Expression``, ``Polynomial`` and ``RationalFunction``. Arithmetic,
    slicing, and NumPy functions of such arrays
    (e.g., ``numpy.dot``, ``numpy.concatenate``) keep the type. A new array
    built from scratch, e.g., ``numpy.array([x0, x1])``, is a plain
    ``numpy.ndarray``; use ``pydrake.math.eq`` and its siblings to compare
    those.
    """

    def __array_ufunc__(self, ufunc, method, *inputs, **kwargs):
        # N.B. We can't delegate to `super().__array_ufunc__()`, because it
        # returns NotImplemented when any operand overrides this method. We
        # run the ufunc on plain views instead, and re-wrap the results.
        plain_inputs = tuple(_as_plain(x) for x in inputs)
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
        if compare_as_objects and _is_bool_array(result):
            # Nothing symbolic came out (e.g., comparing the results of an
            # earlier comparison, or arrays of plain numbers stored as
            # objects). Return the bool array that callers expect for masks.
            return result.astype(bool)
        if isinstance(result, tuple):
            return tuple(_as_symbolic(x) for x in result)
        return _as_symbolic(result)

    def __array_function__(self, func, types, args, kwargs):
        # Run NumPy functions (e.g., ``numpy.dot``, ``numpy.concatenate``) on
        # plain views and re-wrap the object array results, so that the result
        # still compares to Formula arrays.
        for t in types:
            if not issubclass(t, np.ndarray) and hasattr(t, "__array_function__"):
                return NotImplemented
        result = func(*_map_plain(args), **_map_plain(kwargs))
        if isinstance(result, tuple):
            return tuple(_as_symbolic(x) for x in result)
        return _as_symbolic(result)

    def __repr__(self):
        # Show the same text as a plain array, which is what users expect.
        return repr(self.view(np.ndarray))
