"""Checks FindCubicRealRoots' number of real roots against exact arithmetic.

Unlike most pydrake tests, this one tests the C++ implementation, not the
bindings: Python's `fractions` module provides exact rational arithmetic, an
oracle independent of the implementation, with which to compute the sign of
the cubic discriminant of the given (double) coefficients. That sign is
exactly what decides the number of real roots, and it is the quantity that
rounding most easily gets wrong near repeated roots.
"""

import pydrake.math as mut  # ruff: isort: skip

from fractions import Fraction
import math
import random
import sys
import unittest


def _exact_discriminant(a, b, c, d):
    a, b, c, d = (Fraction(x) for x in (a, b, c, d))
    return (
        18 * a * b * c * d
        - 4 * b**3 * d
        + b * b * c * c
        - 4 * a * c**3
        - 27 * a * a * d * d
    )


def _exact_repeated_root(a, b, c, d):
    """For a zero discriminant, returns the repeated root (exactly)."""
    a, b, c, d = (Fraction(x) for x in (a, b, c, d))
    denominator = 2 * (b * b - 3 * a * c)
    if denominator == 0:
        return -b / (3 * a)
    return (9 * a * d - b * c) / denominator


def _from_roots(r0, r1, r2, scale):
    """The (exact, for small integers and power-of-two scale) coefficients of
    (x - r0⋅scale)(x - r1⋅scale)(x - r2⋅scale)."""
    return (
        1.0,
        -(r0 + r1 + r2) * scale,
        (r0 * r1 + r1 * r2 + r2 * r0) * scale * scale,
        -r0 * r1 * r2 * scale * scale * scale,
    )


def _nudge(coeffs, rng):
    """Moves one coefficient by one to three ulps."""
    coeffs = list(coeffs)
    i = rng.randrange(4)
    direction = rng.choice([math.inf, -math.inf])
    for _ in range(rng.randint(1, 3)):
        coeffs[i] = math.nextafter(coeffs[i], direction)
    return coeffs


def _is_usable(coeffs):
    """Excludes cases outside the documented scope: a zero leading or constant
    coefficient (handled by separate, exact code paths), and subnormal
    coefficients beside normal ones (the documented extreme range)."""
    a, _, _, d = coeffs
    if a == 0 or d == 0:
        return False
    return all(x == 0 or abs(x) >= sys.float_info.min for x in coeffs)


def _cases():
    """Deterministic cubics with repeated, nearly repeated, and clustered
    roots, at several scales."""
    rng = random.Random(25394)
    nonzero = [i for i in range(-40, 41) if i != 0]
    for scale in (2.0**-300, 1.0, 2.0**300):
        for _ in range(300):
            r, s = rng.choice(nonzero), rng.choice(nonzero)
            double = _from_roots(r, r, s, scale)
            triple = _from_roots(r, r, r, scale)
            yield double
            yield triple
            yield _nudge(double, rng)
            yield _nudge(triple, rng)
        for n in range(1, 30):
            # (x - 1)((x - 1)² - h²): three distinct, clustered roots.
            h = 2.0**-n
            h2 = h * h
            yield (1.0, -3 * scale, (3 - h2) * scale**2, (h2 - 1) * scale**3)
    for _ in range(300):
        # (x - t)((x - r)² + e): a real root and a nearby complex pair (e > 0),
        # or a close real pair (e < 0).
        t, r = rng.randint(-20, 20), rng.randint(-20, 20)
        e = rng.choice([1, -1]) * 2.0 ** -rng.randint(5, 45)
        yield (1.0, -(t + 2 * r), r * r + e + 2 * r * t, -t * (r * r + e))


class TestFindCubicRealRootsExact(unittest.TestCase):
    def test_number_of_real_roots(self):
        num_checked = 0
        for coeffs in _cases():
            coeffs = [float(x) for x in coeffs]
            if not _is_usable(coeffs):
                continue
            num_checked += 1
            discriminant = _exact_discriminant(*coeffs)
            roots = mut.FindCubicRealRoots(*coeffs)
            num_finite = sum(math.isfinite(x) for x in roots)
            expected = 1 if discriminant < 0 else 3
            self.assertEqual(
                num_finite,
                expected,
                msg=f"coefficients {[x.hex() for x in coeffs]}, roots {roots}",
            )
            if discriminant == 0:
                # The repeated root is reported (at least) twice, accurately.
                repeated = float(_exact_repeated_root(*coeffs))
                matches = sum(
                    abs(x - repeated) <= 4 * math.ulp(repeated) for x in roots
                )
                self.assertGreaterEqual(
                    matches, 2, msg=f"coefficients {coeffs}, roots {roots}"
                )
        # Guard against the generator silently producing nothing.
        self.assertGreater(num_checked, 3000)
