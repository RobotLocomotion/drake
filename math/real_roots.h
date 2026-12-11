#pragma once

#include <array>

/* This file is the home for functions that find the real roots of low-degree
 polynomials in one variable: quadratic, cubic, and cubic restricted to an
 interval. */

namespace drake {
namespace math {

/** Computes the real roots of the quadratic polynomial a⋅x² + b⋅x + c.

The roots are returned in ascending order, with NaN padding for missing
roots, and finite roots always come before the padding:

 - two real roots (including a repeated root): `{x₀, x₁}` with x₀ ≤ x₁;
 - one real root (i.e., when `a` is zero and the polynomial is linear):
   `{x₀, NaN}`;
 - no real roots: `{NaN, NaN}`. This includes the identically-zero
   polynomial, whose roots cannot be enumerated.

The coefficients may have any finite magnitudes, and each reported root is
accurate to within a few ulps. A root whose magnitude exceeds the largest
finite double is not reported (e.g., the large root of a⋅x² + x - 1 for
subnormal `a`), and is treated like any other missing root. Because of that
rounding error, a root within a few ulps of the largest finite double may
likewise go unreported.

@throws std::exception if any coefficient is not finite. */
std::array<double, 2> FindQuadraticRealRoots(double a, double b, double c);

/** Computes the real roots of the cubic polynomial a⋅x³ + b⋅x² + c⋅x + d.

The roots are returned in ascending order, with NaN padding for missing
roots, and finite roots always come before the padding. When `a` is zero, the
roots are those of the quadratic b⋅x² + c⋅x + d (see FindQuadraticRealRoots()).
The identically-zero polynomial returns all NaN.

All real roots are reported, even when they differ greatly in magnitude (e.g.,
when the leading coefficient is tiny relative to the others). The only
exception is a root whose magnitude exceeds the largest finite double, which
is not reported.

Repeated and tightly clustered roots are inherently ill-conditioned: rounding
in the coefficients may cause a repeated root to be reported as a repeated
value, as nearby distinct values, or (when rounding makes it a complex pair)
not at all.

@throws std::exception if any coefficient is not finite. */
std::array<double, 3> FindCubicRealRoots(double a, double b, double c,
                                         double d);

}  // namespace math
}  // namespace drake
