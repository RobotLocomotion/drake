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

/** Computes the real roots of the cubic polynomial a⋅x³ + b⋅x² + c⋅x + d that
lie between `t_min` and `t_max`, inclusive.

The roots of the derivative split the interval into sub-intervals on which
the polynomial is monotonic, and each sub-interval that brackets a sign change
is solved with Newton's method safeguarded by bisection. The roots are
returned in ascending order, with NaN padding for missing roots. The
identically-zero polynomial returns all NaN.

The coefficients and bounds may have any finite magnitudes. Each bracketed root
is converged to a relative tolerance of about 1e-14: either in the root itself,
or in f's residual relative to the size of f's terms there (so a poorly
conditioned root, e.g., one of a near-double pair, is less accurate). A root
too small in magnitude to represent as a double is reported as zero.

This function is deliberately conservative. A sub-interval boundary (an
interval endpoint or an interior root of the derivative) where |f| is within a
small tolerance of zero, relative to the size of f's terms near that boundary,
is reported as a root. "Near" is at the scale of the boundary's magnitude or
its distance to the nearest other boundary, whichever is larger; for an
interval such as [0, 1], that size is that of the largest coefficient. This
finds tangential (double) roots, which have no sign change to bracket. As a
consequence, it may occasionally report a near-root that is not a true root, or
report both a boundary near-root and the adjacent true root. If this yields more
than three candidates, the three smallest are returned.

Because "near" grows with the distance between boundaries, the tolerance at an
endpoint grows with the width of the interval (when no derivative root lies
in between). For example, t³ - 8 has its only real root at 2, but on
[0, 3⋅10⁴] the endpoint t = 0 is also reported, because |f(0)| = 8 is
negligible next to the size of f's terms over that interval (~10¹³). (The
tolerance is invariant to rescaling t, so normalizing the interval does not
change this.) To keep such false positives rare, don't make the interval much
wider than the range in which roots are of interest.

This function doesn't report roots with multiplicity: a double root is
reported once (or, as described above, as both a boundary near-root and the
adjacent true root).

@throws std::exception if any coefficient or bound is not finite, or if
        `t_min >= t_max`. */
std::array<double, 3> FindCubicRealRootsInInterval(double a, double b, double c,
                                                   double d, double t_min,
                                                   double t_max);

}  // namespace math
}  // namespace drake
