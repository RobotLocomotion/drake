#include "drake/math/real_roots.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include "drake/common/drake_assert.h"
#include "drake/common/drake_throw.h"

namespace drake {
namespace math {

namespace {

constexpr double NaN = std::numeric_limits<double>::quiet_NaN();

/* Returns the finite values among x0 and x1 in ascending order, with NaN
 padding at the tail. Non-finite values are roots whose magnitude exceeds the
 largest finite double. */
std::array<double, 2> SortFiniteRoots(double x0, double x1) {
  using std::isfinite;
  if (!isfinite(x0)) std::swap(x0, x1);
  if (!isfinite(x0)) return {NaN, NaN};
  if (!isfinite(x1)) return {x0, NaN};
  if (x1 < x0) std::swap(x0, x1);
  return {x0, x1};
}

/* Solves for the real roots of a⋅x² + b⋅x + c with coefficients that are
 already scaled so that the discriminant b² - 4ac cannot overflow, and so that
 where one of its terms underflows, that term is negligible relative to the
 other. FindQuadraticRealRootsImpl() establishes this. (When `a` or `c` is
 zero, the discriminant isn't formed, and no scaling is required.) A root
 itself may still overflow (e.g., -c/b with tiny b); such roots are not
 reported.
 @pre The coefficients are finite, not all zero, and scaled as described. */
std::array<double, 2> FindScaledQuadraticRealRoots(double a, double b,
                                                   double c) {
  using std::copysign;
  using std::sqrt;

  // Handle degenerate cases.
  if (a == 0) {
    // Non-zero constant polynomial has no roots.
    if (b == 0) {
      return {NaN, NaN};
    }
    // Linear case. Adding +0.0 maps a -0.0 quotient (e.g., c = 0, b > 0) to
    // +0.0, so that zero roots are consistently +0.0.
    return SortFiniteRoots(-c / b + 0.0, NaN);
  }
  if (b == 0) {
    // Double root at x = 0.
    if (c == 0) {
      return {0.0, 0.0};
    }
    // No real roots.
    if (std::signbit(a) == std::signbit(c)) {
      return {NaN, NaN};
    }
    // The scaling in FindQuadraticRealRootsImpl() keeps -c/a normal: unscaled
    // coefficients put it in [2⁻⁹⁵⁰, 2⁹⁵⁰], and rescaling makes a and c
    // comparable.
    const double x0_sq = -c / a;
    DRAKE_ASSERT(std::isnormal(x0_sq));
    const double x0 = sqrt(x0_sq);
    return {-x0, x0};
  }
  if (c == 0) {
    return SortFiniteRoots(-b / a, 0.0);
  }

  // General case.
  // b² and 4ac can nearly cancel, so compute their difference with Kahan's
  // FMA-based algorithm: w = 4ac rounded, fma(-4a, c, w) recovers the rounding
  // error of w, and fma(b, b, -w) avoids rounding b². Barring underflow, the
  // result is accurate to a few ulps, so its sign is correct even near a
  // repeated root.
  const double four_a = 4.0 * a;
  const double w = four_a * c;
  const double discriminant = std::fma(b, b, -w) + std::fma(-four_a, c, w);

  // No real roots.
  if (discriminant < 0) {
    return {NaN, NaN};
  }
  // Avoid catastrophic cancellation. With |q| ≥ |b|/2, c/q cannot overflow:
  // a real root requires either b² ≥ 4ac or ac < 0, and in the latter case
  // |q| ≥ √|ac|, so |c/q| ≤ √|c/a|.
  const double q = -0.5 * (b + copysign(sqrt(discriminant), b));
  // The scaling also keeps q/a finite: |q/a| < ~2⁹⁵¹ for unscaled
  // coefficients, and rescaling keeps |a| ≳ 2⁻¹⁰⁰¹ with |q| ≲ 4.
  const double x0 = q / a;
  const double x1 = c / q;
  DRAKE_ASSERT(std::isfinite(x0));
  if (x0 < x1) return {x0, x1};
  return {x1, x0};
}

/* Solves for the real roots of a⋅x² + b⋅x + c with arbitrary finite
 coefficients (see FindQuadraticRealRoots()), by scaling them for
 FindScaledQuadraticRealRoots().

 When every non-zero coefficient's magnitude lies in [2⁻⁴⁵⁰, 2⁵⁰⁰], they need
 no scaling: b² and 4ac can neither overflow nor underflow, and the rounding
 errors of those products (which the discriminant's FMA compensation recovers)
 are normal doubles, so that compensation is exact. When `a` or `c` is zero,
 the roots are direct quotients, which need no scaling either. Otherwise,
 scaling all coefficients by a common power of two is not enough: the ratio
 between them can be too extreme to survive it (e.g., 1e-170⋅x² - 1e170, whose
 roots ±1e170 are representable but whose a/c = 1e-340 is not). So x is
 rescaled as x = 2ᵏ⋅y, with 2ᵏ ≈ √|c/a|, which makes the coefficients of y² and
 y⁰ comparable, and the resulting coefficients are normalized by a power of
 two. If b² exceeds 4ac by so much that even this would underflow them, the
 roots are -b/a and -c/b to full double precision. */
std::array<double, 2> FindQuadraticRealRootsImpl(double a, double b, double c) {
  using std::ilogb;
  using std::scalbn;

  // Identically-zero polynomial: technically infinite roots, but we'll treat
  // this as no roots.
  if (a == 0 && b == 0 && c == 0) {
    return {NaN, NaN};
  }

  // The common case: no scaling needed. (A zero coefficient is fine too.)
  // kSafeMin keeps the products' rounding errors (≈ 2⁻¹⁰⁶ relative to products
  // as small as 2⁻⁹⁰⁰) out of the subnormal range.
  constexpr double kSafeMin = 0x1p-450;
  constexpr double kSafeMax = 0x1p500;
  const auto in_safe_range = [](double v) {
    const double m = std::abs(v);
    return v == 0 || (m >= kSafeMin && m <= kSafeMax);
  };
  if (in_safe_range(a) && in_safe_range(b) && in_safe_range(c)) {
    return FindScaledQuadraticRealRoots(a, b, c);
  }

  /* With a or c zero, the roots are {-c/b} or {0, -b/a}. These are single,
   correctly rounded quotients that need no scaling;
   FindScaledQuadraticRealRoots handles these cases without forming the
   discriminant. */
  if (a == 0 || c == 0) {
    return FindScaledQuadraticRealRoots(a, b, c);
  }

  const int e_a = ilogb(a);
  const int e_c = ilogb(c);
  /* b² exceeds |4ac| by more than 2^kMaxGap. Then the discriminant is b² to
   full precision and the roots are -b/a and -c/b. This also bounds how small
   the balanced, normalized a and c can get (≈ 2^(-kMaxGap/2)), keeping them
   normal. */
  constexpr int kMaxGap = 2000;
  if (b != 0 && 2 * ilogb(b) - e_a - e_c > kMaxGap) {
    return SortFiniteRoots(-b / a, -c / b);
  }

  // Balance: the coefficients of y = x / 2ᵏ are a⋅2²ᵏ, b⋅2ᵏ, and c, which we
  // also normalize, in one exact scaling per coefficient.
  const int k = (e_c - e_a) / 2;
  int m = std::max(e_a + 2 * k, e_c);
  if (b != 0) m = std::max(m, ilogb(b) + k);
  const auto [y0, y1] = FindScaledQuadraticRealRoots(
      scalbn(a, 2 * k - m), scalbn(b, k - m), scalbn(c, -m));
  // Scaling by a positive factor preserves order; overflowed roots drop out.
  return SortFiniteRoots(scalbn(y0, k), scalbn(y1, k));
}

}  // namespace

std::array<double, 2> FindQuadraticRealRoots(double a, double b, double c) {
  DRAKE_THROW_UNLESS(std::isfinite(a));
  DRAKE_THROW_UNLESS(std::isfinite(b));
  DRAKE_THROW_UNLESS(std::isfinite(c));
  return FindQuadraticRealRootsImpl(a, b, c);
}

}  // namespace math
}  // namespace drake
