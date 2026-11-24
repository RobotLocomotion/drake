#include "drake/math/real_roots.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <initializer_list>
#include <limits>
#include <numbers>
#include <utility>
#include <vector>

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

namespace {

/* The exponent manipulation in this file is on the hot path of its solvers,
 and the corresponding library functions (std::ilogb, std::scalbn) are
 out-of-line calls; for normal doubles, the same exact results come from the
 bits directly. */

/* Returns std::ilogb(x), reading the exponent bits directly when x is normal,
 and deferring to std::ilogb otherwise (zero, subnormal, or non-finite). */
int FastIlogb(double x) {
  const uint64_t bits = std::bit_cast<uint64_t>(x);
  const int biased = static_cast<int>((bits >> 52) & 0x7ff);
  if (biased != 0 && biased != 0x7ff) return biased - 1023;
  return std::ilogb(x);
}

/* Returns std::scalbn(x, n): when 2ⁿ is a normal double, as one multiplication
 by 2ⁿ constructed from its bits (the same single rounding), and otherwise by
 deferring to std::scalbn. */
double FastScalbn(double x, int n) {
  if (n >= -1022 && n <= 1023) {
    return x * std::bit_cast<double>(static_cast<uint64_t>(n + 1023) << 52);
  }
  return std::scalbn(x, n);
}

constexpr double sqrt3 = std::numbers::sqrt3;

/* Rescales the coefficients by an exact power of two so that the largest
 magnitude lies in [1, 2). This changes neither the roots nor (barring
 underflow of negligible coefficients) any coefficient's significand.
 @pre At least one coefficient is non-zero. */
template <std::size_t N>
void NormalizeByPowerOfTwo(std::array<double, N>* coeffs) {
  double m = 0;
  for (const double c : *coeffs) m = std::max(m, std::abs(c));
  DRAKE_ASSERT(m > 0);
  const int e = FastIlogb(m);
  if (e >= std::numeric_limits<double>::min_exponent - 1) {
    // Multiplying by a (representable) power of two is exact, barring
    // underflow.
    const double scale = FastScalbn(1.0, -e);
    for (double& c : *coeffs) c *= scale;
  } else {
    // The largest coefficient is subnormal, so 2⁻ᵉ is not representable.
    for (double& c : *coeffs) c = std::scalbn(c, -e);
  }
}

/* Polishes a root with one iteration of Halley's method (falling back to
 Newton's method), evaluating the full cubic ax³ + bx² + cx + d. A step that
 isn't tiny is taken only if it reduces the residual: among clustered roots,
 the derivatives are small and noisy, and an unguarded step from an accurate
 root can land far from any root. Non-finite roots, and roots at which the cubic
 cannot be evaluated finitely, are returned unchanged. */
double PolishRoot(double a, double b, double c, double d, double x) {
  using std::isfinite;
  if (!isfinite(x)) return x;
  const double f = ((a * x + b) * x + c) * x + d;
  const double df = (3 * a * x + 2 * b) * x + c;
  if (df == 0 || !isfinite(f) || !isfinite(df)) return x;
  const double d2f = 6 * a * x + 2 * b;
  const double denom = 2 * df * df - f * d2f;
  // Halley's method, falling back to Newton's method.
  const double x_next =
      denom != 0 && isfinite(denom) ? x - 2 * f * df / denom : x - f / df;
  if (!isfinite(x_next)) return x;
  // A step this small can't be a gross jump, and near a root the residual is
  // dominated by rounding, so it may not show the step's improvement.
  if (std::abs(x_next - x) <= 0x1p-30 * std::abs(x)) return x_next;
  const double f_next = ((a * x_next + b) * x_next + c) * x_next + d;
  return std::abs(f_next) < std::abs(f) ? x_next : x;
}

/* Refines a root of ax³ + bx² + cx + d with (at most a few) Newton
 iterations. A step is taken only if it reduces the residual: near a repeated
 root the derivative nearly vanishes, and a Newton step from an already
 accurate estimate can land far from the root. */
double RefineRoot(double a, double b, double c, double d, double x) {
  using std::abs;
  using std::isfinite;
  constexpr int kMaxIterations = 4;
  for (int i = 0; i < kMaxIterations; ++i) {
    const double f = ((a * x + b) * x + c) * x + d;
    const double df = (3 * a * x + 2 * b) * x + c;
    if (df == 0 || !isfinite(f) || !isfinite(df)) break;
    const double x_next = x - f / df;
    if (x_next == x || !isfinite(x_next)) break;
    const double f_next = ((a * x_next + b) * x_next + c) * x_next + d;
    if (!(abs(f_next) < abs(f))) break;
    x = x_next;
  }
  return x;
}

/* Like PolishRoot(), but safe for coefficients and roots of any finite
 magnitude. Outside of a safe range, it is iterated (up to a few times) until
 the root stops changing.
 It polishes y = x / 2ᵉ (with |y| ∈ [1, 2)) against the cubic in y, whose
 coefficients cᵢ⋅2ⁱᵉ are shifted by a common power of two so that the largest
 term at the root is ~1. Then no term that matters at the root can overflow
 or underflow, even when the caller's coefficients are subnormal. Iterating
 matters because the root may arrive with only a few correct bits: a
 deflated root inherits the error of a quotient coefficient that fell into
 the subnormal range. */
double PolishRootScaled(double a, double b, double c, double d, double x) {
  using std::abs;
  using std::scalbn;
  if (!std::isfinite(x) || x == 0) return x;

  /* The common case: with every non-zero coefficient within 2^±300 and the
   root within 2^±200, every term of the cubic and its derivatives at the
   root lies within 2^±900, so no rescaling is needed, and a root deflated
   from such coefficients is already accurate enough for a single step. */
  const auto in_range = [](double v, double bound) {
    return v == 0 || (abs(v) >= 1 / bound && abs(v) <= bound);
  };
  constexpr double kCoeffBound = 0x1p300;
  constexpr double kRootBound = 0x1p200;
  if (in_range(a, kCoeffBound) && in_range(b, kCoeffBound) &&
      in_range(c, kCoeffBound) && in_range(d, kCoeffBound) &&
      in_range(x, kRootBound)) {
    return PolishRoot(a, b, c, d, x);
  }

  const int e = std::ilogb(x);
  int m = std::numeric_limits<int>::min();
  const std::array<double, 4> coeffs{d, c, b, a};  // Indexed by power.
  for (int i = 0; i < 4; ++i) {
    if (coeffs[i] != 0) m = std::max(m, std::ilogb(coeffs[i]) + i * e);
  }
  const double ya = scalbn(a, 3 * e - m);
  const double yb = scalbn(b, 2 * e - m);
  const double yc = scalbn(c, e - m);
  const double yd = scalbn(d, -m);
  double y = scalbn(x, -e);
  constexpr int kMaxIterations = 3;
  for (int i = 0; i < kMaxIterations; ++i) {
    const double y_next = PolishRoot(ya, yb, yc, yd, y);
    if (y_next == y) break;
    y = y_next;
  }
  return scalbn(y, e);
}

/* Moves the finite roots to the front (preserving NaN padding at the tail)
 and sorts them in ascending order. Only the finite prefix is sorted (with a
 sorting network, which for three values is much cheaper than std::sort), so
 NaNs are never compared. */
void CompactAndSortRoots(std::array<double, 3>* roots_in_out) {
  std::array<double, 3>& roots = *roots_in_out;
  int num_finite = 0;
  for (int i = 0; i < 3; ++i) {
    if (std::isfinite(roots[i])) roots[num_finite++] = roots[i];
  }
  for (int i = num_finite; i < 3; ++i) roots[i] = NaN;
  const auto order = [&roots](int i, int j) {
    if (roots[j] < roots[i]) std::swap(roots[i], roots[j]);
  };
  if (num_finite >= 2) order(0, 1);
  if (num_finite == 3) {
    order(1, 2);
    order(0, 1);
  }
}

/* Returns the largest-magnitude finite value in `roots`, or NaN if none. */
double FindDominantRoot(const std::array<double, 3>& roots) {
  double x = NaN;
  for (const double r : roots) {
    if (std::isfinite(r) && !(std::abs(r) <= std::abs(x))) x = r;
  }
  return x;
}

/* The result of CalcClosedFormCubicRoots(). */
struct ClosedFormCubicRoots {
  /* The roots, unpolished and in no particular order, with NaN padding at the
   tail. */
  std::array<double, 3> roots{NaN, NaN, NaN};
  /* When the sign of the discriminant is within its rounding error, so that
   the closed form can't tell whether two of the roots are a close real pair
   or a complex pair, this is the remaining (simple) real root. Otherwise
   NaN. */
  double isolated_root{NaN};
  /* Whether `isolated_root` is at least as large in magnitude as the
   (possibly complex) pair. */
  bool isolated_root_is_largest{false};
};

/* Solves for the real roots of ax³ + bx² + cx + d = 0 (a ≠ 0) with the
 closed-form formulas. The intermediate quantities grow like the sixth power
 of the root magnitudes, so the caller must keep those magnitudes moderate.

 The number of real roots depends on the sign of the discriminant R² - Q³,
 which is the small difference of large quantities when two roots are close
 (or a repeated root). There, rounding (in R and Q, and in R² - Q³ itself)
 can change the number of real roots, so instead of trusting that sign, we
 report the isolated root, which is well conditioned. In exact arithmetic,
 R² = Q³ makes the roots -2⋅sgn(R)⋅√Q - p/3 (simple) and sgn(R)⋅√Q - p/3
 (double). The caller then decides whether the remaining pair is real (see
 SolveNearlyRepeatedRoots()).

 Adapted from:
   https://github.com/boostorg/math/blob/develop/include/boost/math/tools/cubic_roots.hpp.
 Follows Numerical Recipes, Chapter 5, section 6. */
ClosedFormCubicRoots CalcClosedFormCubicRoots(double a, double b, double c,
                                              double d) {
  using std::abs;
  using std::acos;
  using std::cbrt;
  using std::clamp;
  using std::copysign;
  using std::cos;
  using std::max;
  using std::sin;
  using std::sqrt;

  ClosedFormCubicRoots result;
  std::array<double, 3>& roots = result.roots;
  const double p = b / a;
  const double q = c / a;
  const double r = d / a;
  const double Q = (p * p - 3 * q) / 9;
  const double R = (2 * p * p * p - 9 * p * q + 27 * r) / 54;
  /* Branch on the very value whose square root we take: R² - Q³ may be
   evaluated with a fused multiply-add (e.g., clang on arm64), in which case
   it can differ in sign from the rounded comparison R² < Q³. (R² - Q³ < 0
   implies Q > 0, even when fused.) */
  const double arg = R * R - Q * Q * Q;

  /* A bound on the rounding error of `arg`, from the errors δR and δQ of R
   and Q (each a sum of terms with relative error of a few ε) and of the
   products R² and Q³. Near a triple root, R and Q are themselves the result of
   cancellation, so δR and δQ can exceed them, and the higher-order terms of
   (R + δR)² - R² and (Q + δQ)³ - Q³ matter. The safety factor only widens
   the band in which the
   (exact, but slower) classification is used; it does not decide the number
   of roots. */
  constexpr double kEps = std::numeric_limits<double>::epsilon();
  constexpr double kSafetyFactor = 16;
  const double R_err =
      kEps * (2 * abs(p * p * p) + 9 * abs(p * q) + 27 * abs(r)) / 54;
  const double Q_err = kEps * (p * p + 3 * abs(q)) / 9;
  const double arg_err = (2 * abs(R) + R_err) * R_err +
                         (3 * Q * Q + (3 * abs(Q) + Q_err) * Q_err) * Q_err +
                         kEps * (R * R + abs(Q * Q * Q));
  if (abs(arg) <= kSafetyFactor * arg_err) {
    const double rtQ = sqrt(max(Q, 0.0));
    const double isolated = -2 * copysign(rtQ, R) - p / 3;
    const double paired = copysign(rtQ, R) - p / 3;
    result.isolated_root = isolated;
    result.isolated_root_is_largest = abs(isolated) >= abs(paired);
  }

  if (arg < 0) {
    const double rtQ = sqrt(Q);
    const double theta = acos(clamp(R / (Q * rtQ), -1.0, 1.0)) / 3;
    const double st = sin(theta);
    const double ct = cos(theta);
    roots[0] = -2 * rtQ * ct - p / 3;
    roots[1] = -rtQ * (-ct + sqrt3 * st) - p / 3;
    roots[2] = rtQ * (ct + sqrt3 * st) - p / 3;
  } else {
    const double A = (R >= 0 ? -1 : 1) * cbrt(abs(R) + sqrt(arg));
    double B = 0;
    if (A != 0) {
      B = Q / A;
    }
    /* With Q < 0, A and B have opposite signs, and A + B cancels (near a
     triple root, catastrophically). Then use the equivalent
     (A + B)⋅(A² - AB + B²) = A³ + B³ = -2R, with AB = Q. */
    const double t = Q < 0 ? -2 * R / (A * A - Q + B * B) : A + B;
    roots[0] = t - p / 3;
    // Special case: double real root.
    if (A == B || arg == 0) {
      roots[1] = -A - p / 3;
      roots[2] = roots[1];
    }
  }
  return result;
}

/* Given a (refined) largest-magnitude root x of ax³ + bx² + cx + d, returns
 the roots of the quadratic quotient (ax³ + bx² + cx + d) / (x - root).
 Backward deflation (from the constant term) is the numerically stable
 direction for the largest-magnitude root: the quotient is a⋅x² + q1⋅x + q0
 with q0 = -d/root and q1 = (q0 - c)/root. When the root is huge, though, q0
 and q1 can underflow, losing the smaller roots (or inventing a root at zero).
 So we solve the quotient multiplied through by the root instead, which has
 the same roots:
   (a⋅root)⋅x² - (c + d/root)⋅x - d.
 Here a⋅root ≈ -b unless the roots' sum cancels, the term d/root can only
 underflow where it is negligible relative to c, and d is exact.

 When some coefficient is near the largest finite double, a⋅root or
 c + d/root can overflow even though the quotient's roots are moderate. Then
 the quotient is formed from a, c, and d scaled by 1/4, which has the same
 roots. (That scaling is exact, since such coefficients are far from the
 subnormal range, and any bit lost from a tiny d is restored by the caller's
 polishing.) */
std::array<double, 2> CalcDeflatedRoots(double a, double c, double d,
                                        double x) {
  const double a_x = a * x;
  const double linear = -(c + d / x);
  if (std::isfinite(a_x) && std::isfinite(linear)) {
    return FindQuadraticRealRootsImpl(a_x, linear, -d);
  }
  const double a4 = 0.25 * a;
  const double c4 = 0.25 * c;
  const double d4 = 0.25 * d;
  const double a4_x = a4 * x;
  const double linear4 = -(c4 + d4 / x);
  DRAKE_ASSERT(std::isfinite(a4_x) && std::isfinite(linear4));
  return FindQuadraticRealRootsImpl(a4_x, linear4, -d4);
}

/* Given a (refined) root x of ax³ + bx² + cx + d that is no larger in
 magnitude than the other two, returns the roots of the quadratic quotient
 (ax³ + bx² + cx + d) / (x - root). Forward deflation (from the leading
 coefficient) is the numerically stable direction for the smallest root: the
 quotient is a⋅x² + q1⋅x + q0 with q1 = b + a⋅root and q0 = c + root⋅q1. If
 either overflows (only possible for coefficients near the largest finite
 double), this falls back to backward deflation (see CalcDeflatedRoots()). */
std::array<double, 2> CalcForwardDeflatedRoots(double a, double b, double c,
                                               double d, double x) {
  const double q1 = b + a * x;
  const double q0 = c + x * q1;
  if (std::isfinite(q1) && std::isfinite(q0)) {
    return FindQuadraticRealRootsImpl(a, q1, q0);
  }
  return CalcDeflatedRoots(a, c, d, x);
}

/* Given a (refined) root x of ax³ + bx² + cx + d, returns all of its real
 roots: x itself, and the (polished) roots of the quadratic quotient. Deflation
 is `forward` (see CalcForwardDeflatedRoots()) if x is no larger in magnitude
 than the other roots, and backward (see CalcDeflatedRoots()) if it is the
 largest. */
std::array<double, 3> DeflateAndSolve(double a, double b, double c, double d,
                                      double x, bool forward) {
  const auto [x0, x1] = forward ? CalcForwardDeflatedRoots(a, b, c, d, x)
                                : CalcDeflatedRoots(a, c, d, x);
  std::array<double, 3> roots{x, PolishRootScaled(a, b, c, d, x0),
                              PolishRootScaled(a, b, c, d, x1)};
  CompactAndSortRoots(&roots);
  return roots;
}

/* An exact sum of doubles, as an "expansion": non-overlapping components,
 in increasing order of magnitude, without zeros. The empty expansion is zero.
 See Shewchuk, Jonathan Richard. "Adaptive precision floating-point arithmetic
 and fast robust geometric predicates." Discrete & Computational Geometry 18.3
 (1997): 305-363.

 The operations below are exact barring overflow and underflow. They rely on
 each floating-point operation being rounded on its own, so each is a
 separate statement: compilers may fuse a multiplication and an addition
 within one expression into an FMA (e.g., clang's default), but not across
 statements under ISO C++ (which Drake uses). */
using Expansion = std::vector<double>;

/* Returns s and e such that s + e = x + y exactly, with s = fl(x + y). */
std::pair<double, double> TwoSum(double x, double y) {
  const double s = x + y;
  const double y_virtual = s - x;
  const double x_virtual = s - y_virtual;
  const double y_roundoff = y - y_virtual;
  const double x_roundoff = x - x_virtual;
  const double e = x_roundoff + y_roundoff;
  return {s, e};
}

/* Returns p and e such that p + e = x⋅y exactly, with p = fl(x⋅y). */
std::pair<double, double> TwoProduct(double x, double y) {
  const double p = x * y;
  const double e = std::fma(x, y, -p);
  return {p, e};
}

/* Evaluates c₃⋅x³ + c₂⋅x² + c₁⋅x + c₀ at x with compensated Horner's rule: the
 result is as accurate as if computed in twice the working precision, then
 rounded. See Graillat, Stef, Philippe Langlois, and Nicolas Louvet.
 "Compensated Horner scheme." (2005). Unlike the expansion arithmetic below,
 this allocates nothing. */
double EvaluateCompensated(double c3, double c2, double c1, double c0,
                           double x) {
  double s = c3;
  double error = 0;
  for (const double coeff : {c2, c1, c0}) {
    const auto [product, product_error] = TwoProduct(s, x);
    const auto [sum, sum_error] = TwoSum(product, coeff);
    // The error terms are small, so rounding here is harmless (fused or not).
    error = error * x + (product_error + sum_error);
    s = sum;
  }
  return s + error;
}

/* Refines the simple real root x of ax³ + bx² + cx + d with Newton's method,
 evaluating the cubic with compensated Horner's rule (EvaluateCompensated()).
 Near a cluster of roots (e.g., a perturbed triple root), evaluation in double
 precision can't resolve the root beyond roughly ∛ε, but compensated
 evaluation can. Newton's method needs only an approximate derivative, so it
 is evaluated in double precision, unless cancellation makes even that
 inaccurate. A step is taken only if it reduces the residual and keeps the
 root within `max_move` of its starting value. Given half the distance to the
 nearest other real root, that keeps Newton's method from converging to a
 different root; for a sole real root, there is none to converge to, so
 `max_move` may be infinite. */
double RefineRootCompensated(double a, double b, double c, double d, double x,
                             double max_move) {
  using std::abs;
  using std::isfinite;
  constexpr int kMaxIterations = 4;
  const double x_start = x;
  double f = EvaluateCompensated(a, b, c, d, x);
  for (int i = 0; i < kMaxIterations && isfinite(f) && f != 0; ++i) {
    const double ax = abs(x);
    double df = (3 * a * x + 2 * b) * x + c;
    const double df_terms = (3 * abs(a) * ax + 2 * abs(b)) * ax + abs(c);
    if (abs(df) < 0x1p-20 * df_terms) {
      df = EvaluateCompensated(0, 3 * a, 2 * b, c, x);
    }
    if (df == 0 || !isfinite(df)) break;
    const double step = f / df;
    const double x_next = x - step;
    if (x_next == x || !isfinite(x_next)) break;
    if (!(abs(x_next - x_start) <= max_move)) break;
    const double f_next = EvaluateCompensated(a, b, c, d, x_next);
    if (!(abs(f_next) < abs(f))) break;
    x = x_next;
    f = f_next;
    // Newton's method converges quadratically: after a step of a few ulps,
    // the remaining error is far below an ulp.
    if (abs(step) <= 0x1p-50 * abs(x)) break;
  }
  return x;
}

/* Given a simple real root x of ax³ + bx² + cx + d, already polished in double
 precision, refines it further (see RefineRootCompensated()) only if it is
 ill-conditioned. Polishing in double precision leaves a relative error of
 about κ⋅ε, where κ = (|a⋅x³| + |b⋅x²| + |c⋅x| + |d|) / |x⋅f'(x)| is the
 root's condition number; the threshold keeps a well-conditioned root (the
 common case) on the fast path, at a few ulps of accuracy.

 The threshold trades speed for accuracy. It was chosen by measuring both
 over a range of thresholds (4 to ∞), against roots certified (and correctly
 rounded) by CGAL's exact algebraic kernel, for ~20,000 cubics in families
 from well-conditioned to nearly repeated roots. At 32, refinement costs ~12
 ns per call for random cubics with three real roots (vs. never refining),
 and well-conditioned roots are within 8 ulps. Lowering it to 16 gained
 accuracy only for well-conditioned roots (worst case 4 ulps) at a further
 ~6 ns; below 16, nothing improved. Raising it to 64 or 256 saved only ~2 or
 ~8 ns, at worst cases of 14 or 51 ulps. */
double RefineRootIfIllConditioned(
    double a, double b, double c, double d, double x,
    double max_move = std::numeric_limits<double>::infinity()) {
  using std::abs;
  constexpr double kMaxCondition = 32;
  const double ax = abs(x);
  const double terms = ((abs(a) * ax + abs(b)) * ax + abs(c)) * ax + abs(d);
  const double df = (3 * a * x + 2 * b) * x + c;
  if (terms <= kMaxCondition * abs(x * df)) return x;
  return RefineRootCompensated(a, b, c, d, x, max_move);
}

/* Given estimates x0 ≤ x1 of a close pair of real roots of ax³ + bx² + cx + d
 (possibly equal, when rounding has collapsed the pair), re-estimates them
 from the cubic's Taylor expansion about their midpoint m:
   f(m + t) ≈ f(m) + f'(m)⋅t + (3am + b)⋅t²,
 whose cubic term a⋅t³ is negligible for a pair much closer to each other
 than to the third root. f(m), which decides the pair's separation, is
 evaluated with compensated Horner's rule. Leaves the estimates unchanged if
 that quadratic has no real roots, or if its roots lie where the omitted
 cubic term is not negligible (|a⋅t³| > 2⁻¹⁰⋅|(3am + b)⋅t²|): when all three
 roots cluster, a collapsed pair can otherwise yield an offset far outside
 the range in which the quadratic is accurate. */
void SplitClosePair(double a, double b, double c, double d, double* x0,
                    double* x1) {
  const double m = 0.5 * (*x0 + *x1);
  const double q0 = EvaluateCompensated(a, b, c, d, m);
  const double q1 = EvaluateCompensated(0, 3 * a, 2 * b, c, m);
  const double q2 = 3 * a * m + b;
  const auto [t0, t1] = FindQuadraticRealRootsImpl(q2, q1, q0);
  if (std::isfinite(t0) && std::isfinite(t1) &&
      std::abs(a) * std::max(std::abs(t0), std::abs(t1)) <=
          0x1p-10 * std::abs(q2)) {
    *x0 = m + t0;
    *x1 = m + t1;
  }
}

/* The public entry point allows one cluster shift. The recursive solve of
 the shifted cubic disables further shifting. */
std::array<double, 3> FindCubicRealRootsImpl(double a, double b, double c,
                                             double d,
                                             bool allow_cluster_shift);

/* Re-solves three clustered real roots by re-centering the cubic at the
 cluster (defined below, after the exact-arithmetic helpers it uses). */
bool ResolveClusterByShifting(double a, double b, double c, double d,
                              bool allow_cluster_shift,
                              std::array<double, 3>* roots);

/* Refines each distinct finite value in `roots` (of ax³ + bx² + cx + d) with
 RefineRootIfIllConditioned(), each kept within half the distance to its
 nearest neighbor. A pair much closer to each other than to the third root is
 first re-estimated (see SplitClosePair()), and so is a cluster of all three
 (see ResolveClusterByShifting()), since rounding may have collapsed them, or
 left their estimates too far apart for the half-distance limit to admit the
 true roots. Leaves the roots sorted. */
void RefineDistinctRoots(double a, double b, double c, double d,
                         bool allow_cluster_shift,
                         std::array<double, 3>* roots_in_out) {
  using std::abs;
  using std::isfinite;
  std::array<double, 3>& roots = *roots_in_out;
  CompactAndSortRoots(&roots);
  const int num_finite = isfinite(roots[2]) ? 3 : isfinite(roots[1]) ? 2 : 1;
  if (!isfinite(roots[0]) || num_finite == 1) return;
  // Whether a root was re-estimated (by SplitClosePair() or
  // ResolveClusterByShifting()), and so must be refined regardless of its
  // conditioning.
  std::array<bool, 3> was_split{false, false, false};
  constexpr double kCloseRatio = 0x1p-10;
  if (num_finite == 3 && roots[2] - roots[0] <= kCloseRatio * abs(roots[1])) {
    // All three roots cluster, relative to their magnitude: no pair is close
    // relative to the third root, so re-solve the cluster as a whole.
    if (ResolveClusterByShifting(a, b, c, d, allow_cluster_shift, &roots)) {
      was_split = {true, true, true};
    }
  } else if (num_finite == 3) {
    // Find the closest pair, and split it if it's close, relative both to its
    // own magnitude and to the third root.
    const double gap01 = roots[1] - roots[0];
    const double gap12 = roots[2] - roots[1];
    const int i = gap01 <= gap12 ? 0 : 1;
    const double pair_gap = std::min(gap01, gap12);
    const double other_gap = std::max(gap01, gap12);
    const double midpoint = 0.5 * (roots[i] + roots[i + 1]);
    if (pair_gap <= kCloseRatio * std::min(other_gap, abs(midpoint))) {
      SplitClosePair(a, b, c, d, &roots[i], &roots[i + 1]);
      was_split[i] = was_split[i + 1] = true;
      if (roots[i] > roots[i + 1]) std::swap(roots[i], roots[i + 1]);
    }
  }
  // The roots are sorted, so each one's nearest neighbor is adjacent. Each
  // gap is from the estimates before any refinement.
  std::array<double, 3> gap;
  gap.fill(std::numeric_limits<double>::infinity());
  for (int i = 0; i + 1 < num_finite; ++i) {
    const double g = roots[i + 1] - roots[i];
    gap[i] = std::min(gap[i], g);
    gap[i + 1] = g;
  }
  for (int i = 0; i < num_finite; ++i) {
    if (gap[i] == 0) continue;
    roots[i] =
        was_split[i]
            ? RefineRootCompensated(a, b, c, d, roots[i], gap[i] / 2)
            : RefineRootIfIllConditioned(a, b, c, d, roots[i], gap[i] / 2);
  }
  // Each root moved by less than half the distance to its neighbors, so the
  // order is unchanged.
}

/* Returns the expansion e + y (Shewchuk's GROW-EXPANSION, eliminating
 zeros). */
Expansion GrowExpansion(const Expansion& e, double y) {
  Expansion h;
  h.reserve(e.size() + 1);
  double q = y;
  for (const double e_i : e) {
    const auto [sum, roundoff] = TwoSum(q, e_i);
    if (roundoff != 0) h.push_back(roundoff);
    q = sum;
  }
  if (q != 0) h.push_back(q);
  return h;
}

/* Returns the expansion e⋅y (Shewchuk's SCALE-EXPANSION, eliminating
 zeros). */
Expansion ScaleExpansion(const Expansion& e, double y) {
  Expansion h;
  if (e.empty() || y == 0) return h;
  h.reserve(2 * e.size());
  auto [q, roundoff] = TwoProduct(e[0], y);
  if (roundoff != 0) h.push_back(roundoff);
  for (std::size_t i = 1; i < e.size(); ++i) {
    const auto [product_hi, product_lo] = TwoProduct(e[i], y);
    const auto [sum, sum_roundoff] = TwoSum(q, product_lo);
    if (sum_roundoff != 0) h.push_back(sum_roundoff);
    const auto [next_q, next_roundoff] = TwoSum(product_hi, sum);
    if (next_roundoff != 0) h.push_back(next_roundoff);
    q = next_q;
  }
  if (q != 0) h.push_back(q);
  return h;
}

/* Returns the exact product of the given factors, as an expansion. */
Expansion ExactProduct(std::initializer_list<double> factors) {
  Expansion product{1.0};
  for (const double f : factors) product = ScaleExpansion(product, f);
  return product;
}

/* Returns the exact sum of the given expansions, as an expansion. */
Expansion ExactSum(std::initializer_list<Expansion> terms) {
  Expansion sum;
  for (const Expansion& term : terms) {
    for (const double t : term) sum = GrowExpansion(sum, t);
  }
  return sum;
}

/* Returns the sign (-1, 0, or 1) of the value of e. Since the components do
 not overlap, the largest one determines it. */
int Sign(const Expansion& e) {
  if (e.empty()) return 0;
  return e.back() > 0 ? 1 : -1;
}

/* Returns the value of e, rounded (to within about an ulp). */
double Estimate(const Expansion& e) {
  double sum = 0;
  for (const double e_i : e) sum += e_i;
  return sum;
}

/* Returns the discriminant of ax³ + bx² + cx + d,
   Δ = 18abcd - 4b³d + b²c² - 4ac³ - 27a²d²,
 computed exactly: its sign is positive for three distinct real roots, zero
 for a repeated root, and negative for one real root and a complex pair.
 Exactness requires that no partial product underflow (or overflow), which
 holds when each nonzero coefficient's magnitude is in [2⁻¹⁹⁰, 2] (see
 SolveNearlyRepeatedRoots()). */
Expansion CalcCubicDiscriminant(double a, double b, double c, double d) {
  return ExactSum({ExactProduct({18, a, b, c, d}),
                   ExactProduct({-4, b, b, b, d}), ExactProduct({b, b, c, c}),
                   ExactProduct({-4, a, c, c, c}),
                   ExactProduct({-27, a, a, d, d})});
}

/* Given a cubic ax³ + bx² + cx + d whose discriminant is zero, returns its
 repeated root: (9ad - bc) / (2⋅(b² - 3ac)) for a double root, or -b/(3a) for
 a triple root (when b² = 3ac). The numerator and denominator are formed
 exactly, and rounded once. Also returns whether the root is triple. With
 coefficients normalized as for CalcCubicDiscriminant(), nothing overflows.
 Where the discriminant is merely small (a close pair), the double-root
 formula approximates the center of the pair. */
std::pair<double, bool> CalcRepeatedRoot(double a, double b, double c,
                                         double d) {
  const Expansion denominator =
      ExactSum({ExactProduct({b, b}), ExactProduct({-3, a, c})});
  if (denominator.empty()) return {-b / (3 * a), true};
  const Expansion numerator =
      ExactSum({ExactProduct({9, a, d}), ExactProduct({-b, c})});
  return {Estimate(numerator) / (2 * Estimate(denominator)), false};
}

/* Returns the value of ax³ + bx² + cx + d at x, computed exactly and rounded
 once. Near a cluster of roots, the terms cancel far beyond what evaluation in
 double precision can resolve. */
double EvaluateCubicExactly(double a, double b, double c, double d, double x) {
  return Estimate(ExactSum({ExactProduct({a, x, x, x}), ExactProduct({b, x, x}),
                            ExactProduct({c, x}), Expansion{d}}));
}

/* Given estimates (ascending) of three real roots of ax³ + bx² + cx + d that
 cluster within a small fraction of their magnitude, re-solves for them from
 the cubic re-centered at the middle estimate m,
   f(m + t) = q₀ + q₁⋅t + q₂⋅t² + a⋅t³,  with q₀ = f(m), q₁ = f'(m), and
   q₂ = 3am + b,
 an exact identity for a cubic. Each qᵢ is computed exactly and rounded once,
 so the shifted cubic carries the cluster's shape to full precision: relative
 to their own (tiny) magnitude, its roots are well separated, so it is well
 conditioned. Rounding the original cubic's roots, in contrast, collapses the
 cluster's structure (see CalcClosedFormCubicRoots()). Returns false, leaving
 the estimates unchanged, unless the shifted cubic has three real roots. With
 coefficients normalized as for CalcCubicDiscriminant(), nothing overflows.

 The shifted cubic is solved by FindCubicRealRootsImpl() with further
 cluster shifts disabled, so recursion is limited to one shift per call. */
bool ResolveClusterByShifting(double a, double b, double c, double d,
                              bool allow_cluster_shift,
                              std::array<double, 3>* roots) {
  if (!allow_cluster_shift) return false;
  std::array<double, 3>& r = *roots;
  const double m = r[1];
  const double q0 = EvaluateCubicExactly(a, b, c, d, m);
  const double q1 = Estimate(ExactSum(
      {ExactProduct({3, a, m, m}), ExactProduct({2, b, m}), Expansion{c}}));
  const double q2 = Estimate(ExactSum({ExactProduct({3, a, m}), Expansion{b}}));
  const std::array<double, 3> t =
      FindCubicRealRootsImpl(a, q2, q1, q0, /* allow_cluster_shift = */ false);
  if (!std::isfinite(t[2])) return false;
  for (int i = 0; i < 3; ++i) r[i] = m + t[i];
  return true;
}

/* Given a cubic ax³ + bx² + cx + d whose exact discriminant `discriminant` is
 negative, returns its sole real root.

 Near a triple root, that root can be far (relatively) from the limiting
 isolated-root estimate of CalcClosedFormCubicRoots(); e.g., (x - 1)³ + δ has
 root 1 - ∛δ. So we evaluate Cardano's formula from exactly computed
 invariants, Q = (b² - 3ac)/(9a²), R = (2b³ - 9abc + 27a²d)/(54a³), and
 R² - Q³ = -Δ/(108a⁴), each rounded once (rather than as differences of
 rounded values), then refine with Newton's method, evaluating the cubic and
 its derivative exactly. With coefficients normalized as for
 CalcCubicDiscriminant(), nothing overflows. */
double CalcSoleRealRoot(double a, double b, double c, double d,
                        const Expansion& discriminant) {
  using std::abs;
  const Expansion S =
      ExactSum({ExactProduct({b, b}), ExactProduct({-3, a, c})});
  const Expansion J =
      ExactSum({ExactProduct({2, b, b, b}), ExactProduct({-9, a, b, c}),
                ExactProduct({27, a, a, d})});
  const double a2 = a * a;
  const double Q = Estimate(S) / (9 * a2);
  const double R = Estimate(J) / (54 * a2 * a);
  const double radicand = -Estimate(discriminant) / (108 * a2 * a2);
  const double A = -std::copysign(std::cbrt(abs(R) + std::sqrt(radicand)), R);
  const double B = A == 0 ? 0 : Q / A;
  // With Q < 0, A and B have opposite signs, and A + B cancels; instead use
  // (A + B)⋅(A² - AB + B²) = A³ + B³ = -2R, with AB = Q.
  const double t = Q < 0 ? -2 * R / (A * A - Q + B * B) : A + B;
  double x = t - b / (3 * a);

  constexpr int kMaxIterations = 6;
  for (int i = 0; i < kMaxIterations; ++i) {
    const double f = EvaluateCubicExactly(a, b, c, d, x);
    const double df = Estimate(ExactSum(
        {ExactProduct({3, a, x, x}), ExactProduct({2, b, x}), Expansion{c}}));
    if (df == 0 || !std::isfinite(f) || !std::isfinite(df)) break;
    const double x_next = x - f / df;
    if (!std::isfinite(x_next) || x_next == x) break;
    if (!(abs(EvaluateCubicExactly(a, b, c, d, x_next)) < abs(f))) break;
    x = x_next;
  }
  return x;
}

/* Solves ax³ + bx² + cx + d = 0 when two of its roots are so close (or
 repeated) that the closed form can't tell whether they are a real pair or a
 complex pair (see CalcClosedFormCubicRoots()). Rounding in the coefficients
 of a deflated quadratic loses exactly the information that decides that, so
 instead the number of real roots is decided by the exact sign of the cubic's
 discriminant. The values of the roots come from exactly evaluated formulas
 (for a sole real root or a repeated root) or from deflation (for three
 distinct roots).

 (sa, sb, sc, sd) are the coefficients of the cubic in y = x/2ᵏ, normalized
 (see CalcCubicDiscriminant()). `x_isolated` is the (refined, finite)
 isolated root, which is the largest root if `isolated_is_largest`. */
std::array<double, 3> SolveNearlyRepeatedRoots(double a, double b, double c,
                                               double d, double sa, double sb,
                                               double sc, double sd, int k,
                                               double x_isolated,
                                               bool isolated_is_largest,
                                               bool allow_cluster_shift) {
  /* The discriminant is exact only if its partial products, of up to four
   coefficients (each scaled to at most 2), stay normal. A coefficient
   smaller than this (or one that underflowed in scaling) means the roots
   differ enormously in magnitude, e.g., a pair near zero beside a huge
   isolated root. Then we fall back to classifying the pair by deflation;
   this is the "extreme range of magnitudes" caveat in the documentation. */
  constexpr double kMinExactMagnitude = 0x1p-190;
  const auto is_exact = [](double original, double scaled) {
    return original == 0 || std::abs(scaled) >= kMinExactMagnitude;
  };
  if (!(is_exact(a, sa) && is_exact(b, sb) && is_exact(c, sc) &&
        is_exact(d, sd))) {
    return DeflateAndSolve(a, b, c, d, x_isolated, !isolated_is_largest);
  }

  const Expansion discriminant = CalcCubicDiscriminant(sa, sb, sc, sd);
  const int discriminant_sign = Sign(discriminant);
  if (discriminant_sign < 0) {
    const double x_sole =
        std::scalbn(CalcSoleRealRoot(sa, sb, sc, sd, discriminant), k);
    return {std::isfinite(x_sole) ? x_sole : x_isolated, NaN, NaN};
  }

  const auto [y_repeated, is_triple] = CalcRepeatedRoot(sa, sb, sc, sd);
  const double x_repeated = std::scalbn(y_repeated, k);
  if (is_triple) return {x_repeated, x_repeated, x_repeated};
  std::array<double, 3> roots{x_isolated, x_repeated, x_repeated};
  if (discriminant_sign == 0) {
    /* A double root r and simple root s. By Vieta, a⋅r²⋅s = -d, which gives
     s without cancellation, and more accurately than refining the isolated
     root, which is poorly conditioned when s is close to r. (d ≠ 0, so r ≠
     0.) */
    const double y_simple = -sd / (sa * y_repeated * y_repeated);
    const double x_simple = std::scalbn(y_simple, k);
    if (std::isfinite(x_simple)) roots[0] = x_simple;
  }
  if (discriminant_sign > 0) {
    /* Three distinct real roots. Deflation gives the pair, unless rounding
     has collapsed it into a complex pair; then its center (twice) is the
     best estimate of the pair. */
    std::array<double, 3> deflated =
        DeflateAndSolve(a, b, c, d, x_isolated, !isolated_is_largest);
    const int num_finite =
        std::count_if(deflated.begin(), deflated.end(), [](double r) {
          return std::isfinite(r);
        });
    if (num_finite > 1) roots = deflated;
    /* The pair (deflated, or collapsed to its center) inherits the rounding
     of the quotient's coefficients; refine all three against the cubic
     itself, in y (where nothing overflows). */
    for (double& r : roots) r = std::scalbn(r, -k);
    RefineDistinctRoots(sa, sb, sc, sd, allow_cluster_shift, &roots);
    for (double& r : roots) r = std::scalbn(r, k);
  }
  CompactAndSortRoots(&roots);
  return roots;
}

/* Given that the largest roots of ax³ + bx² + cx + d (a ≠ 0) are a complex pair
 of magnitude ρ, returns its single real root x, which is much smaller than ρ
 (see kComplexPairGap). Expanding a⋅(x - r)⋅(x² - 2ρ⋅cos(θ)⋅x + ρ²) gives
 c = a⋅(ρ² + 2⋅r⋅ρ⋅cos(θ)) ≠ 0 and d = -a⋅r⋅ρ², so r ≈ -d/c to within a
 relative O(|r|/ρ). Iterated polishing against the cubic itself brings that
 to full precision. If -d/c overflows, the root is not reported (NaN). */
double CalcSoleSmallRealRoot(double a, double b, double c, double d) {
  DRAKE_ASSERT(c != 0);
  double x = -d / c;
  constexpr int kMaxIterations = 4;
  for (int i = 0; i < kMaxIterations && std::isfinite(x); ++i) {
    const double x_next = PolishRootScaled(a, b, c, d, x);
    if (x_next == x) break;
    x = x_next;
  }
  return std::isfinite(x) ? x : NaN;
}

/* The exponent estimate k in FindCubicRealRoots() bounds the largest root
 magnitude M from below: Vieta's formulas give |b/a| ≤ 3M, |c/a| ≤ 3M², and
 |d/a| ≤ M³, and accounting for the truncation of the exponents, 2ᵏ ≤ 6M. So
 a dominant *real* root smaller than 2^(k - kComplexPairGap) is smaller than
 M/40 and can't be the largest root: the largest roots are a complex pair,
 and the cubic has exactly one real root, which needs no deflation (and whose
 deflation would divide by a tiny value). */
constexpr int kComplexPairGap = 8;

/* Solves for the real roots of ax³ + bx² + cx + d = 0.

 The closed-form solution is accurate for the largest-magnitude root, but the
 smaller roots are computed as differences of quantities on the scale of the
 largest one, so they lose accuracy (or are lost outright) when the roots
 differ greatly in magnitude. When that happens, only the largest root is
 taken from the closed form; it is refined and divided out (deflated), and
 the remaining roots come from the numerically stable quadratic formula.
 When two roots are so close (or repeated) that rounding obscures whether they
 are real, the exact sign of the cubic's discriminant decides that, and the
 roots' values come from the isolated root, deflation, or (for a repeated
 root) a closed-form expression.

 Scaling: the closed form's intermediates grow like the sixth power of the
 root magnitudes, so it is applied to a rescaled cubic, either with the
 coefficients normalized by an exact power of two (see line 1080 of RPOLY:
 Jenkins, Michael A. "Algorithm 493: Zeros of a real polynomial [c2]." ACM
 Transactions on Mathematical Software (TOMS) 1.2 (1975): 178-189) or, when
 the roots are far from unit magnitude, with x itself also rescaled by a power
 of two. Either rescaling can underflow coefficients that are negligible for
 the largest root but not for the smaller ones, so deflation, and everything
 after it, works with the caller's coefficients. */
std::array<double, 3> FindCubicRealRootsImpl(double a, double b, double c,
                                             double d,
                                             bool allow_cluster_shift) {
  using std::abs;
  using std::ilogb;
  using std::isfinite;
  using std::max;
  using std::scalbn;
  using std::sqrt;

  DRAKE_THROW_UNLESS(isfinite(a));
  DRAKE_THROW_UNLESS(isfinite(b));
  DRAKE_THROW_UNLESS(isfinite(c));
  DRAKE_THROW_UNLESS(isfinite(d));

  std::array<double, 3> roots = {NaN, NaN, NaN};

  // Identically-zero polynomial: every x is a root; none can be enumerated.
  if (a == 0 && b == 0 && c == 0 && d == 0) {
    return roots;
  }
  if (a == 0) {
    const auto [x0, x1] = FindQuadraticRealRootsImpl(b, c, d);
    roots[0] = x0;
    roots[1] = x1;
    return roots;
  }
  if (d == 0) {
    // x⋅(ax² + bx + c): the quadratic's roots are exact roots of the cubic.
    const auto [x0, x1] = FindQuadraticRealRootsImpl(a, b, c);
    roots = {0.0, x0, x1};
    CompactAndSortRoots(&roots);
    return roots;
  }

  /* Estimate k ≈ log₂ of the largest root magnitude from the coefficients'
   exponents: max(|b/a|, |c/a|^½, |d/a|^⅓) bounds it to within a small
   factor (Fujiwara's bound). */
  const int e_a = FastIlogb(a);
  int k = (FastIlogb(d) - e_a) / 3;
  if (b != 0) k = max(k, FastIlogb(b) - e_a);
  if (c != 0) k = max(k, (FastIlogb(c) - e_a) / 2);

  /* Within this range, the closed form's intermediates (∝ root magnitude⁶)
   can neither overflow nor underflow once the coefficients are normalized. */
  constexpr int kMaxUnscaledExponent = 64;
  double x = NaN;  // The largest-magnitude root.
  if (abs(k) <= kMaxUnscaledExponent) {
    /* Normalize. With the largest root within 2^±64 of unity, a and the
     largest coefficient are within ~2¹⁹⁴ of each other, so `na` can't
     underflow. A coefficient that does underflow is negligible for the
     largest root, and for all roots within the deflation spread of it. */
    std::array<double, 4> coeffs{a, b, c, d};
    NormalizeByPowerOfTwo(&coeffs);
    const auto [na, nb, nc, nd] = coeffs;
    DRAKE_ASSERT(na != 0);

    const ClosedFormCubicRoots closed =
        CalcClosedFormCubicRoots(na, nb, nc, nd);
    if (isfinite(closed.isolated_root)) {
      return SolveNearlyRepeatedRoots(
          a, b, c, d, na, nb, nc, nd, 0,
          RefineRoot(na, nb, nc, nd, closed.isolated_root),
          closed.isolated_root_is_largest, allow_cluster_shift);
    }
    roots = closed.roots;
    x = FindDominantRoot(roots);
    if (!isfinite(x)) return {NaN, NaN, NaN};
    if (abs(x) < FastScalbn(1.0, k - kComplexPairGap)) {
      return {CalcSoleSmallRealRoot(a, b, c, d), NaN, NaN};
    }

    /* The smallest root magnitude. With a single real root x, the other two
     are a complex pair whose modulus is √|d / (a⋅x)|. */
    double x_min = std::numeric_limits<double>::infinity();
    int num_finite = 0;
    for (const double r : roots) {
      if (isfinite(r)) {
        ++num_finite;
        x_min = std::min(x_min, abs(r));
      }
    }
    if (num_finite == 1) x_min = sqrt(abs(nd / (na * x)));

    /* Deflate only when the roots span enough magnitude for the closed form
     to lose accuracy in the smaller ones; otherwise its roots are fine and
     the common case pays nothing extra. */
    constexpr double kDeflationSpread = 1e4;
    if (!(abs(x) > kDeflationSpread * x_min)) {
      if (num_finite == 1) {
        return {RefineRootIfIllConditioned(na, nb, nc, nd,
                                           PolishRoot(na, nb, nc, nd, x)),
                NaN, NaN};
      }
      for (double& r : roots) r = PolishRoot(na, nb, nc, nd, r);
      RefineDistinctRoots(na, nb, nc, nd, allow_cluster_shift, &roots);
      CompactAndSortRoots(&roots);
      return roots;
    }
    x = RefineRoot(na, nb, nc, nd, x);
    if (num_finite == 1) x = RefineRootIfIllConditioned(na, nb, nc, nd, x);
  } else {
    /* Solve for the largest root in y = x / 2ᵏ, whose largest root has
     magnitude ~1. The coefficient of yⁱ is scaled by 2ⁱᵏ; the common
     exponent shift `m` keeps the largest one in range. (a's scaled exponent
     is within a few bits of the largest, by the choice of k, so `ya` can't
     underflow.) */
    int m = std::numeric_limits<int>::min();
    const std::array<double, 4> x_coeffs{d, c, b, a};  // Indexed by power.
    for (int i = 0; i < 4; ++i) {
      if (x_coeffs[i] != 0) m = max(m, ilogb(x_coeffs[i]) + i * k);
    }
    const double ya = scalbn(a, 3 * k - m);
    const double yb = scalbn(b, 2 * k - m);
    const double yc = scalbn(c, k - m);
    const double yd = scalbn(d, -m);
    const ClosedFormCubicRoots closed =
        CalcClosedFormCubicRoots(ya, yb, yc, yd);
    if (isfinite(closed.isolated_root)) {
      const double x_isolated =
          scalbn(RefineRoot(ya, yb, yc, yd, closed.isolated_root), k);
      // An isolated root that overflows is the largest root, which is
      // handled below like any other unrepresentable largest root.
      if (isfinite(x_isolated)) {
        return SolveNearlyRepeatedRoots(
            a, b, c, d, ya, yb, yc, yd, k, x_isolated,
            closed.isolated_root_is_largest, allow_cluster_shift);
      }
    }
    double y = FindDominantRoot(closed.roots);
    if (!isfinite(y)) return {NaN, NaN, NaN};
    if (abs(y) < std::ldexp(1.0, -kComplexPairGap)) {
      return {CalcSoleSmallRealRoot(a, b, c, d), NaN, NaN};
    }
    const bool is_sole_root =
        std::count_if(closed.roots.begin(), closed.roots.end(), [](double r) {
          return std::isfinite(r);
        }) == 1;
    y = RefineRoot(ya, yb, yc, yd, y);
    if (is_sole_root) y = RefineRootIfIllConditioned(ya, yb, yc, yd, y);
    x = scalbn(y, k);
    if (!isfinite(x)) {
      /* The largest root X = y⋅2ᵏ's magnitude exceeds the largest finite
       double, so it is not reported, but the cubic can still be deflated by
       it. As in CalcDeflatedRoots(), the quotient multiplied through by X is
       (a⋅X)⋅x² - (c + d/X)⋅x - d. Since X is a root, a⋅X = -b - (c + d/X)/X,
       which (unlike a⋅X itself) needs no overflowing product. Dividing by X
       via y and k keeps every intermediate finite, and d is exact even when
       subnormal. Polishing against the full cubic then restores whatever
       accuracy the deflation lost. */
      const auto divide_by_x = [y, k](double v) {
        int e;
        const double mantissa = std::frexp(v, &e);
        return scalbn(mantissa / y, e - k);
      };
      const double q1 = -(c + divide_by_x(d));
      const double q2 = -b + divide_by_x(q1);
      const auto [x0, x1] = FindQuadraticRealRootsImpl(q2, q1, -d);
      roots = {PolishRootScaled(a, b, c, d, x0),
               PolishRootScaled(a, b, c, d, x1), NaN};
      CompactAndSortRoots(&roots);
      return roots;
    }
  }

  return DeflateAndSolve(a, b, c, d, x, /* forward = */ false);
}

}  // namespace

std::array<double, 3> FindCubicRealRoots(double a, double b, double c,
                                         double d) {
  return FindCubicRealRootsImpl(a, b, c, d, /* allow_cluster_shift = */ true);
}

}  // namespace math
}  // namespace drake
