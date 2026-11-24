#include "drake/math/real_roots.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <utility>

#include "drake/common/drake_assert.h"
#include "drake/common/drake_throw.h"
#include "drake/math/newton_with_bisection.h"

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

/* Evaluates the cubic f(t) = k₃⋅t³ + k₂⋅t² + k₁⋅t + k₀ and its derivative
 *relative* to the magnitude of f's terms, robustly for coefficients and t of
 any finite magnitude. */
class RelativeCubic {
 public:
  RelativeCubic(double a, double b, double c, double d) : k_{d, c, b, a} {
    for (const double k : k_) {
      if (k != 0 && !InSafeRange(k, kSafeCoeff)) fast_ = false;
    }
  }

  /* Returns {f(t), 2ᵖ⋅f'(t)} / T(t), where T(t) = Σᵢ |kᵢ|⋅|t|ⁱ is the
   magnitude of f's terms at t; or {0, 0} where all of f's terms vanish (so
   f(t) = 0 exactly). |f(t)| / T(t) is f's residual relative to the rounding
   error in evaluating it, so a tolerance on it is scale-free. The second value
   is the derivative with respect to y = t / 2ᵖ, so the ratio of the two values
   is the Newton step in y. f'(t) / T(t) scales like 1/|t|, and overflows for
   subnormal t; choosing 2ᵖ ≈ |t| keeps it finite. */
  std::pair<double, double> Eval(double t, int p = 0) const {
    using std::abs;
    if (fast_ && (t == 0 || InSafeRange(t, kSafeT))) {
      const auto& [k0, k1, k2, k3] = k_;
      const double f = ((k3 * t + k2) * t + k1) * t + k0;
      const double df = (3 * k3 * t + 2 * k2) * t + k1;
      const double at = abs(t);
      const double T = ((abs(k3) * at + abs(k2)) * at + abs(k1)) * at + abs(k0);
      if (T == 0) return {0.0, 0.0};
      return {f / T, FastScalbn(df / T, p)};
    }
    const Scaled s = EvalScaled(t);
    if (s.T == 0) return {0.0, 0.0};
    return {s.f / s.T, FastScalbn(s.df_dy / s.T, p - s.e)};
  }

  /* Returns true iff |f(t)| ≤ tolerance ⋅ maxᵢ |kᵢ|⋅ρⁱ, i.e., iff |f(t)| is
   small relative to the size of f's terms over |t| ≤ ρ.
   @pre ρ > 0. */
  bool IsNearZero(double t, double tolerance, double rho) const {
    using std::abs;
    if (fast_ && (t == 0 || InSafeRange(t, kSafeT)) &&
        InSafeRange(rho, kSafeT)) {
      const auto& [k0, k1, k2, k3] = k_;
      const double f = ((k3 * t + k2) * t + k1) * t + k0;
      const double scale =
          std::max({abs(k0), abs(k1) * rho, abs(k2) * rho * rho,
                    abs(k3) * rho * rho * rho});
      return abs(f) <= tolerance * scale;
    }
    // f's terms over |t| ≤ ρ, as scale⋅2^m_rho (see EvalScaled()).
    const int e_rho = FastIlogb(rho);
    const int m_rho = MaxTermExponent(e_rho);
    const double y_rho = FastScalbn(rho, -e_rho);
    double scale = 0;
    double y_pow = 1;
    for (int i = 0; i < 4; ++i) {
      scale =
          std::max(scale, abs(FastScalbn(k_[i], i * e_rho - m_rho)) * y_pow);
      y_pow *= y_rho;
    }
    const Scaled s = EvalScaled(t);
    if (s.T == 0) return true;  // f(t) = 0 exactly.
    // |f(t)| = |s.f|⋅2^s.m.
    return abs(s.f) <= FastScalbn(tolerance * scale, m_rho - s.m);
  }

  /* Returns true if f is provably bounded away from zero on [t_min, t_max]:
   |f(t)| > 10⋅tolerance⋅S for every t there, where S = Σᵢ |kᵢ|⋅Rⁱ and
   R = max(|t_min|, |t_max|). Then f has no root in the interval, and, for any
   t in it and any ρ ≤ 2R, IsNearZero(t, tolerance, ρ) is false (its scale,
   maxᵢ |kᵢ|⋅ρⁱ, is at most 8⋅S). The remaining 2⋅tolerance⋅S absorbs the
   rounding error here, which is O(100⋅ε⋅S). Returns false whenever that
   can't be shown cheaply, including whenever f's terms might leave the
   range in which they are computed without underflow or overflow.
   @pre t_min < t_max, and tolerance ≥ 1e-13. */
  bool IsBoundedAwayFromZero(double t_min, double t_max,
                             double tolerance) const {
    using std::abs;
    const double R = std::max(abs(t_min), abs(t_max));
    if (!fast_ || !InSafeRange(R, kSafeT)) return false;
    const auto& [k0, k1, k2, k3] = k_;
    // Σᵢ₌₁³ |kᵢ|⋅Rⁱ bounds |f(t) - k₀| for |t| ≤ R.
    const double S1 = ((abs(k3) * R + abs(k2)) * R + abs(k1)) * R;
    const double threshold = 10 * tolerance * (abs(k0) + S1);
    // First, the cheapest test: |f(t)| ≥ |k₀| - S1 for |t| ≤ R.
    if (abs(k0) - S1 > threshold) return true;
    /* Then the Bernstein form on [t_min, t_max]: with t = t_min + w⋅s,
     f = Σⱼ βⱼ⋅C(3, j)⋅sʲ⋅(1 - s)³⁻ʲ for s ∈ [0, 1], a convex combination of the
     βⱼ, so f lies between their min and max. The qⱼ are the coefficients of
     f in s (Taylor coefficients at t_min, times wʲ). Each is a sum of terms
     of magnitude at most ~12⋅S (|t_min| ≤ R and w ≤ 2R), as is each βⱼ
     computed from them; their rounding errors (including that of w) are
     within the slack above. */
    const double lo = t_min;
    const double w = t_max - t_min;
    const double q0 = ((k3 * lo + k2) * lo + k1) * lo + k0;
    const double q1 = ((3 * k3 * lo + 2 * k2) * lo + k1) * w;
    const double q2 = (3 * k3 * lo + k2) * w * w;
    const double q3 = k3 * w * w * w;
    constexpr double kThird = 1.0 / 3.0;
    const double beta1 = q0 + q1 * kThird;
    const double beta2 = q0 + (2 * q1 + q2) * kThird;
    const double beta3 = q0 + q1 + q2 + q3;
    return std::min({q0, beta1, beta2, beta3}) > threshold ||
           std::max({q0, beta1, beta2, beta3}) < -threshold;
  }

  /* Returns a positive lower bound on the magnitude of f's non-zero roots
   (or the smallest positive double, if every root is smaller than that). 1/t is
   a root of the reversed polynomial k₀⋅u³ + k₁⋅u² + k₂⋅u + k₃, whose roots are
   bounded by 2⋅max(|k₁/k₀|, |k₂/k₀|^½, |k₃/k₀|^⅓) (Fujiwara's bound).
   @pre k₀ ≠ 0, and not all of k₁, k₂, k₃ are zero. */
  double RootMagnitudeLowerBound() const {
    const int e0 = FastIlogb(k_[0]);
    int K = std::numeric_limits<int>::min();
    for (int i = 1; i < 4; ++i) {
      if (k_[i] == 0) continue;
      // |kᵢ/k₀| < 2^(Δ + 2), so |kᵢ/k₀|^(1/i) < 2^⌈(Δ + 2) / i⌉.
      const int delta = FastIlogb(k_[i]) - e0 + 2;
      K = std::max(K,
                   static_cast<int>(std::ceil(static_cast<double>(delta) / i)));
    }
    DRAKE_ASSERT(K != std::numeric_limits<int>::min());
    // |u| < 2⋅2ᴷ, so |t| > 2^(-K - 1). That bound can underflow to zero (the
    // smallest root is then too small to represent); clamp it to the smallest
    // positive double so that it remains a usable, non-zero bound.
    return std::max(FastScalbn(1.0, -K - 1),
                    std::numeric_limits<double>::denorm_min());
  }

 private:
  // f(t) = f⋅2ᵐ, T(t) = T⋅2ᵐ, and f'(t) = df_dy⋅2^(m - e).
  struct Scaled {
    double f{};
    double df_dy{};
    double T{};
    int e{};
    int m{};
  };

  static constexpr double kSafeCoeff = 0x1p300;
  static constexpr double kSafeT = 0x1p100;

  // Within these ranges, every term of f and f' at t lies within 2^±900.
  static bool InSafeRange(double v, double bound) {
    return std::abs(v) >= 1 / bound && std::abs(v) <= bound;
  }

  // Returns maxᵢ (log₂|kᵢ| + i⋅e) over the non-zero coefficients.
  int MaxTermExponent(int e) const {
    int m = std::numeric_limits<int>::min();
    for (int i = 0; i < 4; ++i) {
      if (k_[i] != 0) m = std::max(m, FastIlogb(k_[i]) + i * e);
    }
    return m;
  }

  /* Evaluates f in y = t / 2ᵉ (|y| ∈ [1, 2)), with the coefficients kᵢ⋅2ⁱᵉ of
   yⁱ shifted by the common 2⁻ᵐ that makes the largest term ~1. Terms that
   underflow are negligible relative to it. */
  Scaled EvalScaled(double t) const {
    using std::abs;
    Scaled s;
    if (t == 0) {
      // Only k₀ contributes to f(0); f'(0) = k₁.
      if (k_[0] == 0) return s;  // T = 0.
      s.m = FastIlogb(k_[0]);
      s.f = FastScalbn(k_[0], -s.m);
      s.T = abs(s.f);
      s.df_dy = FastScalbn(k_[1], -s.m);
      return s;
    }
    s.e = FastIlogb(t);
    s.m = MaxTermExponent(s.e);
    std::array<double, 4> q;
    for (int i = 0; i < 4; ++i) q[i] = FastScalbn(k_[i], i * s.e - s.m);
    const double y = FastScalbn(t, -s.e);
    const double ay = abs(y);
    s.f = ((q[3] * y + q[2]) * y + q[1]) * y + q[0];
    s.df_dy = (3 * q[3] * y + 2 * q[2]) * y + q[1];
    s.T = ((abs(q[3]) * ay + abs(q[2])) * ay + abs(q[1])) * ay + abs(q[0]);
    return s;
  }

  std::array<double, 4> k_;  // Indexed by power of t.
  bool fast_{true};
};

/* Narrows a bracket [*lo, *hi] of f (on which f is monotonic and changes
 sign) that spans many binades, by bisecting on the exponent (the geometric
 mean) rather than the value. Arithmetic bisection, as in
 DoNewtonWithBisectionFallback(), would need ~log₂(width / root) halvings to
 isolate a root much smaller than the bracket, which can far exceed its
 iteration budget. On return, the bracket spans no more than a factor of
 kMaxSpan (or is [0, x] with x within kMaxSpan of the smallest possible
 root). Returns the root if one is hit exactly, otherwise NaN. */
double NarrowWideBracket(const RelativeCubic& f, double* lo, double* f_lo,
                         double* hi, double* f_hi) {
  using std::abs;
  using std::signbit;
  constexpr double kMaxSpan = 0x1p16;

  // A bracket straddling zero: split at zero first.
  if (*lo < 0 && *hi > 0) {
    const double f0 = f.Eval(0).first;
    if (f0 == 0) return 0.0;
    if (signbit(f0) == signbit(*f_lo)) {
      *lo = 0;
      *f_lo = f0;
    } else {
      *hi = 0;
      *f_hi = f0;
    }
  }

  // Now both endpoints are on the same side of zero (or one is zero).
  const bool lo_is_near = abs(*lo) <= abs(*hi);
  double* near = lo_is_near ? lo : hi;
  double* f_near = lo_is_near ? f_lo : f_hi;
  double* far = lo_is_near ? hi : lo;
  double* f_far = lo_is_near ? f_hi : f_lo;

  // With an endpoint at zero, f(0) ≠ 0 (otherwise the caller would not have
  // bracketed), and no root lies closer to zero than this.
  const double root_lower_bound =
      *near == 0 ? f.RootMagnitudeLowerBound() : 0.0;
  while (*near == 0 ? abs(*far) > kMaxSpan * root_lower_bound
                    : abs(*far) > kMaxSpan * abs(*near)) {
    const double mid =
        *near == 0
            ? std::copysign(root_lower_bound, *far)
            : std::copysign(std::sqrt(abs(*near)) * std::sqrt(abs(*far)), *far);
    const double f_mid = f.Eval(mid).first;
    if (f_mid == 0) return mid;
    if (signbit(f_mid) == signbit(*f_near)) {
      *near = mid;
      *f_near = f_mid;
    } else {
      *far = mid;
      *f_far = f_mid;
    }
  }
  return NaN;
}

/* Returns the root of f within the bracket [t_lower, t_upper], on which f is
 monotonic and changes sign (f_lower and f_upper being f's relative values
 there; see RelativeCubic::Eval()).

 It is kept out of line: inlined, its Newton iteration (itself inlined for
 speed) bloats FindCubicRealRootsInInterval(), measurably slowing the
 common calls that bracket no root at all. */
__attribute__((noinline)) double SolveMonotonicBracket(const RelativeCubic& f,
                                                       double t_lower,
                                                       double f_lower,
                                                       double t_upper,
                                                       double f_upper) {
  using std::abs;
  double root = NarrowWideBracket(f, &t_lower, &f_lower, &t_upper, &f_upper);
  if (std::isnan(root)) {
    /* Solve in y = t / 2ᵖ, where 2ᵖ is the bracket's magnitude, so that
     |y| < 2. This keeps the derivative finite (see Eval()) and the x
     tolerance from underflowing, even for a subnormal bracket. The scaling
     is exact: after narrowing, the bracket's smaller endpoint is either zero
     or within a factor of 2¹⁶ of the larger. */
    const int p = FastIlogb(std::max(abs(t_lower), abs(t_upper)));
    const double y_lower = FastScalbn(t_lower, -p);
    const double y_upper = FastScalbn(t_upper, -p);
    internal::Bracket bracket(y_lower, f_lower, y_upper, f_upper);
    const double y_guess = 0.5 * (y_lower + y_upper);
    // Both tolerances are relative: to the bracket's magnitude, and to f's
    // terms (see Eval()).
    const double y_tolerance = 1e-14 * std::max(abs(y_lower), abs(y_upper));
    const double f_tolerance = 1e-14;
    // The bracket is narrower than 2 and y_tolerance ≥ 1e-14, so bisection
    // alone reaches y_tolerance in ~log₂(2e14) ≈ 48 steps; this budget is
    // never exhausted, and the solver's non-convergence exception is not
    // expected.
    const int max_iterations = 100;
    // DoNewtonWithBisectionFallback() takes the callable as a template
    // parameter, so this lambda's evaluation of f is inlined.
    const double y_root =
        internal::DoNewtonWithBisectionFallback(
            [&f, p](double y) {
              return f.Eval(FastScalbn(y, p), p);
            },
            bracket, y_guess, y_tolerance, f_tolerance, max_iterations)
            .first;
    root = FastScalbn(y_root, p);
  }
  return root;
}

}  // namespace

std::array<double, 3> FindCubicRealRootsInInterval(double a, double b, double c,
                                                   double d, double t_min,
                                                   double t_max) {
  using std::abs;
  using std::isfinite;

  DRAKE_THROW_UNLESS(isfinite(a));
  DRAKE_THROW_UNLESS(isfinite(b));
  DRAKE_THROW_UNLESS(isfinite(c));
  DRAKE_THROW_UNLESS(isfinite(d));
  DRAKE_THROW_UNLESS(isfinite(t_min) && isfinite(t_max) && t_min < t_max);

  std::array<double, 3> interval_roots = {NaN, NaN, NaN};

  // Identically-zero polynomial: every t is a root; none can be enumerated.
  if (a == 0 && b == 0 && c == 0 && d == 0) {
    return interval_roots;
  }

  /* f is evaluated relative to the magnitude of its terms (see
   RelativeCubic), which keeps the evaluation free of overflow and underflow,
   and makes the tolerances below relative. */
  const RelativeCubic f(a, b, c, d);

  /* |f| at or below this threshold at a boundary, relative to the size of f's
   terms near it, is treated as a root there. "Near" is |t| ≤ ρ, where ρ is the
   larger of the boundary's own magnitude and its distance to the nearest other
   boundary: the scale at which the boundary is resolved. (For [0, 1] with no
   interior boundaries, ρ = 1 and the size of the terms is just the largest
   coefficient, so this is an effectively relative tolerance ~1e4·ε.) It is
   what makes the solver conservative for tangential (double-root) contacts:
   an exact double root coincides with a derivative root — one of the
   boundaries — and a *near* double root that never quite crosses zero has no
   sign change for bracketing to find, but leaves |f| tiny at that boundary.
   Reporting the boundary as a root errs toward reporting a root rather than
   missing one. */
  constexpr double kBoundaryRootTol = 1e-12;

  /* Fast exit: where f is provably bounded away from zero over the whole
   interval, no step below can report a root (bracketed, or a boundary
   near-root), so the result is the same. In applications such as continuous
   collision detection, most calls are of this kind, and this cheap test
   (a few multiplies; see IsBoundedAwayFromZero()) skips the derivative's
   roots and the boundary tests altogether. */
  if (f.IsBoundedAwayFromZero(t_min, t_max, kBoundaryRootTol)) {
    return interval_roots;
  }

  /* The boundaries of the monotonic sub-intervals of [t_min, t_max]: the
   interval endpoints plus any derivative roots inside. (NaN derivative roots
   fail both comparisons and are excluded.) FindQuadraticRealRoots() returns
   ascending roots, so `boundary` is ascending by construction. The derivative
   is scaled by ¼ (which doesn't change its roots) so 3a can't overflow. */
  const std::array<double, 2> df_roots =
      FindQuadraticRealRoots(0.75 * a, 0.5 * b, 0.25 * c);
  std::array<double, 4> boundary;
  int num_boundaries = 0;
  boundary[num_boundaries++] = t_min;
  if (df_roots[0] > t_min && df_roots[0] < t_max) {
    boundary[num_boundaries++] = df_roots[0];
  }
  if (df_roots[1] > t_min && df_roots[1] < t_max &&
      df_roots[1] != df_roots[0]) {
    boundary[num_boundaries++] = df_roots[1];
  }
  boundary[num_boundaries++] = t_max;

  int count = 0;
  // Whether each boundary has been reported as a root.
  std::array<bool, 4> boundary_reported = {false, false, false, false};
  for (int i = 0; i < num_boundaries; ++i) {
    double gap = std::numeric_limits<double>::infinity();
    if (i > 0) gap = boundary[i] - boundary[i - 1];
    if (i + 1 < num_boundaries)
      gap = std::min(gap, boundary[i + 1] - boundary[i]);
    const double rho = std::max(abs(boundary[i]), gap);
    if (count < 3 && f.IsNearZero(boundary[i], kBoundaryRootTol, rho)) {
      interval_roots[count++] = boundary[i];
      boundary_reported[i] = true;
    }
  }

  /* Bracket-solve each sub-interval whose endpoint values straddle zero. f is
   monotonic on each sub-interval, so a straddling one holds exactly one root.
   An endpoint with f *exactly* zero is skipped — by monotonicity its interval
   holds no additional root, and the boundary pass above already reported it.
   An endpoint with f tiny-but-nonzero still brackets: its true crossing can
   lie well inside the interval (the derivative vanishes at interior
   boundaries), so the boundary root recorded above is not a substitute. Such
   an interval reports both the (conservative) boundary root and the bracketed
   true root. */
  std::array<double, 3> bracketed = {NaN, NaN, NaN};
  int num_bracketed = 0;
  for (int i = 0; i + 1 < num_boundaries; ++i) {
    const double t_lower = boundary[i];
    const double t_upper = boundary[i + 1];
    const double f_lower = f.Eval(t_lower).first;
    const double f_upper = f.Eval(t_upper).first;
    if (f_lower == 0 || f_upper == 0) continue;
    if (!(std::signbit(f_lower) ^ std::signbit(f_upper))) continue;

    const double root =
        SolveMonotonicBracket(f, t_lower, f_lower, t_upper, f_upper);

    // The solver returns a bracket endpoint outright when f's residual there
    // is within its tolerance; such an endpoint is also near zero by the
    // (looser) boundary test above, and was reported there already.
    if ((root == boundary[i] && boundary_reported[i]) ||
        (root == boundary[i + 1] && boundary_reported[i + 1])) {
      continue;
    }

    if (num_bracketed < 3) {
      bracketed[num_bracketed++] = root;
    }
  }

  // Merge (both sequences are ascending; at most 3 roots survive — a cubic
  // has at most 3 real roots, and any overflow beyond 3 candidates can only
  // come from multiply-reported near-degenerate boundaries, where dropping
  // the largest candidates keeps the earliest roots in the interval).
  if (num_bracketed > 0) {
    std::array<double, 3> merged = {NaN, NaN, NaN};
    int mi = 0, ri = 0, bi = 0;
    while (mi < 3 && (ri < count || bi < num_bracketed)) {
      if (ri < count &&
          (bi >= num_bracketed || interval_roots[ri] <= bracketed[bi])) {
        merged[mi++] = interval_roots[ri++];
      } else {
        merged[mi++] = bracketed[bi++];
      }
    }
    interval_roots = merged;
  }
  return interval_roots;
}

}  // namespace math
}  // namespace drake
