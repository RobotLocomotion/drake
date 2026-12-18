#include "drake/math/real_roots.h"

#include <bit>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include <fmt/format.h>
#include <fmt/ranges.h>
#include <gtest/gtest.h>

namespace drake {
namespace math {
namespace {

using std::isfinite;
using std::isnan;

::testing::AssertionResult AreBothNaN(const std::array<double, 2>& roots) {
  if (isnan(roots[0]) && isnan(roots[1])) {
    return ::testing::AssertionSuccess();
  }
  return ::testing::AssertionFailure()
         << "Expected both NaN, got [" << roots[0] << ", " << roots[1] << "]";
}

constexpr double kTol = std::numeric_limits<double>::epsilon();

GTEST_TEST(FindQuadraticRealRootsTest, DegenerateConstantNonZero) {
  // a = 0, b = 0, c != 0 -> no roots -> both NaN.
  const std::array<double, 2> roots = FindQuadraticRealRoots(0.0, 0.0, 1.0);
  EXPECT_TRUE(AreBothNaN(roots));
}

GTEST_TEST(FindQuadraticRealRootsTest, DegenerateConstantZero) {
  // a = 0, b = 0, c = 0 -> identically zero polynomial. Every point is a
  // root; the implementation cannot enumerate them and returns all NaN.
  const std::array<double, 2> roots = FindQuadraticRealRoots(0.0, 0.0, 0.0);
  EXPECT_TRUE(AreBothNaN(roots));
}

GTEST_TEST(FindQuadraticRealRootsTest, LinearCase) {
  // a = 0, b != 0 -> linear root at -c / b, second is NaN.
  const std::array<double, 2> roots = FindQuadraticRealRoots(0.0, 2.0, -6.0);
  ASSERT_TRUE(isfinite(roots[0]));
  EXPECT_EQ(roots[0], 6.0 / 2.0);
  EXPECT_TRUE(isnan(roots[1]));

  // A zero root is +0.0, regardless of the sign of b.
  for (const double b : {1.0, -1.0}) {
    const std::array<double, 2> zero = FindQuadraticRealRoots(0.0, b, 0.0);
    EXPECT_EQ(zero[0], 0.0);
    EXPECT_FALSE(std::signbit(zero[0]));
    EXPECT_TRUE(isnan(zero[1]));
  }
}

GTEST_TEST(FindQuadraticRealRootsTest, DoubleRootAtZero) {
  // b = 0, c = 0 -> double root at 0.
  const std::array<double, 2> roots = FindQuadraticRealRoots(1.0, 0.0, 0.0);
  EXPECT_EQ(roots[0], 0.0);
  EXPECT_EQ(roots[1], 0.0);
}

GTEST_TEST(FindQuadraticRealRootsTest, NoRealRootsFromBSymmetric) {
  // b = 0, a*c > 0 -> no real roots.
  const std::array<double, 2> roots = FindQuadraticRealRoots(1.0, 0.0, 1.0);
  EXPECT_TRUE(AreBothNaN(roots));
}

GTEST_TEST(FindQuadraticRealRootsTest, SymmetricNonZeroRootsFromBSymmetric) {
  // b = 0, a*c < 0 -> roots are ±sqrt(-c/a), ordered ascending.
  const std::array<double, 2> roots = FindQuadraticRealRoots(1.0, 0.0, -4.0);
  ASSERT_TRUE(isfinite(roots[0]));
  ASSERT_TRUE(isfinite(roots[1]));
  EXPECT_EQ(roots[0], -2.0);
  EXPECT_EQ(roots[1], 2.0);
}

GTEST_TEST(FindQuadraticRealRootsTest, CZeroNegativeFirst) {
  // c = 0 and -b/a < 0 -> {x0, 0}.
  const std::array<double, 2> roots = FindQuadraticRealRoots(1.0, 2.0, 0.0);
  // Polynomial x^2 + 2x = x(x+2) -> roots -2 and 0.
  EXPECT_EQ(roots[0], -2.0);
  EXPECT_EQ(roots[1], 0.0);
}

GTEST_TEST(FindQuadraticRealRootsTest, CZeroPositiveFirst) {
  // c = 0 and -b/a >= 0 -> {0, x0}.
  const std::array<double, 2> roots = FindQuadraticRealRoots(-1.0, 2.0, 0.0);
  // Polynomial -x^2 + 2x = -x(x-2) -> roots 0 and 2.
  EXPECT_EQ(roots[0], 0.0);
  EXPECT_EQ(roots[1], 2.0);
}

GTEST_TEST(FindQuadraticRealRootsTest, GeneralNoRealRoots) {
  // Discriminant < 0.
  const std::array<double, 2> roots = FindQuadraticRealRoots(1.0, 2.0, 5.0);
  EXPECT_TRUE(AreBothNaN(roots));
}

GTEST_TEST(FindQuadraticRealRootsTest, GeneralTwoRealRootsAscendingOrder) {
  //  x^2 - 5x + 6 = 0 -> roots 2 and 3.
  const std::array<double, 2> roots = FindQuadraticRealRoots(1.0, -5.0, 6.0);
  ASSERT_TRUE(isfinite(roots[0]));
  ASSERT_TRUE(isfinite(roots[1]));
  EXPECT_EQ(roots[0], 2.0);
  EXPECT_EQ(roots[1], 3.0);
}

GTEST_TEST(FindQuadraticRealRootsTest, GeneralTwoRealRootsAlreadyInOrder) {
  // x^2 + x - 6 = 0 -> roots -3 and 2. With b > 0, q < 0, so the root q/a is
  // already the smaller one (no swap); the previous test, with b < 0, swaps.
  const std::array<double, 2> roots = FindQuadraticRealRoots(1.0, 1.0, -6.0);
  ASSERT_TRUE(isfinite(roots[0]));
  ASSERT_TRUE(isfinite(roots[1]));
  EXPECT_EQ(roots[0], -3.0);
  EXPECT_EQ(roots[1], 2.0);
}

GTEST_TEST(FindQuadraticRealRootsTest, ScaledCoefficients) {
  /* Scaling every coefficient by the same factor doesn't change the roots,
   even when the factor is so large or small that the discriminant b² - 4ac
   would overflow or underflow if computed directly. Scaling by a power of two
   keeps the coefficients exact. */
  for (const int e : {-1072, -1000, -600, -100, 0, 100, 600, 1000, 1021}) {
    SCOPED_TRACE(fmt::format("s = 2^{}", e));
    const double s = std::ldexp(1.0, e);
    // s⋅(x - 1)(x - 3).
    const std::array<double, 2> roots =
        FindQuadraticRealRoots(s, -4 * s, 3 * s);
    EXPECT_EQ(roots[0], 1.0);
    EXPECT_EQ(roots[1], 3.0);
    // s⋅(x - 1)² has a non-zero repeated root; the discriminant must come out
    // exactly zero.
    const std::array<double, 2> repeated = FindQuadraticRealRoots(s, -2 * s, s);
    EXPECT_EQ(repeated[0], 1.0);
    EXPECT_EQ(repeated[1], 1.0);
    // s⋅(x² + x + 1) has no real roots.
    EXPECT_TRUE(AreBothNaN(FindQuadraticRealRoots(s, s, s)));
  }

  // Non-power-of-two scale factors.
  EXPECT_TRUE(AreBothNaN(FindQuadraticRealRoots(1e-200, 1e-200, 1e-200)));
  const std::array<double, 2> roots =
      FindQuadraticRealRoots(1e200, 2e200, 0.5e200);  // 1e200⋅(x² + 2x + ½).
  EXPECT_NEAR(roots[0], -1 - std::sqrt(0.5), 4 * kTol);
  EXPECT_NEAR(roots[1], -1 + std::sqrt(0.5), 4 * kTol);
}

GTEST_TEST(FindQuadraticRealRootsTest, RootsOfExtremeMagnitude) {
  /* With b = 0, the roots are ±√(-c/a). The ratio -c/a of the original
   coefficients can overflow or underflow even though its square root is
   representable; rescaling x keeps the ratio representable. */
  // x² - 2⁻¹⁰⁶⁰ = 0 (subnormal c) → x = ±2⁻⁵³⁰.
  std::array<double, 2> roots = FindQuadraticRealRoots(1, 0, -0x1p-1060);
  EXPECT_EQ(roots[0], -0x1p-530);
  EXPECT_EQ(roots[1], 0x1p-530);
  // 2⁻¹⁰⁶⁰⋅x² - 1 = 0 (subnormal a) → x = ±2⁵³⁰.
  roots = FindQuadraticRealRoots(0x1p-1060, 0, -1);
  EXPECT_EQ(roots[0], -0x1p530);
  EXPECT_EQ(roots[1], 0x1p530);
  // 1e-170⋅x² - 1e170 = 0 → x = ±1e170.
  roots = FindQuadraticRealRoots(1e-170, 0, -1e170);
  EXPECT_NEAR(roots[0], -1e170, 4 * kTol * 1e170);
  EXPECT_NEAR(roots[1], 1e170, 4 * kTol * 1e170);
}

GTEST_TEST(FindQuadraticRealRootsTest, CoefficientsOfWidelyDifferentMagnitude) {
  /* The ratio between coefficients can be too extreme to survive scaling the
   coefficients alone (which would underflow c to zero here). The roots are
   2ᵉ and (1 + 2⁻²⁰)⋅2ᵉ with e = -800; with a = 2⁶⁰⁰ every coefficient is an
   exact normal double: a = 2⁶⁰⁰, b ≈ -2⁻¹⁹⁹, c ≈ 2⁻¹⁰⁰⁰. */
  const double a = 0x1p600;
  const double r0 = 0x1p-800;
  const double r1 = (1 + 0x1p-20) * 0x1p-800;
  const std::array<double, 2> roots =
      FindQuadraticRealRoots(a, -a * (r0 + r1), a * r0 * r1);
  EXPECT_NEAR(roots[0], r0, 4 * kTol * r0);
  EXPECT_NEAR(roots[1], r1, 4 * kTol * r1);

  /* When b² exceeds 4ac by more than ~2²⁰⁰⁰, even rescaling x can't keep both
   a and c representable alongside b. Then the roots are -c/b and -b/a to full
   precision: 2⁻¹⁰⁷⁰⋅x² + 2⁵¹⁰⋅x + 2⁻⁷⁰ has roots ≈ -2⁻⁵⁸⁰ and ≈ -2¹⁵⁸⁰, and
   only the former is representable. */
  const std::array<double, 2> gap_roots =
      FindQuadraticRealRoots(0x1p-1070, 0x1p510, 0x1p-70);
  EXPECT_EQ(gap_roots[0], -0x1p-580);
  EXPECT_TRUE(isnan(gap_roots[1]));

  // Subnormal coefficients with c = 0: 2⁻¹⁰⁷²⋅(x² - 3x) → {0, 3}.
  const std::array<double, 2> zero_c_roots =
      FindQuadraticRealRoots(0x1p-1072, -3 * 0x1p-1072, 0);
  EXPECT_EQ(zero_c_roots[0], 0.0);
  EXPECT_EQ(zero_c_roots[1], 3.0);
}

GTEST_TEST(FindQuadraticRealRootsTest, RootsBeyondDoubleRangeAreNotReported) {
  // 2⁻¹⁰⁷⁰⋅x + 1 = 0 → x = -2¹⁰⁷⁰, which is not a finite double.
  EXPECT_TRUE(AreBothNaN(FindQuadraticRealRoots(0, 0x1p-1070, 1)));
  // 2⁻¹⁰⁷⁰⋅x² + x - 1 = 0 → x ≈ 1 and x ≈ -2¹⁰⁷⁰.
  std::array<double, 2> roots = FindQuadraticRealRoots(0x1p-1070, 1, -1);
  EXPECT_EQ(roots[0], 1.0);
  EXPECT_TRUE(isnan(roots[1]));
  // 2⁻¹⁰⁷⁰⋅x² + x = 0 → x = 0 and x = -2¹⁰⁷⁰.
  roots = FindQuadraticRealRoots(0x1p-1070, 1, 0);
  EXPECT_EQ(roots[0], 0.0);
  EXPECT_TRUE(isnan(roots[1]));
}

GTEST_TEST(FindQuadraticRealRootsTest, NonFiniteCoefficientsThrows) {
  const double inf = std::numeric_limits<double>::infinity();
  const double NaN = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(FindQuadraticRealRoots(inf, 1.0, 1.0),
               std::runtime_error);  // non-finite a
  EXPECT_THROW(FindQuadraticRealRoots(1.0, inf, 1.0),
               std::runtime_error);  // non-finite b
  EXPECT_THROW(FindQuadraticRealRoots(1.0, 1.0, inf),
               std::runtime_error);  // non-finite c
  EXPECT_THROW(FindQuadraticRealRoots(NaN, 1.0, 1.0),
               std::runtime_error);  // non-finite a
  EXPECT_THROW(FindQuadraticRealRoots(1.0, NaN, 1.0),
               std::runtime_error);  // non-finite b
  EXPECT_THROW(FindQuadraticRealRoots(1.0, 1.0, NaN),
               std::runtime_error);  // non-finite c
}

GTEST_TEST(FindQuadraticRealRootsTest, DistinctNearbyRoots) {
  // Exact factorization: (x + 1)⋅(2²⁷⋅x + 2²⁷ + 1). The exact discriminant is
  // 1, but computing b² and 4ac as separately rounded products gives 0.
  const std::array<double, 2> roots =
      FindQuadraticRealRoots(0x1p27, 0x1p28 + 1, 0x1p27 + 1);
  EXPECT_EQ(roots[0], -1.0 - 0x1p-27);
  EXPECT_EQ(roots[1], -1.0);
}

GTEST_TEST(FindQuadraticRealRootsTest, NegativeSmallDiscriminant) {
  // In exact arithmetic, a⋅c > 1, so the discriminant is negative. Computing
  // b² and 4ac as separately rounded products gives 0 (a repeated root).
  const double a = std::nextafter(1.0, 2.0);
  const double c = std::nextafter(1.0, 0.0);
  EXPECT_TRUE(AreBothNaN(FindQuadraticRealRoots(a, 2.0, c)));
}

GTEST_TEST(FindQuadraticRealRootsTest, DegenerateFiniteRootNearDoubleMax) {
  /* With a or c zero, a root is a single quotient. Here, the correctly rounded
   value of -4/t is finite, even though it is close to overflowing. */
  constexpr double t = 0x1.0000000000001p-1022;
  constexpr double expected = -0x1.ffffffffffffep+1023;
  const std::array<double, 2> linear = FindQuadraticRealRoots(0.0, t, 4.0);
  EXPECT_EQ(linear[0], expected);
  EXPECT_TRUE(isnan(linear[1]));

  const std::array<double, 2> quadratic = FindQuadraticRealRoots(t, 4.0, 0.0);
  EXPECT_EQ(quadratic[0], expected);
  EXPECT_EQ(quadratic[1], 0.0);
}

/* Returns the number of doubles from x to y (0 iff x == y, counting -0.0 and
 0.0 as equal). Unlike a relative tolerance, this is meaningful for subnormal
 values. */
int64_t UlpDistance(double x, double y) {
  const auto ordered = [](double v) {
    const int64_t i = std::bit_cast<int64_t>(v);
    return i >= 0 ? i : std::numeric_limits<int64_t>::min() - i;
  };
  const int64_t ix = ordered(x);
  const int64_t iy = ordered(y);
  return ix > iy ? ix - iy : iy - ix;
}

/* Reports whether `roots` matches the ascending `expected` roots, each to
 within `max_ulps` ulps, with NaN padding after them. */
::testing::AssertionResult RootsMatch(const std::array<double, 3>& roots,
                                      const std::vector<double>& expected,
                                      int64_t max_ulps = 8) {
  for (int i = 0; i < 3; ++i) {
    const bool ok = i < std::ssize(expected)
                        ? isfinite(roots[i]) &&
                              UlpDistance(roots[i], expected[i]) <= max_ulps
                        : isnan(roots[i]);
    if (!ok) {
      return ::testing::AssertionFailure() << fmt::format(
                 "roots = [{:a}, {:a}, {:a}], expected = [{:a}]", roots[0],
                 roots[1], roots[2], fmt::join(expected, ", "));
    }
  }
  return ::testing::AssertionSuccess();
}

/* Builds the coefficients of (x - r0)(x - r1)(x - r2). For suitably chosen
 roots (small integers, scaled by powers of two), the coefficients are exact,
 and so are the expected roots. */
std::array<double, 4> CubicFromRoots(double r0, double r1, double r2) {
  return {1.0, -(r0 + r1 + r2), r0 * r1 + r1 * r2 + r2 * r0, -r0 * r1 * r2};
}

/* Converts a relative tolerance to ulps: a relative error of `rel_tol` spans
 at most this many ulps (the relative spacing of doubles is at least ε/2). */
constexpr int64_t UlpsForRelTol(double rel_tol) {
  return static_cast<int64_t>(rel_tol / (kTol / 2));
}

/* A cubic, an interval, and the roots expected in it (ascending). Unless
 noted, the expected roots are exact, and are required to within a relative
 1e-12. */
struct IntervalCase {
  const char* description;
  double a, b, c, d, t_min, t_max;
  std::vector<double> expected;
  int64_t max_ulps{UlpsForRelTol(1e-12)};
};

/* Returns the IntervalCase for (t - r0)(t - r1)(t - r2) on [t_min, t_max]. */
IntervalCase FromRoots(const char* description, double r0, double r1, double r2,
                       double t_min, double t_max, std::vector<double> expected,
                       int64_t max_ulps = UlpsForRelTol(1e-12)) {
  const auto [a, b, c, d] = CubicFromRoots(r0, r1, r2);
  return {description, a, b, c, d, t_min, t_max, std::move(expected), max_ulps};
}

void CheckIntervalCases(const std::vector<IntervalCase>& cases) {
  for (const auto& [description, a, b, c, d, t_min, t_max, expected, max_ulps] :
       cases) {
    SCOPED_TRACE(description);
    EXPECT_TRUE(
        RootsMatch(FindCubicRealRootsInInterval(a, b, c, d, t_min, t_max),
                   expected, max_ulps));
  }
}

GTEST_TEST(FindCubicRealRootsInIntervalTest, BasicCases) {
  CheckIntervalCases({
      // The interior derivative root splits [0, 1].
      FromRoots("no roots inside; derivative root inside", 2, 3, -1, 0, 1, {}),
      FromRoots("no roots inside; derivative roots above", 2, 3, 4, 0, 1, {}),
      FromRoots("exact root at t_min", 0, 0.5, 2, 0, 1, {0, 0.5}),
      FromRoots("exact root at t_max", 1, 0.25, -3, 0, 1, {0.25, 1}),
      FromRoots("interval of negative values", -1, -2, -3, -4, -0.5,
                {-3, -2, -1}),
      /* Relative to the size of f's terms (~10⁹), these roots are poorly
       conditioned: |f'| is only ~1 at the outer roots. Converging f's relative
       residual to ~1e-14 then leaves those roots with a relative error of
       ~1e-8 (see the header's discussion of accuracy). */
      FromRoots("interval offset far from zero", 1000, 1001, 1002, 999.5,
                1002.5, {1000, 1001, 1002}, UlpsForRelTol(1e-8)),
      /* f is tiny between these nearly coincident roots (~1e-11). Converging
       on f's residual relative to the size of its terms there, rather than in
       absolute terms, still pins down both roots. (The coefficients round, so
       the constructed roots are accurate only to ~1e-12.) */
      FromRoots("near-double root", 1e-3, 1e-3 + 1e-5, 0.5, 0, 1,
                {1e-3, 1e-3 + 1e-5, 0.5}),
  });
}

GTEST_TEST(FindCubicRealRootsInIntervalTest, DegenerateCases) {
  CheckIntervalCases({
      // Every t is a root; none can be enumerated.
      {"identically zero", 0, 0, 0, 0, 0, 1, {}},
      {"non-zero constant", 0, 0, 0, 1, 0, 1, {}},
      {"linear: 2t - 1", 0, 0, 2, -1, 0, 1, {0.5}},
      {"quadratic: (t - 0.25)(t - 0.5)", 0, 1, -0.75, 0.125, 0, 1, {0.25, 0.5}},
  });
}

GTEST_TEST(FindCubicRealRootsInIntervalTest, TangentialRoots) {
  /* A double root has no sign change to bracket, but it coincides with a
   derivative root (a sub-interval boundary) where |f| is (near) zero, so the
   conservative boundary acceptance reports it. The coefficients round, so the
   expected root is only accurate to ~1e-6. */
  CheckIntervalCases({
      {"(t - 0.4)²⋅(t - 2)",
       1,
       -2.8,
       1.76,
       -0.32,
       0,
       1,
       {0.4},
       UlpsForRelTol(1e-6)},
      /* Lifted off the axis, this never crosses zero near 0.4, so there is
       genuinely no real root there. But rounding can easily produce exactly
       this shape from a true tangency, so the solver errs toward reporting
       it. */
      {"(t - 0.4)²⋅(t - 2) - 1e-14",
       1,
       -2.8,
       1.76,
       -0.32 - 1e-14,
       0,
       1,
       {0.4},
       UlpsForRelTol(1e-6)},
  });
}

GTEST_TEST(FindCubicRealRootsInIntervalTest, BoundedAwayFromZero) {
  /* When f is provably bounded away from zero on the interval, the solver
   exits early. These cases exercise both of its tests (a bound on |f - f(0)|,
   and f's Bernstein coefficients), and check that the early exit doesn't
   preempt a near-root that the boundary tests report. */
  CheckIntervalCases({
      // |d| exceeds the sum of the other terms' magnitudes over |t| ≤ 1.
      {"t³ + t + 3", 1, 0, 1, 3, 0, 1, {}},
      {"-(t³ + t + 3) on [-1, 0]", -1, 0, -1, -3, -1, 0, {}},
      /* Here |d| doesn't dominate, but f ≥ 1 on [0, 1]: its Bernstein
       coefficients there are all at least 1. */
      {"t² - 3t + 3", 0, 1, -3, 3, 0, 1, {}},
      {"-(t² - 3t + 3)", 0, -1, 3, -3, 0, 1, {}},
      {"(t - 10)² - 3(t - 10) + 3 on [10, 11]", 0, 1, -23, 133, 10, 11, {}},
      /* f doesn't vanish on the interval, but |f| at an endpoint is within
       the boundary tolerance, so that endpoint is reported as a near-root.
       The early exit must leave these alone. */
      {"t + 1e-13", 0, 0, 1, 1e-13, 0, 1, {0}},
      {"-t - 1e-13", 0, 0, -1, -1e-13, 0, 1, {0}},
      {"1 + 1e-13 - t", 0, 0, -1, 1 + 1e-13, 0, 1, {1}},
      {"t³ + 1e-13 on [0, 2]", 1, 0, 0, 1e-13, 0, 2, {0}},
  });
}

GTEST_TEST(FindCubicRealRootsInIntervalTest, RootsAtAnyScale) {
  /* Substituting t = s⋅u scales every root, and the interval, by s; the
   solver's tolerances are relative, so the results scale with them. Use
   (t - s)(t - 2s)(t - 3s) on [0, 4s] for power-of-two s, whose coefficients
   are exact. */
  for (int e = -300; e <= 300; e += 50) {
    SCOPED_TRACE(fmt::format("s = 2^{}", e));
    const double s = std::ldexp(1.0, e);
    CheckIntervalCases(
        {FromRoots("", s, 2 * s, 3 * s, 0, 4 * s, {s, 2 * s, 3 * s})});
  }
}

GTEST_TEST(FindCubicRealRootsInIntervalTest, ExtremeMagnitudes) {
  const double r = std::ldexp(1.0, -1040);
  const double s = std::ldexp(1.0, -1070);
  CheckIntervalCases({
      // t = ∛(1e320) ≈ 4.64e106. Normalizing the coefficients would underflow
      // the leading one to zero.
      {"1e-160⋅t³ - 1e160",
       1e-160,
       0,
       0,
       -1e160,
       1e106,
       1e107,
       {std::cbrt(1e160) / std::cbrt(1e-160)}},
      /* Roots that are tiny relative to the interval. Bisecting the bracket
       [0, 1e300] by value would take ~1000 halvings to isolate them; the
       solver narrows such brackets by exponent first. */
      FromRoots("wide interval", 2, 3, 4, 0, 1e300, {2, 3, 4}),
      /* At the scale of this interval (equivalently, t³ - 8⋅10⁻⁶⁰⁰ on [0, 1]),
       |f(0)| = 8 is negligible relative to f's terms, so t = 0 is also
       reported as a (conservative) near-root. */
      {"t³ - 8 on a wide interval", 1, 0, 0, -8, 0, 1e200, {0, 2}},
      // Subnormal roots are found to within the spacing of the subnormal
      // doubles.
      {"t⋅(t - 2⁻¹⁰⁴⁰)", 0, 1, -r, 0, 0, 1, {0, r}, 1},
      {"t + 2⁻¹⁰⁷⁰", 0, 0, 1, s, -1, 1, {-s}, 1},
  });
}

GTEST_TEST(FindCubicRealRootsInIntervalTest, Regressions) {
  CheckIntervalCases({
      /* The root at -1e-600 underflows, and is reported as zero (-0 or 0,
       which are equal). The bracket narrowing once looped forever on these
       inputs. */
      {"1e300⋅t + 1e-300", 0, 0, 1e300, 1e-300, -1, 1, {0}, 0},
      {"1e300⋅t - 1e-300", 0, 0, 1e300, -1e-300, 0, 1, {0}, 0},
      /* A root 2⁻⁴⁸ inside t_max = 1 leaves |f(1)| so small that 1 is both a
       boundary near-root and, within the bracket solver's residual tolerance,
       the bracketed root. It must be reported once, not twice. */
      FromRoots("boundary root reported once", 0.5, 3.0,
                1 - std::ldexp(1.0, -48), 0, 1, {0.5, 1}),
  });
}

GTEST_TEST(FindCubicRealRootsInIntervalTest, InvalidInputsThrow) {
  const double inf = std::numeric_limits<double>::infinity();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (const double bad : {inf, -inf, nan}) {
    for (int i = 0; i < 6; ++i) {
      std::array<double, 6> args{1, 1, 1, 1, 0, 1};
      args[i] = bad;
      const auto [a, b, c, d, t_min, t_max] = args;
      EXPECT_THROW(FindCubicRealRootsInInterval(a, b, c, d, t_min, t_max),
                   std::exception);
    }
  }
  // t_min >= t_max.
  EXPECT_THROW(FindCubicRealRootsInInterval(1, 1, 1, 1, 1, 1), std::exception);
  EXPECT_THROW(FindCubicRealRootsInInterval(1, 1, 1, 1, 2, 1), std::exception);
}

}  // namespace
}  // namespace math
}  // namespace drake
