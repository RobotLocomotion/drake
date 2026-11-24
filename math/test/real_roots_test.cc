#include "drake/math/real_roots.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <limits>
#include <stdexcept>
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
uint64_t UlpDistance(double x, double y) {
  const auto ordered = [](double v) {
    const int64_t i = std::bit_cast<int64_t>(v);
    return i >= 0 ? i : std::numeric_limits<int64_t>::min() - i;
  };
  const int64_t ix = ordered(x);
  const int64_t iy = ordered(y);
  // The distance can exceed the largest int64_t (e.g., for values of opposite
  // sign), but always fits in uint64_t.
  const auto [lo, hi] = std::minmax(ix, iy);
  return static_cast<uint64_t>(hi) - static_cast<uint64_t>(lo);
}

GTEST_TEST(RealRootsTestHelpers, UlpDistance) {
  EXPECT_EQ(UlpDistance(1.0, 1.0), 0u);
  EXPECT_EQ(UlpDistance(1.0, std::nextafter(1.0, 2.0)), 1u);
  EXPECT_EQ(UlpDistance(-0.0, 0.0), 0u);
  EXPECT_EQ(UlpDistance(-2.0, 2.0), uint64_t{1} << 63);
  EXPECT_EQ(UlpDistance(2.0, -2.0), uint64_t{1} << 63);
}

/* Reports whether `roots` matches the ascending `expected` roots, each to
 within `max_ulps` ulps, with NaN padding after them. */
::testing::AssertionResult RootsMatch(const std::array<double, 3>& roots,
                                      const std::vector<double>& expected,
                                      uint64_t max_ulps = 8) {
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

/* A cubic's coefficients and its expected (ascending, finite) roots. */
struct CubicCase {
  const char* description;
  double a, b, c, d;
  std::vector<double> expected;
};

void CheckCubicCases(const std::vector<CubicCase>& cases) {
  for (const auto& [description, a, b, c, d, expected] : cases) {
    SCOPED_TRACE(description);
    EXPECT_TRUE(RootsMatch(FindCubicRealRoots(a, b, c, d), expected));
  }
}

GTEST_TEST(FindCubicRealRootsTest, DegenerateCases) {
  CheckCubicCases({
      {"non-zero constant", 0, 0, 0, 1, {}},
      // Every x is a root; none can be enumerated.
      {"identically zero", 0, 0, 0, 0, {}},
      {"linear: 2x - 6", 0, 0, 2, -6, {3}},
      {"quadratic: x² - 5x + 6", 0, 1, -5, 6, {2, 3}},
      // d = 0: a root at zero plus the roots of the quadratic a⋅x² + b⋅x + c.
      {"x⋅(x² + x + 1)", 1, 1, 1, 0, {0}},
      {"x⋅(x² - 5x + 6)", 1, -5, 6, 0, {0, 2, 3}},
  });
}

GTEST_TEST(FindCubicRealRootsTest, ClosedFormCases) {
  CheckCubicCases({
      // The expected root is correctly rounded.
      {"one real root: x³ - x + 1", 1, 0, -1, 1, {-0x1.5320b74eca44bp+0}},
      {"double root: (x - 1)²⋅(x - 2)", 1, -4, 5, -2, {1, 1, 2}},
  });
}

GTEST_TEST(FindCubicRealRootsTest, NearlyRepeatedRoots) {
  /* When two roots are close or repeated, the closed form's discriminant is
   the small difference of large quantities, and its rounding can change the
   number of real roots, in either direction. Each of these cubics has exact
   coefficients, so its number of real roots is well defined. */
  const double r = 1 + 0x1p-14;
  const auto [a, b, c, d] = CubicFromRoots(1, r, 10000);
  constexpr double e = 0x1p-46;
  CheckCubicCases({
      {"two close simple roots", a, b, c, d, {1, r, 10000}},
      // The isolated root is the smallest.
      {"double root: (x + 3)²⋅(x - 2)", 1, 4, -3, -18, {-3, -3, 2}},
      // The isolated root is the largest.
      {"double root: (x - 1)²⋅(x + 3)", 1, 1, -5, 3, {-3, 1, 1}},
      // (x - 8)⋅((x - 5)² + e) has just one real root.
      {"nearby complex pair", 1, -18, 105 + e, -200 - 8 * e, {8}},
      // (x - 2)⋅((x - 5)² + e) has just one real root, the smallest.
      {"nearby complex pair beyond the real root",
       1,
       -12,
       45 + e,
       -50 - 2 * e,
       {2}},
      /* Deflating in double precision by an isolated root that is only
       accurate to a few ulps (here, -1) perturbs the quotient enough to lose
       the double root. */
      {"exact double root lost by rounded deflation",
       1,
       13,
       48,
       36,
       {-6, -6, -1}},
      /* With b = 1 - δ, δ = 2⁻⁵³, the discriminant is -32δ + 13δ² - 4δ³ < 0,
       but the quotient by the isolated root (which rounds to 1) rounds to
       (x + 1)², a real double root. */
      {"complex pair invented by rounded deflation",
       1,
       0x1.fffffffffffffp-1,
       -1,
       -1,
       {1}},
      {"triple root: (x - 2)³", 1, -6, 12, -8, {2, 2, 2}},
  });

  // The same, at scales beyond the solver's internal rescaling of x.
  for (const double s : {0x1p-200, 0x1p200}) {
    SCOPED_TRACE(fmt::format("s = {}", s));
    const auto [as, bs, cs, ds] = CubicFromRoots(-3 * s, -3 * s, 2 * s);
    EXPECT_TRUE(RootsMatch(FindCubicRealRoots(as, bs, cs, ds),
                           {-3 * s, -3 * s, 2 * s}));
    const auto [at, bt, ct, dt] = CubicFromRoots(-s, -s, -s);
    EXPECT_TRUE(RootsMatch(FindCubicRealRoots(at, bt, ct, dt), {-s, -s, -s}));
  }

  /* A distinct pair this close (2⁻⁴⁰ apart, with exact coefficients) is still
   reported as two real roots, but only to roughly √ε accuracy, since
   rounding in the deflated quotient is comparable to its discriminant. */
  {
    const double r1 = 1 + 0x1p-40;
    const auto [a1, b1, c1, d1] = CubicFromRoots(1, r1, 3);
    EXPECT_TRUE(RootsMatch(FindCubicRealRoots(a1, b1, c1, d1), {1, r1, 3},
                           uint64_t{1} << 28));
  }
}

GTEST_TEST(FindCubicRealRootsTest, SoleRootNearTripleRoot) {
  /* Each of these has exactly one real root, near a triple root at 1. That
   root can be far (relative to ε) from 1, e.g., 1 - ∛δ for (x - 1)³ + δ, and
   evaluating the cubic in double precision can't resolve it. The tolerance
   is deliberately loose; it detects reporting the triple-root limit. */
  for (const double delta : {-0x1p-52, 0x1p-53}) {
    SCOPED_TRACE(fmt::format("delta = {:a}", delta));
    const auto roots = FindCubicRealRoots(1, -3, 3, -1 + delta);
    EXPECT_NEAR(roots[0], 1 - std::cbrt(delta), 1e-8);
    EXPECT_TRUE(isnan(roots[1]));
    EXPECT_TRUE(isnan(roots[2]));
  }
  // (x - 1 + h)⋅((x - 1)² - h⋅(x - 1) + 2h²). The quadratic's discriminant is
  // -7h², so only 1 - h is real. All coefficients are exact.
  constexpr double h = 0x1p-16;
  const auto roots =
      FindCubicRealRoots(1, -3, 3 + h * h, -1 - h * h + 2 * h * h * h);
  EXPECT_NEAR(roots[0], 1 - h, 1e-8);
  EXPECT_TRUE(isnan(roots[1]));
  EXPECT_TRUE(isnan(roots[2]));
}

GTEST_TEST(FindCubicRealRootsTest, SoleRootNearTripleRootFullAccuracy) {
  /* Perturbed triple roots whose single real root the closed form classifies
   with confidence, but evaluates with cancellation, and which polishing in
   double precision can't resolve (beyond roughly ∛ε). The expected roots are
   correctly rounded (computed with exact rational arithmetic). */
  CheckCubicCases({
      {"near (x - 4)³",
       1,
       -0x1.8p+3,
       0x1.8000002p+5,
       -0x1.0000003ffffffp+6,
       {0x1.ffffff8000002p+1}},
      {"near (x - 2⁴⁰)³",
       1,
       -0x1.8p+41,
       0x1.80000001ffffdp+81,
       -0x1.00000004p+120,
       {0x1.000017f298d04p+40}},
      {"near (x - 15⋅2⁻⁴⁰)³",
       0x1.0000000000002p+0,
       -0x1.68p-35,
       0x1.51800004p-71,
       -0x1.a5e0000fp-109,
       {0x1.dffff9688938cp-37}},
  });
}

GTEST_TEST(FindCubicRealRootsTest, ThreeRealRootsFullAccuracy) {
  /* Three distinct real roots whose values the closed form (polished in
   double precision) gets wrong by thousands of ulps or more, because they are
   ill-conditioned or close together. The expected roots are correctly
   rounded, as certified by CGAL's exact algebraic kernel. */
  CheckCubicCases({
      {"three roots between 9 and 9.4",
       1,
       -0x1.bae4464d45b6ap+4,
       0x1.febfdf30c6782p+7,
       -0x1.889e5b76246edp+9,
       {0x1.213169e2574e8p+3, 0x1.27d602473edc0p+3, 0x1.2cc12070f542cp+3}},
      // Deflation collapses this pair into a repeated value.
      {"collapsed close pair near -27",
       1,
       0x1.6000000000001p+4,
       -0x1.f38p+9,
       -0x1.6c8p+14,
       {-0x1.b00000383dda2p+4, -0x1.afffffc7c225ep+4, 0x1p+5}},
      // The pair's initial estimates are too far apart for the true roots to
      // lie within half their distance of each estimate.
      {"close pair near -24",
       0x1.fffffffffffffp-1,
       1,
       -0x1.a4p+10,
       -0x1.a7p+14,
       {-0x1.800000277784dp+4, -0x1.7fffffd8887b4p+4, 0x1.78p+5}},
  });
}

GTEST_TEST(FindCubicRealRootsTest, ThreeClusteredRealRoots) {
  for (int n = 1; n <= 25; ++n) {
    SCOPED_TRACE(fmt::format("n = {}", n));
    const double h = std::ldexp(1.0, -n);
    // (x - 1)⋅((x - 1)² - h²): exact coefficients and three distinct real
    // roots {1 - h, 1, 1 + h}.
    const auto roots = FindCubicRealRoots(1, -3, 3 - h * h, -1 + h * h);
    for (const double root : roots) EXPECT_TRUE(isfinite(root));
  }
}

GTEST_TEST(FindCubicRealRootsTest, IntegerRepeatedRootCounts) {
  int omitted_pairs = 0;
  int cases = 0;
  for (int r = -100; r <= 100; ++r) {
    for (int s = -100; s <= 100; ++s) {
      if (r == 0 || s == 0 || r == s) continue;
      ++cases;
      // (x - r)²⋅(x - s), with exact integer coefficients.
      const auto roots =
          FindCubicRealRoots(1, -(2 * r + s), r * r + 2 * r * s, -r * r * s);
      if (!isfinite(roots[0]) || !isfinite(roots[1]) || !isfinite(roots[2])) {
        ++omitted_pairs;
      }
    }
  }
  EXPECT_EQ(cases, 39800);
  EXPECT_EQ(omitted_pairs, 0);
}

GTEST_TEST(FindCubicRealRootsTest, TripleRootPolishingDoesNotJump) {
  // (61x + 145)³ has the triple root -145/61. The tolerance is loose; it
  // detects gross displacement by an unguarded polishing step.
  const auto roots = FindCubicRealRoots(226981, 1618635, 3847575, 3048625);
  for (const double root : roots) {
    ASSERT_TRUE(isfinite(root));
    EXPECT_NEAR(root, -145.0 / 61.0, 1e-3);
  }
}

GTEST_TEST(FindCubicRealRootsTest, ExactRationalRepeatedRoots) {
  for (int n = 1; n <= 50; ++n) {
    for (int m = -50; m <= 50; ++m) {
      if (m == 0) continue;
      for (const int q : {m - 1, m, m + 1}) {
        // (n⋅x - m)²⋅(n⋅x - q), including triple roots when q == m. Every
        // coefficient is an exactly represented integer.
        const double a = n * n * n;
        const double b = -n * n * (q + 2 * m);
        const double c = n * m * (2 * q + m);
        const double d = -m * m * q;
        std::vector<double> expected{static_cast<double>(m) / n,
                                     static_cast<double>(m) / n,
                                     static_cast<double>(q) / n};
        std::sort(expected.begin(), expected.end());
        for (const int e : {-40, 0, 40}) {
          SCOPED_TRACE(fmt::format("n={}, m={}, q={}, scale=2^{}", n, m, q, e));
          const auto roots =
              FindCubicRealRoots(std::ldexp(a, e), std::ldexp(b, e),
                                 std::ldexp(c, e), std::ldexp(d, e));
          for (int i = 0; i < 3; ++i) {
            ASSERT_TRUE(isfinite(roots[i]));
            // Allow ample error for the conditioning of repeated roots.
            EXPECT_NEAR(roots[i], expected[i],
                        1e-6 * std::max(1.0, std::abs(expected[i])));
          }
        }
      }
    }
  }
}

GTEST_TEST(FindCubicRealRootsTest, ThreeClusteredRootsKeepAccurateValues) {
  /* Small perturbations of the triple root (x - 1)³ in which the ε terms sum
   to zero, so that x = 1 stays an exact root, beside two distinct real roots
   within 5e-8 of it. Rounding collapses such a cluster; re-estimating it as a
   pair (ignoring the third root), or an unguarded polishing step, can then
   place a root far away (e.g., near 0.26 or 1.13). The expected roots are
   correctly rounded (certified by CGAL's exact algebraic kernel). */
  constexpr double e = 0x1p-52;
  CheckCubicCases({
      {"(1 - ε)x³ - (3 + 2ε)x² + (3 - 2ε)x - (1 - 5ε)",
       1 - e,
       -3 - 2 * e,
       3 - 2 * e,
       -1 + 5 * e,
       {0x1.fffffe8000005p-1, 1, 0x1.000000c000003p+0}},
      {"(1 - 49ε)x³ - (3 - 104ε)x² + (3 - 66ε)x - (1 - 11ε)",
       1 - 49 * e,
       -3 + 104 * e,
       3 - 66 * e,
       -1 + 11 * e,
       {0x1.fffffee1c888fp-1, 1, 0x1.0000008f1bbe3p+0}},
      // (x - 1)((1 - ε)x² - (2 + ε)x + (1 - ε)): an unguarded Halley step
      // moved the exact root 1 to 1.2.
      {"(1 - ε)x³ - 3x² + 3x - (1 - ε)",
       1 - e,
       -3,
       3,
       -1 + e,
       {0x1.ffffff224c28fp-1, 1, 0x1.0000006ed9ebcp+0}},
  });
}

GTEST_TEST(FindCubicRealRootsTest, RepeatedLargestRoot) {
  /* The largest root is a double root, at which the cubic's derivative
   vanishes. A Newton step from an already accurate estimate of it can land
   far away. */
  for (const double s : {1.0, 0x1p70, 0x1p-70}) {
    SCOPED_TRACE(fmt::format("s = {}", s));
    const auto [a, b, c, d] = CubicFromRoots(-4 * s, -4 * s, 3 * s);
    EXPECT_TRUE(
        RootsMatch(FindCubicRealRoots(a, b, c, d), {-4 * s, -4 * s, 3 * s}));
  }
}

GTEST_TEST(FindCubicRealRootsTest, TinyLeadingCoefficient) {
  /* A leading coefficient that is tiny relative to the others means one huge
   root (≈ -1/a) alongside moderate ones. The closed-form formulas alone lose
   or fabricate the moderate roots here. All three roots must be reported.

   The roots of a⋅x³ + x² - 5x + 6 approach 2 and 3 (the roots of the
   quadratic) as a → 0, shifted by O(a): 2 + 8a and 3 - 27a to first order.
   The huge root is ≈ -1/a - 5, since the roots sum to -1/a. For these values
   of a, the second-order corrections are far below double precision. */
  for (const double a : {1e-12, 1e-18, 1e-30, 1e-100, 1e-300}) {
    SCOPED_TRACE(fmt::format("a = {}", a));
    EXPECT_TRUE(RootsMatch(FindCubicRealRoots(a, 1.0, -5.0, 6.0),
                           {-1 / a - 5, 2 + 8 * a, 3 - 27 * a}));
  }
}

GTEST_TEST(FindCubicRealRootsTest, RootsAtAnyScale) {
  /* The roots of a cubic don't depend on the scale of x: substituting x = s⋅y
   scales every root by s. Construct cubics with exact roots {R⋅s, 2s, 3s}
   for power-of-two s, so the coefficients are exact.

   With R = 1, the roots are of the same magnitude; with R = -2³⁰ there is one
   root ~10⁹ times larger than the others (as with a tiny leading
   coefficient). Scales beyond 2^±64 exercise the solver's internal rescaling
   of x. */
  for (const double R : {1.0, -0x1p30}) {
    for (int e = -200; e <= 200; e += 20) {
      const double s = std::ldexp(1.0, e);
      SCOPED_TRACE(fmt::format("R = {}, s = 2^{}", R, e));
      const auto [a, b, c, d] = CubicFromRoots(R * s, 2 * s, 3 * s);
      std::vector<double> expected{R * s, 2 * s, 3 * s};
      std::sort(expected.begin(), expected.end());
      EXPECT_TRUE(RootsMatch(FindCubicRealRoots(a, b, c, d), expected));
    }
  }
}

GTEST_TEST(FindCubicRealRootsTest, RootsOfVariedMagnitude) {
  // Cubics built by CubicFromRoots() have exact coefficients.
  const auto from_roots = [](const char* description, double r0, double r1,
                             double r2) {
    const auto [a, b, c, d] = CubicFromRoots(r0, r1, r2);
    return CubicCase{description, a, b, c, d, {r0, r1, r2}};
  };
  constexpr double kBig = 0x1p20;
  CheckCubicCases({
      from_roots("one tiny root beside moderate ones", 0x1p-30, 1, 2),
      // Deflating by the largest root leaves a quadratic whose own roots are
      // widely separated. (2^±25 keeps every coefficient exact.)
      from_roots("three widely separated magnitudes", 0x1p-25, 1, 0x1p25),
      // With b = 0 the two large roots have nearly equal magnitude and
      // opposite sign, so the deflated quadratic has a large root too.
      from_roots("two large roots of opposite sign", -kBig, 1, kBig - 1),
      {"single tiny real root: x³ + 2⁻⁶⁰⁰", 1, 0, 0, 0x1p-600, {-0x1p-200}},
      {"single huge real root: 2⁻⁶⁰⁰⋅x³ - 1", 0x1p-600, 0, 0, -1, {0x1p200}},
  });
}

GTEST_TEST(FindCubicRealRootsTest, CoefficientsOfWidelyDifferentMagnitude) {
  /* The ratio between coefficients can be too extreme to survive normalizing
   the coefficients alone (which would underflow the smaller ones to zero),
   even though the roots are representable. */
  CheckCubicCases({
      {"1e-170⋅x³ - 1e170",
       1e-170,
       0,
       0,
       -1e170,
       {std::cbrt(1e170) / std::cbrt(1e-170)}},
      // The roots are ≈ -1e170 and ≈ ±1e85 (the corrections are far below
      // double precision).
      {"1e-170⋅x³ + x² - 1e170", 1e-170, 1, 0, -1e170, {-1e170, -1e85, 1e85}},
      /* x²⋅(x + 1) = 2⁻¹⁹⁰⁰ → x ≈ -1 and x ≈ ±2⁻⁹⁵⁰. The largest root is ~1,
       so the cubic needs no rescaling of x, but normalizing its coefficients
       would still underflow d (which determines the small roots) to zero. */
      {"2¹⁰⁰⁰⋅(x³ + x²) - 2⁻⁹⁰⁰",
       0x1p1000,
       0x1p1000,
       0,
       -0x1p-900,
       {-1, -0x1p-950, 0x1p-950}},
  });
}

GTEST_TEST(FindCubicRealRootsTest, SubnormalCoefficients) {
  constexpr double s = 0x1p-1072;
  const double r = std::sqrt(0x1p-1010 / 3);
  CheckCubicCases({
      {"2⁻¹⁰⁷²⋅(x - 1)(x - 2)(x - 3), all coefficients subnormal",
       s,
       -6 * s,
       11 * s,
       -6 * s,
       {1, 2, 3}},
      /* x²⋅(x + 3) = 2⁻¹⁰¹⁰: the roots are ≈ -3 and ≈ ±√(2⁻¹⁰¹⁰ / 3). Deflating
       by -3 puts the quotient's constant term in the subnormal range, where it
       has only a few significant bits, so the small roots must be polished
       back to full precision against the cubic itself. */
      {"2⁻⁶⁰⋅x²⋅(x + 3) - 2⁻¹⁰⁷⁰",
       0x1p-60,
       3 * 0x1p-60,
       0,
       -0x1p-1070,
       {-3, -r, r}},
  });
}

GTEST_TEST(FindCubicRealRootsTest, DeflationThreshold) {
  /* When the largest root is much larger than the smallest, the solver stops
   trusting the closed-form formulas for the smaller roots and instead deflates
   by the largest root. Sweep the spread across that switch (from 2⁴ to 2²⁴,
   spanning the ~10⁴ threshold) and require full accuracy on both sides.

   The roots are {r0, r1, R}: small moderate roots of varied sign and shape,
   and a large root R = ±k⋅2ʲ with small odd k. These are all exact
   binary fractions with few significant bits, so the coefficients, and
   therefore the expected roots, are exact. */
  for (int j = 4; j <= 24; ++j) {
    for (const double r0 : {1.0, -1.0}) {
      for (const double r1 : {3.0, -3.0, 1.5, -0.75}) {
        for (const double sign : {1.0, -1.0}) {
          for (const double k : {1.0, 3.0, 5.0, 7.0}) {
            const double R = sign * k * std::ldexp(1.0, j);
            SCOPED_TRACE(fmt::format("roots = {}, {}, {}", r0, r1, R));
            const auto [a, b, c, d] = CubicFromRoots(r0, r1, R);
            std::vector<double> expected{r0, r1, R};
            std::sort(expected.begin(), expected.end());
            EXPECT_TRUE(RootsMatch(FindCubicRealRoots(a, b, c, d), expected));
          }
        }
      }
    }
  }
}

/* The expected roots in the remaining tests that aren't exact by construction
 are correctly rounded values certified offline in exact rational arithmetic
 (bisection over the doubles on the exact sign of the cubic). Most of the
 cubics were found by fuzzing earlier versions of FindCubicRealRoots(), with
 coefficients each zero with probability 0.1 and otherwise ±m⋅2ᵉ, with
 m ~ U[1, 2) and e ~ U[-1074, 1023] or U[-60, 60] (equally likely). */

GTEST_TEST(FindCubicRealRootsTest, TinyRealRootBesideLargeComplexPair) {
  /* Each cubic here has a single real root that is tiny compared to the
   modulus of its complex pair. Deflating by that root would divide by a tiny
   (or underflowed) value, so the solver instead estimates the root as -d/c
   and polishes it against the cubic itself. */
  CheckCubicCases({
      // The complex pair has modulus ≈ 2¹⁰⁰.
      {"x³ + 2²⁰⁰⋅x + 2⁻⁸⁰⁰", 1, 0, 0x1p200, 0x1p-800, {-0x1p-1000}},
      // The exact root 2⁻⁹ beside a complex pair of modulus 1. The estimate
      // -d/c is off by a relative ~2⁻⁸, so a single polishing step does not
      // reach full precision.
      {"(x - 2⁻⁹)⋅(x² + 1.875⋅x + 1)",
       1,
       1.875 - 0x1p-9,
       1 - 1.875 * 0x1p-9,
       -0x1p-9,
       {0x1p-9}},
      {"fuzzed: subnormal root",
       -0x1.b1891a683758cp+21,
       0x1.5fb447d018919p-949,
       -0x1.67760ea326078p-38,
       0x0.00000000000dep-1022,
       {0x0.027869ca92c1fp-1022}},
      {"fuzzed: subnormal root, x rescaled",
       0x1.71caeb008bdd9p+749,
       0x1.24ddd86f0c4c8p-32,
       0x1.0cb45b85b1426p+5,
       0x0.00000000fa536p-1022,
       {-0x0.000000000773fp-1022}},
  });
}

GTEST_TEST(FindCubicRealRootsTest, HugeRootBesideTinyRoots) {
  /* Each cubic here has a huge root X and smaller ones (or a complex pair) so
   tiny that, deflating by X, the textbook quotient a⋅x² + q1⋅x + q0 with
   q0 = -d/X underflows (often to zero), collapsing the small roots to zero or
   inventing a spurious root at zero. CalcDeflatedRoots() avoids that. */
  CheckCubicCases({
      // The small roots, of 2⁸⁰⁰⋅x² - 2⁻²⁰⁰⋅x - 2⁻¹⁰⁰⁰ ≈ 0, are ≈ ±2⁻⁹⁰⁰.
      // Here q0 = 2⁻¹⁸⁰⁰ underflows to zero.
      {"x³ + 2⁸⁰⁰⋅x² - 2⁻²⁰⁰⋅x - 2⁻¹⁰⁰⁰",
       1,
       0x1p800,
       -0x1p-200,
       -0x1p-1000,
       {-0x1p800, -0x1p-900, 0x1p-900}},
      {"fuzzed: small roots collapse to zero",
       -0x1.f6342d94993e8p+71,
       -0x1.e0757807bcde2p+936,
       -0x1.cbf8851e22114p-805,
       0x1.edc9540b10b11p-924,
       {-0x1.e9d4b457c6e4bp+864, -0x1.0386be2288760p-930,
        0x1.0386be2288760p-930}},
      {"fuzzed: spurious roots at zero",
       1,
       -0x1.9daa76b4a4f58p+736,
       0x1.eca3cb83f4eb0p-796,
       -0x1.125e8af95865bp-424,
       {0x1.9daa76b4a4f58p+736}},
  });
}

GTEST_TEST(FindCubicRealRootsTest, LargeRootBesideUnrepresentableRoot) {
  /* Each cubic here has a root X whose magnitude exceeds the largest finite
   double, so it is not reported. Dropping the cubic term perturbs each other
   root r by a relative ~|r/X|, which is large for a root near the largest
   finite double, so such a root must be polished against the full cubic. */
  CheckCubicCases({
      // The huge root is ≈ -1e309.
      {"subnormal a: 1e-309⋅x³ + x² - 5x + 6", 1e-309, 1, -5, 6, {2, 3}},
      // Dropping the cubic term gives 2¹⁰²²/1.125.
      {"roots ≈ {1, 2¹⁰²², 2¹⁰²⁵}",
       0x0.2p-1022,
       -0x1.2p+0,
       0x1p+1022,
       -0x1p+1022,
       {0x1p+0, 0x1p+1022}},
      {"roots ≈ {-2¹⁰²⁶, 1/3, 2¹⁰²⁰}",
       0x0.1p-1022,
       0x1.f8p-1,
       -0x1p+1020,
       0x1.5555555555555p+1018,
       {0x1.5555555555555p-2, 0x1p+1020}},
      /* Dropping the cubic term would put the negative root's estimate near
       -2¹⁰²⁴, which overflows before polishing could recover it. */
      {"roots ≈ {-2¹⁰²³, 1, 2¹⁰²⁴}",
       0x1p-1024,
       -0.5,
       -0x1p1023,
       0x1p1023,
       {-0x1p1023, 1}},
  });
}

GTEST_TEST(FindCubicRealRootsTest, CoefficientsNearLargestDouble) {
  /* With coefficients near the largest finite double, forming the deflated
   quadratic (see CalcDeflatedRoots()) can overflow even though the roots are
   moderate. */
  CheckCubicCases({
      {"roots ≈ {-15000, 1, 1.5}",
       0x1.bf67e5b7f093bp+1008,
       0x1.998b44e14db1dp+1022,
       -0x1.fffeb074a771cp+1023,
       0x1.33358f343528fp+1023,
       {-0x1.d4cp+13, 0x1.ffffffffffffep-1, 0x1.8000000000002p+0}},
  });
}

GTEST_TEST(FindCubicRealRootsTest, NonFiniteCoefficientsThrows) {
  for (const double bad : {std::numeric_limits<double>::infinity(),
                           std::numeric_limits<double>::quiet_NaN()}) {
    for (int i = 0; i < 4; ++i) {
      std::array<double, 4> coeffs{1.0, 1.0, 1.0, 1.0};
      coeffs[i] = bad;
      const auto [a, b, c, d] = coeffs;
      EXPECT_THROW(FindCubicRealRoots(a, b, c, d), std::exception);
    }
  }
}

}  // namespace
}  // namespace math
}  // namespace drake
