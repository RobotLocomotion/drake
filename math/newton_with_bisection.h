#pragma once

#include <cmath>
#include <tuple>
#include <utility>

#include "drake/common/drake_assert.h"
#include "drake/common/drake_copyable.h"
#include "drake/common/drake_throw.h"

namespace drake {
namespace math {
namespace internal {

// Class to represent an interval [x_lower, x_upper] within which we know there
// is a root. For a continuous function f(x) we know there is a root within the
// given interval if sign(f(x_lower)) != sign(f(x_upper)).
class Bracket {
 public:
  DRAKE_DEFAULT_COPY_AND_MOVE_AND_ASSIGN(Bracket);

  // Constructs a valid bracket [x_lower, x_upper].
  // Assuming the function is continuous, validity is verified by checking that
  // sign(f_lower) != sign(f_upper).
  Bracket(double x_lower, double f_lower, double x_upper, double f_upper)
      : x_lower_(x_lower),
        f_lower_(f_lower),
        x_upper_(x_upper),
        f_upper_(f_upper) {
    DRAKE_DEMAND(x_lower < x_upper);
    DRAKE_DEMAND(has_different_sign(f_lower, f_upper));
  }

  // Returns `true` if x is inside the bracket.
  bool inside(double x) { return x_lower_ <= x && x <= x_upper_; }

  // Updates `this` bracket to [x, x_upper()] if sign(f) == sign(f_lower) or to
  // [x_lower(), x] if sign(f) == sign(f_upper)
  void Update(double x, double f) {
    if (has_different_sign(f, f_upper_)) {
      x_lower_ = x;
      f_lower_ = f;
    } else {
      x_upper_ = x;
      f_upper_ = f;
    }
  }

  double x_lower() const { return x_lower_; }
  double x_upper() const { return x_upper_; }
  double f_lower() const { return f_lower_; }
  double f_upper() const { return f_upper_; }

 private:
  // Helper that returns true if sign(a) == sign(b).
  static bool has_different_sign(double a, double b) {
    return std::signbit(a) ^ std::signbit(b);
  }
  double x_lower_{};
  double f_lower_{};
  double x_upper_{};
  double f_upper_{};
};

// Out-of-line helpers for DoNewtonWithBisectionFallback(), so that this header
// needn't format messages: debug-build logging of each iterate and step, and
// the exception that reports a failure to converge.
void LogNewtonWithBisectionIterate(double x, double x_lower, double x_upper,
                                   double dx, double f, double df);
void LogNewtonWithBisectionStep(const char* step, int num_evaluations);
[[noreturn]] void ThrowNewtonWithBisectionNotConverged(double abs_dx,
                                                       double x_lower,
                                                       double x_upper, double x,
                                                       double f);

/*
  Uses a Newton-Raphson method to compute a root of `function` within the
  bracket [x_lower, x_upper].

  This method returns successfully when either:
    1. the difference between the previous iterate xᵏ and the next iteration
       xᵏ⁺¹ is below the absolute tolerance `x_tolerance`, i.e. when |xᵏ⁺¹ -
       xᵏ| < x_tolerance or,
    2. the value of `function` at iterate xᵏ is within absolute tolerance
       `f_tolerance`, i.e. |f(xᵏ)| < f_tolerance.

  This method iteratively shrinks the bracket containing the root. Moreover, it
  switches to bisection whenever a Newton iterate falls outside the bracket or
  when Newton's method is slow. Using this procedure, this method is guaranteed
  to find a root (which might not be unique) within [x_lower, x_upper], with
  accuracy given by `abs_tolerance`. This guarantee is only true for continuous
  functions (discontinuous derivatives are allowed).

  TODO(amcastro-tri): Consider exploring the secant method instead of bisection.

  @param function Function f(x). It returns the pair (value, derivative) at x.
  It is a template parameter (any callable, including a std::function) so
  that calls to it can be inlined.
  @param bracket Search bracket.
  @param x_guess Initial guess for the root.
  @param x_tolerance Absolute tolerance for the root, with the same units as the
  function argument x. The user is responsible for providing tolerances that are
  attainable in practice when we consider round-off errors.
  @param f_tolerance Absolute tolerance for the function value, with the same
  units as `function`. The user is responsible for providing tolerances that are
  attainable in practice when we consider round-off errors.
  @param max_interations Maximum number of iterations the solver is allowed to
  take.

  @returns the pair (root, number_of_evaluations)
  @throws std::exception if convergence is not attained in `max_iterations`.

  @pre `function` is a C⁰ function.
  @pre x_lower <= x_upper
  @pre x_guess is in bracket.
  @pre x_tolerance > 0
  @pre f_tolerance > 0
  @pre max_iterations > 0
*/
template <typename Function>
std::pair<double, int> DoNewtonWithBisectionFallback(
    const Function& function, Bracket bracket, double x_guess,
    double x_tolerance, double f_tolerance, int max_iterations) {
  using std::abs;
  using std::swap;
  // Pre-conditions on the bracket.
  DRAKE_THROW_UNLESS(bracket.inside(x_guess));

  // Pre-conditions on the algorithm's parameters.
  DRAKE_THROW_UNLESS(x_tolerance > 0);
  DRAKE_THROW_UNLESS(f_tolerance > 0);
  DRAKE_THROW_UNLESS(max_iterations > 0);

  if (abs(bracket.f_lower()) < f_tolerance)
    return std::make_pair(bracket.x_lower(), 0);

  if (abs(bracket.f_upper()) < f_tolerance)
    return std::make_pair(bracket.x_upper(), 0);

  double root = x_guess;  // Initialize to user supplied guess.
  double minus_dx = bracket.x_lower() - bracket.x_upper();
  double minus_dx_previous = minus_dx;
  double f{NAN}, df{NAN};  // Initialize with garbage.

  // Helper to perform a bisection update. It returns the pair (root, -dx).
  auto do_bisection = [&bracket]() {
    const double dx_negative = 0.5 * (bracket.x_lower() - bracket.x_upper());
    // N.B. This way of updating the root will lead to root == x_lower if
    // the value of minus_dx is insignificant compared to x_lower when using
    // floating point precision.
    const double x = bracket.x_lower() - dx_negative;
    return std::make_pair(x, dx_negative);
  };

  // Helper to perform a Newton update. It returns the pair (root, -dx).
  auto do_newton = [&f, &df, &root]() {
    const double dx_negative = f / df;
    double x = root;
    // N.B. x will not change if dx_negative is negligible within machine
    // precision.
    x -= dx_negative;
    return std::make_pair(x, dx_negative);
  };

  for (int num_evaluations = 1; num_evaluations <= max_iterations;
       ++num_evaluations) {
    // The one evaluation per iteration.
    std::tie(f, df) = function(root);

    // Update the bracket around root to guarantee that there exist a root
    // within the interval [x_lower, x_upper].
    bracket.Update(root, f);

#ifndef NDEBUG
    LogNewtonWithBisectionIterate(root, bracket.x_lower(), bracket.x_upper(),
                                  -minus_dx, f, df);
#endif

    // Exit if f(root) is close to zero.
    if (abs(f) < f_tolerance) return std::make_pair(root, num_evaluations);

    // N.B. This check is based on the check used within method rtsafe from
    // Numerical Recipes.
    // N.B. One way to think about this: if we assume 0 ≈ |fᵏ| << |fᵏ⁻¹| and
    // f'ᵏ⁻¹ ≈ f'ᵏ (this would be the case when Newton is converging
    // quadratically), then we can estimate fᵏ⁻¹ from values at the last
    // iteration as fᵏ⁻¹ ≈ fᵏ + dxᵏ⁻¹⋅f'ᵏ⁻¹ ≈ dxᵏ⁻¹⋅f'ᵏ. Therefore the
    // inequality below is an approximation for |2⋅fᵏ| > |fᵏ⁻¹|. That is, we use
    // Newton's method when |fᵏ| < |fᵏ⁻¹|/2. Otherwise we use bisection which
    // guarantees convergence, though linearly.
    const bool newton_is_slow = 2.0 * abs(f) > abs(minus_dx_previous * df);

    minus_dx_previous = minus_dx;
    if (newton_is_slow) {
      std::tie(root, minus_dx) = do_bisection();
#ifndef NDEBUG
      LogNewtonWithBisectionStep("Bisect", num_evaluations);
#endif
    } else {
      std::tie(root, minus_dx) = do_newton();
      if (bracket.inside(root)) {
#ifndef NDEBUG
        LogNewtonWithBisectionStep("Newton", num_evaluations);
#endif
      } else {
        std::tie(root, minus_dx) = do_bisection();
#ifndef NDEBUG
        LogNewtonWithBisectionStep("Bisect", num_evaluations);
#endif
      }
    }

    // No need for additional evaluations if the root is within tolerance.
    if (abs(minus_dx) < x_tolerance)
      return std::make_pair(root, num_evaluations);
  }

  // If here, then DoNewtonWithBisectionFallback did not converge.
  // This will happen for instance when the maximum number of iterations is too
  // small.
  ThrowNewtonWithBisectionNotConverged(abs(minus_dx), bracket.x_lower(),
                                       bracket.x_upper(), root, f);
}

}  // namespace internal
}  // namespace math
}  // namespace drake
