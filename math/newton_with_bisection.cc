#include "drake/math/newton_with_bisection.h"

#include <stdexcept>

#include "drake/common/fmt.h"
#include "drake/common/text_logging.h"

namespace drake {
namespace math {
namespace internal {

#ifndef NDEBUG
// Called only in debug builds (see the header).
void LogNewtonWithBisectionIterate(double x, double x_lower, double x_upper,
                                   double dx, double f, double df) {
  DRAKE_LOGGER_DEBUG(
      "x = {:10.4g}. [x_lower, x_upper] = [{:10.4g}, "
      "{:10.4g}]. dx = {:10.4g}. f = {:10.4g}. dfdx = {:10.4g}.",
      x, x_lower, x_upper, dx, f, df);
}

void LogNewtonWithBisectionStep(const char* step, int num_evaluations) {
  DRAKE_LOGGER_DEBUG("{}. k = {:d}.", step, num_evaluations);
}
#endif

void ThrowNewtonWithBisectionNotConverged(double abs_dx, double x_lower,
                                          double x_upper, double x, double f) {
  throw std::runtime_error(
      fmt::format("NewtonWithBisectionFallback did not converge.\n"
                  "|dx| = {}. x_lower = {}. x_upper = {}. x = {}. f = {}.",
                  abs_dx, x_lower, x_upper, x, f));
}

}  // namespace internal
}  // namespace math
}  // namespace drake
