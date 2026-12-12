#include "drake/math/continuous_algebraic_riccati_equation.h"

#include <cmath>
#include <optional>
#include <stdexcept>

#include <fmt/format.h>

#include "drake/common/drake_assert.h"
#include "drake/common/is_approx_equal_abstol.h"
#include "drake/systems/primitives/linear_system_internal.h"

namespace drake {
namespace math {
namespace {

// Byers' matrix-sign iteration scales Z by |det(Z)|^(-1 / Z.rows())
// (Linear Algebra Appl., 85:267–279, 1987). Return the base-2 logarithm of
// that scale, or nullopt if Z is singular.
std::optional<double> CalcLog2Scale(const Eigen::MatrixXd& Z) {
  // Equilibrate the columns by powers of two before LU to reduce the risk
  // of underflow in individual pivots. With D = diag(scales), we have
  // P Z D⁻¹ = L U, so |det(Z)| = det(D) ∏ᵢ |Uᵢᵢ|.
  Eigen::RowVectorXd scales = Z.cwiseAbs().colwise().maxCoeff();
  double log2_det = 0;
  for (double& scale : scales) {
    if (scale == 0.0) {
      return std::nullopt;
    }
    const int exponent = std::ilogb(scale);
    scale = std::ldexp(1.0, exponent);
    log2_det += exponent;
  }
  const Eigen::PartialPivLU<Eigen::MatrixXd> lu(
      (Z.array().rowwise() / scales.array()).matrix());
  for (const double pivot : lu.matrixLU().diagonal()) {
    if (pivot == 0.0) {
      return std::nullopt;
    }
    log2_det += std::log2(std::abs(pivot));
  }
  return -log2_det / Z.rows();
}

}  // namespace

Eigen::MatrixXd ContinuousAlgebraicRiccatiEquation(
    const Eigen::Ref<const Eigen::MatrixXd>& A,
    const Eigen::Ref<const Eigen::MatrixXd>& B,
    const Eigen::Ref<const Eigen::MatrixXd>& Q,
    const Eigen::LLT<Eigen::MatrixXd>& R_cholesky) {
  const Eigen::Index n = B.rows(), m = B.cols();
  DRAKE_DEMAND(A.rows() == n && A.cols() == n);
  DRAKE_DEMAND(Q.rows() == n && Q.cols() == n);
  DRAKE_DEMAND(R_cholesky.matrixL().rows() == m &&
               R_cholesky.matrixL().cols() == m);

  DRAKE_DEMAND(is_approx_equal_abstol(Q, Q.transpose(), 1e-10));

  const auto iteration_error = [](int iteration, const char* cause) {
    return std::runtime_error(fmt::format(
        "ContinuousAlgebraicRiccatiEquation fails at matrix-sign iteration "
        "{}: {}.",
        iteration, cause));
  };

  // The initial matrix-sign iterate is the Hamiltonian H.
  Eigen::MatrixXd Z(2 * n, 2 * n);
  Z << A, B * R_cholesky.solve(B.transpose()), Q, -A.transpose();
  if (!Z.allFinite()) {
    throw iteration_error(0, "non-finite initial Hamiltonian");
  }
  // A stabilizing solution requires H to have no eigenvalues on the imaginary
  // axis. Check for singularity when computing the first scale.
  std::optional<double> log2_scale = CalcLog2Scale(Z);
  if (!log2_scale) {
    throw std::runtime_error(
        "ContinuousAlgebraicRiccatiEquation fails. The Hamiltonian is not "
        "invertible. Either your (A, B) is not stabilizable, or (Q, A) is not "
        "detectable.");
  }
  // Check stabilizability and detectability separately.
  constexpr bool continuous_time = true;
  constexpr std::optional<double> threshold = std::nullopt;
  if (!systems::internal::IsStabilizable(A, B, continuous_time, threshold)) {
    throw std::runtime_error(
        "ContinuousAlgebraicRiccatiEquation fails. The system is not "
        "stabilizable.");
  }
  if (!systems::internal::IsDetectable(A, /* C = */ Q, continuous_time,
                                       threshold)) {
    throw std::runtime_error(
        "ContinuousAlgebraicRiccatiEquation fails. The system is not "
        "detectable.");
  }

  constexpr double kTolerance = 1e-9;
  constexpr int kMaxIterations = 100;
  Eigen::MatrixXd Z_next;
  for (int iteration = 1;; ++iteration) {
    if (!std::isfinite(*log2_scale)) {
      throw iteration_error(iteration, "non-finite LU pivot");
    }
    // Keep the exponent nonpositive so the scale cannot overflow.
    if (*log2_scale < 0) {
      Z *= std::exp2(*log2_scale);
    } else {
      Z /= std::exp2(-*log2_scale);
    }
    if (!Z.allFinite()) {
      throw iteration_error(iteration, "non-finite updated iterate");
    }

    // Invert Z after scaling, when its inverse is less likely to overflow.
    Z_next = 0.5 * Z + 0.5 * Z.inverse();
    if (!Z_next.allFinite()) {
      throw iteration_error(iteration, "non-finite updated iterate");
    }

    // Measure the Newton step from the scaled Z. The unscaled Z and Z_next
    // can both be tiny far from convergence. Normalize large entries
    // individually so that they cannot mask changes in smaller entries.
    const double step_norm =
        (Z_next - Z).cwiseQuotient(Z.cwiseAbs().cwiseMax(1.0)).norm();
    Z.swap(Z_next);
    if (step_norm <= kTolerance || iteration == kMaxIterations) {
      break;
    }
    log2_scale = CalcLog2Scale(Z);
    if (!log2_scale) {
      throw iteration_error(iteration + 1, "singular iterate");
    }
  }

  Eigen::MatrixXd W11 = Z.block(0, 0, n, n);
  Eigen::MatrixXd W12 = Z.block(0, n, n, n);
  Eigen::MatrixXd W21 = Z.block(n, 0, n, n);
  Eigen::MatrixXd W22 = Z.block(n, n, n, n);

  Eigen::MatrixXd lhs(2 * n, n);
  Eigen::MatrixXd rhs(2 * n, n);
  Eigen::MatrixXd eye = Eigen::MatrixXd::Identity(n, n);
  lhs << W12, W22 + eye;
  rhs << W11 + eye, W21;

  Eigen::JacobiSVD<Eigen::MatrixXd> svd(
      lhs, Eigen::ComputeThinU | Eigen::ComputeThinV);

  return svd.solve(rhs);
}

Eigen::MatrixXd ContinuousAlgebraicRiccatiEquation(
    const Eigen::Ref<const Eigen::MatrixXd>& A,
    const Eigen::Ref<const Eigen::MatrixXd>& B,
    const Eigen::Ref<const Eigen::MatrixXd>& Q,
    const Eigen::Ref<const Eigen::MatrixXd>& R) {
  DRAKE_DEMAND(is_approx_equal_abstol(R, R.transpose(), 1e-10));

  Eigen::LLT<Eigen::MatrixXd> R_cholesky(R);
  if (R_cholesky.info() != Eigen::Success)
    throw std::runtime_error("R must be positive definite");
  return ContinuousAlgebraicRiccatiEquation(A, B, Q, R_cholesky);
}

}  // namespace math
}  // namespace drake
