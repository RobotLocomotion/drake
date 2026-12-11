#include "drake/math/discrete_lyapunov_equation.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <limits>
#include <stdexcept>

#include <Eigen/LU>
#include <Eigen/QR>

#include "drake/common/drake_assert.h"
#include "drake/common/is_approx_equal_abstol.h"

namespace drake {
namespace math {

using Eigen::Matrix2d;
using Eigen::MatrixXd;
using Eigen::VectorXcd;

namespace {
const double kTolerance = 5 * std::numeric_limits<double>::epsilon();
bool is_zero(double x, double eps = 1e-10) {
  return std::fabs(x) < eps;
}
// TODO(weiqiao.han): figure out what the tolerance ε ought to be.
}  // namespace

MatrixXd RealDiscreteLyapunovEquation(const Eigen::Ref<const MatrixXd>& A,
                                      const Eigen::Ref<const MatrixXd>& Q) {
  if (A.rows() != A.cols() || Q.rows() != Q.cols() || A.rows() != Q.rows()) {
    throw std::runtime_error(
        "RealDiscreteLyapunovEquation(): A and Q must be square and of equal "
        "size!");
  }
  DRAKE_DEMAND(is_approx_equal_abstol(Q, Q.transpose(), 1e-10));

  VectorXcd eig_val{A.eigenvalues()};
  for (int i = 0; i < eig_val.size(); ++i) {
    if (is_zero(eig_val(i).imag()) &&
        (is_zero(eig_val(i).real() - 1) || is_zero(eig_val(i).real() + 1))) {
      throw std::runtime_error(
          "RealDiscreteLyapunovEquation(): Solution is not unique!");
    }
    for (int j = i + 1; j < eig_val.size(); ++j) {
      std::complex<double> eig_prod = eig_val(i) * eig_val(j);
      if (is_zero(eig_prod.real() - 1) && is_zero(eig_prod.imag())) {
        throw std::runtime_error(
            "RealDiscreteLyapunovEquation(): Solution is not unique!");
      }
    }
  }

  // The cases where A is 1-by-1 or 2-by-2 are caught as we have an efficient
  // methods at hand to solve these without the use of Schur factorization.
  if (static_cast<int>(A.cols()) == 1)
    return internal::Solve1By1RealDiscreteLyapunovEquation(A, Q);
  if (static_cast<int>(A.cols()) == 2) {
    // Reducing Q to upper triangular form.
    MatrixXd Q_upper{Q};
    Q_upper(1, 0) = NAN;
    return internal::Solve2By2RealDiscreteLyapunovEquation(A, Q_upper);
  }

  // Transform into reduced form S' * X̅ * S - X̅ = -Q̅, where A = U*S*U', X =
  // U*X̅*U', Q = U*Q̅*U', U is the unitary matrix, and S the reduced form.
  Eigen::RealSchur<MatrixXd> schur(A);
  const MatrixXd U{schur.matrixU()};
  MatrixXd S{schur.matrixT()};

  if (schur.info() != Eigen::Success) {
    throw std::runtime_error(
        "RealDiscreteLyapunovEquation(): Schur factorization failed.");
  }
  // Reduce the symmetric Q̅ to its upper triangular form Q̅_ᵤₚₚₑᵣ.
  MatrixXd Q_bar_upper{MatrixXd::Constant(Q.rows(), Q.cols(), NAN)};
  Q_bar_upper.triangularView<Eigen::Upper>() = U.transpose() * Q * U;
  // This transformation is not in adherence to [2]! In keeping with the
  // routine, the transformation should be U.transpose()*X*U, however this is
  // a typo! See [1] for references!
  return (U *
          internal::SolveReducedRealDiscreteLyapunovEquation(S, Q_bar_upper) *
          U.transpose());
}

namespace internal {

using Eigen::Matrix3d;
using Eigen::Vector3d;
using Eigen::VectorXd;

Vector1d Solve1By1RealDiscreteLyapunovEquation(
    const Eigen::Ref<const Vector1d>& A, const Eigen::Ref<const Vector1d>& Q) {
  return Vector1d(-Q(0) / (A(0) * A(0) - 1));
}

Matrix2d Solve2By2RealDiscreteLyapunovEquation(
    const Eigen::Ref<const Matrix2d>& A, const Eigen::Ref<const Matrix2d>& Q) {
  DRAKE_DEMAND(std::isnan(Q(1, 0)));
  // Rewrite AᵀXA - X + Q = 0 (case where A,Q are 2-by-2) into linear set A_vec
  // *vec(X) = -vec(Q) and solve for X.
  Matrix3d A_vec;
  A_vec << A(0, 0) * A(0, 0) - 1, 2 * A(0, 0) * A(1, 0), A(1, 0) * A(1, 0),
      A(0, 0) * A(0, 1), A(0, 0) * A(1, 1) + A(0, 1) * A(1, 0) - 1,
      A(1, 0) * A(1, 1), A(0, 1) * A(0, 1), 2 * A(0, 1) * A(1, 1),
      A(1, 1) * A(1, 1) - 1;
  const Vector3d Q_vec(-Q(0, 0), -Q(0, 1), -Q(1, 1));

  // See https://eigen.tuxfamily.org/dox/group__TutorialLinearAlgebra.html for
  // quick overview of possible solver algorithms.
  // ColPivHouseholderQR is accurate and fast for small systems.
  const Vector3d x{A_vec.colPivHouseholderQr().solve(Q_vec)};
  Matrix2d X;
  X << x(0), x(1), x(1), x(2);

  return X;
}

namespace {

// Represents mantissa * 2^exponent. The separate exponent lets finite
// products and partial sums cancel even outside the range of a double.
struct ScaledSum {
  double mantissa{};
  int exponent{};

  void Add(double term_mantissa, int term_exponent) {
    if (term_mantissa == 0) return;
    const int common =
        mantissa == 0 ? term_exponent : std::max(exponent, term_exponent);
    const double total = std::ldexp(mantissa, exponent - common) +
                         std::ldexp(term_mantissa, term_exponent - common);
    int adjustment;
    mantissa = std::frexp(total, &adjustment);
    exponent = mantissa == 0 ? 0 : common + adjustment;
  }
};

// Retry only a block whose ordinary residual overflowed. Keep the final RHS
// representable through the local solve, even when C - known exceeds DBL_MAX.
int CalcScaledResidual(const Eigen::Ref<const MatrixXd>& S_1,
                       const Eigen::Ref<const MatrixXd>& s_11,
                       const Eigen::Ref<const MatrixXd>& C, const MatrixXd& X,
                       int i, int p, Matrix2d* R) {
  const int n = s_11.rows();
  if (!S_1.block(0, i, i, p).allFinite() || !s_11.allFinite() ||
      !C.middleRows(i, p).allFinite() || !X.topRows(i).allFinite()) {
    return 0;
  }
  ScaledSum sums[2][2];
  int shift = 0;
  for (int row = 0; row < p; ++row) {
    for (int col = 0; col < n; ++col) {
      ScaledSum& sum = sums[row][col];
      for (int j = 0; j < i; ++j) {
        for (int k = 0; k < n; ++k) {
          int ea, eb, ex;
          const double a = std::frexp(S_1(j, i + row), &ea);
          const double b = std::frexp(s_11(k, col), &eb);
          const double x = std::frexp(X(j, k), &ex);
          sum.Add(-(a * b) * x, ea + eb + ex);
        }
      }
      int ec;
      const double c = std::frexp(C(i + row, col), &ec);
      sum.Add(c, ec);
      // Leave three bits of headroom for elimination on at most four rows.
      shift =
          std::max(shift, sum.exponent -
                              (std::numeric_limits<double>::max_exponent - 3));
    }
  }
  for (int row = 0; row < p; ++row) {
    for (int col = 0; col < n; ++col) {
      const ScaledSum& sum = sums[row][col];
      (*R)(row, col) = std::ldexp(sum.mantissa, sum.exponent - shift);
    }
  }
  return shift;
}

}  // namespace

// Solves S₁ᵀ X s₁₁ - X = C, where S₁ is upper quasi-triangular and s₁₁ is
// 1-by-1 or 2-by-2. Since S₁ᵀ is lower quasi-triangular, block row i of X
// depends only on rows 0..i-1, so the block rows are determined in order.
// This block traversal is mirrored in SolveTransposedSylvester; only the
// residual update and the local operator differ. Keep the two in sync.
MatrixXd SolveTransposedDiscreteSylvester(
    const Eigen::Ref<const MatrixXd>& S_1,
    const Eigen::Ref<const MatrixXd>& s_11,
    const Eigen::Ref<const MatrixXd>& C) {
  const int q{static_cast<int>(S_1.rows())};
  const int n{static_cast<int>(s_11.rows())};
  DRAKE_DEMAND(S_1.cols() == q);
  DRAKE_DEMAND(s_11.cols() == n);
  DRAKE_DEMAND(C.rows() == q);
  DRAKE_DEMAND(C.cols() == n);
  DRAKE_DEMAND(n <= 2);
  MatrixXd X(q, n);
  int i{0};
  while (i < q) {
    // Eigen's RealSchur stores a 1-by-1 block with an exact zero
    // subdiagonal and a 2-by-2 block with a structural nonzero subdiagonal.
    // Use that structure instead of a tolerance, which can split a genuine
    // block when its entries span many scales.
    const bool is_2x2{(i + 1 < q) && (S_1(i + 1, i) != 0.0)};
    const int p{is_2x2 ? 2 : 1};
    Matrix2d B = Matrix2d::Zero();
    B.topLeftCorner(p, p) = S_1.block(i, i, p, p).transpose();
    Matrix2d R = Matrix2d::Zero();
    R.topLeftCorner(p, n) = C.middleRows(i, p);
    if (i > 0) {
      for (int row = 0; row < p; ++row) {
        for (int col = 0; col < n; ++col) {
          double known = 0;
          for (int j = 0; j < i; ++j) {
            for (int k = 0; k < n; ++k) {
              const double coefficient = S_1(j, i + row) * s_11(k, col);
              known += coefficient * X(j, k);
            }
          }
          R(row, col) -= known;
        }
      }
    }
    const int rhs_shift =
        R.allFinite() ? 0 : CalcScaledResidual(S_1, s_11, C, X, i, p, &R);
    // Vectorize B X_i s₁₁ - X_i = R with column-major ordering:
    // (s₁₁ᵀ ⊗ B - I) vec(X_i) = vec(R).
    const int d{p * n};
    Eigen::Matrix4d M = Eigen::Matrix4d::Zero();
    for (int col = 0; col < n; ++col) {
      for (int row = 0; row < p; ++row) {
        const int r{col * p + row};
        for (int k = 0; k < n; ++k) {
          for (int l = 0; l < p; ++l) {
            M(r, k * p + l) += s_11(k, col) * B(row, l);
          }
        }
        M(r, r) -= 1.0;
      }
    }
    Eigen::Vector4d rhs = Eigen::Vector4d::Zero();
    for (int col = 0; col < n; ++col) {
      for (int row = 0; row < p; ++row) rhs(col * p + row) = R(row, col);
    }
    Eigen::Vector4d x = Eigen::Vector4d::Zero();
    // The local operator is nonsingular. A rank cutoff can discard a small
    // pivot that is necessary for the solution.
    x.head(d) = M.topLeftCorner(d, d).partialPivLu().solve(rhs.head(d));
    if (rhs_shift != 0) {
      for (int j = 0; j < d; ++j) x(j) = std::ldexp(x(j), rhs_shift);
    }
    for (int col = 0; col < n; ++col) {
      for (int row = 0; row < p; ++row) X(i + row, col) = x(col * p + row);
    }
    i += p;
  }
  return X;
}

MatrixXd SolveReducedRealDiscreteLyapunovEquation(
    const Eigen::Ref<const MatrixXd>& S,
    const Eigen::Ref<const MatrixXd>& Q_bar) {
  const int m{static_cast<int>(S.rows())};
  if (m == 1) return Solve1By1RealDiscreteLyapunovEquation(S, Q_bar);
  if (m == 2) return Solve2By2RealDiscreteLyapunovEquation(S, Q_bar);
  // Notation & partition adapted from SB03MD:
  //
  //
  //    S = [s₁₁    s']   Q̅ = [q̅₁₁   q̅']   X̅ = [x̅₁₁    x̅']
  //        [0      S₁] ,     [q̅     Q₁] ,     [x̅      X₁]
  //
  // where s₁₁ is a 1-by-1 or 2-by-2 matrix.
  //
  //    s₁₁'x̅₁₁s₁₁ - x̅₁₁ = -q̅₁₁                                      (4.1)
  //
  //    S₁'x̅s₁₁ - x̅      = -q̅₁₁ - sx̅₁₁s₁₁                            (4.2)
  //
  //    S₁'X₁S₁ - X₁     = -Q₁ - sx̅₁₁s' - [s(S₁'x̅)' + (S₁'x̅)s']      (4.3)

  int n{1};  // n equals the size of the n-by-n block in the left-upper
             // corner of S.
  // Check if the top block of S is 1-by-1 or 2-by-2.
  if (std::abs(S(1, 0)) > kTolerance * S.norm()) {
    n = 2;
  }
  // TODO(FischerGundlach) Reserve memory and pass it to recursive function
  // calls.
  const MatrixXd s_11{S.topLeftCorner(n, n)};
  const MatrixXd s{S.transpose().bottomLeftCorner(m - n, n)};
  const MatrixXd S_1{S.bottomRightCorner(m - n, m - n)};
  const MatrixXd q_bar_11{Q_bar.topLeftCorner(n, n)};
  const MatrixXd q_bar{Q_bar.transpose().bottomLeftCorner(m - n, n)};
  const MatrixXd Q_1{Q_bar.bottomRightCorner(m - n, m - n)};

  MatrixXd x_bar_11(n, n);
  if (n == 1) {
    // solving equation 4.1
    x_bar_11 << Solve1By1RealDiscreteLyapunovEquation(s_11, q_bar_11);
  } else {
    // solving equation 4.1
    x_bar_11 << Solve2By2RealDiscreteLyapunovEquation(s_11, q_bar_11);
  }
  // solving equation 4.2: S₁'x̅s₁₁ - x̅ = -q̅₁₁ - sx̅₁₁s₁₁
  const MatrixXd rhs{-q_bar - s * x_bar_11 * s_11};
  const MatrixXd x_bar = SolveTransposedDiscreteSylvester(S_1, s_11, rhs);

  // Set up equation 4.3
  const Eigen::MatrixXd temp_summand{s * (S_1.transpose() * x_bar).transpose()};
  // Since Q₁ is only a upper triangular matrix, with NAN in the lower part,
  // Q_NEW_ᵤₚₚₑᵣ is so as well.
  const Eigen::MatrixXd Q_new_upper{Q_1 + s * x_bar_11 * s.transpose() +
                                    temp_summand + temp_summand.transpose()};
  // The solution is found recursively.
  MatrixXd X_bar(S.cols(), S.rows());
  X_bar << x_bar_11, x_bar.transpose(), x_bar,
      SolveReducedRealDiscreteLyapunovEquation(S_1, Q_new_upper);

  return X_bar;
}

}  // namespace internal
}  // namespace math
}  // namespace drake
