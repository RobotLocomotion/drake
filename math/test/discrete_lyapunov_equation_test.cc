#include "drake/math/discrete_lyapunov_equation.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

#include <Eigen/Core>
#include <Eigen/LU>
#include <gtest/gtest.h>

#include "drake/common/test_utilities/eigen_matrix_compare.h"
#include "drake/common/test_utilities/expect_no_throw.h"

namespace drake {
namespace math {
namespace {

const double kEps = std::numeric_limits<double>::epsilon();

using Eigen::MatrixXd;

// Dense reference for S₁ᵀ X s₁₁ - X = C.
MatrixXd SolveTransposedDiscreteSylvesterDenseReference(
    const Eigen::Ref<const MatrixXd>& S_1,
    const Eigen::Ref<const MatrixXd>& s_11,
    const Eigen::Ref<const MatrixXd>& C) {
  const int q = S_1.rows();
  const int n = s_11.rows();
  MatrixXd M = MatrixXd::Zero(q * n, q * n);
  Eigen::VectorXd rhs(q * n);
  for (int col = 0; col < n; ++col) {
    for (int row = 0; row < q; ++row) {
      const int r = col * q + row;
      for (int k = 0; k < n; ++k) {
        for (int l = 0; l < q; ++l) {
          M(r, k * q + l) += S_1(l, row) * s_11(k, col);
        }
      }
      M(r, r) -= 1.0;
      rhs(r) = C(row, col);
    }
  }
  const Eigen::VectorXd x = M.fullPivLu().solve(rhs);
  MatrixXd X(q, n);
  for (int col = 0; col < n; ++col) {
    for (int row = 0; row < q; ++row) {
      X(row, col) = x(col * q + row);
    }
  }
  return X;
}

void ExpectTransposedDiscreteSylvesterSolution(const MatrixXd& S_1,
                                               const MatrixXd& s_11,
                                               const MatrixXd& C,
                                               double tolerance) {
  const MatrixXd X = internal::SolveTransposedDiscreteSylvester(S_1, s_11, C);
  const MatrixXd X_ref =
      SolveTransposedDiscreteSylvesterDenseReference(S_1, s_11, C);
  EXPECT_LT((X - X_ref).norm(), tolerance * std::max(1.0, X.norm()));
}

// Dense reference for Aᵀ X A - X = -Q.
MatrixXd SolveDenseDiscreteLyapunovReference(const MatrixXd& A,
                                             const MatrixXd& Q) {
  const int n = A.rows();
  MatrixXd M = MatrixXd::Zero(n * n, n * n);
  Eigen::VectorXd rhs(n * n);
  for (int col = 0; col < n; ++col) {
    for (int row = 0; row < n; ++row) {
      const int r = col * n + row;
      for (int l = 0; l < n; ++l) {
        for (int k = 0; k < n; ++k) {
          M(r, k * n + l) += A(l, row) * A(k, col);
        }
      }
      M(r, r) -= 1.0;
      rhs(r) = -Q(row, col);
    }
  }
  const Eigen::VectorXd x = M.fullPivLu().solve(rhs);
  MatrixXd X(n, n);
  for (int col = 0; col < n; ++col) {
    for (int row = 0; row < n; ++row) {
      X(row, col) = x(col * n + row);
    }
  }
  return X;
}

const double kTolerance = 5 * std::numeric_limits<double>::epsilon();

void SolveRealLyapunovEquationAndVerify(const Eigen::Ref<const MatrixXd>& A,
                                        const Eigen::Ref<const MatrixXd>& Q,
                                        double symmetry_tol = 0) {
  MatrixXd X{RealDiscreteLyapunovEquation(A, Q)};
  // Check that X is symmetric.
  EXPECT_TRUE(CompareMatrices(X, X.transpose(), symmetry_tol,
                              MatrixCompareType::absolute));
  // Check that X is the solution to the discrete time ARE.
  EXPECT_TRUE(CompareMatrices(A.transpose() * X * A - X, -Q,
                              5 * kTolerance * Q.norm(),
                              MatrixCompareType::absolute));
}

GTEST_TEST(RealDiscreteLyapunovEquation, ThrowInvalidSizedMatricesTest) {
  // This tests if the exceptions are thrown for invalidly sized matrices. A and
  // Q need to be square and of same size.
  const int n{1}, m{2};

  // non-square A
  MatrixXd A1(n, m);
  A1 << 1, 1;
  MatrixXd Q1(m, m);
  Q1 << 1, 1, 1, 1;

  // non-square Q
  MatrixXd A2(m, m);
  A2 << 1, 1, 1, 1;
  MatrixXd Q2(n, m);
  Q2 << 1, 1;

  // not-same sized
  MatrixXd A3(m, m);
  A3 << 1, 1, 1, 1;
  MatrixXd Q3(n, n);
  Q3 << 1;

  std::vector<MatrixXd> As{A1, A2, A3};
  std::vector<MatrixXd> Qs{Q1, Q2, Q3};

  for (int i = 0; i < static_cast<int>(As.size()); ++i) {
    EXPECT_ANY_THROW(RealDiscreteLyapunovEquation(As[i], Qs[i]));
  }
}

GTEST_TEST(RealDiscreteLyapunovEquation, ThrowEigenValuesATest) {
  // Given the Eigenvalues of @param A as lambda_1, ..., lambda_n, then the
  // solution is unique if and only if lambda_i * lambda_j != 1 for all  i, j.
  // (see Barraud, A.Y., "A numerical algorithm to solve AᵀXA - X = Q," IEEE®
  // Trans. Auto. Contr., AC-22, pp. 883-885, 1977.)
  // This tests if an exception is thrown if the eigenvalues violate this
  // requirement.
  const int n{3};
  // pair of eigenvalues that multiplies to 1
  MatrixXd A1(n, n);
  A1 << 1, 0, 0, 0, 1, 0, 0, 0, 1;
  // pairs of eigenvalues that multiply to ±i, i.e should not throw
  MatrixXd A2(n, n);
  A2 << 0.5, 0, 0, 0, 0, 2.0, 0, -2.0, 0;
  // pair of eigenvalues whose product is within tol of 1
  MatrixXd A3(n, n);
  A3 << 1 + 1e-6, 0, 0, 0, 0.5, 0, 0, 0, 1 - 1e-6;
  // no pair of eigenvalues whose product is within tol of 1
  MatrixXd A4(n, n);
  A4 << 1 + 1e-6, 0, 0, 0, 1 + 1e-6, 0, 0, 0, 1 + 1e-6;
  MatrixXd Q(n, n);
  Q << 1, 0, 0, 0, 1, 0, 0, 0, 1;

  EXPECT_ANY_THROW(RealDiscreteLyapunovEquation(A1, Q));
  DRAKE_EXPECT_NO_THROW(RealDiscreteLyapunovEquation(A2, Q));
  EXPECT_ANY_THROW(RealDiscreteLyapunovEquation(A3, Q));
  DRAKE_EXPECT_NO_THROW(RealDiscreteLyapunovEquation(A4, Q));
}

GTEST_TEST(RealDiscreteLyapunovEquation, Solve1by1Test) {
  // This is a simple 1-by-1 test case, it tests the internal 1-by-1 solver.
  const int n{1};
  MatrixXd A(n, n);
  A << 0.5;
  MatrixXd Q(n, n);
  Q << 1;
  MatrixXd X(n, n);
  X << 4.0 / 3.0;

  EXPECT_TRUE(
      CompareMatrices(internal::Solve1By1RealDiscreteLyapunovEquation(A, Q), X,
                      kTolerance, MatrixCompareType::absolute));

  SolveRealLyapunovEquationAndVerify(A, Q);
}

GTEST_TEST(RealDiscreteLyapunovEquation, Solve2by2Test) {
  // This is a simple 2-by-2 test case, which tests the internal 2-by-2 solver.
  // The result is compared to the one generated by Matlab's dlyap function.
  const int n{2};
  MatrixXd A(n, n);
  A << 0.5, -0.5, 0, 0.25;
  MatrixXd X(n, n);
  X << 4.0, 0, 0, 2.0 + 1.0 / 7.5;

  MatrixXd Q_internal(n, n);
  Q_internal << 3, 1, NAN, 1;
  EXPECT_TRUE(CompareMatrices(
      internal::Solve2By2RealDiscreteLyapunovEquation(A, Q_internal), X,
      kTolerance, MatrixCompareType::absolute));

  MatrixXd Q(n, n);
  Q << 3, 1, 1, 1;
  EXPECT_TRUE(CompareMatrices(RealDiscreteLyapunovEquation(A, Q), X, kTolerance,
                              MatrixCompareType::absolute));
  SolveRealLyapunovEquationAndVerify(A.transpose(), Q);
}

GTEST_TEST(RealDiscreteLyapunovEquation, Solve3by3Test1) {
  // Tests if a 3-by-3 problem is reduced.
  const int n{3};
  MatrixXd A(n, n);
  A << -0.5 * MatrixXd::Identity(n, n);
  MatrixXd Q(n, n);
  Q << MatrixXd::Identity(n, n);

  SolveRealLyapunovEquationAndVerify(A, Q);
}

GTEST_TEST(RealDiscreteLyapunovEquation, Solve3by3Test2) {
  // The system has eigenvalues: lambda_1/2  = -0 +/- 0.5i
  // and lambda_3 = -0.5. Therefore, there exists a 2-by-2 block on the
  // diagonal.
  // The compared solution is generated by matlab's dlyap function.

  int n{3};
  MatrixXd A(n, n);
  A << 0.5, 0, 0, 0, 0, 0.5, 0, -0.5, 0;
  MatrixXd Q(n, n);
  Q << MatrixXd::Identity(n, n);
  MatrixXd X(n, n);
  X << (4.0 / 3.0) * MatrixXd::Identity(n, n);

  EXPECT_TRUE(CompareMatrices(RealDiscreteLyapunovEquation(A, Q), X, kTolerance,
                              MatrixCompareType::absolute));
  SolveRealLyapunovEquationAndVerify(A, Q);

  // clang-format off
  Q << 10, 2, 3,
       2, 4, 1,
       3, 1, 5;
  // clang-format on
  SolveRealLyapunovEquationAndVerify(A, Q, 100 * kEps);
}

GTEST_TEST(RealDiscreteLyapunovEquation, Solve4by4Test1) {
  // The system has eigenvalues: lambda_1/2  = -0.4500 +/- 0.7794i
  // and lambda_3/4 = -0.9.

  const int n{4};
  MatrixXd A(n, n);
  A << -0.9, 0, 0, 0, 0, 0, 0.9, 0, 0, -0.9, -0.9, 0, 0, 0, 0, -0.9;
  MatrixXd Q(n, n);
  Q << MatrixXd::Identity(n, n);
  SolveRealLyapunovEquationAndVerify(A, Q);
}

GTEST_TEST(RealDiscreteLyapunovEquation, Solve4by4Test2) {
  // The system has eigenvalues: lambda_1/2  = 0.3 +/- 0.4i
  // and lambda_3/4 = 0.4 +/- 0.5i

  const int n{4};
  MatrixXd A(n, n);
  A << 0.3, 0, 0, 0.4, 0, 0.4, 0.5, 0, 0, -0.5, 0.4, 0, -0.4, 0, 0, 0.3;
  MatrixXd Q(n, n);
  Q << MatrixXd::Identity(n, n);
  SolveRealLyapunovEquationAndVerify(A, Q);

  // clang-format off
  Q << 5, 1, 2, 1,
       1, 6, -1, 0,
       2, -1, 4, 1,
       1, 0, 1, 3;
  // clang-format on
  SolveRealLyapunovEquationAndVerify(A, Q, 10 * kEps);
}

GTEST_TEST(RealDiscreteLyapunovEquation,
           SolveTransposedDiscreteSylvesterMixedBlocksTest) {
  // A 5-by-5 quasi-triangular S_1 with 2-by-2, 1-by-1, and 2-by-2 diagonal
  // blocks, so that the block forward substitution must handle multiple
  // preceding blocks.
  // clang-format off
  MatrixXd S_1(5, 5);
  S_1 <<  0.3,  0.4,  0.2,  0.3,  0.4,
         -0.4,  0.3,  0.5,  0.6,  0.7,
          0.0,  0.0, -0.5,  0.8,  0.9,
          0.0,  0.0,  0.0,  0.2,  0.5,
          0.0,  0.0,  0.0, -0.5,  0.2;
  MatrixXd C(5, 2);
  C << 1, 2,
       3, 4,
       5, 6,
       7, 8,
       9, 10;
  MatrixXd s_11(2, 2);
  s_11 << 0.5, 0.1,
          -0.1, 0.5;
  // clang-format on
  ExpectTransposedDiscreteSylvesterSolution(S_1, s_11, C, 1e-12);

  // The same test with a 1-by-1 s_11.
  MatrixXd s_11_1(1, 1);
  s_11_1 << 0.25;
  MatrixXd C_1(5, 1);
  C_1 << 1, 2, 3, 4, 5;
  ExpectTransposedDiscreteSylvesterSolution(S_1, s_11_1, C_1, 1e-12);
}

GTEST_TEST(RealDiscreteLyapunovEquation,
           SolveTransposedDiscreteSylvesterAll1x1Test) {
  // A 4-by-4 upper-triangular matrix with only 1-by-1 Schur blocks.
  MatrixXd S_1(4, 4);
  S_1 << 0.5, 0.1, 0.2, 0.3, 0.0, -0.5, 0.4, 0.5, 0.0, 0.0, 0.25, 0.6, 0.0, 0.0,
      0.0, -0.25;
  MatrixXd s_11(1, 1);
  s_11 << 0.5;
  MatrixXd C(4, 1);
  C << 1, 2, 3, 4;
  ExpectTransposedDiscreteSylvesterSolution(S_1, s_11, C, 1e-12);
}

GTEST_TEST(RealDiscreteLyapunovEquation,
           SolveTransposedDiscreteSylvesterAll2x2Test) {
  // A 6-by-6 matrix made of three 2-by-2 Schur blocks.
  MatrixXd S_1 = MatrixXd::Zero(6, 6);
  S_1.block<2, 2>(0, 0) << 0.438791, 0.239713, -0.239713, 0.438791;
  S_1.block<2, 2>(2, 2) << 0.324210, 0.504846, -0.504846, 0.324210;
  S_1.block<2, 2>(4, 4) << 0.049495, 0.698248, -0.698248, 0.049495;
  S_1(0, 2) = 0.1;
  S_1(0, 3) = 0.2;
  S_1(1, 4) = 0.3;
  S_1(2, 5) = 0.4;
  MatrixXd s_11(2, 2);
  s_11 << 0.438791, 0.239713, -0.239713, 0.438791;
  MatrixXd C(6, 2);
  C << 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12;
  ExpectTransposedDiscreteSylvesterSolution(S_1, s_11, C, 1e-12);
}

GTEST_TEST(RealDiscreteLyapunovEquation,
           SolveTransposedDiscreteSylvesterSmallCouplingTest) {
  // The subdiagonal is structurally nonzero, so this must be treated as a
  // 2-by-2 block. Ignoring it would change X by O(1e-12).
  MatrixXd S_1 = MatrixXd::Zero(2, 2);
  S_1 << 0.5, 0.1, 1e-12, 0.5;
  MatrixXd s_11(1, 1);
  s_11 << 0.25;
  MatrixXd C(2, 1);
  C << 1, 2;
  ExpectTransposedDiscreteSylvesterSolution(S_1, s_11, C, 1e-13);
}

GTEST_TEST(RealDiscreteLyapunovEquation,
           SolveTransposedDiscreteSylvesterMixedScaleBlockTest) {
  // A stable but highly non-normal Schur form. The huge coupling makes
  // S_1.norm() large enough to mask the trailing 2-by-2 subdiagonal.
  MatrixXd S_1(3, 3);
  // clang-format off
  S_1 << 0.5, 1e15, 0,
         0.0,  0.5, 1,
         0.0, -1.0, 0.5;
  // clang-format on
  MatrixXd s_11(1, 1);
  s_11 << 0.25;
  MatrixXd C(3, 1);
  C << 0, 1, 1;

  // The dense reference is ill-conditioned at this scale, so compare against
  // the exact solution instead.
  const MatrixXd X = internal::SolveTransposedDiscreteSylvester(S_1, s_11, C);
  MatrixXd X_expected(3, 1);
  X_expected << 0, -40.0 / 53.0, -72.0 / 53.0;
  EXPECT_LT((X - X_expected).norm(), 1e-12);
}

GTEST_TEST(RealDiscreteLyapunovEquation,
           SolveTransposedDiscreteSylvesterNearResonantTest) {
  // Eigenvalues are close to the unit circle, so the local Sylvester operator
  // is ill-conditioned but still nonsingular.
  const double eps = 1e-6;
  const double rho = 1.0 - eps;
  MatrixXd S_1 = MatrixXd::Zero(6, 6);
  S_1.block<2, 2>(0, 0) << rho * 0.877583, rho * 0.479426, -rho * 0.479426,
      rho * 0.877583;
  S_1(2, 2) = rho;
  S_1.block<2, 2>(3, 3) << rho * 0.540302, rho * 0.841471, -rho * 0.841471,
      rho * 0.540302;
  S_1(5, 5) = rho;
  S_1(0, 2) = 0.01;
  S_1(1, 3) = 0.01;
  S_1(2, 4) = 0.01;
  S_1(3, 5) = 0.01;
  MatrixXd s_11(2, 2);
  s_11 << rho * 0.877583, rho * 0.479426, -rho * 0.479426, rho * 0.877583;
  MatrixXd C = MatrixXd::Ones(6, 2);
  ExpectTransposedDiscreteSylvesterSolution(S_1, s_11, C, 1e-9);
}

GTEST_TEST(RealDiscreteLyapunovEquation, SolveReduced20by20MixedBlockTest) {
  // A 20-by-20 upper quasi-triangular matrix with a genuine mix of 1-by-1
  // and 2-by-2 diagonal blocks. This exercises the recursion beyond the
  // small cases.
  const int n = 20;
  const std::vector<int> block_sizes{2, 1, 2, 2, 1, 2, 1, 2, 2, 1, 2, 2};
  MatrixXd A = MatrixXd::Zero(n, n);
  int i = 0;
  for (const int p : block_sizes) {
    if (p == 1) {
      A(i, i) = 0.5 - 0.01 * i;
    } else {
      const double r = 0.5 + 0.02 * i;
      const double theta = 0.3 + 0.1 * i;
      const double c = r * std::cos(theta);
      const double s = r * std::sin(theta);
      A(i, i) = c;
      A(i, i + 1) = s;
      A(i + 1, i) = -s;
      A(i + 1, i + 1) = c;
    }
    for (int row = i; row < i + p; ++row) {
      for (int col = i + p; col < n; ++col) {
        A(row, col) = 0.01 * std::sin(row + 2.0 * col);
      }
    }
    i += p;
  }
  ASSERT_EQ(i, n);
  const MatrixXd Q = MatrixXd::Identity(n, n);
  MatrixXd Q_bar = MatrixXd::Constant(n, n, NAN);
  Q_bar.triangularView<Eigen::Upper>() = Q;
  const MatrixXd X =
      internal::SolveReducedRealDiscreteLyapunovEquation(A, Q_bar);
  const MatrixXd X_ref = SolveDenseDiscreteLyapunovReference(A, Q);
  EXPECT_TRUE(CompareMatrices(X, X_ref, 1e-10, MatrixCompareType::relative));
  EXPECT_TRUE(
      CompareMatrices(X, X.transpose(), 1e-12, MatrixCompareType::absolute));
}

GTEST_TEST(RealDiscreteLyapunovEquation, PreserveStructuralSubdiagonalTest) {
  // The trailing 2-by-2 Schur block has a small but structural subdiagonal.
  MatrixXd A(3, 3);
  // clang-format off
  A << 2, 0, 0,
       0, 0.5, 1,
       0, -5e-16, 0.5;
  // clang-format on
  MatrixXd Q = MatrixXd::Zero(3, 3);
  Q(0, 2) = Q(2, 0) = -1;
  SolveRealLyapunovEquationAndVerify(A, Q);
}

GTEST_TEST(RealDiscreteLyapunovEquation, PreserveLocalPivotsTest) {
  // A rank-revealing factorization can discard the small pivot in the local
  // 2-by-2 system and return an all-zero solution.
  MatrixXd A(3, 3);
  // clang-format off
  A << -0.5, 0, 0,
       0, -0.5, 3 * std::ldexp(1.0, 25),
       0, -std::ldexp(1.0, -29), -0.5;
  // clang-format on
  MatrixXd Q = MatrixXd::Zero(3, 3);
  Q(0, 1) = Q(1, 0) = 1;
  SolveRealLyapunovEquationAndVerify(A, Q);
}

GTEST_TEST(RealDiscreteLyapunovEquation, PreserveUnderflowedTermTest) {
  // The known term S_1^T X s_11 must form S_1 * s_11 before multiplying by
  // X; otherwise 2^-1080 rounds to zero before s_11 can scale it back up.
  MatrixXd A = MatrixXd::Zero(4, 4);
  A(1, 0) = std::ldexp(1.0, 120);
  A(0, 1) = -std::ldexp(1.0, -122);
  A(2, 3) = std::ldexp(1.0, -120);
  MatrixXd Q = MatrixXd::Zero(4, 4);
  Q(1, 2) = Q(2, 1) = std::ldexp(1.0, -960);

  const MatrixXd X = RealDiscreteLyapunovEquation(A, Q);
  const double expected = std::ldexp(1.0, -960);
  EXPECT_NE(X(0, 3), 0.0);
  EXPECT_NEAR(X(0, 3) / expected, 1.0, 1e-12);
}

GTEST_TEST(RealDiscreteLyapunovEquation, PreserveSmallPivotInFourStateSystem) {
  // Both eigenvalues of the 2-by-2 Schur block are stable. Its Sylvester
  // system has a small nonzero pivot that is needed for the first row of X.
  const double c = std::ldexp(1.0, 27);
  MatrixXd A = MatrixXd::Zero(4, 4);
  A.diagonal() << 0.5, 0.5, 0.5, 0.25;
  A(2, 1) = c;
  A(1, 2) = -0.25 / c;
  MatrixXd Q = MatrixXd::Zero(4, 4);
  Q(0, 2) = Q(2, 0) = -1;

  MatrixXd X_expected = MatrixXd::Zero(4, 4);
  X_expected(0, 1) = X_expected(1, 0) = -4.0 * c / 5;
  X_expected(0, 2) = X_expected(2, 0) = -6.0 / 5;
  const MatrixXd X = RealDiscreteLyapunovEquation(A, Q);
  ASSERT_TRUE(X.allFinite());
  EXPECT_TRUE(
      CompareMatrices(X, X_expected, 1e-13, MatrixCompareType::relative));
}

GTEST_TEST(RealDiscreteLyapunovEquation, CancelLargeSylvesterTerms) {
  MatrixXd A = MatrixXd::Zero(7, 7);
  A(1, 0) = 2;
  A(0, 1) = -0.125;
  A.block<4, 1>(2, 6) << 16, 16, -16, -16;
  MatrixXd Q_unit = MatrixXd::Zero(7, 7);
  for (int j = 2; j < 6; ++j) {
    Q_unit(1, j) = Q_unit(j, 1) = 1;
  }

  // The four terms in (Aᵀ Q A)(0, 6) are ±2^1023 and cancel exactly.
  // Aᵀ Q A = 0 everywhere, so X = Q. Scale before comparing entries.
  const double scale = std::ldexp(1.0, 1018);
  const MatrixXd X = RealDiscreteLyapunovEquation(A, scale * Q_unit);
  ASSERT_TRUE(X.allFinite());
  EXPECT_TRUE(CompareMatrices(X / scale, Q_unit, 1e-13));
}

GTEST_TEST(RealDiscreteLyapunovEquation, ScaleRightHandSideThroughLocalSolve) {
  // The solution is (h, h). The second row has RHS h - (-h) and pivot 2.
  // Its unscaled RHS overflows even though both solution entries fit.
  const double h = std::ldexp(1.0, 1023);
  Eigen::Matrix2d S;
  S << 0, -1, 0, 3;
  const Vector1d s_11 = Vector1d::Ones();
  const Eigen::Vector2d C(-h, h);
  const MatrixXd X = internal::SolveTransposedDiscreteSylvester(S, s_11, C);
  ASSERT_TRUE(X.allFinite());
  EXPECT_TRUE(CompareMatrices(X / h, Eigen::Vector2d::Ones(), 1e-13));
}

GTEST_TEST(RealDiscreteLyapunovEquation, PreserveLeadingSchurBlock) {
  // The leading 2-by-2 Schur block has a small subdiagonal and a nonzero
  // leading block in Q-bar. Splitting it makes the local solve singular; the
  // base 2-by-2 solver must also preserve the pivot.
  const double c = std::ldexp(1.0, 14);
  MatrixXd A = MatrixXd::Zero(3, 3);
  A.diagonal() << 0.5, 0.5, 0.5;
  A(0, 1) = c;
  A(1, 0) = -0.25 / c;
  MatrixXd X_expected(3, 3);
  // clang-format off
  X_expected << 1,   2, 0.5,
                2,   3,   1,
                0.5, 1,   2;
  // clang-format on
  const MatrixXd Q = X_expected - A.transpose() * X_expected * A;

  const MatrixXd X = RealDiscreteLyapunovEquation(A, Q);
  ASSERT_TRUE(X.allFinite());
  EXPECT_TRUE(CompareMatrices(X, X_expected, 1e-12));
}

}  // namespace
}  // namespace math
}  // namespace drake
