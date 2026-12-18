#include "drake/math/continuous_algebraic_riccati_equation.h"

#include <cmath>

#include <gtest/gtest.h>

#include "drake/common/test_utilities/eigen_matrix_compare.h"
#include "drake/common/test_utilities/expect_throws_message.h"

using Eigen::MatrixXd;

namespace drake {
namespace math {
namespace {

// @param is_X_pd X should always be positive semidefinite. Under some
// conditions on A, B, Q, the matrix X is positive definite. Check
// http://webpages.iust.ac.ir/b_moaveni/courses/paper_Riccati.pdf for the
// condition on whether the solution X is positive definite or positive
// semidefinite.
void SolveCAREandVerify(const Eigen::Ref<const MatrixXd>& A,
                        const Eigen::Ref<const MatrixXd>& B,
                        const Eigen::Ref<const MatrixXd>& Q,
                        const Eigen::Ref<const MatrixXd>& R, bool is_X_pd) {
  MatrixXd X = ContinuousAlgebraicRiccatiEquation(A, B, Q, R);

  EXPECT_TRUE(
      CompareMatrices(X, X.transpose(), 1E-10, MatrixCompareType::absolute));
  int n = X.rows();

  if (is_X_pd) {
    // Checks X is positive definite.
    Eigen::LLT<Eigen::MatrixXd> llt(X);
    EXPECT_EQ(llt.info(), Eigen::Success);
  } else {
    // Checks X is positive semidefinite.
    Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> es_X(X);
    EXPECT_TRUE((es_X.eigenvalues().array() >= -1E-10).all());
  }

  // Tests the solution:
  // A^T * X + X * A - X * B * R^-1 * B^T * X + Q = 0
  MatrixXd Y = (A.transpose() * X) + (X * A) -
               (X * B * R.inverse() * B.transpose() * X) + Q;

  EXPECT_TRUE(CompareMatrices(Y, MatrixXd::Zero(n, n), 1E-10,
                              MatrixCompareType::absolute));

  // Checks the closed loop system's stability.
  MatrixXd K = R.inverse() * B.transpose() * X;
  Eigen::EigenSolver<MatrixXd> es(A - B * K);
  for (int i = 0; i < n; i++) {
    EXPECT_LT(es.eigenvalues()[i].real(), 0);
  }
}

GTEST_TEST(Care, TestCare) {
  MatrixXd A1(2, 2), B1(2, 1), Q(2, 2), R1(1, 1);
  A1 << -3, 2, 1, 1;
  B1 << 0, 1;
  Q << 3, 0, 0, 3;
  R1 << 3;
  SolveCAREandVerify(A1, B1, Q, R1, true /* is_X_pd */);
}

// Test the stabilization of the linearized pendulum (at the top).
GTEST_TEST(Care, TestCare2) {
  MatrixXd A1(2, 2), B1(2, 1), Q(2, 2), R1(1, 1);
  A1 << 0, 1, 10, 0;
  B1 << 0, 1;
  Q << 1, 0, 0, 1;
  R1 << 1;
  SolveCAREandVerify(A1, B1, Q, R1, true /* is_X_pd */);
}

// This test case is reported in
// https://github.com/RobotLocomotion/drake/issues/19191
GTEST_TEST(Care, TestUndetectable) {
  // The pair (Q, A) is not detectable. Hence the continuous algebraic Riccati
  // equation will fail.
  Eigen::MatrixXd A = Eigen::MatrixXd::Zero(12, 12);
  A.topRightCorner<6, 6>() = Eigen::MatrixXd::Identity(6, 6);
  A(6, 0) = -12;
  A(6, 4) = 9;
  A(7, 5) = -9;

  Eigen::MatrixXd B = Eigen::MatrixXd::Zero(12, 4);
  // clang-format off
  B.bottomRows<4>() << 1, 1, 1, 1,
                       7, -7, 7, -7,
                       -59, 0, 59, 0,
                       0, 99, 0, -99;
  // clang-format on
  Eigen::MatrixXd Q = Eigen::MatrixXd::Zero(12, 12);
  Q(0, 0) = 10;
  Q(1, 1) = 10;
  Q(2, 2) = 10;
  Eigen::MatrixXd R = Eigen::Matrix4d::Identity();
  DRAKE_EXPECT_THROWS_MESSAGE(ContinuousAlgebraicRiccatiEquation(A, B, Q, R),
                              "ContinuousAlgebraicRiccatiEquation fails.*");

  // Undetectable (Q, A)
  A.resize(2, 2);
  // clang-format off
  A << 1, 2,
       0, 2;
  // clang-format on
  Q.resize(2, 2);
  // clang-format off
  Q << 0, 0,
       0, 1;
  // clang-format on
  B.resize(2, 1);
  B << 1, 1;
  R.resize(1, 1);
  R << 1;
  DRAKE_EXPECT_THROWS_MESSAGE(ContinuousAlgebraicRiccatiEquation(A, B, Q, R),
                              "ContinuousAlgebraicRiccatiEquation fails. The "
                              "system is not detectable.");

  // Test an example in which (A, B) is stabilizable and (Q, A) is detectable
  // but (Q, A) is not observable. The example was created by Thomas Cohn in
  // https://github.com/RobotLocomotion/drake/pull/19222#issuecomment-1516939077
  A.resize(3, 3);
  // clang-format off
  A << 0, 1, 0,
       0, 0, 1,
       -1, -1, -1;
  // clang-format on
  B.resize(3, 1);
  B << 0, 0, 1;
  Q.resize(3, 3);
  // clang-format off
  Q << 1, 1, 0,
       1, 1, 0,
       0, 0, 0;
  // clang-format on
  R.resize(1, 1);
  R << 1;
  SolveCAREandVerify(A, B, Q, R, false /* is_X_pd */);
}

GTEST_TEST(Care, TestUnstabilizable) {
  // The pair (A, B) is not stabilizable.
  Eigen::Matrix2d A;
  // clang-format off
  A << 0, 1,
       0, 0;
  // clang-format on
  Eigen::Vector2d B(1, 0);
  Eigen::Matrix2d Q = Eigen::Matrix2d::Identity();
  Eigen::Matrix<double, 1, 1> R(1);
  DRAKE_EXPECT_THROWS_MESSAGE(ContinuousAlgebraicRiccatiEquation(A, B, Q, R),
                              "ContinuousAlgebraicRiccatiEquation fails.*");

  // (A, B) is not stabilizable.
  // clang-format off
  A << 1, -1,
       0, 2;
  // clang-format on
  B << 1, -1;
  DRAKE_EXPECT_THROWS_MESSAGE(ContinuousAlgebraicRiccatiEquation(A, B, Q, R),
                              "ContinuousAlgebraicRiccatiEquation fails. The "
                              "system is not stabilizable.");

  // The pair (A, B) is stabilizable (but not controllable), so the Riccati
  // equation should have a solution.
  // clang-format off
  A << -11, 30,
       -4, 11;
  // clang-format on
  B << 10, 4;
  SolveCAREandVerify(A, B, Q, R, true /* is_X_pd */);
}

// Verify well-conditioned Hamiltonians whose determinants underflow or overflow
// a double still solve accurately, while genuinely singular Hamiltonians still
// throw the expected diagnostic.
GTEST_TEST(Care, DeterminantUnderflowAndOverflow) {
  // Two independent integrators: A = 0, B = I, Q = a*I, R = I/a -> X = I,
  // cond(H) = 1, |det(H)| = a^4 (underflows for a = 2^-300, overflows for
  // a = 2^300).
  const MatrixXd I2 = MatrixXd::Identity(2, 2);
  const MatrixXd A2 = MatrixXd::Zero(2, 2);
  for (const int exponent : {-300, 300}) {
    SCOPED_TRACE(exponent);
    const double a = std::ldexp(1.0, exponent);
    const MatrixXd Q = a * I2;
    const MatrixXd R = I2 / a;
    for (const MatrixXd& X :
         {ContinuousAlgebraicRiccatiEquation(A2, I2, Q, R),
          ContinuousAlgebraicRiccatiEquation(A2, I2, Q, R.llt())}) {
      ASSERT_TRUE(X.allFinite());
      EXPECT_TRUE(CompareMatrices(X, I2, 1e-12, MatrixCompareType::absolute));
    }
  }

  // Moderate-scale 68-state system: |det(H)| = 2^-1088 underflows in double.
  constexpr int n = 68;
  const MatrixXd In = MatrixXd::Identity(n, n);
  const MatrixXd An = MatrixXd::Zero(n, n);
  const MatrixXd Xn =
      ContinuousAlgebraicRiccatiEquation(An, In, In / 256.0, 256.0 * In);
  ASSERT_TRUE(Xn.allFinite());
  EXPECT_TRUE(CompareMatrices(Xn, In, 1e-11, MatrixCompareType::absolute));

  // Subnormal and extreme-scale scalar pivots (A = -a, B = 0, Q = 2a -> X = 1).
  const MatrixXd I1 = MatrixXd::Identity(1, 1);
  const MatrixXd zero1 = MatrixXd::Zero(1, 1);
  for (const int exponent : {-1074, -1050, 990}) {
    SCOPED_TRACE(exponent);
    const double a = std::ldexp(1.0, exponent);
    const MatrixXd X =
        ContinuousAlgebraicRiccatiEquation(-a * I1, zero1, 2.0 * a * I1, I1);
    ASSERT_TRUE(X.allFinite());
    EXPECT_TRUE(CompareMatrices(X, I1, 1e-12, MatrixCompareType::absolute));
  }

  // Mixed-scale nonsingular system.
  MatrixXd A_mixed = -I2;
  A_mixed(0, 0) = -std::ldexp(1.0, -80);
  const MatrixXd X_mixed = ContinuousAlgebraicRiccatiEquation(
      A_mixed, MatrixXd::Zero(2, 2), -2.0 * A_mixed, I2);
  ASSERT_TRUE(X_mixed.allFinite());
  EXPECT_TRUE(CompareMatrices(X_mixed, I2, 1e-12, MatrixCompareType::absolute));

  // With A = 0, identical columns of Q give the Hamiltonian a zero LU
  // pivot even though none of its columns are zero.
  DRAKE_EXPECT_THROWS_MESSAGE(
      ContinuousAlgebraicRiccatiEquation(A2, I2, MatrixXd::Ones(2, 2), I2),
      ".*The Hamiltonian is not invertible\\..*");

  // A zero column is detected before the LU factorization.
  DRAKE_EXPECT_THROWS_MESSAGE(
      ContinuousAlgebraicRiccatiEquation(zero1, zero1, I1, I1),
      "ContinuousAlgebraicRiccatiEquation fails\\. The Hamiltonian is not "
      "invertible\\. Either your \\(A, B\\) is not stabilizable, or \\(Q, A\\) "
      "is not detectable\\.");
}

GTEST_TEST(Care, FirstOrderModesDeterminantOverflow) {
  // Independent first-order modes with decay rates from 256 to 319. With
  // B = R = I and Q = I - 2A, the stabilizing solution is X = I and the
  // Hamiltonian eigenvalues are ±(1 - Aᵢᵢ). Thus |det(H)| exceeds 256¹²⁸.
  constexpr int n = 64;
  const MatrixXd I = MatrixXd::Identity(n, n);
  MatrixXd A = MatrixXd::Zero(n, n);
  for (int i = 0; i < n; ++i) {
    A(i, i) = -(256 + i);
  }
  const MatrixXd Q = I - 2 * A;
  const MatrixXd X = ContinuousAlgebraicRiccatiEquation(A, I, Q, I);
  ASSERT_TRUE(X.allFinite());
  EXPECT_LT((X - I).cwiseAbs().maxCoeff(), 1e-12) << "||X|| = " << X.norm();
  const MatrixXd residual = A.transpose() * X + X * A - X * X + Q;
  EXPECT_LT(residual.cwiseAbs().maxCoeff(), 1e-10);
}

GTEST_TEST(Care, LightlyDampedOscillators) {
  // For each oscillator, X = xI reduces the CARE to x² + 2x - 8 = 0.
  // Both H and the first matrix-sign update are tiny, even though that
  // update is far from the matrix sign.
  constexpr int n = 16;
  constexpr double s = 1e-10;
  constexpr double d = 1e-11;
  const MatrixXd I = MatrixXd::Identity(n, n);
  MatrixXd A = -s * d * I;
  for (int i = 0; i < n; i += 2) {
    A(i, i + 1) = -s;
    A(i + 1, i) = s;
  }
  const MatrixXd X = ContinuousAlgebraicRiccatiEquation(A, std::sqrt(s * d) * I,
                                                        8 * s * d * I, I);
  EXPECT_TRUE(CompareMatrices(X, 2 * I, 1e-12));
}

GTEST_TEST(Care, PivotUnderflow) {
  // With A = -a, B = 0 and Q = 1, the second pivot of H is a². Without
  // equilibration it rounds to twice the smallest subnormal or to zero,
  // respectively. In both cases the solution X = 1/(2a) is representable.
  const MatrixXd one = MatrixXd::Ones(1, 1);
  for (const int exponent : {-537, -600}) {
    SCOPED_TRACE(exponent);
    const double a = std::ldexp(1.5, exponent);
    const MatrixXd X = ContinuousAlgebraicRiccatiEquation(
        -a * one, MatrixXd::Zero(1, 1), one, one);
    EXPECT_NEAR(2 * a * X(0, 0), 1.0, 1e-14);
  }
}

GTEST_TEST(Care, LargeCostWeights) {
  // Scaling both costs by c scales X by c. Roundoff in the matrix-sign
  // iterates can then exceed an absolute convergence tolerance.
  const MatrixXd I = MatrixXd::Identity(3, 3);
  MatrixXd A(3, 3);
  // clang-format off
  A << -3,  2,  0,
        1, -2,  1,
        0, -1, -2;
  // clang-format on
  const double c = std::ldexp(1.0, 40);
  const MatrixXd Q = c * (I - A - A.transpose());
  const MatrixXd X = ContinuousAlgebraicRiccatiEquation(A, I, Q, c * I);
  EXPECT_TRUE(CompareMatrices(X / c, I, 1e-12));
}

GTEST_TEST(Care, CheapControl) {
  // Two lightly damped oscillators share one input with a very small control
  // cost, so the closed-loop eigenvalues span five orders of magnitude.
  // Roundoff in small entries can prevent an entrywise test from passing.
  MatrixXd A(4, 4);
  // clang-format off
  A <<  0,     1,     0,  0,
       -1, -0.02,     0,  0,
        0,     0,     0,  1,
        0,     0, -1e4, -2;
  // clang-format on
  const Eigen::Vector4d B(0, 1, 0, 1);
  const MatrixXd Q = MatrixXd::Identity(4, 4);
  const MatrixXd R = MatrixXd::Constant(1, 1, 1e-10);
  const MatrixXd X = ContinuousAlgebraicRiccatiEquation(A, B, Q, R);
  ASSERT_TRUE(X.allFinite());
  EXPECT_TRUE(
      CompareMatrices(X, X.transpose(), 1e-9 * X.cwiseAbs().maxCoeff()));

  // Measure the CARE residual relative to the size of its terms.
  const MatrixXd K = R.llt().solve(B.transpose() * X);
  const MatrixXd XBK = X * B * K;
  const MatrixXd residual = A.transpose() * X + X * A - XBK + Q;
  const double scale =
      (A.transpose() * X).norm() + (X * A).norm() + XBK.norm() + Q.norm();
  EXPECT_LT(residual.norm() / scale, 1e-6);

  // X is the stabilizing solution.
  const Eigen::VectorXcd closed_loop_eigenvalues = (A - B * K).eigenvalues();
  EXPECT_LT(closed_loop_eigenvalues.real().maxCoeff(), 0);
}

GTEST_TEST(Care, NonFiniteLuPivot) {
  // Reverse the rows of a unit lower triangular matrix to make Q symmetric.
  // The ones on its anti-diagonal are the unique pivots for the first n
  // columns of H. Elimination grows entries in the last column by a factor
  // of 1.99 per step, enough to overflow double even after column scaling.
  constexpr int n = 1040;
  const MatrixXd A = -0.5 * MatrixXd::Identity(n, n);
  // Couple the first state so the overflow reaches a pivot even if LU
  // skips updates with zero multipliers.
  const Eigen::VectorXd B = Eigen::VectorXd::Unit(n, 0);
  MatrixXd Q = MatrixXd::Identity(n, n);
  Q.triangularView<Eigen::StrictlyLower>().setConstant(-0.99);
  Q.colwise().reverseInPlace();
  const MatrixXd R = MatrixXd::Ones(1, 1);
  DRAKE_EXPECT_THROWS_MESSAGE(
      ContinuousAlgebraicRiccatiEquation(A, B, Q, R),
      ".*matrix-sign iteration 1: non-finite LU pivot\\.");
}

GTEST_TEST(Care, MatrixSignIterationFailures) {
  const MatrixXd one = MatrixXd::Ones(1, 1);
  const MatrixXd zero = MatrixXd::Zero(1, 1);

  // H has eigenvalues ±i, so the first update gives the zero matrix.
  DRAKE_EXPECT_THROWS_MESSAGE(
      ContinuousAlgebraicRiccatiEquation(zero, one, -one, one),
      ".*matrix-sign iteration 2: singular iterate\\.");

  // H is finite, but its upper-right entry overflows when scaled by 4.
  const MatrixXd B = std::ldexp(1.0, 511) * one;
  DRAKE_EXPECT_THROWS_MESSAGE(
      ContinuousAlgebraicRiccatiEquation(-0.25 * one, B, zero, one),
      ".*matrix-sign iteration 1: non-finite updated iterate\\.");

  // Doubling B makes the same entry overflow when H is first assembled.
  DRAKE_EXPECT_THROWS_MESSAGE(
      ContinuousAlgebraicRiccatiEquation(-0.25 * one, 2 * B, zero, one),
      ".*matrix-sign iteration 0: non-finite initial Hamiltonian\\.");
}

}  // namespace
}  // namespace math
}  // namespace drake
