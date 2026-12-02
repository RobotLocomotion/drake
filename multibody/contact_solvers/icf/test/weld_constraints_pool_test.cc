#include "drake/multibody/contact_solvers/icf/weld_constraints_pool.h"

#include <limits>
#include <memory>
#include <utility>
#include <vector>

#include <fmt/format.h>
#include <fmt/ranges.h>
#include <gtest/gtest.h>

#include "drake/common/test_utilities/eigen_matrix_compare.h"
#include "drake/common/test_utilities/limit_malloc.h"
#include "drake/math/autodiff_gradient.h"
#include "drake/math/cross_product.h"
#include "drake/multibody/contact_solvers/icf/icf_data.h"
#include "drake/multibody/contact_solvers/icf/icf_model.h"
#include "drake/multibody/contact_solvers/icf/icf_search_direction_data.h"
#include "drake/multibody/contact_solvers/icf/test_utilities/icf_model_test_helpers.h"

using Eigen::MatrixXd;
using Eigen::VectorXd;

namespace drake {
namespace multibody {
namespace contact_solvers {
namespace icf {
namespace internal {
namespace {

constexpr double kEpsilon = std::numeric_limits<double>::epsilon();

template <typename T>
class WeldConstraintsPoolBaseTest : public ::testing::Test {
 protected:
  explicit WeldConstraintsPoolBaseTest(bool use_islands)
      : use_islands_(use_islands) {}

  void SetUp() override {
    // Create a simple model with two cliques.

    MakeUnconstrainedModel(&model_);
    std::unique_ptr<IcfParameters<T>> params = model_.ReleaseParameters();
    params->use_islands = use_islands_;
    model_.ResetParameters(std::move(params));
  }

  IcfModel<T> model_;
  bool use_islands_{};
};

template <typename T>
class WeldConstraintsPoolParamTest
    : public WeldConstraintsPoolBaseTest<T>,
      public ::testing::WithParamInterface<bool> {
 protected:
  WeldConstraintsPoolParamTest()
      : WeldConstraintsPoolBaseTest<T>(/* use_islands = */ GetParam()) {}
};

using WeldConstraintsPoolParamTestD = WeldConstraintsPoolParamTest<double>;
using WeldConstraintsPoolParamTestAd = WeldConstraintsPoolParamTest<AutoDiffXd>;

/* Checks that model.CalcData does not incur any heap allocations on a problem
with weld constraints. */
TEST_P(WeldConstraintsPoolParamTestD, LimitMallocOnCalcData) {
  AddWeldConstraints(&model_);
  model_.SetSparsityPattern();
  EXPECT_EQ(model_.num_cliques(), 3);
  EXPECT_EQ(model_.num_velocities(), 18);
  EXPECT_EQ(model_.num_constraints(), 2);
  EXPECT_EQ(model_.num_weld_constraints(), 2);

  IcfData<double> data;
  model_.ResizeData(&data);
  EXPECT_EQ(data.weld_constraints_data().num_constraints(), 2);

  const int nv = model_.num_velocities();
  const VectorXd v = VectorXd::LinSpaced(nv, -10.0, 10.0);

  // Computing data should not cause any new allocations.
  {
    drake::test::LimitMalloc guard;
    model_.CalcAllData(v, &data);
  }
}

/* Checks that pool.ReduceInto does not incur any heap allocations on a
problem with weld constraints. */
TEST_P(WeldConstraintsPoolParamTestD, LimitMallocOnReduceInto) {
  AddWeldConstraints(&model_);

  IcfModel<double> reduced_model;
  ReducedMapping mapping;

  // Do a not-smaller reduction to allocate memory in the reduced model.
  MakeModelReducible(&model_, {});
  model_.ReduceInto(&reduced_model, &mapping);

  // Given prior allocation of a big enough model, the constraint pool
  // reduction does not allocate.
  {
    drake::test::LimitMalloc guard;
    model_.weld_constraints_pool().ReduceInto(
        mapping, &reduced_model.weld_constraints_pool());
  }
}

/* Verifies that weld constraints produce correct data. */
TEST_P(WeldConstraintsPoolParamTestAd, Data) {
  model_.SetSparsityPattern();
  EXPECT_EQ(model_.num_cliques(), 3);
  EXPECT_EQ(model_.num_velocities(), 18);
  EXPECT_EQ(model_.num_constraints(), 0);

  IcfData<AutoDiffXd> data;
  model_.ResizeData(&data);
  EXPECT_EQ(data.num_velocities(), model_.num_velocities());
  EXPECT_EQ(data.weld_constraints_data().num_constraints(), 0);

  // At this point there should be no weld constraints.
  EXPECT_EQ(model_.num_weld_constraints(), 0);
  EXPECT_EQ(model_.num_constraints(), 0);

  // Add weld constraints.
  AddWeldConstraints(&model_);
  EXPECT_EQ(model_.num_weld_constraints(), 2);
  EXPECT_EQ(model_.num_constraints(), 2);

  // Re-set sparsity since weld constraints introduce cross-clique coupling.
  model_.SetSparsityPattern();

  // Resize data to include weld constraints data.
  model_.ResizeData(&data);
  EXPECT_EQ(data.weld_constraints_data().num_constraints(), 2);

  const int nv = model_.num_velocities();
  VectorXd v_value = VectorXd::LinSpaced(nv, -10, 10.0);
  VectorX<AutoDiffXd> v(nv);
  math::InitializeAutoDiff(v_value, &v);
  model_.CalcAllData(v, &data);

  const WeldConstraintsDataPool<AutoDiffXd>& weld_data =
      data.weld_constraints_data();
  EXPECT_EQ(weld_data.num_constraints(), 2);

  // The weld constraints should add positive cost (non-zero constraint error).
  EXPECT_GT(weld_data.ComputeCost().value(), 0.0);

  // Impulses should be finite and non-zero.
  for (int k = 0; k < 2; ++k) {
    const Vector6<AutoDiffXd>& gamma = weld_data.gamma(k);
    EXPECT_TRUE(math::ExtractValue(gamma).allFinite());
    EXPECT_GT(math::ExtractValue(gamma).norm(), 0.0);
  }

  // The total cost should include the weld contribution.
  EXPECT_GT(data.ComputeCost().value(), data.ComputeMomentumCost().value());

  // Verify accumulated total cost and gradients via AutoDiff.
  const VectorXd total_cost_derivatives = data.ComputeCost().derivatives();
  const VectorXd total_gradient_value = math::ExtractValue(data.gradient());
  EXPECT_TRUE(CompareMatrices(total_gradient_value, total_cost_derivatives,
                              2 * kEpsilon, MatrixCompareType::relative));

  // Verify contributions to Hessian.
  std::vector<IcfHessian<AutoDiffXd>> island_hessians;
  for (int i = 0; i < model_.partition().num_islands(); ++i) {
    island_hessians.emplace_back(*model_.MakeHessian(i, data));
  }
  auto weld_hessian = CombineSubHessians(model_.sparsity_pattern(),
                                         model_.partition(), island_hessians);
  MatrixXd weld_hessian_value =
      math::ExtractValue(weld_hessian->MakeDenseMatrix());
  MatrixXd weld_gradient_derivatives = math::ExtractGradient(data.gradient());
  EXPECT_TRUE(CompareMatrices(weld_hessian_value, weld_gradient_derivatives,
                              10 * kEpsilon, MatrixCompareType::relative));

  // The cross-clique weld (body 2, clique 1 to body 3, clique 2) should
  // produce non-zero off-diagonal blocks in the Hessian.
  const double off_diag_norm = weld_hessian_value.block<6, 6>(6, 12).norm();
  EXPECT_GT(off_diag_norm, 0.0);

  // Check CalcCostAlongLine for weld constraints.
  const VectorX<AutoDiffXd> w = VectorX<AutoDiffXd>::LinSpaced(
      nv, 0.1, -0.2);  // Arbitrary search direction.

  // Set data with constant value of v.
  VectorX<AutoDiffXd> v_constant =
      VectorX<AutoDiffXd>::LinSpaced(nv, -10, 10.0);
  model_.CalcAllData(v_constant, &data);
  std::vector<IcfSearchDirectionData<AutoDiffXd>> search_data{3};
  for (int i = 0; i < model_.partition().num_islands(); ++i) {
    model_.CalcSearchDirectionData(data, w, i, &search_data[i]);
  }

  const AutoDiffXd alpha = {
      0.35 /* arbitrary value */,
      VectorXd::Ones(1) /* This is the independent variable */};
  AutoDiffXd total_dcost = 0, total_d2cost = 0;
  AutoDiffXd total_cost = 0;
  for (int i = 0; i < model_.partition().num_islands(); ++i) {
    AutoDiffXd dcost, d2cost;
    total_cost += model_.CalcCostAlongLine(alpha, data, i, search_data[i],
                                           &dcost, &d2cost);
    total_dcost += dcost;
    total_d2cost += d2cost;
  }

  const double scale = std::abs(total_dcost.value());
  EXPECT_NEAR(total_dcost.value(), total_cost.derivatives()[0],
              scale * kEpsilon);
  EXPECT_NEAR(total_d2cost.value(), total_dcost.derivatives()[0],
              scale * kEpsilon);
}

/* Sets up a simple model with 3 bodies in separate cliques, suitable for
testing weld constraints. Body 0 is the world (anchored), bodies 1-3 are
dynamic with 6 DOFs each. */
template <typename T>
void MakeModelForWeld(IcfModel<T>* model, double time_step = 0.01) {
  const int nv = 18;

  std::unique_ptr<IcfParameters<T>> params = model->ReleaseParameters();
  ASSERT_TRUE(params != nullptr);

  params->time_step = time_step;
  params->v0 = VectorX<T>::LinSpaced(nv, -1.0, 1.0);

  // Sparse mass matrix with three cliques of size 6.
  const Matrix6<T> A1 = 0.3 * Matrix6<T>::Identity();
  const Matrix6<T> A2 = 2.3 * Matrix6<T>::Identity();
  const Matrix6<T> A3 = 1.5 * Matrix6<T>::Identity();

  MatrixX<T>& M0 = params->M0;
  M0 = MatrixX<T>::Identity(nv, nv);
  M0.template block<6, 6>(0, 0) = A1;
  M0.template block<6, 6>(6, 6) = A2;
  M0.template block<6, 6>(12, 12) = A3;

  params->D0 = VectorX<T>::Constant(nv, 0.1);
  params->k0 = VectorX<T>::LinSpaced(nv, -1.0, 1.0);

  params->clique_sizes = {6, 6, 6};

  // Body 0 = world (anchored), body 1 = floating, body 2 = floating,
  // body 3 = non-floating (uses non-identity Jacobian).
  params->body_is_floating = {0, 1, 1, 0};
  params->body_mass = {1.0e20, 0.3, 2.3, 1.5};

  // Body-to-clique mapping. World is anchored (clique = -1).
  params->body_to_clique = {-1, 0, 1, 2};

  const Matrix6<T> J_WB3 = VectorX<T>::LinSpaced(36, -1.0, 1.0).reshaped(6, 6);

  params->J_WB.Resize(4, 6, 6);
  params->J_WB[0] = Matrix6<T>::Identity();  // World (ignored).
  params->J_WB[1] = Matrix6<T>::Identity();  // Floating body.
  params->J_WB[2] = Matrix6<T>::Identity();  // Floating body.
  params->J_WB[3] = J_WB3;

  // No joint locking.
  auto& reduction = params->reduction;
  reduction.unlocked_dofs = {0,  1,  2,  3,  4,  5,   // BR
                             6,  7,  8,  9,  10, 11,  //
                             12, 13, 14, 15, 16, 17};
  reduction.per_clique_unlocked_dofs = {
      {0, 1, 2, 3, 4, 5},
      {0, 1, 2, 3, 4, 5},
      {0, 1, 2, 3, 4, 5},
  };

  model->ResetParameters(std::move(params));
}

/* Verifies basic construction and accessors. */
TEST_P(WeldConstraintsPoolParamTestD, BasicConstruction) {
  MakeModelForWeld(&model_);

  WeldConstraintsPool<double>& welds = model_.weld_constraints_pool();
  EXPECT_EQ(welds.num_constraints(), 0);

  welds.Resize(2);
  EXPECT_EQ(welds.num_constraints(), 2);
}

/* Verifies that the weld constraint correctly computes impulses, cost,
gradient, and Hessian for a simple case: a weld between a floating body
(body 1) and the world (body 0, anchored). Expected values are computed
by hand from the weld constraint formulation. */
GTEST_TEST(WeldConstraintsPool, WeldToWorld) {
  IcfModel<double> model_;
  MakeModelForWeld(&model_);

  WeldConstraintsPool<double>& welds = model_.weld_constraints_pool();
  welds.Resize(1);

  // Small constraint error: P and Q are slightly offset.
  const Vector3<double> p_AP_W(0.1, 0.0, 0.0);
  const Vector3<double> p_BQ_W(0.0, 0.0, 0.0);
  const Vector3<double> p_PoQo_W(0.05, 0.0, 0.0);  // Small translational err.
  const Vector3<double> a_PQ_W(0.0, 0.0, 0.01);    // Small rotational error.

  // Body 0 (anchored) = A, body 1 (floating, clique 0) = B.
  welds.Set(0, /*bodyA=*/0, /*bodyB=*/1, p_AP_W, p_BQ_W, p_PoQo_W, a_PQ_W);

  // Set the sparsity pattern (required for Hessian).
  model_.SetSparsityPattern();

  // Set up data.
  IcfData<double> data;
  model_.ResizeData(&data);

  // Use v = v0 for simplicity.
  const VectorXd& v0 = model_.v0();
  const VectorXd v = v0;
  model_.CalcAllData(v, &data);

  // --- Hand calculation of expected weld constraint values ---
  //
  // Body 1 is floating in clique 0, so V_WB[1] = v0[0:6].
  const double dt = model_.time_step();
  const double mass_B = model_.body_mass(1);

  // Body B spatial velocity components (body 1, floating).
  const Vector3<double> w_WB = v0.head<3>();       // angular
  const Vector3<double> v_WBo = v0.segment<3>(3);  // linear at Bo

  // Midpoint M is halfway between P and Q.
  // Bm is on B, coincident with M: p_BoBm = p_BQ - 0.5*p_PoQo.
  const Vector3<double> p_BoBm_W = p_BQ_W - 0.5 * p_PoQo_W;
  // Linear velocity of Bm: v_WBm = v_WBo + w_WB × p_BoBm.
  const Vector3<double> v_WBm = v_WBo + w_WB.cross(p_BoBm_W);

  // Body A is anchored, so vc = V_WBm (relative to zero).
  Vector6<double> vc;
  vc.head<3>() = w_WB;
  vc.tail<3>() = v_WBm;

  // Near-rigid regularization (from weld_constraints_pool.cc constants).
  constexpr double kBeta = IcfModel<double>::kBeta;
  const double taud = kBeta * dt / M_PI;
  const double dt_plus_taud = dt + taud;

  // Constraint function g0 = (a_PQ, p_PoQo).
  Vector6<double> g0;
  g0 << a_PQ_W, p_PoQo_W;

  // Bias velocity: v̂ = -g0 / (dt + τ_d).
  const Vector6<double> v_hat = -g0 / dt_plus_taud;

  // Regularization R is a uniform diagonal: R = (r_scale/mass_B) * I₆,
  // (body A is anchored so only B contributes).
  const double r_scale =
      (kBeta * kBeta * dt * dt) / (4.0 * M_PI * M_PI * dt * dt_plus_taud);
  const double R_scalar = r_scale / mass_B;

  // Expected impulse: γ = R⁻¹(v̂ - vc), with R diagonal and uniform.
  const Vector6<double> expected_gamma = (v_hat - vc) / R_scalar;

  // Expected weld cost: ℓ = ½(v̂ - vc)ᵀ R⁻¹ (v̂ - vc) = ½(v̂ - vc)ᵀ γ.
  const double expected_weld_cost = 0.5 * (v_hat - vc).dot(expected_gamma);

  // Expected momentum cost for v = v0.
  // A = M + dt*D (block diagonal), r = A*v0 - dt*k0.
  // momentum_cost = v0ᵀ(½A v0 - r).
  MatrixXd A_mat = model_.M0();
  A_mat.diagonal() += dt * model_.D0();
  const VectorXd Av0 = A_mat * v0;
  const VectorXd r = Av0 - dt * model_.k0();
  const double expected_momentum_cost = v0.dot(0.5 * Av0 - r);
  const double expected_total_cost =
      expected_momentum_cost + expected_weld_cost;

  // --- Verify computed values match hand calculation ---

  const Vector6<double>& gamma = data.weld_constraints_data().gamma(0);
  EXPECT_TRUE(CompareMatrices(gamma, expected_gamma, 4 * kEpsilon,
                              MatrixCompareType::relative));

  const double weld_cost = data.weld_constraints_data().ComputeCost();
  EXPECT_NEAR(weld_cost, expected_weld_cost,
              4 * kEpsilon * std::abs(expected_weld_cost));

  EXPECT_NEAR(data.ComputeMomentumCost(), expected_momentum_cost,
              4 * kEpsilon * std::abs(expected_momentum_cost));
  EXPECT_NEAR(data.ComputeCost(), expected_total_cost,
              4 * kEpsilon * std::abs(expected_total_cost));

  // --- Hand calculation of expected Hessian block for body B (clique 0) ---
  //
  // The full Hessian is H = A + weld_contribution, where A = M + dt*D is block
  // diagonal. For a weld-to-world constraint with floating body B, the weld
  // contribution to the (c_b, c_b) block is:
  //   H_BB = G_Bp = Φ(p_BoBm)ᵀ G Φ(p_BoBm)
  // where G = diag(R⁻¹) and Φ(p) = [I₃, 0; -p×, I₃] is the spatial shift
  // operator. Body B is floating so J_WB = I₆, giving H_BB = G_Bp directly.

  const double R_inv = 1.0 / R_scalar;

  // p_BoBm_W was already computed above for the velocity calculation.

  // Skew-symmetric matrix [p_BoBm]×.
  const Eigen::Matrix3d px = math::VectorToSkewSymmetric(p_BoBm_W);
  const Eigen::Matrix3d I3 = Eigen::Matrix3d::Identity();

  // G_Bp = Φᵀ G Φ with G = R⁻¹ I₆ (uniform scalar).
  // G_Bp = R⁻¹ [ I₃ - p×⋅p×  p× ]
  //            [    -p×      I₃ ]
  Matrix6<double> expected_H_BB;
  expected_H_BB.topLeftCorner<3, 3>() = R_inv * (I3 - px * px);
  expected_H_BB.topRightCorner<3, 3>() = R_inv * px;
  expected_H_BB.bottomLeftCorner<3, 3>() = -R_inv * px;
  expected_H_BB.bottomRightCorner<3, 3>() = R_inv * I3;

  // Expected Hessian block: A_clique0 + H_BB.
  const Matrix6<double> A_clique0 = A_mat.block<6, 6>(0, 0);
  const Matrix6<double> expected_hessian_block = A_clique0 + expected_H_BB;

  // Build Hessian, verify it is finite, and check the result for bodyB.
  std::vector<IcfHessian<double>> island_hessians;
  for (int i = 0; i < model_.partition().num_islands(); ++i) {
    island_hessians.emplace_back(*model_.MakeHessian(i, data));
  }
  const MatrixXd hessian =
      CombineSubHessians(model_.sparsity_pattern(), model_.partition(),
                         island_hessians)
          ->MakeDenseMatrix();
  EXPECT_TRUE(hessian.allFinite());

  const Matrix6<double> hessian_block_B = hessian.block<6, 6>(0, 0);
  EXPECT_TRUE(CompareMatrices(hessian_block_B, expected_hessian_block,
                              4 * kEpsilon, MatrixCompareType::relative));
}

/* Verifies the weld constraint between two dynamic bodies in different
cliques (cross-clique case). Parameterized to test both clique orderings:
  - false: bodyA=1 (clique 0), bodyB=2 (clique 1), i.e. c_b > c_a.
  - true:  bodyA=2 (clique 1), bodyB=1 (clique 0), i.e. c_a > c_b. */
class CrossCliqueWeldTest : public testing::TestWithParam<bool> {};

TEST_P(CrossCliqueWeldTest, CrossCliqueWeld) {
  const bool reverse_bodies = GetParam();

  IcfModel<double> model;
  MakeModelForWeld(&model);

  WeldConstraintsPool<double>& welds = model.weld_constraints_pool();
  welds.Resize(1);

  // Weld between body 1 (clique 0) and body 2 (clique 1).
  const Vector3<double> p_AP_W(0.1, 0.2, 0.3);
  const Vector3<double> p_BQ_W(0.0, 0.1, 0.0);
  const Vector3<double> p_PoQo_W(0.02, -0.01, 0.03);
  const Vector3<double> a_PQ_W(0.005, -0.003, 0.001);

  if (reverse_bodies) {
    // Body 2 = A (clique 1), Body 1 = B (clique 0), i.e. c_a > c_b.
    welds.Set(0, /*bodyA=*/2, /*bodyB=*/1, p_AP_W, p_BQ_W, p_PoQo_W, a_PQ_W);
  } else {
    // Body 1 = A (clique 0), Body 2 = B (clique 1), i.e. c_b > c_a.
    welds.Set(0, /*bodyA=*/1, /*bodyB=*/2, p_AP_W, p_BQ_W, p_PoQo_W, a_PQ_W);
  }

  model.SetSparsityPattern();

  IcfData<double> data;
  model.ResizeData(&data);
  const VectorXd v = model.v0();
  model.CalcAllData(v, &data);

  // Verify cost and impulse.
  EXPECT_GT(data.weld_constraints_data().ComputeCost(), 0.0);
  const Vector6<double>& gamma = data.weld_constraints_data().gamma(0);
  EXPECT_TRUE(gamma.allFinite());
  EXPECT_GT(gamma.norm(), 0.0);

  // Build Hessian and verify it has off-diagonal blocks.
  std::vector<IcfHessian<double>> island_hessians;
  for (int i = 0; i < model.partition().num_islands(); ++i) {
    island_hessians.emplace_back(*model.MakeHessian(i, data));
  }
  auto hessian = CombineSubHessians(model.sparsity_pattern(), model.partition(),
                                    island_hessians);
  const MatrixXd H_dense = hessian->MakeDenseMatrix();
  EXPECT_TRUE(H_dense.allFinite());

  // The off-diagonal block between clique 0 and clique 1 should be non-zero.
  const double off_diag_norm = H_dense.block<6, 6>(0, 6).norm();
  EXPECT_GT(off_diag_norm, 0.0);
}

INSTANTIATE_TEST_SUITE_P(
    WeldConstraintsPool, CrossCliqueWeldTest, testing::Bool(),
    [](const testing::TestParamInfo<bool>& test_param_info) {
      return test_param_info.param ? "CliqueAGreater" : "CliqueBGreater";
    });

/* Verifies that CalcCostAlongLine produces consistent derivatives using
AutoDiff. For each sampled α value, we verify the cost, first derivative, and
second derivative by comparing CalcCostAlongLine outputs against the
full-precision AutoDiff result obtained by evaluating CalcData at v + α·w. */
TEST_P(WeldConstraintsPoolParamTestAd, CalcCostAlongLine) {
  MakeModelForWeld(&model_);

  WeldConstraintsPool<AutoDiffXd>& welds = model_.weld_constraints_pool();
  welds.Resize(1);

  const Vector3<AutoDiffXd> p_AP_W(0.1, 0.0, 0.0);
  const Vector3<AutoDiffXd> p_BQ_W(0.0, 0.0, 0.0);
  const Vector3<AutoDiffXd> p_PoQo_W(0.05, 0.0, 0.0);
  const Vector3<AutoDiffXd> a_PQ_W(0.0, 0.0, 0.01);

  welds.Set(0, 0, 1, p_AP_W, p_BQ_W, p_PoQo_W, a_PQ_W);

  model_.SetSparsityPattern();

  const int nv = model_.num_velocities();
  IcfData<AutoDiffXd> data, scratch;
  model_.ResizeData(&data);
  model_.ResizeData(&scratch);

  // Compute data at the base point v = v0.
  const VectorX<AutoDiffXd> v = VectorXd::LinSpaced(nv, -1.0, 1.0);
  model_.CalcAllData(v, &data);

  // Arbitrary search direction.
  const VectorX<AutoDiffXd> w = VectorX<AutoDiffXd>::LinSpaced(nv, 0.1, 0.5);

  // Precompute search direction data.
  std::vector<IcfSearchDirectionData<AutoDiffXd>> search_data{3};
  for (int i = 0; i < model_.partition().num_islands(); ++i) {
    model_.CalcSearchDirectionData(data, w, i, &search_data[i]);
  }

  // Verify at several α values.
  for (double alpha_value : {-0.45, 0.0, 0.15, 0.34, 0.93, 1.32}) {
    // Make α the independent variable for AutoDiff.
    const AutoDiffXd alpha = {alpha_value, VectorXd::Ones(1)};

    // Compute the expected cost and its derivative w.r.t. α via AutoDiff.
    const VectorX<AutoDiffXd> v_alpha = v + alpha * w;
    model_.CalcAllData(v_alpha, &scratch);
    const double cost_expected = scratch.ComputeCost().value();
    const double dcost_expected = scratch.ComputeCost().derivatives()[0];
    const VectorXd w_times_H = math::ExtractGradient(scratch.gradient());
    const double d2cost_expected = w_times_H.dot(math::ExtractValue(w));

    // Compare against CalcCostAlongLine.
    AutoDiffXd total_dcost = 0, total_d2cost = 0;
    AutoDiffXd total_cost = 0;
    for (int i = 0; i < model_.partition().num_islands(); ++i) {
      AutoDiffXd dcost, d2cost;
      total_cost += model_.CalcCostAlongLine(alpha, data, i, search_data[i],
                                             &dcost, &d2cost);
      total_dcost += dcost;
      total_d2cost += d2cost;
    }
    EXPECT_NEAR(total_cost.value(), cost_expected,
                8 * kEpsilon * std::abs(cost_expected));
    EXPECT_NEAR(total_dcost.value(), dcost_expected,
                8 * kEpsilon * std::abs(dcost_expected));
    EXPECT_NEAR(total_d2cost.value(), d2cost_expected,
                8 * kEpsilon * std::abs(d2cost_expected));
  }
}

/* Verifies gradient consistency using AutoDiff. */
TEST_P(WeldConstraintsPoolParamTestAd, GradientConsistency) {
  MakeModelForWeld(&model_);

  WeldConstraintsPool<AutoDiffXd>& welds = model_.weld_constraints_pool();
  welds.Resize(1);

  const Vector3<AutoDiffXd> p_AP_W(0.1, 0.0, 0.0);
  const Vector3<AutoDiffXd> p_BQ_W(0.0, 0.0, 0.0);
  const Vector3<AutoDiffXd> p_PoQo_W(0.05, 0.0, 0.0);
  const Vector3<AutoDiffXd> a_PQ_W(0.0, 0.0, 0.01);

  welds.Set(0, 0, 1, p_AP_W, p_BQ_W, p_PoQo_W, a_PQ_W);

  model_.SetSparsityPattern();

  const int nv = model_.num_velocities();
  IcfData<AutoDiffXd> data;
  model_.ResizeData(&data);

  const VectorXd v_values = math::ExtractValue(model_.v0());
  VectorX<AutoDiffXd> v(nv);
  math::InitializeAutoDiff(v_values, &v);

  model_.CalcAllData(v, &data);

  // The AutoDiff derivatives of the cost give the full-precision gradient.
  const VectorXd cost_derivatives = data.ComputeCost().derivatives();
  const VectorXd gradient_value = math::ExtractValue(data.gradient());

  EXPECT_TRUE(CompareMatrices(gradient_value, cost_derivatives, 100 * kEpsilon,
                              MatrixCompareType::relative));
}

/* Verifies that reducing the weld constraint pool produces correct data. */
TEST_P(WeldConstraintsPoolParamTestD, Reduce) {
  AddWeldConstraints(&model_);
  model_.SetSparsityPattern();

  IcfData<double> data;
  model_.ResizeData(&data);
  const int nv = model_.num_velocities();
  const VectorXd v = VectorXd::LinSpaced(nv, -10, 10.0);
  model_.CalcAllData(v, &data);

  auto check_reduced = [&](const std::vector<int>& locked_dofs) {
    SCOPED_TRACE(fmt::format("locked_dofs [{}]", fmt::join(locked_dofs, ", ")));
    MakeModelReducible(&model_, locked_dofs);
    IcfModel<double> reduced_model;
    ReducedMapping mapping;
    model_.ReduceInto(&reduced_model, &mapping);

    // Check the data transmitted by pool.ReduceInto().
    const auto& full_pool = model_.weld_constraints_pool();
    const auto& reduced_pool = reduced_model.weld_constraints_pool();

    int r_k{0};  // Reduced constraints cursor.
    for (int k = 0; k < full_pool.num_constraints(); ++k) {
      SCOPED_TRACE(
          fmt::format("full constraint {} vs. reduced constraint {}", k, r_k));
      const auto& [a, b] = full_pool.body_pairs()[k];
      const int clique_b = model_.params().body_to_clique[b];
      const int clique_a = model_.params().body_to_clique[a];
      const bool have_b = mapping.clique_subsequence.participates(clique_b);
      const bool have_a =
          clique_a >= 0 && mapping.clique_subsequence.participates(clique_a);
      if (!(have_a || have_b)) {
        continue;
      }
      const bool is_flipped = have_a && !have_b;
      const auto& [r_a, r_b] = reduced_pool.body_pairs()[r_k];
      SCOPED_TRACE(fmt::format("flipped? {} have a? {} have b? {}", is_flipped,
                               have_a, have_b));
      if (is_flipped) {
        EXPECT_EQ(r_a, b);
        EXPECT_EQ(r_b, a);
        EXPECT_EQ(reduced_pool.p_AP_W()[r_k], full_pool.p_BQ_W()[k]);
        EXPECT_EQ(reduced_pool.p_BQ_W()[r_k], full_pool.p_AP_W()[k]);
        EXPECT_EQ(reduced_pool.p_PoQo_W()[r_k], -full_pool.p_PoQo_W()[k]);
        EXPECT_EQ(reduced_pool.g0()[r_k], -full_pool.g0()[k]);
      } else {
        EXPECT_EQ(r_a, a);
        EXPECT_EQ(r_b, b);
        EXPECT_EQ(reduced_pool.p_AP_W()[r_k], full_pool.p_AP_W()[k]);
        EXPECT_EQ(reduced_pool.p_BQ_W()[r_k], full_pool.p_BQ_W()[k]);
        EXPECT_EQ(reduced_pool.p_PoQo_W()[r_k], full_pool.p_PoQo_W()[k]);
        EXPECT_EQ(reduced_pool.g0()[r_k], full_pool.g0()[k]);
      }
      ++r_k;
    }
    EXPECT_EQ(ssize(reduced_pool.R()), r_k);
    EXPECT_EQ(reduced_pool.hessian_blocks_size(), r_k);
    EXPECT_EQ(reduced_pool.num_constraints(), r_k);
  };

  // Reduce by none; essentially, just copy.
  const std::vector<int> none_locked;
  check_reduced(none_locked);

  // Lock some arbitrary dofs.
  const std::vector<int> arbitrary_locked = {0, 17};
  check_reduced(arbitrary_locked);

  // Lock clique 0.
  const std::vector<int> clique0_locked = {0, 1, 2, 3, 4, 5};
  check_reduced(clique0_locked);

  // Lock clique 1.
  const std::vector<int> clique1_locked = {6, 7, 8, 9, 10, 11};
  check_reduced(clique1_locked);

  // Lock clique 2.
  const std::vector<int> clique2_locked = {12, 13, 14, 15, 16, 17};
  check_reduced(clique2_locked);

  // Lock everything.
  std::vector<int> all_locked(model_.num_velocities());
  std::iota(all_locked.begin(), all_locked.end(), 0);
  check_reduced(all_locked);
}

/* With every body in one clique, each body's Jacobian is nonzero in only six
of the clique's 18 columns, and the pool forms its Hessian blocks over only
those columns. Weld 1 connects bodies 2 and 3, whose columns don't overlap.
Checks that the Hessian still matches the derivative of the gradient. */
GTEST_TEST(WeldConstraintsPool, SingleCliqueHessianSparsity) {
  IcfModel<AutoDiffXd> model;
  MakeUnconstrainedModel(&model, /* single_clique = */ true);
  AddWeldConstraints(&model);
  model.SetSparsityPattern();
  ASSERT_EQ(model.num_cliques(), 1);
  ASSERT_EQ(model.clique_size(0), 18);

  IcfData<AutoDiffXd> data;
  model.ResizeData(&data);
  const int nv = model.num_velocities();
  VectorX<AutoDiffXd> v(nv);
  math::InitializeAutoDiff(VectorXd::LinSpaced(nv, -10, 10.0), &v);
  model.CalcAllData(v, &data);

  std::vector<IcfHessian<AutoDiffXd>> island_hessians;
  for (int i = 0; i < model.partition().num_islands(); ++i) {
    island_hessians.emplace_back(*model.MakeHessian(i, data));
  }
  const MatrixXd hessian =
      math::ExtractValue(CombineSubHessians(model.sparsity_pattern(),
                                            model.partition(), island_hessians)
                             ->MakeDenseMatrix());
  const MatrixXd gradient_derivatives = math::ExtractGradient(data.gradient());
  EXPECT_TRUE(CompareMatrices(hessian, gradient_derivatives, 10 * kEpsilon,
                              MatrixCompareType::relative));

  // Weld 1 couples bodies 2 and 3.
  EXPECT_GT((hessian.block<6, 6>(12, 6).norm()), 0.0);
}

/* Differentiates a model parameter, rather than the decision velocity. At
x = 0, the second column of J = [e0, x*e0] has zero values but nonzero
derivatives. Its Hessian cross term is x/R, whose derivative is 1/R. */
GTEST_TEST(WeldConstraintsPool, HessianPreservesZeroValueColumnDerivatives) {
  const auto calc_hessian = [](const AutoDiffXd& x) {
    IcfModel<AutoDiffXd> model;
    auto params = model.ReleaseParameters();
    params->time_step = 0.01;
    params->v0 = VectorX<AutoDiffXd>::Zero(2);
    params->M0 = MatrixX<AutoDiffXd>::Identity(2, 2);
    params->D0 = VectorX<AutoDiffXd>::Zero(2);
    params->k0 = VectorX<AutoDiffXd>::Zero(2);
    params->clique_sizes = {2};
    params->body_is_floating = {0, 0};
    params->body_mass = {1.0e20, 1.0};
    params->body_to_clique = {-1, 0};
    params->J_WB.Resize(2, 6, 2);
    params->J_WB[0].setZero();
    params->J_WB[1].setZero();
    params->J_WB[1](0, 0) = 1.0;
    params->J_WB[1](0, 1) = x;
    params->reduction.unlocked_dofs = {0, 1};
    params->reduction.per_clique_unlocked_dofs = {{0, 1}};
    model.ResetParameters(std::move(params));

    auto& welds = model.weld_constraints_pool();
    welds.Resize(1);
    const Vector3<AutoDiffXd> zero = Vector3<AutoDiffXd>::Zero();
    welds.Set(0, 0, 1, zero, zero, zero, zero);
    model.SetSparsityPattern();
    IcfData<AutoDiffXd> data;
    model.ResizeData(&data);
    model.CalcAllData(VectorX<AutoDiffXd>::Zero(2), &data);
    return model.MakeHessian(0, data)->MakeDenseMatrix();
  };

  const AutoDiffXd x(0.0, VectorXd::Ones(1));
  const MatrixX<AutoDiffXd> hessian = calc_hessian(x);
  const MatrixXd hessian_gradient = math::ExtractGradient(hessian, 1);
  const double step = 1.0e-6;
  const MatrixXd finite_difference =
      (math::ExtractValue(calc_hessian(AutoDiffXd(step))) -
       math::ExtractValue(calc_hessian(AutoDiffXd(-step)))) /
      (2.0 * step);
  const double inverse_regularization = hessian(0, 0).value() - 1.0;
  EXPECT_GT(inverse_regularization, 0.0);
  EXPECT_NEAR(finite_difference(0, 1), inverse_regularization, 1.0e-9);
  EXPECT_NEAR(finite_difference(1, 0), inverse_regularization, 1.0e-9);
  EXPECT_NEAR(hessian_gradient(2, 0), finite_difference(0, 1), 1.0e-9);
  EXPECT_NEAR(hessian_gradient(1, 0), finite_difference(1, 0), 1.0e-9);
}

INSTANTIATE_TEST_SUITE_P(FlipIslandsD, WeldConstraintsPoolParamTestD,
                         ::testing::Bool());
INSTANTIATE_TEST_SUITE_P(FlipIslandsAd, WeldConstraintsPoolParamTestAd,
                         ::testing::Bool());

}  // namespace
}  // namespace internal
}  // namespace icf
}  // namespace contact_solvers
}  // namespace multibody
}  // namespace drake
