#include "drake/multibody/contact_solvers/icf/icf_model.h"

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
#include "drake/multibody/contact_solvers/icf/icf_data.h"
#include "drake/multibody/contact_solvers/icf/icf_search_direction_data.h"
#include "drake/multibody/contact_solvers/icf/test_utilities/icf_model_test_helpers.h"
#include "drake/multibody/plant/slicing_and_indexing.h"

using Eigen::MatrixXd;
using Eigen::VectorXd;

namespace drake {
namespace multibody {
namespace contact_solvers {
namespace icf {
namespace internal {
namespace {

using multibody::internal::ExpandRows;
using multibody::internal::SelectRows;
using multibody::internal::SelectRowsCols;

constexpr double kEpsilon = std::numeric_limits<double>::epsilon();

/* Checks that a default constructed model is empty. */
GTEST_TEST(IcfModel, EmptyModel) {
  IcfModel<double> model;
  EXPECT_EQ(model.num_bodies(), 0);
  EXPECT_EQ(model.num_cliques(), 0);
  EXPECT_EQ(model.num_velocities(), 0);
  EXPECT_EQ(model.num_constraints(), 0);
  EXPECT_EQ(model.max_clique_size(), 0);

  EXPECT_EQ(model.M0().rows(), 0);
  EXPECT_EQ(model.M0().cols(), 0);
  EXPECT_EQ(model.v0().size(), 0);
  EXPECT_EQ(model.D0().size(), 0);
  EXPECT_EQ(model.k0().size(), 0);
  EXPECT_EQ(model.scale_factor().size(), 0);
  EXPECT_EQ(model.r().size(), 0);
}

/* Checks that an empty model is constructed with minimal heap allocations. */
GTEST_TEST(IcfModel, LimitMallocOnModelUpdate) {
  IcfModel<double> model;
  MakeUnconstrainedModel(&model);  // Memory is allocated here.
  EXPECT_EQ(model.num_bodies(), 4);
  EXPECT_EQ(model.num_cliques(), 3);
  EXPECT_EQ(model.num_velocities(), 18);
  EXPECT_EQ(model.num_constraints(), 0);
  EXPECT_EQ(model.max_clique_size(), 6);

  EXPECT_EQ(model.M0().rows(), 18);
  EXPECT_EQ(model.M0().cols(), 18);
  EXPECT_EQ(model.v0().size(), 18);
  EXPECT_EQ(model.D0().size(), 18);
  EXPECT_EQ(model.k0().size(), 18);
  EXPECT_EQ(model.scale_factor().size(), 18);
  EXPECT_EQ(model.r().size(), 18);
  EXPECT_EQ(model.A(0).rows(), 6);
  EXPECT_EQ(model.A(0).cols(), 6);

  // Updating on the same size model should cause no new allocations.
  {
    drake::test::LimitMalloc guard;
    MakeUnconstrainedModel(&model);
  }

  IcfModel<double> reduced_model;
  ReducedMapping mapping;
  // Do a non-reducing reduce to allocate storage in the reduced model.
  MakeModelReducible(&model, {});
  model.ReduceInto(&reduced_model, &mapping);

  // Reducing into a same size model should cause no new allocations.
  {
    // TODO(#23912): measured 10 allocations:
    // 4 in ReduceInto itself (selects on Eigen params).
    // 6 in SetSparsityPattern.
    drake::test::LimitMalloc guard({10});
    model.ReduceInto(&reduced_model, &mapping);
  }

  // Reducing into a smaller model should have minimal allocations.
  MakeModelReducible(&model, {2, 16});
  {
    // TODO(#23912): measured 13 allocations:
    // 4 in ReduceInto itself (selects on Eigen params).
    // 3 in ResetParameters.
    // 6 in SetSparsityPattern.
    drake::test::LimitMalloc guard({13});
    model.ReduceInto(&reduced_model, &mapping);
  }
}

/* Checks the heap allocations in SetSparsityPattern() for a multi-island model,
since it runs every step. Each of the 3 cliques is its own island. */
GTEST_TEST(IcfModel, LimitMallocOnSetSparsityPattern) {
  IcfModel<double> model;
  MakeUnconstrainedModel(&model);  // Memory is allocated here.
  model.SetSparsityPattern();      // So is memory for the first partition.
  ASSERT_EQ(model.partition().num_islands(), 3);

  {
    // TODO(#23912): measured 15 allocations: 6 for the global sparsity pattern
    // and 3 per island (block sizes, neighbors, and its one neighbor list).
    drake::test::LimitMalloc guard({15});
    model.SetSparsityPattern();
  }
  EXPECT_EQ(model.partition().num_islands(), 3);
}

GTEST_TEST(IcfModel, ReducedMapping) {
  IcfModel<double> model;
  MakeUnconstrainedModel(&model);

  IcfModel<double> reduced_model;
  ReducedMapping mapping;

  auto check_permutations_are_sorted = [](const ReducedMapping& m,
                                          std::string_view message) {
    SCOPED_TRACE(message);
    EXPECT_TRUE(
        std::ranges::is_sorted(m.velocity_subsequence.inverse_permutation()));
    EXPECT_TRUE(
        std::ranges::is_sorted(m.clique_subsequence.inverse_permutation()));
    for (const auto& clique_dofs : m.clique_dof_subsequences) {
      EXPECT_TRUE(std::ranges::is_sorted(clique_dofs.inverse_permutation()));
    }
  };

  // Lock some arbitrary dofs.
  const std::vector<int> arbitrary_locked = {0, 17};
  MakeModelReducible(&model, arbitrary_locked);
  model.ReduceInto(&reduced_model, &mapping);
  check_permutations_are_sorted(mapping, "arbitrary dofs");
  EXPECT_EQ(mapping.velocity_subsequence.permuted_domain_size(), 16);
  for (auto dof : arbitrary_locked) {
    EXPECT_FALSE(mapping.velocity_subsequence.participates(dof));
  }
  EXPECT_EQ(mapping.clique_subsequence.permuted_domain_size(), 3);
  EXPECT_EQ(mapping.clique_dof_subsequences.at(0).permuted_domain_size(), 5);
  EXPECT_FALSE(mapping.clique_dof_subsequences.at(0).participates(0));
  EXPECT_EQ(mapping.clique_dof_subsequences.at(1).permuted_domain_size(), 6);
  EXPECT_EQ(mapping.clique_dof_subsequences.at(2).permuted_domain_size(), 5);
  // In clique 2, we've locked overall DOF 17, which is clique-local DOF 5.
  EXPECT_FALSE(mapping.clique_dof_subsequences.at(2).participates(5));

  // Lock an entire clique.
  const std::vector<int> clique0_locked = {0, 1, 2, 3, 4, 5};
  MakeModelReducible(&model, clique0_locked);
  model.ReduceInto(&reduced_model, &mapping);
  check_permutations_are_sorted(mapping, "clique0 locked");
  EXPECT_EQ(mapping.velocity_subsequence.permuted_domain_size(), 12);
  for (auto dof : clique0_locked) {
    EXPECT_FALSE(mapping.velocity_subsequence.participates(dof));
  }
  EXPECT_EQ(mapping.clique_subsequence.permuted_domain_size(), 2);
  EXPECT_FALSE(mapping.clique_subsequence.participates(0));
  EXPECT_EQ(mapping.clique_dof_subsequences.at(0).permuted_domain_size(), 0);
  EXPECT_EQ(mapping.clique_dof_subsequences.at(1).permuted_domain_size(), 6);
  EXPECT_EQ(mapping.clique_dof_subsequences.at(2).permuted_domain_size(), 6);

  // Lock everything.
  std::vector<int> all_locked(model.num_velocities());
  std::iota(all_locked.begin(), all_locked.end(), 0);
  MakeModelReducible(&model, all_locked);
  model.ReduceInto(&reduced_model, &mapping);
  check_permutations_are_sorted(mapping, "all locked");
  EXPECT_EQ(mapping.velocity_subsequence.permuted_domain_size(), 0);
  for (auto dof : all_locked) {
    EXPECT_FALSE(mapping.velocity_subsequence.participates(dof));
  }
  EXPECT_EQ(mapping.clique_subsequence.permuted_domain_size(), 0);
  EXPECT_FALSE(mapping.clique_subsequence.participates(0));
  EXPECT_EQ(mapping.clique_dof_subsequences.at(0).permuted_domain_size(), 0);
  EXPECT_EQ(mapping.clique_dof_subsequences.at(1).permuted_domain_size(), 0);
  EXPECT_EQ(mapping.clique_dof_subsequences.at(2).permuted_domain_size(), 0);
}

GTEST_TEST(IcfModel, ReducedDataAndHessian) {
  IcfModel<double> model;
  IcfData<double> data;
  std::unique_ptr<IcfHessian<double>> hessian;
  MakeUnconstrainedModel(&model);
  model.SetSparsityPattern();
  model.ResizeData(&data);
  auto v = VectorX<double>::Zero(model.num_velocities());
  model.CalcAllData(v, &data);
  std::vector<IcfHessian<double>> island_hessians;
  for (int i = 0; i < model.partition().num_islands(); ++i) {
    island_hessians.emplace_back(*model.MakeHessian(i, data));
  }
  hessian = CombineSubHessians(model.sparsity_pattern(), model.partition(),
                               island_hessians);

  // The Hessian made by the reduced model should be the same as the
  // unlocked-dofs slice of the Hessian made by the full model.
  auto check_reduced_hessian = [&](const std::vector<int>& locked_dofs) {
    IcfModel<double> reduced_model;
    ReducedMapping mapping;
    VectorX<double> reduced_v;
    IcfData<double> reduced_data;

    MakeModelReducible(&model, locked_dofs);
    model.ReduceInto(&reduced_model, &mapping);
    reduced_v = VectorX<double>::Zero(reduced_model.num_velocities());
    reduced_model.SetSparsityPattern();
    reduced_model.ResizeData(&reduced_data);
    reduced_model.CalcAllData(reduced_v, &reduced_data);
    std::vector<IcfHessian<double>> reduced_island_hessians;
    for (int i = 0; i < reduced_model.partition().num_islands(); ++i) {
      reduced_island_hessians.emplace_back(
          *reduced_model.MakeHessian(i, reduced_data));
    }
    const MatrixXd reduced_hessian =
        CombineSubHessians(reduced_model.sparsity_pattern(),
                           reduced_model.partition(), reduced_island_hessians)
            ->MakeDenseMatrix();
    auto sliced_hessian =
        SelectRowsCols(hessian->MakeDenseMatrix(),
                       mapping.velocity_subsequence.inverse_permutation());
    EXPECT_TRUE(CompareMatrices(sliced_hessian, reduced_hessian));
  };

  // Reduce by none; essentially, just copy.
  const std::vector<int> none_locked;
  check_reduced_hessian(none_locked);

  // Lock some arbitrary dofs.
  const std::vector<int> arbitrary_locked = {0, 17};
  check_reduced_hessian(arbitrary_locked);

  // Lock an entire clique.
  const std::vector<int> clique0_locked = {0, 1, 2, 3, 4, 5};
  check_reduced_hessian(clique0_locked);

  // Lock an entire clique.
  const std::vector<int> clique1_locked = {6, 7, 8, 9, 10, 11};
  check_reduced_hessian(clique1_locked);

  // Lock everything.
  std::vector<int> all_locked(model.num_velocities());
  std::iota(all_locked.begin(), all_locked.end(), 0);
  check_reduced_hessian(all_locked);
}

GTEST_TEST(IcfModel, ReducedV_WB0) {
  IcfModel<double> model;
  IcfData<double> data;
  MakeUnconstrainedModel(&model);

  // The V_WB0s made by the reduced model are one of:
  // * 0, if body is anchored or all its dofs are locked,
  // * equal to the full model, if the body is floating and not locked,
  // * equal to the full model's Jacobian, multiplied by a velocity with locked
  // * dofs set to 0.
  auto check_reduced_V_WB0 = [&](const std::vector<int>& locked_dofs) {
    SCOPED_TRACE(fmt::format("locked_dofs [{}]", fmt::join(locked_dofs, ", ")));
    IcfModel<double> reduced_model;
    ReducedMapping mapping;

    MakeModelReducible(&model, locked_dofs);
    model.ReduceInto(&reduced_model, &mapping);
    for (int b = 0; b < model.num_bodies(); ++b) {
      SCOPED_TRACE(fmt::format("body {}", b));
      const Vector6<double> V_WB0 = model.V_WB0(b);
      const Vector6<double> reduced_V_WB0 = reduced_model.V_WB0(b);
      const int reduced_clique = reduced_model.params().body_to_clique.at(b);
      if (model.is_anchored(b) || reduced_clique < 0) {
        EXPECT_TRUE(CompareMatrices(Vector6<double>::Zero(), reduced_V_WB0));
        // Also check that the corresponding Jacobian is 0 size.
        EXPECT_EQ(reduced_model.params().J_WB[b].cols(), 0);
      } else if (model.is_floating(b)) {
        EXPECT_TRUE(CompareMatrices(V_WB0, reduced_V_WB0));
      } else {
        const std::vector<int>& unlocked_dofs =
            mapping.velocity_subsequence.inverse_permutation();
        // Make a full velocity with 0 for locked dofs.
        const VectorXd re_expanded_velocity =
            ExpandRows(SelectRows(model.v0(), unlocked_dofs),
                       model.num_velocities(), unlocked_dofs);
        // Make a clique-local velocity with 0 for locked dofs.
        const int clique = model.params().body_to_clique.at(b);
        const VectorXd clique_velocity =
            model.clique_segment(clique, re_expanded_velocity);
        const Vector6d expected_V_WB0 =
            model.params().J_WB[b] * clique_velocity;
        EXPECT_TRUE(CompareMatrices(expected_V_WB0, reduced_V_WB0));
      }
    }
  };

  // Reduce by none; essentially, just copy.
  const std::vector<int> none_locked;
  check_reduced_V_WB0(none_locked);

  // Lock some arbitrary dofs.
  const std::vector<int> arbitrary_locked = {0, 17};
  check_reduced_V_WB0(arbitrary_locked);

  // Lock an entire clique.
  const std::vector<int> clique0_locked = {0, 1, 2, 3, 4, 5};
  check_reduced_V_WB0(clique0_locked);

  // Lock everything.
  std::vector<int> all_locked(model.num_velocities());
  std::iota(all_locked.begin(), all_locked.end(), 0);
  check_reduced_V_WB0(all_locked);
}

/* Iterates over each body to check sizes and such. */
GTEST_TEST(IcfModel, PerBodyElements) {
  IcfModel<double> model;
  MakeUnconstrainedModel(&model);
  EXPECT_EQ(model.num_bodies(), 4);
  EXPECT_EQ(model.num_velocities(), 18);

  const VectorXd& v = model.v0();

  // We'll fill this with ones, clique by clique.
  VectorXd mutable_vector = VectorXd::Zero(model.num_velocities());

  int num_anchored = 0;
  int num_floating = 0;
  for (int b = 0; b < model.num_bodies(); ++b) {
    const Vector6d& V_WB = model.V_WB0(b);
    const int c = model.body_to_clique(b);
    const int clique_nv = model.clique_size(c);

    if (model.is_anchored(b)) {
      ++num_anchored;
      EXPECT_LT(c, 0);
      EXPECT_EQ(clique_nv, 0);

      // Spatial velocity should be zero.
      EXPECT_TRUE(CompareMatrices(V_WB, Vector6d::Zero(), kEpsilon,
                                  MatrixCompareType::relative));
    } else if (model.is_floating(b)) {
      ++num_floating;
      EXPECT_GE(c, 0);
      EXPECT_EQ(clique_nv, 6);

      // Spatial velocity should equal v0 segment.
      const Vector6d& V_WB_expected = model.clique_segment(c, v);
      EXPECT_TRUE(CompareMatrices(V_WB, V_WB_expected, kEpsilon,
                                  MatrixCompareType::relative));

    } else {
      EXPECT_GE(c, 0);

      // Spatial velocity should equal J_WB * v0 segment.
      const Matrix6X<double>& J_WB = model.J_WB(b);
      EXPECT_EQ(J_WB.cols(), clique_nv);
      const Vector6d V_WB_expected = J_WB * model.clique_segment(c, v);
      EXPECT_TRUE(CompareMatrices(V_WB, V_WB_expected, kEpsilon,
                                  MatrixCompareType::relative));
    }

    EXPECT_GT(model.body_mass(b), 0.0);
    if (!model.is_anchored(b)) {
      EXPECT_GT(model.clique_diagonal_mass_inverse(c).minCoeff(), 0.0);
      model.mutable_clique_segment(c, &mutable_vector) +=
          VectorXd::Ones(clique_nv);
    }
  }

  // Our mutable vector should now be filled with ones in each clique segment.
  // Any zeros would indicate that a segment was missed, while twos would
  // indicate that a segment was double counted.
  EXPECT_TRUE(CompareMatrices(mutable_vector,
                              VectorXd::Ones(model.num_velocities()), kEpsilon,
                              MatrixCompareType::relative));

  // We should have exactly one floating body and one anchored body.
  EXPECT_EQ(num_floating, 1);
  EXPECT_EQ(num_anchored, 1);
}

/* Checks that per-island evaluation zeroes the spatial velocities of anchored
bodies, and leaves those of other islands' bodies untouched, even when the
buffers start out filled with garbage. */
GTEST_TEST(IcfModel, IslandSpatialVelocities) {
  IcfModel<double> model;
  MakeUnconstrainedModel(&model);
  model.SetSparsityPattern();
  const int num_islands = model.partition().num_islands();
  ASSERT_GT(num_islands, 1);
  ASSERT_TRUE(model.is_anchored(0));

  const int nv = model.num_velocities();
  const VectorXd v = VectorXd::LinSpaced(nv, -1.0, 1.0);
  const VectorXd w = VectorXd::LinSpaced(nv, 0.1, -0.2);
  const Vector6d kGarbage =
      Vector6d::Constant(std::numeric_limits<double>::quiet_NaN());
  auto fill_with_garbage = [&](EigenPool<Vector6d>* pool) {
    pool->Resize(model.num_bodies(), 6, 1);
    for (int b = 0; b < pool->size(); ++b) (*pool)[b] = kGarbage;
  };

  for (int island = 0; island < num_islands; ++island) {
    SCOPED_TRACE(fmt::format("island = {}", island));
    IcfData<double> data;
    model.ResizeData(&data);
    data.set_v(v);
    IcfSearchDirectionData<double> search_data;
    EigenPool<Vector6d>& V_WB_alpha = data.scratch().V_WB_alpha;
    fill_with_garbage(&data.mutable_V_WB());
    fill_with_garbage(&search_data.U);
    fill_with_garbage(&V_WB_alpha);

    // Evaluate only this island: data, search direction, and line search.
    model.CalcData(island, &data);
    model.CalcSearchDirectionData(data, w, island, &search_data);
    double dcost, d2cost;
    model.CalcCostAlongLine(0.5, data, island, search_data, &dcost, &d2cost);

    for (int b = 0; b < model.num_bodies(); ++b) {
      SCOPED_TRACE(fmt::format("body = {}", b));
      if (model.is_anchored(b)) {
        EXPECT_EQ(data.V_WB()[b], Vector6d::Zero());
        EXPECT_EQ(search_data.U[b], Vector6d::Zero());
        EXPECT_EQ(V_WB_alpha[b], Vector6d::Zero());
      } else if (model.partition().clique_to_island(model.body_to_clique(b)) !=
                 island) {
        EXPECT_TRUE(data.V_WB()[b].array().isNaN().all());
        EXPECT_TRUE(search_data.U[b].array().isNaN().all());
        EXPECT_TRUE(V_WB_alpha[b].array().isNaN().all());
      }
    }
  }
}

/* Checks that evaluating one island writes exactly that island's entries of the
data: they match a reference evaluation of all islands, while every entry owned
by another (not yet evaluated) island keeps a sentinel value. The islands are
evaluated one at a time, in both orders. */
GTEST_TEST(IcfModel, IslandCalcDataLeavesOtherIslandsUntouched) {
  IcfModel<double> model;
  MakeUnconstrainedModel(&model);
  AddCouplerConstraint(&model);
  AddGainConstraints(&model);
  AddLimitConstraints(&model);
  AddPatchConstraints(&model);
  model.SetSparsityPattern();
  const int num_islands = model.partition().num_islands();
  ASSERT_EQ(num_islands, 2);
  ASSERT_GT(model.island_patches().items(0).size(), 0);
  ASSERT_GT(model.island_patches().items(1).size(), 0);

  const int nv = model.num_velocities();
  const VectorXd v = VectorXd::LinSpaced(nv, -0.5, 0.7);
  IcfData<double> reference;
  model.ResizeData(&reference);
  model.CalcAllData(v, &reference);

  constexpr double kSentinel = 1234.5;
  for (const std::vector<int>& order :
       {std::vector<int>{0, 1}, std::vector<int>{1, 0}}) {
    SCOPED_TRACE(fmt::format("order = {}", fmt::join(order, ", ")));
    IcfData<double> data;
    model.ResizeData(&data);
    data.set_v(v);
    data.mutable_gradient().setConstant(kSentinel);
    data.mutable_Av().setConstant(kSentinel);
    for (int b = 0; b < model.num_bodies(); ++b) {
      data.mutable_V_WB()[b].setConstant(kSentinel);
    }
    PatchConstraintsDataPool<double>& patch_data =
        data.mutable_patch_constraints_data();
    std::ranges::fill(patch_data.mutable_cost_pool(), kSentinel);
    for (int i = 0; i < num_islands; ++i) {
      data.set_island_cost(i, kSentinel);
      data.set_island_momentum_cost(i, kSentinel);
    }

    std::vector<bool> evaluated(num_islands, false);
    for (int active : order) {
      SCOPED_TRACE(fmt::format("after evaluating island {}", active));
      model.CalcData(active, &data);
      evaluated[active] = true;

      for (int i = 0; i < num_islands; ++i) {
        if (evaluated[i]) {
          EXPECT_EQ(data.island_cost(i), reference.island_cost(i));
          EXPECT_EQ(data.island_momentum_cost(i),
                    reference.island_momentum_cost(i));
        } else {
          EXPECT_EQ(data.island_cost(i), kSentinel);
          EXPECT_EQ(data.island_momentum_cost(i), kSentinel);
        }
      }
      for (int c = 0; c < model.num_cliques(); ++c) {
        const bool done = evaluated[model.partition().clique_to_island(c)];
        const VectorXd sentinel =
            VectorXd::Constant(model.clique_size(c), kSentinel);
        EXPECT_EQ(
            model.clique_segment(c, data.gradient()),
            done ? model.clique_segment(c, reference.gradient()) : sentinel);
        EXPECT_EQ(model.clique_segment(c, data.Av()),
                  done ? model.clique_segment(c, reference.Av()) : sentinel);
      }
      for (int b = 0; b < model.num_bodies(); ++b) {
        if (model.is_anchored(b)) {
          EXPECT_EQ(data.V_WB()[b], Vector6d::Zero());
          continue;
        }
        const bool done = evaluated[model.partition().clique_to_island(
            model.body_to_clique(b))];
        EXPECT_EQ(data.V_WB()[b], done ? Vector6d(reference.V_WB()[b])
                                       : Vector6d::Constant(kSentinel));
      }
      for (int i = 0; i < num_islands; ++i) {
        for (int p : model.island_patches().items(i)) {
          EXPECT_EQ(patch_data.cost_pool()[p],
                    evaluated[i]
                        ? reference.patch_constraints_data().cost_pool()[p]
                        : kSentinel);
        }
      }
    }
  }
}

/* Checks that gradients are computed correctly, even in the presence of
constraints. */
GTEST_TEST(IcfModel, CalcGradients) {
  IcfModel<AutoDiffXd> model;
  MakeUnconstrainedModel(&model);
  AddBallConstraints(&model);
  AddCouplerConstraint(&model);
  AddDistanceConstraints(&model);
  AddGainConstraints(&model);
  model.joint_friction_constraints_pool().Add(2, 3, 1.0);
  AddLimitConstraints(&model);
  AddPatchConstraints(&model);
  AddWeldConstraints(&model);
  model.SetSparsityPattern();
  const int nv = model.num_velocities();

  IcfData<AutoDiffXd> data;
  model.ResizeData(&data);
  EXPECT_EQ(data.num_velocities(), nv);
  EXPECT_EQ(model.num_constraints(), 15);

  VectorXd v_values = VectorXd::LinSpaced(nv, -10.0, 10.0);
  VectorX<AutoDiffXd> v(nv);
  math::InitializeAutoDiff(v_values, &v);

  model.CalcAllData(v, &data);

  const VectorXd cost_derivatives = data.ComputeCost().derivatives();
  const VectorXd gradient_value = math::ExtractValue(data.gradient());

  EXPECT_TRUE(CompareMatrices(gradient_value, cost_derivatives, 100 * kEpsilon,
                              MatrixCompareType::relative));
}

/* Checks the Hessian for a problem with a single clique. */
GTEST_TEST(IcfModel, CalcDenseHessian) {
  IcfModel<AutoDiffXd> model;
  MakeUnconstrainedModel(&model, true /* single cliques */);
  AddBallConstraints(&model);
  AddCouplerConstraint(&model);
  AddDistanceConstraints(&model);
  AddGainConstraints(&model);
  model.joint_friction_constraints_pool().Add(0, 0, 1.0);
  AddLimitConstraints(&model);
  AddPatchConstraints(&model);
  AddWeldConstraints(&model);
  model.SetSparsityPattern();
  EXPECT_EQ(model.num_cliques(), 1);
  EXPECT_EQ(model.num_velocities(), 18);
  const int nv = model.num_velocities();

  IcfData<AutoDiffXd> data;
  model.ResizeData(&data);
  EXPECT_EQ(data.num_velocities(), model.num_velocities());

  VectorXd v_values = VectorXd::LinSpaced(nv, -10, 10.0);
  VectorX<AutoDiffXd> v(nv);
  math::InitializeAutoDiff(v_values, &v);

  model.CalcAllData(v, &data);
  MatrixXd gradient_derivatives = math::ExtractGradient(data.gradient());

  ASSERT_EQ(model.partition().num_islands(), 1);
  auto hessian = model.MakeHessian(0, data);
  MatrixXd hessian_value = math::ExtractValue(hessian->MakeDenseMatrix());

  // This tolerance is set to the lowest change-detector value that doesn't
  // break CI but will trip if anything changes.
  constexpr double kTolerance = 14 * kEpsilon;
  EXPECT_TRUE(CompareMatrices(hessian_value, gradient_derivatives, kTolerance,
                              MatrixCompareType::relative));

  // Now we'll only update the values.
  v_values = VectorXd::LinSpaced(nv, -3.0, 7.0);
  v_values[0] =
      0.0;  // The friction constraint switches from sliding to sticking.
  math::InitializeAutoDiff(v_values, &v);
  model.CalcAllData(v, &data);
  ASSERT_EQ(model.partition().num_islands(), 1);
  model.UpdateHessian(0, data, hessian.get());

  gradient_derivatives = math::ExtractGradient(data.gradient());
  hessian_value = math::ExtractValue(hessian->MakeDenseMatrix());

  EXPECT_TRUE(CompareMatrices(hessian_value, gradient_derivatives, kTolerance,
                              MatrixCompareType::relative));
}

/* Checks that we get the same result for the same problem, regardless of how we
break out the cliques. */
GTEST_TEST(IcfModel, SingleVsMultipleCliques) {
  IcfModel<double> model_single;
  MakeUnconstrainedModel(&model_single, true);
  AddBallConstraints(&model_single);
  AddCouplerConstraint(&model_single);
  AddDistanceConstraints(&model_single);
  AddGainConstraints(&model_single);
  AddLimitConstraints(&model_single);
  AddPatchConstraints(&model_single);
  AddWeldConstraints(&model_single);
  model_single.SetSparsityPattern();
  EXPECT_EQ(model_single.num_cliques(), 1);
  EXPECT_EQ(model_single.num_velocities(), 18);

  IcfModel<double> model_multiple;
  MakeUnconstrainedModel(&model_multiple, false);
  AddBallConstraints(&model_multiple);
  AddCouplerConstraint(&model_multiple);
  AddDistanceConstraints(&model_multiple);
  AddGainConstraints(&model_multiple);
  AddLimitConstraints(&model_multiple);
  AddPatchConstraints(&model_multiple);
  AddWeldConstraints(&model_multiple);
  model_multiple.SetSparsityPattern();
  EXPECT_EQ(model_multiple.num_cliques(), 3);
  EXPECT_EQ(model_multiple.num_velocities(), 18);

  // Allocate data.
  IcfData<double> data_single;
  model_single.ResizeData(&data_single);
  IcfData<double> data_multiple;
  model_multiple.ResizeData(&data_multiple);

  // Compute data.
  const int nv = model_single.num_velocities();
  const VectorXd v = VectorXd::LinSpaced(nv, -10, 10.0);
  model_single.CalcAllData(v, &data_single);
  model_multiple.CalcAllData(v, &data_multiple);

  // Compute Hessians.
  ASSERT_EQ(model_single.partition().num_islands(), 1);
  auto hessian_single = model_single.MakeHessian(0, data_single);
  ASSERT_EQ(model_multiple.partition().num_islands(), 1);
  auto hessian_multiple = model_multiple.MakeHessian(0, data_multiple);
  MatrixXd H_single = hessian_single->MakeDenseMatrix();
  MatrixXd H_multiple = hessian_multiple->MakeDenseMatrix();

  // Verify sparsity patterns.
  EXPECT_EQ(hessian_single->block_rows(), 1);
  EXPECT_EQ(hessian_single->block_cols(), 1);
  EXPECT_EQ(hessian_multiple->block_rows(), 3);
  EXPECT_EQ(hessian_multiple->block_cols(), 3);

  EXPECT_EQ(model_single.sparsity_pattern().block_sizes(),
            std::vector<int>({18}));
  EXPECT_EQ(model_multiple.sparsity_pattern().block_sizes(),
            std::vector<int>({6, 6, 6}));

  // Cost, gradient, and Hessian should be the same regardless of sparsity.
  // We use 100 * kEpsilon because cross-clique weld constraints accumulate
  // slightly different round-off when the same problem is decomposed into one
  // vs. three cliques.
  EXPECT_NEAR(data_single.ComputeCost(), data_multiple.ComputeCost(),
              100 * kEpsilon);
  EXPECT_TRUE(CompareMatrices(data_single.gradient(), data_multiple.gradient(),
                              100 * kEpsilon, MatrixCompareType::relative));
  EXPECT_TRUE(CompareMatrices(H_single, H_multiple, 100 * kEpsilon,
                              MatrixCompareType::relative));
}

/* Checks that our exact linesearch computations are correct. */
GTEST_TEST(IcfModel, CalcCostAlongLine) {
  IcfModel<AutoDiffXd> model;
  MakeUnconstrainedModel(&model);
  AddBallConstraints(&model);
  AddCouplerConstraint(&model);
  AddDistanceConstraints(&model);
  AddGainConstraints(&model);
  // The search crosses the stiction threshold at |v[0]| ≈ 0.033.
  model.joint_friction_constraints_pool().Add(0, 0, 1000.0);
  AddLimitConstraints(&model);
  AddPatchConstraints(&model);
  AddWeldConstraints(&model);
  model.SetSparsityPattern();
  EXPECT_EQ(model.num_cliques(), 3);
  EXPECT_EQ(model.num_velocities(), 18);
  EXPECT_EQ(model.num_constraints(), 15);

  // Allocate data, and additional scratch.
  IcfData<AutoDiffXd> data, scratch;
  model.ResizeData(&data);
  model.ResizeData(&scratch);

  // Compute data.
  const int nv = model.num_velocities();
  const VectorX<AutoDiffXd> v = VectorXd::LinSpaced(nv, 0.05, 0.01);
  model.CalcAllData(v, &data);

  // Allocate search direction.
  const VectorX<AutoDiffXd> w = VectorX<AutoDiffXd>::LinSpaced(
      nv, 0.1, -0.2);  // Arbitrary search direction.
  ASSERT_EQ(model.partition().num_islands(), 1);
  IcfSearchDirectionData<AutoDiffXd> search_data;
  model.CalcSearchDirectionData(data, w, 0, &search_data);

  // Try-out a set of arbitrary values.
  for (double alpha_value : {-0.45, 0., 0.15, 0.34, 0.93, 1.32}) {
    const AutoDiffXd alpha = {
        alpha_value, VectorXd::Ones(1) /* This is the independent variable */};

    const VectorX<AutoDiffXd> v_alpha = v + alpha * w;
    model.CalcAllData(v_alpha, &scratch);
    const double cost_expected = scratch.ComputeCost().value();
    const double momentum_cost_expected = scratch.ComputeMomentumCost().value();
    const double dcost_expected = scratch.ComputeCost().derivatives()[0];
    const VectorXd w_times_H = math::ExtractGradient(scratch.gradient());
    const double d2cost_expected = w_times_H.dot(math::ExtractValue(w));

    // Verify pre-computed terms are correct.
    const AutoDiffXd a = search_data.a;
    const AutoDiffXd b = search_data.b;
    const AutoDiffXd c = search_data.c;
    const double momentum_cost =
        (a * alpha * alpha / 2.0 + b * alpha + c).value();
    EXPECT_NEAR(momentum_cost, momentum_cost_expected,
                8 * kEpsilon * abs(momentum_cost_expected));

    AutoDiffXd dcost, d2cost;
    const AutoDiffXd cost =
        model.CalcCostAlongLine(alpha, data, 0, search_data, &dcost, &d2cost);
    EXPECT_NEAR(cost.value(), cost_expected, 8 * kEpsilon * abs(cost_expected));
    EXPECT_NEAR(dcost.value(), dcost_expected,
                8 * kEpsilon * abs(dcost_expected));
    EXPECT_NEAR(d2cost.value(), d2cost_expected,
                8 * kEpsilon * abs(d2cost_expected));
  }
}

/* Checks that updating the time step produces the same result as creating a new
model from scratch. */
GTEST_TEST(IcfModel, UpdateTimeStep) {
  IcfModel<double> model_original;
  MakeUnconstrainedModel(&model_original, false, 0.02);
  AddBallConstraints(&model_original);
  AddCouplerConstraint(&model_original);
  AddDistanceConstraints(&model_original);
  AddGainConstraints(&model_original);
  AddLimitConstraints(&model_original);
  AddPatchConstraints(&model_original);
  AddWeldConstraints(&model_original);
  model_original.SetSparsityPattern();
  EXPECT_EQ(model_original.num_cliques(), 3);
  EXPECT_EQ(model_original.num_velocities(), 18);
  EXPECT_EQ(model_original.time_step(), 0.02);
  EXPECT_EQ(model_original.num_constraints(), 14);

  const double new_time_step = 0.003;

  // Create a second model from scratch with the new time step.
  IcfModel<double> model_new;
  MakeUnconstrainedModel(&model_new, false, new_time_step);
  AddBallConstraints(&model_new);
  AddCouplerConstraint(&model_new);
  AddDistanceConstraints(&model_new);
  AddGainConstraints(&model_new);
  AddLimitConstraints(&model_new);
  AddPatchConstraints(&model_new);
  AddWeldConstraints(&model_new);
  model_new.SetSparsityPattern();
  EXPECT_EQ(model_new.num_cliques(), 3);
  EXPECT_EQ(model_new.num_velocities(), 18);
  EXPECT_EQ(model_new.time_step(), new_time_step);
  EXPECT_EQ(model_new.num_constraints(), 14);

  // Now update the time step of the original model.
  EXPECT_NE(model_original.time_step(), new_time_step);
  model_original.UpdateTimeStep(new_time_step);
  EXPECT_EQ(model_original.time_step(), new_time_step);

  // Allocate data.
  IcfData<double> data_original, data_new;
  model_original.ResizeData(&data_original);
  model_new.ResizeData(&data_new);

  // Compute data for an arbitrary velocity.
  const int nv = model_original.num_velocities();
  const VectorXd v = VectorXd::LinSpaced(nv, -10, 10.0);
  model_original.CalcAllData(v, &data_original);
  model_new.CalcAllData(v, &data_new);

  // Cost and gradient should be the same.
  EXPECT_NEAR(data_original.ComputeCost(), data_new.ComputeCost(),
              8 * kEpsilon);
  EXPECT_TRUE(CompareMatrices(data_original.gradient(), data_new.gradient(),
                              8 * kEpsilon, MatrixCompareType::relative));

  // Hessians should be the same.
  ASSERT_EQ(model_original.partition().num_islands(), 1);
  auto hessian_original = model_original.MakeHessian(0, data_original);
  ASSERT_EQ(model_new.partition().num_islands(), 1);
  auto hessian_new = model_new.MakeHessian(0, data_new);
  MatrixXd H_original = hessian_original->MakeDenseMatrix();
  MatrixXd H_new = hessian_new->MakeDenseMatrix();
  EXPECT_TRUE(CompareMatrices(H_original, H_new, 8 * kEpsilon,
                              MatrixCompareType::relative));
}

/* Verifies that params() and ReleaseParams() use the same address. */
GTEST_TEST(IcfModel, ParamsAccessors) {
  IcfModel<double> model;
  MakeUnconstrainedModel(&model);

  const IcfParameters<double>* params1 = &model.params();
  std::unique_ptr<IcfParameters<double>> params2 = model.ReleaseParameters();
  EXPECT_EQ(params1, params2.get());
}

/* Verifies that use_islands setting is propagated. */
GTEST_TEST(IcfModel, UseIslands) {
  IcfModel<double> model;
  MakeUnconstrainedModel(&model);

  for (bool use_islands : {false, true}) {
    auto params = model.ReleaseParameters();
    params->time_step = 0.01;
    params->use_islands = use_islands;
    model.ResetParameters(std::move(params));
    model.SetSparsityPattern();
    EXPECT_EQ(model.partition().num_islands(), use_islands ? 3 : 1);
  }
}

}  // namespace
}  // namespace internal
}  // namespace icf
}  // namespace contact_solvers
}  // namespace multibody
}  // namespace drake
