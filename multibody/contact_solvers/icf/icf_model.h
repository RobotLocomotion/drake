#pragma once

#include <algorithm>
#include <memory>
#include <utility>
#include <vector>

#include "drake/common/default_scalars.h"
#include "drake/common/drake_assert.h"
#include "drake/common/drake_copyable.h"
#include "drake/common/eigen_types.h"
#include "drake/multibody/contact_solvers/icf/ball_constraints_pool.h"
#include "drake/multibody/contact_solvers/icf/coupler_constraints_pool.h"
#include "drake/multibody/contact_solvers/icf/distance_constraints_pool.h"
#include "drake/multibody/contact_solvers/icf/eigen_pool.h"
#include "drake/multibody/contact_solvers/icf/gain_constraints_pool.h"
#include "drake/multibody/contact_solvers/icf/icf_data.h"
#include "drake/multibody/contact_solvers/icf/icf_hessian.h"
#include "drake/multibody/contact_solvers/icf/icf_partition.h"
#include "drake/multibody/contact_solvers/icf/icf_search_direction_data.h"
#include "drake/multibody/contact_solvers/icf/joint_friction_constraints_pool.h"
#include "drake/multibody/contact_solvers/icf/limit_constraints_pool.h"
#include "drake/multibody/contact_solvers/icf/patch_constraints_pool.h"
#include "drake/multibody/contact_solvers/icf/reduced_mapping.h"
#include "drake/multibody/contact_solvers/icf/weld_constraints_pool.h"

namespace drake {
namespace multibody {
namespace contact_solvers {
namespace icf {
namespace internal {

/* A struct to hold the key parameters that define a convex ICF problem.

These parameters are owned by the IcfModel, and are set externally by
an IcfBuilder. */
template <typename T>
struct IcfParameters {
  // Discrete time step δt.
  T time_step{0.0};

  // Current generalized velocities v₀, size nv.
  VectorX<T> v0;

  // Current mass matrix M₀, size nv x nv.
  MatrixX<T> M0;

  // Current diagonal joint-space damping matrix D₀, size nv.
  VectorX<T> D0;

  // Current bias terms k₀, size nv.
  VectorX<T> k0;

  // Body spatial velocity Jacobians, indexed by body (size nb). Each J_WB[body]
  // is 6 x clique_nv, where clique_nv is the number of velocities in the clique
  // containing `body`.
  EigenPool<Matrix6X<T>> J_WB;

  // (Composite) mass of each body, size nb.
  std::vector<T> body_mass;

  // Clique index for each body, size nb.
  std::vector<int> body_to_clique;

  // 1 if body is free floating, 0 otherwise, size nb.
  std::vector<int> body_is_floating;

  // Number of velocities in each clique, indexed by clique, size nc.
  std::vector<int> clique_sizes;

  // Whether to partition the model into islands (see
  // IcfSolverParameters::use_islands).
  bool use_islands{true};

  // For a model made by IcfModel::ReduceInto(), the velocity index in the full
  // model of each of this model's velocities, size nv. Empty for any other
  // model, whose velocities are their own originals. This identifies velocities
  // across models, since reduction renumbers cliques and velocities.
  std::vector<int> original_velocities;

  // Parameters that are only for model reduction. These do not affect *this*
  // model, but rather describe how to construct a separate, reduced, model.
  struct ReductionParameters {
    // Specifies DOFs that cannot be eliminated, as an ordered sequence of
    // velocity indices.
    std::vector<int> unlocked_dofs;
    // Specifies DOFs that cannot be eliminated, per clique. Each is an ordered
    // sequence of clique-local velocity indices.
    std::vector<std::vector<int>> per_clique_unlocked_dofs;
  };
  ReductionParameters reduction;
};

/* This class defines a convex ICF problem,

   minᵥ ℓ(v;q₀,v₀,δt) = 1/2 v'Av - r'v + ℓ_c(v).

The optimality conditions ∇ℓ = 0 are
   Av - r + ∇ℓ_c = 0,
   Av - r - Jᵀγ = 0,
   Av = r + Jᵀγ,
   Mv = Mv₀ - δt k₀ + Jᵀγ,
   M(v - v₀) + δt k₀ = Jᵀγ,

since A = M, r = Av₀ - δt k₀, and ∇ℓ_c = -Jᵀγ. These are the discrete momentum
balance conditions for a multibody system with contact (and other constraints).
(Note that we really use A = M + δtD to handle joint damping implicitly, but the
above notation is easier to read.)

This class is designed to be independent of the MultibodyPlant used to
construct the problem: the job of constructing the problem given a
MultibodyPlant and its state (Context) falls to IcfBuilder.

Similarly, this model does not change with different values of the decision
variable v: quantities that change with v are stored in IcfData.

@tparam_nonsymbolic_scalar */
template <typename T>
class IcfModel {
 public:
  DRAKE_NO_COPY_NO_MOVE_NO_ASSIGN(IcfModel);

  using ConstJacobianView = typename EigenPool<Matrix6X<T>>::ConstMatrixView;
  using ConstVector6View = typename EigenPool<Vector6<T>>::ConstMatrixView;
  using ConstVectorXView = typename EigenPool<VectorX<T>>::ConstMatrixView;
  using ConstMatrixXView = typename EigenPool<MatrixX<T>>::ConstMatrixView;
  using MatrixXView = typename EigenPool<MatrixX<T>>::MatrixView;
  using VectorXView = typename EigenPool<VectorX<T>>::MatrixView;

  /* The near-rigid time scale factor β.  See [Castro et al., 2022], section
  V.B. */
  static constexpr double kBeta = 0.1;

  /* Constructs an empty model. */
  IcfModel();

  /* Releases ownership of parameters so that we can re-use memory.
  The typical usage is something like:

    auto params = model.ReleaseParameters();
    ... modify params ...
    model.ResetParameters(std::move(params));

  @warning Between ReleaseParameters() and ResetParameters(), the model is in an
  invalid state: no other member functions should be called. */
  std::unique_ptr<IcfParameters<T>> ReleaseParameters() {
    return std::move(params_);
  }

  /* Sets problem parameters. Verifies that the parameters are valid and
  computes some auxiliary data that will be useful during the solve. */
  void ResetParameters(std::unique_ptr<IcfParameters<T>> params);

  /* Provides access to problem parameters. */
  const IcfParameters<T>& params() const {
    DRAKE_ASSERT(params_ != nullptr);
    return *params_;
  }

  /* Returns the number of bodies involved in the problem.*/
  int num_bodies() const { return num_bodies_; }

  /* Returns the number of generalized velocities in the problem. */
  int num_velocities() const { return num_velocities_; }

  /* Returns the number of cliques in the problem. Each clique corresponds to a
  diagonal block in the mass matrix. */
  int num_cliques() const { return num_cliques_; }

  /* Returns the maximum number of velocities in any clique. */
  int max_clique_size() const { return max_clique_size_; }

  /* Returns a vector of starting indices into the velocity vector for each
  clique, size num_cliques() + 1. The final entry contains num_velocities(). */
  const std::vector<int>& clique_starts() const { return clique_starts_; }

  /* Returns the index of velocity `i` in the full model that this model was
  reduced from by ReduceInto(), or `i` itself if this model is not a reduced
  model. Unlike velocity and clique indices, this identifies a velocity across
  models that came from the same full model. */
  int original_velocity(int i) const {
    DRAKE_ASSERT(0 <= i && i < num_velocities_);
    const std::vector<int>& original = params().original_velocities;
    return original.empty() ? i : original[i];
  }

  /* Returns the total number of constraints of any type in the problem. */
  int num_constraints() const {
    return num_ball_constraints() + num_coupler_constraints() +
           num_distance_constraints() + num_gain_constraints() +
           num_joint_friction_constraints() + num_limit_constraints() +
           num_patch_constraints() + num_weld_constraints();
  }

  /* Provides const access to the pool of all ball constraints. */
  const BallConstraintsPool<T>& ball_constraints_pool() const {
    return ball_constraints_pool_;
  }

  /* Provides mutable access to the pool of all ball constraints. */
  BallConstraintsPool<T>& ball_constraints_pool() {
    return ball_constraints_pool_;
  }

  /* Provides const access to the pool of all coupler constraints. */
  const CouplerConstraintsPool<T>& coupler_constraints_pool() const {
    return coupler_constraints_pool_;
  }

  /* Provides mutable access to the pool of all coupler constraints. */
  CouplerConstraintsPool<T>& coupler_constraints_pool() {
    return coupler_constraints_pool_;
  }

  /* Provides const access to the pool of all distance constraints. */
  const DistanceConstraintsPool<T>& distance_constraints_pool() const {
    return distance_constraints_pool_;
  }

  /* Provides mutable access to the pool of all distance constraints. */
  DistanceConstraintsPool<T>& distance_constraints_pool() {
    return distance_constraints_pool_;
  }

  /* Provides const access to the pool of all gain (e.g., actuation)
  constraints. */
  const GainConstraintsPool<T>& gain_constraints_pool() const {
    return gain_constraints_pool_;
  }

  /* Provides mutable access to the pool of all gain (e.g., actuation)
  constraints. */
  GainConstraintsPool<T>& gain_constraints_pool() {
    return gain_constraints_pool_;
  }

  /* Provides const access to the joint dry friction constraints. */
  const JointFrictionConstraintsPool<T>& joint_friction_constraints_pool()
      const {
    return joint_friction_constraints_pool_;
  }

  /* Provides mutable access to the joint dry friction constraints. */
  JointFrictionConstraintsPool<T>& joint_friction_constraints_pool() {
    return joint_friction_constraints_pool_;
  }

  /* Provides const access to the pool of all joint limit constraints. */
  const LimitConstraintsPool<T>& limit_constraints_pool() const {
    return limit_constraints_pool_;
  }

  /* Provides mutable access to the pool of all joint limit constraints. */
  LimitConstraintsPool<T>& limit_constraints_pool() {
    return limit_constraints_pool_;
  }

  /* Provides const access to the pool of all patch (contact) constraints. */
  const PatchConstraintsPool<T>& patch_constraints_pool() const {
    return patch_constraints_pool_;
  }

  /* Provides mutable access to the pool of all patch (contact) constraints. */
  PatchConstraintsPool<T>& patch_constraints_pool() {
    return patch_constraints_pool_;
  }

  /* Provides const access to the pool of all weld constraints. */
  const WeldConstraintsPool<T>& weld_constraints_pool() const {
    return weld_constraints_pool_;
  }

  /* Provides mutable access to the pool of all weld constraints. */
  WeldConstraintsPool<T>& weld_constraints_pool() {
    return weld_constraints_pool_;
  }

  int num_ball_constraints() const {
    return ball_constraints_pool_.num_constraints();
  }

  int num_coupler_constraints() const {
    return coupler_constraints_pool_.num_constraints();
  }

  int num_distance_constraints() const {
    return distance_constraints_pool_.num_constraints();
  }

  int num_gain_constraints() const {
    return gain_constraints_pool_.num_constraints();
  }

  int num_joint_friction_constraints() const {
    return joint_friction_constraints_pool_.num_constraints();
  }

  int num_limit_constraints() const {
    return limit_constraints_pool_.num_constraints();
  }

  int num_patch_constraints() const {
    return patch_constraints_pool_.num_patches();
  }

  int num_weld_constraints() const {
    return weld_constraints_pool_.num_constraints();
  }

  /* Returns the time step δt. */
  const T& time_step() const { return params().time_step; }

  /* Returns the effective time step for computing near-rigid parameters for
  constraints. At very small actual time steps, the effective time step will be
  limited to some minimum value to avoid unreasonable stiffness and dissipation
  effects.
  */
  T effective_time_step() const {
    using std::max;
    return max(time_step(), static_cast<T>(kHMin));
  }

  /* Returns the initial generalized velocities v₀. */
  const VectorX<T>& v0() const { return params().v0; }

  /* Returns the initial mass matrix M₀. */
  const MatrixX<T>& M0() const { return params().M0; }

  /* Returns the initial joint damping vector. */
  const VectorX<T>& D0() const { return params().D0; }

  /* Returns the initial coriolis, centrifugal, and gravitational terms, k₀. */
  const VectorX<T>& k0() const { return params().k0; }

  /* Returns true if the model can be made smaller by ReduceInto(). */
  bool is_reducible() const {
    return ssize(params().reduction.unlocked_dofs) < ssize(params().v0);
  }

  /* Returns a reference to the spatial velocity Jacobian for the given body. */
  ConstJacobianView J_WB(int body) const {
    DRAKE_ASSERT(0 <= body && body < num_bodies());
    return params().J_WB[body];
  }

  /* Returns the (composite) mass of the given body. */
  const T& body_mass(int body) const {
    DRAKE_ASSERT(0 <= body && body < num_bodies());
    return params().body_mass[body];
  }

  /* Maps a body index to a clique index. */
  int body_to_clique(int body) const {
    DRAKE_ASSERT(0 <= body && body < num_bodies());
    return params().body_to_clique[body];
  }

  /* Checks whether the given body is anchored to the world. Anchored bodies are
  not included in the problem, and thus have a negative clique index. */
  bool is_anchored(int body) const {
    DRAKE_ASSERT(0 <= body && body < num_bodies());
    return body_to_clique(body) < 0;
  }

  /* Checks whether the given body is free floating, for optimizing computations
  for identity Jacobians. */
  bool is_floating(int body) const {
    DRAKE_ASSERT(0 <= body && body < num_bodies());
    return params().body_is_floating[body] == 1;
  }

  /* Returns the number of generalized velocities in the given clique. */
  int clique_size(int clique) const {
    return clique < 0 ? 0 : params().clique_sizes[clique];
  }

  /* Accesses the subset of elements of `full_vector` that go with a given
  clique. This is useful when `full_vector` contains quantities for all
  velocities, e.g., generalized velocities or forces. */
  Eigen::VectorBlock<const VectorX<T>> clique_segment(
      int clique, const VectorX<T>& full_vector) const;
  Eigen::VectorBlock<VectorX<T>> mutable_clique_segment(
      int clique, VectorX<T>* full_vector) const;

  /* Returns the initial spatial velocity of the given body. */
  ConstVector6View V_WB0(int body) const {
    DRAKE_ASSERT(0 <= body && body < num_bodies());
    return V_WB0_[body];
  }

  /* Returns the scaling factor diag(M)⁻¹/² for convergence checks. */
  const VectorX<T>& scale_factor() const { return scale_factor_; }

  /* Returns the linearized dynamics matrix block for the given clique. */
  ConstMatrixXView A(int clique) const {
    DRAKE_ASSERT(0 <= clique && clique < num_cliques());
    return A_[clique];
  }

  /* Returns the linear cost term r = A v₀ - δt k₀ */
  const VectorX<T>& r() const { return r_; }

  /* Returns diag(M)⁻¹. This is often used to approximate the Delassus operator
  W = J⋅M⁻¹⋅Jᵀ ≈ J⋅diag(M)⁻¹⋅Jᵀ. */
  ConstVectorXView clique_diagonal_mass_inverse(int clique) const {
    DRAKE_ASSERT(0 <= clique && clique < num_cliques());
    return clique_diagonal_mass_inverse_[clique];
  }

  /* Returns the Hessian sparsity pattern. This is useful for detecting when the
  sparsity pattern is the same (in which case we use UpdateHessian()), and when
  it has changed (in which case we use MakeHessian()). */
  const contact_solvers::internal::BlockSparsityPattern& sparsity_pattern()
      const {
    DRAKE_ASSERT(sparsity_pattern_ != nullptr);
    return *sparsity_pattern_;
  }

  /* Returns the partition of cliques into islands: the connected components of
  the clique graph, or a single island holding all cliques when
  params().use_islands is false. Islands are independent convex subproblems
  that may be solved separately. Computed alongside the sparsity pattern by
  SetSparsityPattern(), so it changes only when the sparsity pattern changes. */
  const IcfPartition& partition() const { return partition_; }

  /* Per-island groupings of each constraint kind and of the (dynamic) bodies.
  For example, island_patches().items(i) lists the patch indices whose
  constraint belongs to island i, and island_bodies().items(i) lists the
  dynamic bodies in island i. These are recomputed by SetSparsityPattern() and
  let per-island evaluation iterate over only the items it owns. */
  const IslandItemMap& island_balls() const { return island_balls_; }
  const IslandItemMap& island_couplers() const { return island_couplers_; }
  const IslandItemMap& island_distances() const { return island_distances_; }
  const IslandItemMap& island_gains() const { return island_gains_; }
  const IslandItemMap& island_joint_frictions() const {
    return island_joint_frictions_;
  }
  const IslandItemMap& island_limits() const { return island_limits_; }
  const IslandItemMap& island_patches() const { return island_patches_; }
  const IslandItemMap& island_welds() const { return island_welds_; }
  const IslandItemMap& island_bodies() const { return island_bodies_; }

  /* Resizes `data` to fit this model.
  No allocations are required if `data`'s capacity is already enough.
  @pre SetSparsityPattern() has been called. */
  void ResizeData(IcfData<T>* data) const;

  /* Updates `data` as a function of its velocities v = data->v(). Performs no
  heap allocations. Computes the cost, gradient, and per-constraint data
  contributed by `island` only, writing into the island's clique/body segments
  of `data` (other segments are left untouched). The island cost is stored via
  data->set_island_cost(island, ...) and also returned. The caller must have
  set data's velocities (data->set_v()) beforehand; this method does not, so
  that evaluating one island leaves the other islands' regions of `data`
  intact.

  @pre `data` has been resized to fit this model via ResizeData(). */
  T CalcData(int island, IcfData<T>* data) const;

  /* Makes a new sub-Hessian over only the cliques of `island`, using the
  island's local block indexing (block i corresponds to the i-th clique of
  partition().island_cliques(island)).

  If only `data` changes for the same ICF model, calling UpdateHessian() to
  reuse the sparsity pattern of the Hessian is cheaper, and incurs no memory
  allocations.

  The workflow to use the Hessian should be:

  // The integrator will own the factorization.
  internal::BlockSparseCholeskySolver<Eigen::MatrixXd> factorization;

  // Make an entirely new Hessian when Newton's convergence is slow and the
  // sparsity changed (i.e. across time steps).
  auto hessian = model.MakeHessian(island, data);

  // This performs sparsity analysis, so only call when Hessian's sparsity
  // changed (i.e. MakeHessian() was called).
  factorization.SetMatrix(*hessian);
  factorization.Factor(); // Actual numerical factorization.

  // Start Newton iteration.
  VectorXd search_direction = factorization.Solve(-residual);

  if (slow convergence within Newton) {
     // The model did not change, we can reuse the sparsity within the Newton
     // iterations.
     factorization.UpdateMatrix(*hessian);  // Update values, not the sparsity.
     factorization.Factor();  // Perform actual factorization.
  }

  Note: For "dense" hessians, we can get one with
  IcfHessian::MakeDenseMatrix(). The additional bookkeeping in this class is
  indeed necessary to build the matrix even if dense.

  See documentation in internal::BlockSparseCholeskySolver for further details.
  */
  std::unique_ptr<IcfHessian<T>> MakeHessian(int island,
                                             const IcfData<T>& data) const;

  /* Updates the values of the island's sub-Hessian for the input `data`.

  @pre The sparsity of the `hessian` matches the structure of `island` in
       `this` model.
  @pre `hessian` was produced by MakeHessian(island, ...) for the same model. */
  void UpdateHessian(int island, const IcfData<T>& data,
                     IcfHessian<T>* hessian) const;

  /* Returns the block sparsity pattern of island `island`'s sub-Hessian (local
  block indexing). Recomputed by SetSparsityPattern(). */
  const contact_solvers::internal::BlockSparsityPattern&
  island_sparsity_pattern(int island) const {
    DRAKE_ASSERT(0 <= island && island < partition_.num_islands());
    return island_sparsity_patterns_[island];
  }

  /* Pre-computes line-search quantities for `island`, using only the island's
  clique segments of `w` and the island's bodies. */
  void CalcSearchDirectionData(
      const IcfData<T>& data, const VectorX<T>& w, int island,
      IcfSearchDirectionData<T>* search_direction_data) const;

  /* Computes ℓ̃ (α) = ℓ(v + α⋅w) along w at α, along with first and second
  derivatives of ℓ̃ (α), for `island` only, using the shared scratch
  (data.scratch()).

  @param alpha The value of α.
  @param data Stores velocity v along with cached quantities. See CalcData().
  @param island the island to operate on.
  @param search_direction Stores w along with cached quantities. See
                          CalcSearchDirectionData().
  @param[out] dcost_dalpha dℓ̃ /dα on output.
  @param[out] d2cost_dalpha2 d²ℓ̃ /dα² on output.
  @returns The cost ℓ̃ (α). */
  T CalcCostAlongLine(const T& alpha, const IcfData<T>& data, int island,
                      const IcfSearchDirectionData<T>& search_direction,
                      T* dcost_dalpha, T* d2cost_dalpha2) const;

  /* Computes and stores the Hessian sparsity pattern, the island partition,
  and the per-island constraint/body groupings. Note that this incurs heap
  allocations. */
  void SetSparsityPattern();

  /* Changes only the time step δt, updating all dependent quantities. This
  allows us to reuse pre-computed quantities, like geometry queries, between
  ICF solves that share a common initial state (q₀,v₀). */
  void UpdateTimeStep(const T& time_step);

  /* Makes a "reduced" ICF model in `reduced_model`, guided by the reduction
  parameters at `params().reduction`. The mapping from full problem to reduced
  problem is summarized in `mapping`.

  It is not required that the problem described by the reduction parameters be
  smaller than the full problem. Use `is_reducible()` to check that the
  parameters describe a smaller problem.

  @param[out] reduced_model the reduced model.
  @param[out] mapping the reduction, as partial permutations.

  @pre reduced_model != nullptr.
  @pre mapping != nullptr.
  @post sparsity is uninitialized; call SetSparsity() when needed.
  */
  void ReduceInto(IcfModel<T>* reduced_model, ReducedMapping* mapping) const;

  /* Updates `data` as a function of v. Calls data->set_v(v). For testing only.

  @pre `data` has been resized to fit this model via ResizeData(). */
  void CalcAllData(const VectorX<T>& v, IcfData<T>* data) const;

 private:
  /* Checks that this model's parameters define a valid ICF problem. */
  void VerifyInvariants() const;

  /* Builds the per-island constraint and body groupings (island_*_) from the
  current partition_. Called by SetSparsityPattern(). */
  void BuildIslandMaps();

  /* Builds the per-island sub-Hessian sparsity patterns
  (island_sparsity_patterns_) from the current partition_ and sparsity_pattern_.
  Called by SetSparsityPattern(). */
  void BuildIslandSparsityPatterns();

  /* Computes result = A⋅v, where A is the (sparse) linearized dynamics matrix.
   */
  void MultiplyByDynamicsMatrix(const VectorX<T>& v, VectorX<T>* result) const;

  /* Per-island overload: writes only the clique segments of `island`; other
  segments of `result` are left untouched. */
  void MultiplyByDynamicsMatrix(const VectorX<T>& v, int island,
                                VectorX<T>* result) const;

  /* Writes Av and gradient (Av - r) for the island's clique segments and
  returns the island's momentum cost. */
  T CalcMomentumTerms(const VectorX<T>& v, int island, IcfData<T>* data) const;

  /* Computes spatial velocities V_WB for all bodies, given generalized
  velocities v. */
  void CalcBodySpatialVelocities(const VectorX<T>& v,
                                 EigenPool<Vector6<T>>* V_WB) const;

  /* Per-island overload: writes V_WB for the island's bodies, and zeroes V_WB
  for all anchored bodies. Entries for other islands' bodies are untouched. */
  void CalcBodySpatialVelocities(const VectorX<T>& v, int island,
                                 EigenPool<Vector6<T>>* V_WB) const;

  // Minimum time scale for constraints.
  // For δt ≥ kHMin, constraint calculations follow the near-rigid model;
  // for δt < kHMin, stiffness and dissipation are capped at
  // near-rigid values determined with kHMin as the time scale.
  static constexpr double kHMin = 1e-4;  // [s]

  // Core parameters that define the optimization problem.
  std::unique_ptr<IcfParameters<T>> params_;

  // Secondary parameters that are derived from the core parameters.
  std::vector<int> clique_starts_;
  EigenPool<Vector6<T>> V_WB0_;  // Body spatial velocities at v₀, V = J_WB v₀.
  VectorX<T> scale_factor_;      // Scale diag(M)^{-1/2} for convergence check.
  EigenPool<MatrixX<T>> A_;  // Sparse linearized dynamics matrix A = M₀ + δtD₀.
  EigenPool<VectorX<T>> clique_diagonal_mass_inverse_;  // diag(M₀)⁻¹.
  VectorX<T> Av0_;  // Av₀ storage, used to recompute r with a new δt.
  VectorX<T> r_;    // Linear cost term r = Av₀ - δt k₀.

  // Bookkeeping parameters. Like the core parameters, these do not change if
  // only the time step δt is updated.
  int num_bodies_{0};
  int num_velocities_{0};
  int num_cliques_{0};
  int max_clique_size_{0};

  // Sparsity pattern of the Hessian matrix. Defined on a per-clique basis.
  std::unique_ptr<contact_solvers::internal::BlockSparsityPattern>
      sparsity_pattern_;

  // Partition of cliques into islands (connected components of the sparsity
  // pattern). Recomputed by SetSparsityPattern().
  IcfPartition partition_;

  // Per-island sub-Hessian sparsity patterns (local block indexing), one per
  // island. Recomputed by SetSparsityPattern() via BuildIslandSparsityPatterns.
  std::vector<contact_solvers::internal::BlockSparsityPattern>
      island_sparsity_patterns_;

  // Per-island groupings of constraints (by kind) and dynamic bodies, derived
  // from partition_. Recomputed by SetSparsityPattern() via BuildIslandMaps().
  IslandItemMap island_balls_;
  IslandItemMap island_couplers_;
  IslandItemMap island_distances_;
  IslandItemMap island_gains_;
  IslandItemMap island_joint_frictions_;
  IslandItemMap island_limits_;
  IslandItemMap island_patches_;
  IslandItemMap island_welds_;
  IslandItemMap island_bodies_;
  std::vector<int> anchored_bodies_;  // Recomputed by BuildIslandMaps().
  // Scratch for BuildIslandMaps(), grow-only.
  std::vector<int> scratch_island_keys_;

  // Fixed set of constraints.
  BallConstraintsPool<T> ball_constraints_pool_;
  CouplerConstraintsPool<T> coupler_constraints_pool_;
  DistanceConstraintsPool<T> distance_constraints_pool_;
  GainConstraintsPool<T> gain_constraints_pool_;
  JointFrictionConstraintsPool<T> joint_friction_constraints_pool_;
  LimitConstraintsPool<T> limit_constraints_pool_;
  PatchConstraintsPool<T> patch_constraints_pool_;
  WeldConstraintsPool<T> weld_constraints_pool_;
};

}  // namespace internal
}  // namespace icf
}  // namespace contact_solvers
}  // namespace multibody
}  // namespace drake

DRAKE_DECLARE_CLASS_TEMPLATE_INSTANTIATIONS_ON_DEFAULT_NONSYMBOLIC_SCALARS(
    class ::drake::multibody::contact_solvers::icf::internal::IcfModel);
