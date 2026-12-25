#include "drake/multibody/contact_solvers/icf/icf_builder.h"

#include <algorithm>
#include <limits>
#include <map>
#include <memory>
#include <numeric>
#include <string>
#include <utility>
#include <vector>

#include <fmt/ranges.h>

#include "drake/geometry/scene_graph_config.h"
#include "drake/geometry/scene_graph_inspector.h"
#include "drake/math/rotation_matrix.h"
#include "drake/multibody/plant/contact_properties.h"
#include "drake/multibody/plant/geometry_contact_data.h"
#include "drake/multibody/plant/multibody_plant_icf_attorney.h"
#include "drake/multibody/topology/graph.h"

using drake::multibody::CalcContactFrictionFromSurfaceProperties;
using drake::multibody::DistanceConstraintParams;
using drake::multibody::internal::BallConstraintSpec;
using drake::multibody::internal::CouplerConstraintSpec;
using drake::multibody::internal::FrameBodyPoseCache;
using drake::multibody::internal::GetCombinedHuntCrossleyDissipation;
using drake::multibody::internal::GetCombinedPointContactStiffness;
using drake::multibody::internal::GetCoulombFriction;
using drake::multibody::internal::GetHuntCrossleyDissipation;
using drake::multibody::internal::GetPointContactStiffness;
using drake::multibody::internal::JointLockingCacheData;
using drake::multibody::internal::LinkJointGraph;
using drake::multibody::internal::MobodIndex;
using drake::multibody::internal::MultibodyPlantIcfAttorney;
using drake::multibody::internal::MultibodyTree;
using drake::multibody::internal::SpanningForest;
using drake::multibody::internal::WeldConstraintSpec;

namespace drake {
namespace multibody {
namespace contact_solvers {
namespace icf {
namespace internal {

namespace {
constexpr double kInf = std::numeric_limits<double>::infinity();

// TODO(rpoyner-tri): This apparent near-copy of
// GetCombinedHuntCrossleyDissipation is only used for point contact
// calculations. Do we need it?  A likely story is that this rewrite came about
// to avoid the proximity-properties dives hardcoded into the original version.
template <typename T>
T CombinePointContactHuntCrossleyDissipation(const T& stiffness_A,
                                             const T& stiffness_B,
                                             const T& dissipation_A,
                                             const T& dissipation_B) {
  if (stiffness_A == kInf) return dissipation_B;
  if (stiffness_B == kInf) return dissipation_A;

  // Return zero dissipation if both stiffness values are zero.
  const T denom = stiffness_A + stiffness_B;
  if (denom == 0.0) return 0.0;

  // At this point we know both geometries are compliant and at least one of
  // them has non-zero stiffness (denom != 0).
  return (stiffness_B / denom) * dissipation_A +
         (stiffness_A / denom) * dissipation_B;
}

template <typename T, typename SpecsMap>
int CountActiveConstraints(const MultibodyPlant<T>& plant,
                           const systems::Context<T>& context,
                           const SpecsMap& specs_map) {
  int result{0};
  for (const auto& [id, _] : specs_map) {
    if (plant.GetConstraintActiveStatus(context, id)) {
      ++result;
    }
  }
  return result;
}
}  // namespace

template <typename T>
IcfBuilder<T>::IcfBuilder(const MultibodyPlant<T>* plant)
    : plant_(DRAKE_DEREF(plant)) {
  ValidatePlant();
}

template <typename T>
void IcfBuilder<T>::UpdateModel(
    const systems::Context<T>& context, const T& time_step,
    const IcfLinearFeedbackGains<T>* actuation_feedback,
    const IcfLinearFeedbackGains<T>* external_feedback, IcfModel<T>* model) {
  DRAKE_ASSERT(model != nullptr);
  // Joint dry friction is a context parameter, so ValidatePlant() cannot check
  // it.
  // TODO(xuchen-han): Share this check with
  // MultibodyPlant::ThrowIfUnsupportedContinuousTimeDynamics(), e.g. through
  // MultibodyPlantIcfAttorney, or remove it once ICF models joint dry friction.
  // TODO(xuchen-han): Skip locked joints, as SapDriver does, since dry friction
  // has no effect on them.
  std::vector<std::string> joints_with_dry_friction;
  for (JointIndex joint_index : plant_.GetJointIndices()) {
    const Joint<T>& joint = plant_.get_joint(joint_index);
    // Only joints with a single degree of freedom model dry friction.
    if (joint.num_velocities() != 1) continue;
    if (joint.GetDryFriction(context) != 0.0) {
      joints_with_dry_friction.push_back(fmt::format("'{}'", joint.name()));
    }
  }
  if (!joints_with_dry_friction.empty()) {
    throw std::logic_error(fmt::format(
        "The CENIC integrator does not yet support joint dry friction, but it "
        "is specified for joint{} {} in the given MultibodyPlant.",
        joints_with_dry_friction.size() == 1 ? "" : "s",
        fmt::join(joints_with_dry_friction, ", ")));
  }
  const MultibodyTree<T>& tree = GetInternalTree(plant_);
  const SpanningForest& forest = tree.forest();
  const int nv = forest.num_velocities();

  std::unique_ptr<IcfParameters<T>> params = model->ReleaseParameters();
  DRAKE_DEMAND(params != nullptr);
  // Detect if this is the first time we are setting up params. Use a
  // body-indexed parameter, since any valid initialized state will have at
  // least one body.
  if (params->body_mass.empty()) {
    // These checks will trip if the block was partially allocated.
    DRAKE_DEMAND(params->v0.size() == 0);
    DRAKE_DEMAND(params->M0.size() == 0);
    DRAKE_DEMAND(params->D0.size() == 0);
    DRAKE_DEMAND(params->k0.size() == 0);
    DRAKE_DEMAND(params->J_WB.size() == 0);
    DRAKE_DEMAND(params->body_mass.empty());
    DRAKE_DEMAND(params->body_to_clique.empty());
    DRAKE_DEMAND(params->body_is_floating.empty());
    DRAKE_DEMAND(params->clique_sizes.empty());
    DRAKE_DEMAND(params->reduction.unlocked_dofs.empty());
    DRAKE_DEMAND(params->reduction.per_clique_unlocked_dofs.empty());

    // Yes, Virginia, this is the first time we are setting the params.

    // Allocate memory blocks now, even for values updated on each step.
    params->v0.resize(nv);
    params->M0.resize(nv, nv);
    params->D0.resize(nv);
    params->k0.resize(nv);
    params->body_mass.resize(plant_.num_bodies());
    params->J_WB.Resize(plant_.num_bodies(), 6,
                        plant_facts_.body_jacobian_cols);
    params->reduction.per_clique_unlocked_dofs.resize(
        plant_facts_.clique_sizes.size());

    // Clique membership, and body floating status are defined at builder
    // construction time, since they depend only on the plant and not on the
    // current state (q0, v0).
    params->body_to_clique = plant_facts_.body_to_clique;
    params->body_is_floating = plant_facts_.body_is_floating;

    // Set the sparsity pattern for the dynamics matrix A = M + δt D.
    params->clique_sizes = plant_facts_.clique_sizes;

    DRAKE_DEMAND(params->v0.size() == nv);
    DRAKE_DEMAND(params->M0.size() == nv * nv);
    DRAKE_DEMAND(params->D0.size() == nv);
    DRAKE_DEMAND(params->k0.size() == nv);
    DRAKE_DEMAND(params->J_WB.size() == plant_.num_bodies());
    DRAKE_DEMAND(ssize(params->body_mass) == plant_.num_bodies());
    DRAKE_DEMAND(ssize(params->body_to_clique) == plant_.num_bodies());
    DRAKE_DEMAND(ssize(params->body_is_floating) == plant_.num_bodies());
    DRAKE_DEMAND(params->clique_sizes.size() ==
                 plant_facts_.clique_sizes.size());
    DRAKE_DEMAND(params->reduction.per_clique_unlocked_dofs.size() ==
                 plant_facts_.clique_sizes.size());
  }

  // Set parameters needed from the solver config.
  params->use_islands = solver_parameters_.use_islands;

  // Set the time step δt and initial velocities v₀
  params->time_step = time_step;
  params->v0 = plant_.GetVelocities(context);

  // Set the (dense) mass matrix M₀.
  MatrixX<T>& M = params->M0;
  plant_.CalcMassMatrix(context, &M);

  // Set joint damping D₀.
  params->D0 = plant_.EvalJointDampingCache(context);

  // Set joint locking params.
  const JointLockingCacheData<T>& locking =
      MultibodyPlantIcfAttorney<T>::EvalJointLocking(plant_, context);
  params->reduction.unlocked_dofs = locking.unlocked_velocity_indices;
  // Scatter the (sorted, global) unlocked DOFs into per-clique lists of
  // clique-local indices. A clique may be a sub-mechanism of a SpanningForest
  // tree, so we can't reuse the cache's per-tree lists directly.
  for (auto& clique_unlocked : params->reduction.per_clique_unlocked_dofs) {
    clique_unlocked.clear();
  }
  for (int dof : locking.unlocked_velocity_indices) {
    const int clique = plant_facts_.velocity_to_clique[dof];
    params->reduction.per_clique_unlocked_dofs[clique].push_back(
        dof - plant_facts_.clique_start[clique]);
  }

  // Compute nonlinear bias terms k₀.
  MultibodyForces<T>& forces = scratch_.forces;
  plant_.CalcForceElementsContribution(context, &forces);
  const VectorX<T>& accelerations = scratch_.accelerations;
  params->k0 = plant_.CalcInverseDynamics(context, accelerations, forces);

  // Each tree block has six rows per mobilized body and one column per
  // tree velocity. A clique can span only a subset of those velocities.
  // Defer evaluating the blocks for scenes with only floating bodies.
  const std::vector<MatrixX<T>>* blocks = nullptr;
  const auto& pc = tree.EvalPositionKinematics(context);
  for (int b = 0; b < plant_.num_bodies(); ++b) {
    const int clique = plant_facts_.body_to_clique[b];
    if (clique < 0) continue;  // Anchored.
    const auto& body = plant_.get_body(BodyIndex(b));
    auto J = params->J_WB[b];
    if (body.is_floating_base_body()) {
      J.setIdentity();
      continue;
    }

    if (blocks == nullptr) {
      blocks = &plant_.EvalBlockSystemJacobian(context);
    }
    const auto& mobod = forest.mobods(body.mobod_index());
    const auto& branch = forest.trees(mobod.tree());
    const int row = 6 * (mobod.index() - branch.base_mobod());
    const int col = plant_facts_.clique_start[clique] - branch.v_start();
    J = (*blocks)[branch.index()].block(row, col, 6, J.cols());

    // A fused link can have a different origin from its mobilized body.
    if (body.ordinal() != mobod.active_link_ordinal()) {
      const Vector3<T>& p_BoLo_W = pc.get_p_BoLo_W(body.ordinal());
      for (int j = 0; j < J.cols(); ++j) {
        J.col(j).template tail<3>() +=
            J.col(j).template head<3>().cross(p_BoLo_W);
      }
    }
  }

  // Body mass is affected by context parameters, so needs to be refreshed
  // every step. We use each body's mass as it will be simulated, meaning
  // that primary links and their shadows share the primary's mass evenly.
  const FrameBodyPoseCache<T>& frame_cache = tree.EvalFrameBodyPoses(context);
  for (int b = 0; b < plant_.num_bodies(); ++b) {
    const auto& body = plant_.get_body(BodyIndex(b));
    // If the body has zero mass, we assign it the mass of its composite.
    // TODO(amcastro-tri): consider using forest.link_composites() in
    // combination with LinkJointGraph::Link::composite() to precompute
    // composite's masses.
    params->body_mass[b] = body.get_M_LLo_L(frame_cache).get_mass();
    if (params->body_mass[b] == 0.0) {
      const LinkJointGraph& graph = tree.graph();
      const auto composite = graph.GetLinksWeldedTo(body.index());
      T composite_mass = 0.0;
      for (BodyIndex c : composite) {
        composite_mass +=
            plant_.get_body(c).get_M_LLo_L(frame_cache).get_mass();
      }
      if (composite_mass == 0.0) {
        throw std::logic_error(
            fmt::format("Composite for body '{}' has zero mass.", body.name()));
      }
      params->body_mass[b] = composite_mass;
    }
  }

  // Set the model parameters before adding constraints.
  model->ResetParameters(std::move(params));

  // Contact constraints
  if (plant_.geometry_source_is_registered()) {
    CalcGeometryContactData(context);
    AllocatePatchConstraints(model);
    SetPatchConstraintsForPointContact(context, model);
    SetPatchConstraintsForHydroelasticContact(context, model);
  }

  // Coupler constraints
  SetCouplerConstraints(context, model);

  // Weld constraints
  SetWeldConstraints(context, model);

  // Ball constraints
  SetBallConstraints(context, model);

  // Distance constraints
  SetDistanceConstraints(context, model);

  // Limit constraints
  AllocateLimitConstraints(model);
  SetLimitConstraints(context, model);

  // Gain and external force constraints
  // N.B. external forces must come first, followed by actuation
  const bool has_actuation_forces = actuation_feedback != nullptr;
  const bool has_external_forces = external_feedback != nullptr;
  AllocateGainConstraints(model, has_actuation_forces, has_external_forces);
  if (has_external_forces) {
    const VectorX<T>& Ke = external_feedback->K;
    const VectorX<T>& be = external_feedback->b;
    SetExternalGainConstraints(Ke, be, model);
  }
  if (has_actuation_forces) {
    const VectorX<T>& Ku = actuation_feedback->K;
    const VectorX<T>& bu = actuation_feedback->b;
    // N.B. actuation constraint indices in the pool depend on whether or not
    // external forces are present in the model.
    SetActuationGainConstraints(Ku, bu, has_external_forces, model);
  }

  // Define the sparsity pattern, which defines which cliques are connected by
  // constraints.
  model->SetSparsityPattern();
}

template <typename T>
void IcfBuilder<T>::UpdateFeedbackGains(
    const IcfLinearFeedbackGains<T>* actuation_feedback,
    const IcfLinearFeedbackGains<T>* external_feedback,
    IcfModel<T>* model) const {
  // N.B. external forces must come first, followed by actuation.

  const bool has_actuation = actuation_feedback != nullptr;
  const bool has_external_forces = external_feedback != nullptr;
  const auto& gain_constraints = model->gain_constraints_pool();
  DRAKE_DEMAND(gain_constraints.num_constraints() ==
               (model->num_cliques() * has_external_forces) +
                   (plant_facts_.num_actuation_constraints * has_actuation));

  if (has_external_forces) {
    const VectorX<T>& Ke = external_feedback->K;
    const VectorX<T>& be = external_feedback->b;
    SetExternalGainConstraints(Ke, be, model);
  }
  if (has_actuation) {
    const VectorX<T>& Ku = actuation_feedback->K;
    const VectorX<T>& bu = actuation_feedback->b;
    // N.B. actuation constraint indices in the pool depend on whether or not
    // external forces are present in the model.
    SetActuationGainConstraints(Ku, bu, has_external_forces, model);
  }
}

template <typename T>
void IcfBuilder<T>::ValidatePlant() {
  DRAKE_DEMAND(plant_.is_finalized());

  // Revisit this condition when deformable support is implemented. See #23768.
  DRAKE_THROW_UNLESS(plant_.deformable_model().num_bodies() == 0);

  // Revisit this condition as constraints are implemented. See issues #23759,
  // #23760, #23762, #23763.
  if (plant_.num_constraints() - plant_.num_ball_constraints() -
          plant_.num_coupler_constraints() - plant_.num_distance_constraints() -
          plant_.num_weld_constraints() >
      0) {
    throw std::logic_error(fmt::format(
        "The CENIC integrator does not yet support some constraints, but "
        "they are present in the given MultibodyPlant: {} tendon "
        "constraint(s)",
        plant_.num_tendon_constraints()));
  }

  // Reporting the actuation applied during a step (for the sampled output
  // ports) assumes a single actuator per dof, because the actuation gain
  // constraints act per dof, with a single effort limit each.
  if (!plant_.has_sampled_output_ports()) return;
  std::vector<const JointActuator<T>*> dof_actuators(plant_.num_velocities(),
                                                     nullptr);
  for (JointActuatorIndex i : plant_.GetJointActuatorIndices()) {
    const JointActuator<T>& actuator = plant_.get_joint_actuator(i);
    const JointActuator<T>*& existing =
        dof_actuators[actuator.joint().velocity_start()];
    if (existing != nullptr) {
      throw std::logic_error(fmt::format(
          "The CENIC integrator does not support more than one actuator on a "
          "joint, but joint '{}' is actuated by both '{}' and '{}'. Consider "
          "modeling each motor on its own joint and coupling those joints with "
          "constraints (e.g., MultibodyPlant::AddCouplerConstraint()).",
          actuator.joint().name(), existing->name(), actuator.name()));
    }
    existing = &actuator;
  }
}

template <typename T>
void IcfBuilder<T>::CalcGeometryContactData(
    const systems::Context<T>& context) {
  DRAKE_DEMAND(plant_.geometry_source_is_registered());

  // Source the contact set from MultibodyPlant's position-keyed
  // geometry_contact_data cache. Copies of the result share the plant's
  // immutable, reference-counted storage, so (e.g.) an integrator recording
  // contact results for the plant's output ports can share ownership of the
  // contact surfaces without copying them.
  geometry_contact_data_ =
      MultibodyPlantIcfAttorney<T>::EvalGeometryContactData(plant_, context);
}

template <typename T>
void IcfBuilder<T>::AllocatePatchConstraints(IcfModel<T>* model) const {
  DRAKE_DEMAND(plant_.geometry_source_is_registered());
  // N.B. This assumes that geometry info has already been computed
  DRAKE_ASSERT(model != nullptr);
  PatchConstraintsPool<T>& patches = model->patch_constraints_pool();
  const auto& point_pairs = geometry_contact_data_.get().point_pairs;
  const auto& surfaces = geometry_contact_data_.get().surfaces;
  const int num_surfaces = surfaces.size();

  // First we'll get the number of contact pairs for point contact. There is one
  // pair per contact patch with point contact.
  const int num_point_contacts = point_pairs.size();
  std::vector<int> num_pairs_per_patch(num_point_contacts, 1);

  // Now we'll do hydro contact. With hydro we typically have multiple contact
  // pairs in each patch.
  for (int surface = 0; surface < num_surfaces; ++surface) {
    const auto& s = surfaces[surface];
    num_pairs_per_patch.push_back(s.num_faces());
  }

  patches.Resize(num_pairs_per_patch);

  // Set the stiction tolerance (stiction velocity, in m/s). Unlike other
  // contact parameters (stiffness, dissipation, friction coefficients, etc.),
  // this regularization parameter is shared by all contacts.
  patches.set_stiction_tolerance(plant_.stiction_tolerance());
}

template <typename T>
void IcfBuilder<T>::SetCouplerConstraints(const systems::Context<T>& context,
                                          IcfModel<T>* model) const {
  DRAKE_ASSERT(model != nullptr);

  const std::map<MultibodyConstraintId, CouplerConstraintSpec>& specs_map =
      plant_.get_coupler_constraint_specs();

  CouplerConstraintsPool<T>& couplers = model->coupler_constraints_pool();

  // Resize to account for (in)active constraints.
  couplers.Resize(CountActiveConstraints(plant_, context, specs_map));

  int index = 0;
  for (const auto& [id, spec] : specs_map) {
    if (!plant_.GetConstraintActiveStatus(context, id)) {
      continue;
    }
    const Joint<T>& joint0 = plant_.get_joint(spec.joint0_index);
    const Joint<T>& joint1 = plant_.get_joint(spec.joint1_index);

    const int dof0 = joint0.velocity_start();
    const int dof1 = joint1.velocity_start();
    const int clique0 = plant_facts_.velocity_to_clique[dof0];
    const int clique1 = plant_facts_.velocity_to_clique[dof1];

    // Sanity check.
    DRAKE_DEMAND(clique0 >= 0 && clique1 >= 0);

    if (clique0 != clique1) {
      // TODO(#23992): this limitation is a regression from SAP coupler
      // constraints. It should be removed.
      throw std::logic_error(
          "IcfBuilder: Couplers are only allowed within DoFs in the same "
          "tree.");
    }

    const T q0 = joint0.GetOnePosition(context);
    const T q1 = joint1.GetOnePosition(context);

    // DOFs local to their clique.
    const int clique_dof0 = dof0 - plant_facts_.clique_start[clique0];
    const int clique_dof1 = dof1 - plant_facts_.clique_start[clique0];

    couplers.Set(index, clique0, clique_dof0, clique_dof1, q0, q1,
                 spec.gear_ratio, spec.offset);
    ++index;
  }
}

template <typename T>
void IcfBuilder<T>::SetWeldConstraints(const systems::Context<T>& context,
                                       IcfModel<T>* model) const {
  DRAKE_ASSERT(model != nullptr);
  using drake::math::RigidTransform;
  using drake::math::RotationMatrix;

  const std::map<MultibodyConstraintId, WeldConstraintSpec>& specs_map =
      plant_.get_weld_constraint_specs();

  WeldConstraintsPool<T>& welds = model->weld_constraints_pool();

  // Resize to account for (in)active constraints.
  welds.Resize(CountActiveConstraints(plant_, context, specs_map));

  int index = 0;
  for (const auto& [id, spec] : specs_map) {
    if (!plant_.GetConstraintActiveStatus(context, id)) {
      continue;
    }
    const RigidBody<T>& body_A = plant_.get_body(spec.body_A);
    const RigidBody<T>& body_B = plant_.get_body(spec.body_B);

    // By convention in the ICF weld constraint pool, body B must not be
    // anchored. If body A is anchored, that's fine.
    const bool A_anchored = plant_.IsAnchored(body_A);
    const bool B_anchored = plant_.IsAnchored(body_B);

    // TODO(sherm1): Move this exception up to the plant level so
    //  that it fails as fast as possible. Currently, the earliest this can
    //  happen is in MbP::Finalize() after the topology has been finalized.
    //  Note that there are lots of other potential redundancies (like adding
    //  a weld constraint to bodies connected already by a weld joint) and
    //  decide whether we need to do anything about them.
    if (A_anchored && B_anchored) {
      const std::string message = fmt::format(
          "Creating a weld constraint between bodies '{}' and '{}' where "
          "both are welded to the world is not allowed.",
          body_A.name(), body_B.name());
      throw std::logic_error(message);
    }

    // If B is anchored but A is not, swap roles so that the "B" body in the
    // pool is always the dynamic one.
    const RigidBody<T>& pool_bodyA = B_anchored ? body_B : body_A;
    const RigidBody<T>& pool_bodyB = B_anchored ? body_A : body_B;
    const auto& X_AP_spec = B_anchored ? spec.X_BQ : spec.X_AP;
    const auto& X_BQ_spec = B_anchored ? spec.X_AP : spec.X_BQ;

    const RigidTransform<T>& X_WA = pool_bodyA.EvalPoseInWorld(context);
    const RigidTransform<T>& X_WB = pool_bodyB.EvalPoseInWorld(context);

    // Constraint frame poses in world.
    const RigidTransform<T> X_WP = X_WA * X_AP_spec.template cast<T>();
    const RigidTransform<T> X_WQ = X_WB * X_BQ_spec.template cast<T>();

    // Positions of P in A and Q in B, expressed in world.
    const Vector3<T> p_AP_W =
        X_WA.rotation() * X_AP_spec.translation().template cast<T>();
    const Vector3<T> p_BQ_W =
        X_WB.rotation() * X_BQ_spec.translation().template cast<T>();

    // Relative translation p_PoQo in world.
    const Vector3<T> p_PoQo_W = X_WQ.translation() - X_WP.translation();

    // Relative rotation as Euler vector a_PQ = θ⋅k, expressed in world.
    const Eigen::AngleAxis<T> aa_PQ =
        X_WP.rotation().InvertAndCompose(X_WQ.rotation()).ToAngleAxis();
    // a_PQ has the same components when expressed in P or Q, so we re-express
    // in world using P's orientation.
    const Vector3<T> a_PQ_W = X_WP.rotation() * (aa_PQ.angle() * aa_PQ.axis());

    welds.Set(index, pool_bodyA.index(), pool_bodyB.index(), p_AP_W, p_BQ_W,
              p_PoQo_W, a_PQ_W);
    ++index;
  }
}

template <typename T>
void IcfBuilder<T>::SetBallConstraints(const systems::Context<T>& context,
                                       IcfModel<T>* model) const {
  DRAKE_ASSERT(model != nullptr);
  using drake::math::RigidTransform;

  const std::map<MultibodyConstraintId, BallConstraintSpec>& specs_map =
      plant_.get_ball_constraint_specs();

  BallConstraintsPool<T>& ball_constraints = model->ball_constraints_pool();

  // Resize to account for (in)active constraints.
  ball_constraints.Resize(CountActiveConstraints(plant_, context, specs_map));

  int index = 0;
  for (const auto& [id, spec] : specs_map) {
    if (!plant_.GetConstraintActiveStatus(context, id)) {
      continue;
    }
    // p_BQ is optional pre-Finalize; on a finalized plant it must be set.
    DRAKE_DEMAND(spec.p_BQ.has_value());

    const RigidBody<T>& body_A = plant_.get_body(spec.body_A);
    const RigidBody<T>& body_B = plant_.get_body(spec.body_B);

    // By convention in the ICF ball constraint pool, body B must not be
    // anchored. If body A is anchored, that's fine.
    const bool A_anchored = plant_.IsAnchored(body_A);
    const bool B_anchored = plant_.IsAnchored(body_B);

    // TODO(sherm1): Move this exception up to the plant level so
    //  that it fails as fast as possible. Currently, the earliest this can
    //  happen is in MbP::Finalize() after the topology has been finalized.
    if (A_anchored && B_anchored) {
      const std::string message = fmt::format(
          "Creating a ball constraint between bodies '{}' and '{}' where "
          "both are welded to the world is not allowed.",
          body_A.name(), body_B.name());
      throw std::logic_error(message);
    }

    // If B is anchored but A is not, swap roles so that the "B" body in the
    // pool is always the dynamic one.
    const RigidBody<T>& pool_bodyA = B_anchored ? body_B : body_A;
    const RigidBody<T>& pool_bodyB = B_anchored ? body_A : body_B;
    const Vector3<double>& p_AP_spec =
        B_anchored ? spec.p_BQ.value() : spec.p_AP;
    const Vector3<double>& p_BQ_spec =
        B_anchored ? spec.p_AP : spec.p_BQ.value();

    const RigidTransform<T>& X_WA = pool_bodyA.EvalPoseInWorld(context);
    const RigidTransform<T>& X_WB = pool_bodyB.EvalPoseInWorld(context);

    // Constraint point positions in world.
    const Vector3<T> p_WP = X_WA * p_AP_spec.template cast<T>();
    const Vector3<T> p_WQ = X_WB * p_BQ_spec.template cast<T>();

    // Positions of P in A and Q in B, expressed in world.
    const Vector3<T> p_AP_W = X_WA.rotation() * p_AP_spec.template cast<T>();
    const Vector3<T> p_BQ_W = X_WB.rotation() * p_BQ_spec.template cast<T>();

    // Relative translation p_PQ in world.
    const Vector3<T> p_PQ_W = p_WQ - p_WP;

    ball_constraints.Set(index, pool_bodyA.index(), pool_bodyB.index(), p_AP_W,
                         p_BQ_W, p_PQ_W);
    ++index;
  }
}

template <typename T>
void IcfBuilder<T>::SetDistanceConstraints(const systems::Context<T>& context,
                                           IcfModel<T>* model) const {
  DRAKE_ASSERT(model != nullptr);
  using drake::math::RigidTransform;

  // Distance constraint parameters are context-dependent (runtime-mutable),
  // unlike ball/weld specs; read the current values from the context.
  const std::map<MultibodyConstraintId, DistanceConstraintParams>& params_map =
      plant_.GetDistanceConstraintParams(context);

  DistanceConstraintsPool<T>& distance_constraints =
      model->distance_constraints_pool();

  // Resize to account for (in)active constraints.
  distance_constraints.Resize(
      CountActiveConstraints(plant_, context, params_map));

  int index = 0;
  for (const auto& [id, params] : params_map) {
    if (!plant_.GetConstraintActiveStatus(context, id)) {
      continue;
    }
    const RigidBody<T>& body_A = plant_.get_body(params.bodyA());
    const RigidBody<T>& body_B = plant_.get_body(params.bodyB());

    // By convention in the ICF distance constraint pool, body B must not be
    // anchored. If body A is anchored, that's fine.
    const bool A_anchored = plant_.IsAnchored(body_A);
    const bool B_anchored = plant_.IsAnchored(body_B);

    // TODO(sherm1): Move this exception up to the plant level so
    //  that it fails as fast as possible. Currently, the earliest this can
    //  happen is in MbP::Finalize() after the topology has been finalized.
    if (A_anchored && B_anchored) {
      throw std::logic_error(fmt::format(
          "Creating a distance constraint between bodies '{}' and '{}' where "
          "both are welded to the world is not allowed.",
          body_A.name(), body_B.name()));
    }

    // If B is anchored but A is not, swap roles so that the "B" body in the
    // pool is always the dynamic one.
    const RigidBody<T>& pool_bodyA = B_anchored ? body_B : body_A;
    const RigidBody<T>& pool_bodyB = B_anchored ? body_A : body_B;
    const Vector3<double>& p_AP_spec =
        B_anchored ? params.p_BQ() : params.p_AP();
    const Vector3<double>& p_BQ_spec =
        B_anchored ? params.p_AP() : params.p_BQ();

    const RigidTransform<T>& X_WA = pool_bodyA.EvalPoseInWorld(context);
    const RigidTransform<T>& X_WB = pool_bodyB.EvalPoseInWorld(context);

    // Constraint point positions in world.
    const Vector3<T> p_WP = X_WA * p_AP_spec.template cast<T>();
    const Vector3<T> p_WQ = X_WB * p_BQ_spec.template cast<T>();

    // Positions of P in A and Q in B, expressed in world.
    const Vector3<T> p_AP_W = X_WA.rotation() * p_AP_spec.template cast<T>();
    const Vector3<T> p_BQ_W = X_WB.rotation() * p_BQ_spec.template cast<T>();

    // Current distance d₀ = ‖p_WQ − p_WP‖ and unit direction p̂ from P to Q.
    const Vector3<T> p_PQ_W = p_WQ - p_WP;
    const T d0 = p_PQ_W.norm();
    const double length = params.distance();  // The free length ℓ > 0.

    // When P and Q are (nearly) coincident, p̂ is undefined. The free length ℓ
    // is strictly positive (enforced by DistanceConstraintParams), so
    // g₀ = d₀ − ℓ < 0 and the constraint pushes the points apart; any unit
    // vector serves to seed the direction for the first step, after which
    // d₀ > 0 makes p̂ well defined. This lets CENIC resolve an initial
    // condition with coincident points rather than rejecting it. The threshold
    // is purely a divide-by-zero guard for the normalization below.
    constexpr double kMinimumDistance = 1.0e-14;
    const Vector3<T> p_hat_W = d0 < kMinimumDistance
                                   ? Vector3<T>(Vector3<T>::UnitX())
                                   : Vector3<T>(p_PQ_W / d0);

    // Constraint function g₀ = d₀ − ℓ.
    const T g0 = d0 - length;

    distance_constraints.Set(index, pool_bodyA.index(), pool_bodyB.index(),
                             p_AP_W, p_BQ_W, p_hat_W, g0, T(params.stiffness()),
                             T(params.damping()));
    ++index;
  }
}

template <typename T>
void IcfBuilder<T>::AllocateLimitConstraints(IcfModel<T>* model) const {
  DRAKE_ASSERT(model != nullptr);

  LimitConstraintsPool<T>& limits = model->limit_constraints_pool();

  limits.Resize(plant_facts_.limited_clique_sizes);
}

template <typename T>
void IcfBuilder<T>::SetLimitConstraints(const systems::Context<T>& context,
                                        IcfModel<T>* model) const {
  DRAKE_ASSERT(model != nullptr);
  using std::isinf;

  LimitConstraintsPool<T>& limits = model->limit_constraints_pool();

  for (JointIndex joint_index : plant_.GetJointIndices()) {
    const Joint<T>& joint = plant_.get_joint(joint_index);
    // We only support limits for 1 DOF joints for which we know that q̇ = v.
    if (joint.num_positions() == 1 && joint.num_velocities() == 1) {
      const int velocity_start = joint.velocity_start();
      const int clique = plant_facts_.velocity_to_clique[velocity_start];
      DRAKE_ASSERT(clique >= 0);
      const int clique_dof = velocity_start - plant_facts_.clique_start[clique];

      const double ql = joint.position_lower_limits()[0];
      const double qu = joint.position_upper_limits()[0];
      const T& q0 = joint.GetOnePosition(context);

      if (!isinf(ql) || !isinf(qu)) {
        // Add constraint for this dof in clique.
        const int index = plant_facts_.clique_to_limit_constraint[clique];
        limits.Set(index, clique, clique_dof, q0, ql, qu);
      }
    }
  }
}

template <typename T>
void IcfBuilder<T>::SetPatchConstraintsForPointContact(
    const systems::Context<T>& context, IcfModel<T>* model) const {
  DRAKE_DEMAND(plant_.geometry_source_is_registered());
  const auto& point_pairs = geometry_contact_data_.get().point_pairs;
  const int num_point_contacts = point_pairs.size();
  if (num_point_contacts == 0) {
    return;
  }

  const geometry::SceneGraphInspector<T>& inspector =
      plant_.EvalSceneGraphInspector(context);
  RefreshGeometryDetails(inspector);

  PatchConstraintsPool<T>& patches = model->patch_constraints_pool();

  // Fill in the point contact pairs.
  for (int point_pair_index = 0; point_pair_index < num_point_contacts;
       ++point_pair_index) {
    const geometry::PenetrationAsPointPair<T>& point_pair =
        point_pairs[point_pair_index];

    // Retrieve participating geometries and bodies.
    const geometry::GeometryId Mid = point_pair.id_A;
    const geometry::GeometryId Nid = point_pair.id_B;
    const geometry::FrameId frame_Mid = inspector.GetFrameId(Mid);
    const geometry::FrameId frame_Nid = inspector.GetFrameId(Nid);
    const RigidBody<T>* bodyM = plant_.GetBodyFromFrameId(frame_Mid);
    const RigidBody<T>* bodyN = plant_.GetBodyFromFrameId(frame_Nid);
    DRAKE_DEMAND(bodyM != nullptr && bodyN != nullptr);

    BodiesSortedByAnchorage sorted(plant_, bodyM, bodyN);

    // Kinematics.
    const auto& X_WA = sorted.bodyA->EvalPoseInWorld(context);
    const auto& X_WB = sorted.bodyB->EvalPoseInWorld(context);
    const Vector3<T>& p_WAo = X_WA.translation();
    const Vector3<T>& p_WBo = X_WB.translation();
    const Vector3<T> p_AB_W = p_WBo - p_WAo;

    // Material properties.
    const GeometryDetails& Mid_details = geometry_details_.at(Mid);
    const GeometryDetails& Nid_details = geometry_details_.at(Nid);
    const T& kM = Mid_details.stiffness;
    const T& kN = Nid_details.stiffness;
    const T k = GetCombinedPointContactStiffness(kM, kN);

    const T& dM = Mid_details.dissipation;
    const T& dN = Nid_details.dissipation;
    const T d = CombinePointContactHuntCrossleyDissipation(kM, kN, dM, dN);

    // Friction properties.
    const CoulombFriction<double> mu = CalcContactFrictionFromSurfaceProperties(
        Mid_details.friction, Nid_details.friction);

    // We compute the position of the point contact based on Hertz's theory
    // for contact between two elastic bodies.
    const T denom = kM + kN;
    const T wM = (denom == 0 ? 0.5 : kM / denom);
    const T wN = (denom == 0 ? 0.5 : kN / denom);
    const Vector3<T> p_WC = wM * point_pair.p_WCa + wN * point_pair.p_WCb;
    const Vector3<T> p_BoC_W = p_WC - p_WBo;

    // Normal must always point from A to B, by convention.
    const Vector3<T>& nhat_NM_W =
        point_pair.nhat_BA_W;  // Points from N into M.
    const Vector3<T> nhat_AB_W = sorted.bodyB == bodyN ? -nhat_NM_W : nhat_NM_W;
    const T fn0 = k * point_pair.depth;

    // Surface-velocity bias at the contact point.
    const Vector3<T> v_b_W = CalcSurfaceVelocityBias(context, *sorted.bodyA,
                                                     *sorted.bodyB, nhat_AB_W);

    // For point contact we add single-pair patches.
    patches.SetPatch(point_pair_index, sorted.bodyA->index(),
                     sorted.bodyB->index(), d, mu.static_friction(),
                     mu.dynamic_friction(), p_AB_W);
    patches.SetPair(point_pair_index, 0, p_BoC_W, nhat_AB_W, fn0, k, v_b_W);
  }
}

template <typename T>
void IcfBuilder<T>::SetPatchConstraintsForHydroelasticContact(
    const systems::Context<T>& context, IcfModel<T>* model) const {
  DRAKE_DEMAND(plant_.geometry_source_is_registered());
  using std::max;
  const geometry::SceneGraphInspector<T>& inspector =
      plant_.EvalSceneGraphInspector(context);

  const double kDefaultDissipation =
      geometry::DefaultProximityProperties{}.hunt_crossley_dissipation.value();

  const auto& point_pairs = geometry_contact_data_.get().point_pairs;
  const auto& surfaces = geometry_contact_data_.get().surfaces;
  const int num_surfaces = surfaces.size();

  PatchConstraintsPool<T>& patches = model->patch_constraints_pool();

  for (int surface_index = 0; surface_index < num_surfaces; ++surface_index) {
    // To get the patch index, we need to account for the fact that there may
    // be some point contact pairs that get added before this.
    const int patch_index = surface_index + point_pairs.size();

    const geometry::ContactSurface<T>& s = surfaces[surface_index];
    const bool M_is_compliant = s.HasGradE_M();
    const bool N_is_compliant = s.HasGradE_N();
    DRAKE_DEMAND(M_is_compliant || N_is_compliant);

    // Retrieve participating geometries and bodies.
    const geometry::FrameId frame_Mid = inspector.GetFrameId(s.id_M());
    const geometry::FrameId frame_Nid = inspector.GetFrameId(s.id_N());
    const RigidBody<T>* bodyM = plant_.GetBodyFromFrameId(frame_Mid);
    const RigidBody<T>* bodyN = plant_.GetBodyFromFrameId(frame_Nid);
    DRAKE_DEMAND(bodyM != nullptr && bodyN != nullptr);

    BodiesSortedByAnchorage sorted(plant_, bodyM, bodyN);

    // Get compliance properties.
    const T Em =
        multibody::internal::GetHydroelasticModulus(s.id_M(), kInf, inspector);
    const T En =
        multibody::internal::GetHydroelasticModulus(s.id_N(), kInf, inspector);
    const T d = GetCombinedHuntCrossleyDissipation(
        s.id_M(), s.id_N(), Em, En, kDefaultDissipation, inspector);

    // Get friction properties.
    const CoulombFriction<double> mu = CalcContactFrictionFromSurfaceProperties(
        GetCoulombFriction(s.id_M(), inspector),
        GetCoulombFriction(s.id_N(), inspector));

    const auto& X_WA =
        sorted.bodyA->EvalPoseInWorld(context);  // maybe anchored
    const auto& X_WB = sorted.bodyB->EvalPoseInWorld(context);  // dynamic
    const Vector3<T>& p_WAo = X_WA.translation();
    const Vector3<T>& p_WBo = X_WB.translation();
    const Vector3<T> p_AB_W = p_WBo - p_WAo;

    patches.SetPatch(patch_index, sorted.bodyA->index(), sorted.bodyB->index(),
                     d, mu.static_friction(), mu.dynamic_friction(), p_AB_W);

    for (int face = 0; face < s.num_faces(); ++face) {
      const T Ae = s.area(face);  // Face element area.
      const Vector3<T>& nhat_NM_W = s.face_normal(face);
      const T gM =
          M_is_compliant ? s.EvaluateGradE_M_W(face).dot(nhat_NM_W) : kInf;
      const T gN =
          N_is_compliant ? -s.EvaluateGradE_N_W(face).dot(nhat_NM_W) : kInf;

      const T g = 1.0 / (1.0 / gM + 1.0 / gN);
      const Vector3<T>& p_WC = s.centroid(face);
      const Vector3<T> p_BoC_W = p_WC - p_WBo;

      // Normal must always point from A to B, by convention.
      const Vector3<T> nhat_AB_W =
          sorted.bodyB == bodyN ? -nhat_NM_W : nhat_NM_W;

      // Pressure at the quadrature point.
      const Vector3<T> tri_centroid_barycentric(1 / 3., 1 / 3., 1 / 3.);
      const T p0 = s.is_triangle()
                       ? s.tri_e_MN().Evaluate(face, tri_centroid_barycentric)
                       : s.poly_e_MN().EvaluateCartesian(face, p_WC);

      const T fn0 = Ae * p0;

      // For hydroelastic contact, it is sometimes (though rarely) the case that
      // Ae * g < 0 due to numerical issues. We therefore clamp the stiffness to
      // ensure that the problem is always convex.
      const T k = max(Ae * g, 0.0);

      // Surface-velocity bias at this face's contact point, world frame.
      // Computed per face because each face's normal can differ.
      const Vector3<T> v_b_W = CalcSurfaceVelocityBias(
          context, *sorted.bodyA, *sorted.bodyB, nhat_AB_W);

      patches.SetPair(patch_index, face, p_BoC_W, nhat_AB_W, fn0, k, v_b_W);
    }
  }
}

template <typename T>
Vector3<T> IcfBuilder<T>::CalcSurfaceVelocityBias(
    const systems::Context<T>& context, const RigidBody<T>& bodyA,
    const RigidBody<T>& bodyB, const Vector3<T>& nhat_AB_W) const {
  Vector3<T> v_b_W = Vector3<T>::Zero();
  MultibodyPlantIcfAttorney<T>::AddSurfaceVelocityBias(
      plant_, context, bodyA.index(), bodyB.index(), -nhat_AB_W, &v_b_W);
  return v_b_W;
}

template <typename T>
void IcfBuilder<T>::AllocateGainConstraints(IcfModel<T>* model,
                                            bool has_actuation,
                                            bool has_external_forces) const {
  DRAKE_DEMAND(model != nullptr);

  auto& gain_constraints = model->gain_constraints_pool();
  std::vector<int> gain_constraint_sizes(
      (model->num_cliques() * has_external_forces) +
      (plant_facts_.num_actuation_constraints * has_actuation));

  // The first gain constraints are for external forces τₑ = -Kₑ⋅v + bₑ. These
  // forces are not subject to effort limits.
  int constraint_index = 0;
  if (has_external_forces) {
    for (int c = 0; c < model->num_cliques(); ++c, ++constraint_index) {
      gain_constraint_sizes[constraint_index] = model->clique_size(c);
    }
  }

  // Subsequent constraints are for actuation, τᵤ = clamp(-Kᵤ⋅v + b, e). These
  // are subject to effort limits.
  if (has_actuation) {
    for (int c = 0; c < model->num_cliques(); ++c) {
      if (plant_facts_.clique_nu[c] > 0) {
        gain_constraint_sizes[constraint_index] = model->clique_size(c);
        ++constraint_index;
      }
    }
  }
  DRAKE_DEMAND(constraint_index == ssize(gain_constraint_sizes));

  gain_constraints.Resize(gain_constraint_sizes);
}

template <typename T>
void IcfBuilder<T>::SetActuationGainConstraints(const VectorX<T>& Ku,
                                                const VectorX<T>& bu,
                                                bool has_external_forces,
                                                IcfModel<T>* model) const {
  DRAKE_DEMAND(model != nullptr);
  DRAKE_DEMAND(model->num_velocities() == plant_.num_velocities());
  const int nv = model->num_velocities();
  DRAKE_DEMAND(Ku.size() == nv);
  DRAKE_DEMAND(bu.size() == nv);

  auto& gain_constraints = model->gain_constraints_pool();

  // When external forces are present, actuation constraints come after all the
  // external force constraints in the pool.
  int constraint_index =
      ActuationGainConstraintsStart(*model, has_external_forces);

  // Collect joint effort limits, indexed by velocity.
  VectorX<T>& effort_limits = scratch_.effort_limits;
  effort_limits.setConstant(kInf);
  for (JointActuatorIndex actuator_index : plant_.GetJointActuatorIndices()) {
    const JointActuator<T>& actuator =
        plant_.get_joint_actuator(actuator_index);
    const Joint<T>& joint = actuator.joint();
    effort_limits[joint.velocity_start()] = actuator.effort_limit();
  }

  // Add constraints for cliques with actuation.
  for (int c = 0; c < model->num_cliques(); ++c) {
    if (plant_facts_.clique_nu[c] == 0) {
      continue;
    }

    const auto Ku_c = model->clique_segment(c, Ku);
    const auto bu_c = model->clique_segment(c, bu);
    const auto e_c = model->clique_segment(c, effort_limits);

    gain_constraints.Set(constraint_index, c, Ku_c, bu_c, e_c);
    ++constraint_index;
  }
  // Check that we exactly filled the constraint pool.
  DRAKE_DEMAND(constraint_index == gain_constraints.num_constraints());
}

template <typename T>
void IcfBuilder<T>::SetExternalGainConstraints(const VectorX<T>& Ke,
                                               const VectorX<T>& be,
                                               IcfModel<T>* model) const {
  DRAKE_DEMAND(model != nullptr);
  const int nv = model->num_velocities();
  DRAKE_DEMAND(Ke.size() == nv);
  DRAKE_DEMAND(be.size() == nv);

  auto& gain_constraints = model->gain_constraints_pool();

  for (int c = 0; c < model->num_cliques(); ++c) {
    const auto Ke_c = model->clique_segment(c, Ke);
    const auto be_c = model->clique_segment(c, be);

    // We use infinite effort limits for external force gain constraints.
    // TODO(vincekurtz): consider dealing with gain constraints by just adding
    // to A += dt * K and r += dt * b directly instead of using gain
    // constraints.
    const int clique_nv = model->clique_size(c);
    // TODO(rpoyner-tri): this spelling of `e` and the signature of Set() cost
    // us at least one needless memory allocation.
    const VectorX<T> e = VectorX<T>::Constant(clique_nv, kInf);

    gain_constraints.Set(c, c, Ke_c, be_c, e);
  }
}

template <typename T>
void IcfBuilder<T>::RefreshGeometryDetails(
    const geometry::SceneGraphInspector<T>& inspector) const {
  if (inspector.geometry_version().IsSameAs(geometry_version_,
                                            geometry::Role::kProximity)) {
    return;
  }
  geometry_version_ = inspector.geometry_version();

  // Retrieve constant model parameters.
  const multibody::internal::ContactByPenaltyMethodParameters& contact_params =
      MultibodyPlantIcfAttorney<T>::GetContactByPenaltyMethodParameters(plant_);
  const double default_dissipation = contact_params.dissipation;
  const double default_stiffness = contact_params.geometry_stiffness;

  const std::vector<geometry::GeometryId> geometries =
      inspector.GetAllGeometryIds(geometry::Role::kProximity);

  for (geometry::GeometryId id : geometries) {
    GeometryDetails details;
    details.stiffness =
        GetPointContactStiffness(id, default_stiffness, inspector);
    details.friction = GetCoulombFriction(id, inspector);
    details.dissipation =
        GetHuntCrossleyDissipation(id, default_dissipation, inspector);
    geometry_details_[id] = details;
  }
}

template <typename T>
IcfBuilder<T>::BodiesSortedByAnchorage::BodiesSortedByAnchorage(
    const MultibodyPlant<T>& plant, const RigidBody<T>* bodyM,
    const RigidBody<T>* bodyN) {
  const bool M_anchored = plant.IsAnchored(*bodyM);
  const bool N_anchored = plant.IsAnchored(*bodyN);
  // Sanity check: at most one body is anchored.
  DRAKE_DEMAND(!(M_anchored && N_anchored));

  // By convention, body B is always not-anchored.
  if (N_anchored) {
    // Flip the order.
    bodyA = bodyN;
    bodyB = bodyM;
  } else {
    bodyA = bodyM;
    bodyB = bodyN;
  }
}

template <typename T>
IcfBuilder<T>::Scratch::Scratch(const MultibodyPlant<T>& plant)
    : effort_limits(VectorX<T>::Zero(plant.num_velocities())),
      accelerations(VectorX<T>::Zero(plant.num_velocities())),
      forces(plant) {}

template <typename T>
IcfBuilder<T>::PlantFacts::PlantFacts(const MultibodyPlant<T>& plant) {
  using std::isinf;

  // Define problem cliques based on the spanning forest of the plant. A clique
  // is a maximal set of inertially-coupled velocity DOFs, i.e., a connected
  // component of the movable mobods. A SpanningForest tree is *not* used
  // directly as a clique because a single tree can contain several dynamically
  // independent sub-mechanisms that branch off the anchored "world composite"
  // of bodies welded (directly or transitively) to World -- e.g., several
  // robots and free bodies all mounted on a table that is welded to World end
  // up in one tree. Such branches share only anchored (zero-velocity)
  // ancestors, so the dynamics matrix A = M + δt D is block diagonal across
  // them and they can be solved as independent islands.
  //
  // We assign cliques by walking the mobods in index order: a movable mobod
  // whose inboard mobod is anchored starts a new clique, while any other
  // movable mobod inherits its inboard mobod's clique (an intervening weld to a
  // movable body keeps both in the same clique, since a weld is a rigid
  // coupling). Anchored mobods carry no velocities and belong to no clique.
  // Because mobods are numbered depth-first, the velocity DOFs of a clique form
  // a contiguous range, matching ICF's per-clique contiguous-segment storage.
  const LinkJointGraph& graph = GetInternalTree(plant).graph();
  DRAKE_DEMAND(graph.forest_is_valid());
  const SpanningForest& forest = graph.forest();
  const int nv = forest.num_velocities();
  const int num_mobods = forest.num_mobods();
  std::vector<int> mobod_to_clique(num_mobods, -1);
  velocity_to_clique.assign(nv, -1);
  // Mobod 0 is World; skip it. Inboard mobod indices are always smaller than
  // their outboard mobods, so an inboard clique is assigned before it is read.
  for (int m = 1; m < num_mobods; ++m) {
    const SpanningForest::Mobod& mobod = forest.mobods(MobodIndex(m));
    if (mobod.is_anchored()) continue;  // No velocities; anchored trunk.
    const SpanningForest::Mobod& inboard = forest.mobods(mobod.inboard_mobod());
    int clique;
    if (inboard.is_anchored()) {
      clique = ssize(clique_sizes);
      clique_sizes.push_back(0);
    } else {
      clique = mobod_to_clique[inboard.index()];
      DRAKE_DEMAND(clique >= 0);
    }
    mobod_to_clique[m] = clique;
    clique_sizes[clique] += mobod.nv();
    for (int k = 0; k < mobod.nv(); ++k) {
      velocity_to_clique[mobod.v_start() + k] = clique;
    }
  }

  // Couplers are only supported within a single clique (see TODO(#23992) in
  // SetCouplerConstraints()), but a coupler can join two branches of one tree
  // that the walk above placed in separate cliques. Merge such cliques back
  // together. Cliques are numbered in ascending velocity order, so merging the
  // whole range [c0, c1] keeps each clique's DOFs contiguous; since c0 and c1
  // are in the same tree, so is every clique in between. We merge regardless
  // of whether the coupler is active, so that cliques depend only on the plant.
  // Couplers between different trees are left alone, and are still rejected
  // by SetCouplerConstraints().
  const int num_unmerged_cliques = ssize(clique_sizes);
  std::vector<int> merge_through(num_unmerged_cliques);
  std::iota(merge_through.begin(), merge_through.end(), 0);
  for (const auto& [_, spec] : plant.get_coupler_constraint_specs()) {
    const int v0 = plant.get_joint(spec.joint0_index).velocity_start();
    const int v1 = plant.get_joint(spec.joint1_index).velocity_start();
    if (forest.v_to_tree_index(v0) != forest.v_to_tree_index(v1)) continue;
    const auto [c0, c1] =
        std::minmax(velocity_to_clique[v0], velocity_to_clique[v1]);
    merge_through[c0] = std::max(merge_through[c0], c1);
  }
  std::vector<int> merged_clique(num_unmerged_cliques);
  std::vector<int> merged_sizes;
  for (int c = 0, end = -1; c < num_unmerged_cliques; ++c) {
    if (c > end) merged_sizes.push_back(0);
    end = std::max(end, merge_through[c]);
    merged_clique[c] = ssize(merged_sizes) - 1;
    merged_sizes.back() += clique_sizes[c];
  }
  if (ssize(merged_sizes) < num_unmerged_cliques) {
    for (int& clique : mobod_to_clique) {
      if (clique >= 0) clique = merged_clique[clique];
    }
    for (int& clique : velocity_to_clique) {
      clique = merged_clique[clique];
    }
    clique_sizes = std::move(merged_sizes);
  }

  // Prefix-summed clique velocity starts. This matches the global velocity
  // ordering iff each clique's DOFs are contiguous and cliques appear in
  // ascending v order; velocity_to_clique is non-decreasing exactly when that
  // holds, which we assert here.
  clique_start.assign(clique_sizes.size() + 1, 0);
  std::partial_sum(clique_sizes.begin(), clique_sizes.end(),
                   clique_start.begin() + 1);
  for (int v = 0; v < nv; ++v) {
    DRAKE_DEMAND(velocity_to_clique[v] >= 0);
    if (v > 0) DRAKE_DEMAND(velocity_to_clique[v] >= velocity_to_clique[v - 1]);
    DRAKE_DEMAND(clique_start[velocity_to_clique[v]] <= v &&
                 v < clique_start[velocity_to_clique[v] + 1]);
  }

  // Iterate over bodies to find the size of each Jacobian, clique membership,
  // floating status (floating bodies have an identity Jacobian), body mass. A
  // body's spatial velocity depends only on the movable DOFs along its chain to
  // World, which are exactly its clique's DOFs, so its Jacobian has
  // clique_size(clique) columns.
  body_jacobian_cols.resize(plant.num_bodies());
  body_to_clique.resize(plant.num_bodies());
  body_is_floating.resize(plant.num_bodies());
  for (int b = 0; b < plant.num_bodies(); ++b) {
    const auto& body = plant.get_body(BodyIndex(b));
    const SpanningForest::Mobod& mobod =
        forest.mobods(forest.link_by_index(BodyIndex(b)).mobod_index());

    if (plant.IsAnchored(body)) {
      body_jacobian_cols[b] = 0;
      body_to_clique[b] = -1;
    } else {
      const int clique = mobod_to_clique[mobod.index()];
      DRAKE_DEMAND(clique >= 0);
      body_jacobian_cols[b] = clique_sizes[clique];
      body_to_clique[b] = clique;
    }

    // Distinguish between "free floating body" and "free floating base". The
    // former has an identity Jacobian, the latter does not.
    const bool is_free_floating =
        body.is_floating_base_body() && mobod.is_leaf_mobod();
    body_is_floating[b] = is_free_floating ? 1 : 0;
  }

  // Iterate over actuators to find number of actuators per clique.
  clique_nu.assign(clique_sizes.size(), 0);
  for (JointActuatorIndex actuator_index : plant.GetJointActuatorIndices()) {
    const JointActuator<T>& actuator = plant.get_joint_actuator(actuator_index);
    const Joint<T>& joint = actuator.joint();
    const int c = velocity_to_clique[joint.velocity_start()];
    DRAKE_ASSERT(c >= 0);
    ++clique_nu[c];
  }
  num_actuation_constraints = std::ranges::count_if(clique_nu, [](int k) {
    return k > 0;
  });

  // Iterate over joints to find cliques with at least one 1-DoF joint with
  // finite limits. Each of these cliques will require a limit constraint.
  limited_clique_sizes.clear();
  clique_to_limit_constraint.assign(clique_sizes.size(), -1);
  for (JointIndex joint_index : plant.GetJointIndices()) {
    const Joint<T>& joint = plant.get_joint(joint_index);

    // Check for 1-DoF joints.
    if (joint.num_positions() != 1 || joint.num_velocities() != 1) {
      continue;
    }

    // Check for finite upper or lower limits. Note that this must come after
    // the 1-DoF check above.
    if (isinf(joint.position_lower_limits()[0]) &&
        isinf(joint.position_upper_limits()[0])) {
      continue;
    }

    // Record the size of the clique this joint belongs to, and the mappings
    // from limit constraint index <---> clique index.
    const int clique = velocity_to_clique[joint.velocity_start()];
    const int clique_nv = clique_sizes[clique];
    limited_clique_sizes.push_back(clique_nv);
    clique_to_limit_constraint[clique] = ssize(limited_clique_sizes) - 1;
  }
}

}  // namespace internal
}  // namespace icf
}  // namespace contact_solvers
}  // namespace multibody
}  // namespace drake

DRAKE_DEFINE_CLASS_TEMPLATE_INSTANTIATIONS_ON_DEFAULT_NONSYMBOLIC_SCALARS(
    class ::drake::multibody::contact_solvers::icf::internal::IcfBuilder);
