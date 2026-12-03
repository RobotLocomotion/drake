#pragma once

#include <optional>

#include "drake/math/rigid_transform.h"
#include "drake/multibody/plant/multibody_plant.h"
#include "drake/solvers/constraint.h"
#include "drake/systems/framework/context.h"

namespace drake {
namespace multibody {
/**
 * Constrains a frame P fixed to a frame A to coincide with a frame Q fixed to a
 * frame B, as a weld joint between them would. This imposes six equations,
 *
 *   g(q) = [a_PQ; p_PoQo_P] = 0 ∈ ℝ⁶,
 *
 * where a_PQ = θ⋅k̂ is the Euler vector (the axis-angle vector) of the rotation
 * R_PQ, with unit axis k̂ and angle θ ∈ [0, π], and p_PoQo_P is the position of
 * Q's origin relative to P's origin, expressed in P. Because ‖a_PQ‖ = θ, g = 0
 * only when the two frames coincide. a_PQ has the same components whether it is
 * expressed in P or in Q. This is the formulation that MultibodyPlant uses to
 * simulate a weld constraint (see MultibodyPlant::AddWeldConstraint()).
 *
 * Unlike OrientationConstraint with `theta_bound` = 0, which imposes the single
 * equation tr(R_PQ) = 3, these equations have a nonzero gradient where they are
 * satisfied. That makes them suitable for assembling a mechanism whose
 * constraints are initially far from satisfied, as well as for keeping
 * satisfied constraints that way.
 *
 * Optional tolerances relax the equations into bounds on each component,
 *
 *   −angle_tolerance ≤ a_PQ(i) ≤ angle_tolerance,
 *   −position_tolerance ≤ p_PoQo_P(i) ≤ position_tolerance,  i = 0, 1, 2.
 *
 * The position_tolerance is in meters and the angle_tolerance is in radians.
 * Setting them to the same numerical value is roughly equivalent to saying
 * that a meter is a characteristic length of the model, so that an angle error
 * of ε radians moves a point a meter away by about ε meters. That is
 * reasonable for robot-scale mechanisms, so we make that the default if only
 * the position tolerance is specified.
 *
 * With nonzero tolerances the rows are inequalities rather than equalities,
 * which some solvers handle better when the equations are redundant. Note
 * that a 3D weld constraint used to close a planar (2D) kinematic loop will
 * always have some redundant constraints.
 *
 * The constraint is evaluated on the vector x = q.
 *
 * @ingroup solver_evaluators
 */
class WeldConstraint : public solvers::Constraint {
 public:
  DRAKE_NO_COPY_NO_MOVE_NO_ASSIGN(WeldConstraint);

  /**
   * Constructs a WeldConstraint object.
   * @param plant The MultibodyPlant on which the constraint is imposed. `plant`
   *   should be alive during the lifetime of this constraint.
   * @param frameA The frame to which frame P is fixed.
   * @param X_AP The pose of frame P in frame A.
   * @param frameB The frame to which frame Q is fixed.
   * @param X_BQ The pose of frame Q in frame B.
   * @param plant_context The Context that has been allocated for this
   *   `plant`. We will update the context when evaluating the constraint.
   *   `plant_context` should be alive during the lifetime of this constraint.
   * @param position_tolerance The bound on the magnitude of each component of
   *   p_PoQo_P, in meters.
   * @param angle_tolerance The bound on the magnitude of each component of
   *   a_PQ, in radians. If not given, it is set to `position_tolerance`.
   * @pre `frameA` and `frameB` must belong to `plant`.
   * @throws std::exception if `plant` is nullptr.
   * @throws std::exception if `plant_context` is nullptr.
   * @throws std::exception if `position_tolerance` or `angle_tolerance` is
   *   negative or NaN.
   * @pydrake_mkdoc_identifier{double}
   */
  WeldConstraint(const MultibodyPlant<double>* plant,
                 const Frame<double>& frameA, const math::RigidTransformd& X_AP,
                 const Frame<double>& frameB, const math::RigidTransformd& X_BQ,
                 systems::Context<double>* plant_context,
                 double position_tolerance = 0.0,
                 std::optional<double> angle_tolerance = std::nullopt);

  /**
   * Overloaded constructor. Same as the constructor with the double version
   * (using MultibodyPlant<double> and Context<double>), except that the
   * gradient of the constraint is computed from autodiff.
   * @pydrake_mkdoc_identifier{autodiff}
   */
  WeldConstraint(const MultibodyPlant<AutoDiffXd>* plant,
                 const Frame<AutoDiffXd>& frameA,
                 const math::RigidTransformd& X_AP,
                 const Frame<AutoDiffXd>& frameB,
                 const math::RigidTransformd& X_BQ,
                 systems::Context<AutoDiffXd>* plant_context,
                 double position_tolerance = 0.0,
                 std::optional<double> angle_tolerance = std::nullopt);

  ~WeldConstraint() override;

 private:
  void DoEval(const Eigen::Ref<const Eigen::VectorXd>& x,
              Eigen::VectorXd* y) const override;

  void DoEval(const Eigen::Ref<const AutoDiffVecXd>& x,
              AutoDiffVecXd* y) const override;

  void DoEval(const Eigen::Ref<const VectorX<symbolic::Variable>>&,
              VectorX<symbolic::Expression>*) const override {
    throw std::logic_error(
        "WeldConstraint::DoEval() does not work for symbolic variables.");
  }

  // Base constructor; the public constructors delegate to it. The dummy
  // integer parameter on the end distinguishes it from them.
  template <typename T>
  WeldConstraint(const MultibodyPlant<T>* plant, const Frame<T>& frameA,
                 const math::RigidTransformd& X_AP, const Frame<T>& frameB,
                 const math::RigidTransformd& X_BQ,
                 systems::Context<T>* plant_context, double position_tolerance,
                 double angle_tolerance, int);

  bool use_autodiff() const { return plant_autodiff_ != nullptr; }

  const MultibodyPlant<double>* const plant_double_;
  const FrameIndex frameA_index_;
  const math::RigidTransformd X_PA_;
  const FrameIndex frameB_index_;
  const math::RigidTransformd X_BQ_;
  systems::Context<double>* const context_double_;

  const MultibodyPlant<AutoDiffXd>* const plant_autodiff_;
  systems::Context<AutoDiffXd>* const context_autodiff_;
};
}  // namespace multibody
}  // namespace drake
