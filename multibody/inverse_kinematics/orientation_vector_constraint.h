#pragma once

#include "drake/math/rotation_matrix.h"
#include "drake/multibody/plant/multibody_plant.h"
#include "drake/solvers/constraint.h"
#include "drake/systems/framework/context.h"

namespace drake {
namespace multibody {
/**
 * Constrains the orientation of a frame B relative to a frame A through its
 * Euler vector a_AB = θ⋅k̂, with three equations,
 *
 *   −angle_tolerance ≤ a_AB(i) ≤ angle_tolerance,  i = 0, 1, 2.
 *
 * a_AB, also called the axis-angle vector, represents R_AB, a rotation by an
 * angle θ ∈ [0, π] about a unit axis k̂, as a single vector. a_AB has the same
 * components whether it is expressed in A or in B. Because ‖a_AB‖ = θ, a zero
 * `angle_tolerance` requires A and B to have the same orientation. A nonzero
 * one bounds each component separately, which allows θ up to
 * √3⋅angle_tolerance.
 *
 * This constraint takes the same constructor arguments as
 * OrientationConstraint, except for the tolerance. OrientationConstraint
 * imposes the single equation tr(R_AB) ≥ 2cos(θ_bound) + 1, which bounds θ
 * itself. When θ_bound is zero that equation has a zero gradient where it is
 * satisfied, and when θ_bound is small its gradient there is small. The
 * gradient of these three equations with respect to the angular velocity of B
 * in A is well conditioned everywhere, including where they are satisfied, so
 * they are the better choice when A and B must have the same or nearly the
 * same orientation, and for finding a configuration that satisfies them from
 * far away.
 *
 * Together with a PositionConstraint that puts B's origin at A's origin, this
 * constraint imposes a weld between frames A and B with the same equations
 * that MultibodyPlant uses to simulate a weld constraint (see
 * MultibodyPlant::AddWeldConstraint()). With a nonzero tolerance the rows are
 * inequalities rather than equalities, which some solvers handle better when
 * the equations are redundant. Note that a 3D weld constraint used to close a
 * planar (2D) kinematic loop will always have some redundant constraints.
 *
 * The constraint is evaluated on the vector x = q.
 *
 * @ingroup solver_evaluators
 */
class OrientationVectorConstraint : public solvers::Constraint {
 public:
  DRAKE_NO_COPY_NO_MOVE_NO_ASSIGN(OrientationVectorConstraint);

  /**
   * Constructs an OrientationVectorConstraint object.
   * The frame A is fixed to a frame A̅, with orientation `R_AbarA` measured in
   * frame A̅. The frame B is fixed to a frame B̅, with orientation `R_BbarB`
   * measured in frame B̅. We constrain each component of the Euler vector of
   * R_AB to be within ±`angle_tolerance`.
   * @param plant The MultibodyPlant on which the constraint is imposed. `plant`
   *   should be alive during the lifetime of this constraint.
   * @param frameAbar The frame A̅ in the model to which frame A is fixed.
   * @param R_AbarA The orientation of frame A measured in frame A̅.
   * @param frameBbar The frame B̅ in the model to which frame B is fixed.
   * @param R_BbarB The orientation of frame B measured in frame B̅.
   * @param angle_tolerance The bound on the magnitude of each component of
   *   a_AB, in radians.
   * @param plant_context The Context that has been allocated for this
   *   `plant`. We will update the context when evaluating the constraint.
   *   `plant_context` should be alive during the lifetime of this constraint.
   * @pre `frameAbar` and `frameBbar` must belong to `plant`.
   * @throws std::exception if `plant` is nullptr.
   * @throws std::exception if `angle_tolerance` is negative or NaN.
   * @throws std::exception if `plant_context` is nullptr.
   * @pydrake_mkdoc_identifier{double}
   */
  OrientationVectorConstraint(const MultibodyPlant<double>* plant,
                              const Frame<double>& frameAbar,
                              const math::RotationMatrix<double>& R_AbarA,
                              const Frame<double>& frameBbar,
                              const math::RotationMatrix<double>& R_BbarB,
                              double angle_tolerance,
                              systems::Context<double>* plant_context);

  /**
   * Overloaded constructor. Same as the constructor with the double version
   * (using MultibodyPlant<double> and Context<double>), except that the
   * gradient of the constraint is computed from autodiff.
   * @pydrake_mkdoc_identifier{autodiff}
   */
  OrientationVectorConstraint(const MultibodyPlant<AutoDiffXd>* plant,
                              const Frame<AutoDiffXd>& frameAbar,
                              const math::RotationMatrix<double>& R_AbarA,
                              const Frame<AutoDiffXd>& frameBbar,
                              const math::RotationMatrix<double>& R_BbarB,
                              double angle_tolerance,
                              systems::Context<AutoDiffXd>* plant_context);

  ~OrientationVectorConstraint() override;

 private:
  void DoEval(const Eigen::Ref<const Eigen::VectorXd>& x,
              Eigen::VectorXd* y) const override;

  void DoEval(const Eigen::Ref<const AutoDiffVecXd>& x,
              AutoDiffVecXd* y) const override;

  void DoEval(const Eigen::Ref<const VectorX<symbolic::Variable>>&,
              VectorX<symbolic::Expression>*) const override {
    throw std::logic_error(
        "OrientationVectorConstraint::DoEval() does not work for symbolic "
        "variables.");
  }

  // Base constructor; the public constructors delegate to it. The dummy
  // integer parameter on the end distinguishes it from them.
  template <typename T>
  OrientationVectorConstraint(const MultibodyPlant<T>* plant,
                              const Frame<T>& frameAbar,
                              const math::RotationMatrix<double>& R_AbarA,
                              const Frame<T>& frameBbar,
                              const math::RotationMatrix<double>& R_BbarB,
                              double angle_tolerance,
                              systems::Context<T>* plant_context, int);

  bool use_autodiff() const { return plant_autodiff_ != nullptr; }

  const MultibodyPlant<double>* const plant_double_;
  const FrameIndex frameAbar_index_;
  const FrameIndex frameBbar_index_;
  const math::RotationMatrix<double> R_AAbar_;
  const math::RotationMatrix<double> R_BbarB_;
  systems::Context<double>* const context_double_;

  const MultibodyPlant<AutoDiffXd>* const plant_autodiff_;
  systems::Context<AutoDiffXd>* const context_autodiff_;
};
}  // namespace multibody
}  // namespace drake
