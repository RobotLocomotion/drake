#include "drake/examples/multibody/four_bar/assemble_welds.h"

#include <memory>
#include <vector>

#include "drake/common/drake_throw.h"
#include "drake/common/text_logging.h"
#include "drake/multibody/inverse_kinematics/position_constraint.h"
#include "drake/multibody/inverse_kinematics/unit_quaternion_constraint.h"
#include "drake/multibody/topology/spanning_forest.h"
#include "drake/solvers/ipopt_solver.h"
#include "drake/solvers/mathematical_program.h"

namespace drake {
namespace examples {
namespace multibody {
namespace four_bar {

using drake::multibody::Frame;
using drake::multibody::Joint;
using drake::multibody::JointIndex;
using drake::multibody::MultibodyConstraintId;
using drake::multibody::MultibodyPlant;
using drake::multibody::PositionConstraint;
using drake::multibody::UnitQuaternionConstraint;
using Eigen::MatrixXd;
using Eigen::Vector3d;
using Eigen::VectorXd;
using solvers::MathematicalProgram;
using solvers::MathematicalProgramResult;
using solvers::VectorXDecisionVariable;
using systems::Context;

MathematicalProgramResult AssembleWelds(const MultibodyPlant<double>& plant,
                                        Context<double>* plant_context,
                                        double tolerance) {
  DRAKE_THROW_UNLESS(tolerance > 0);

  // Only the welds are satisfied, so warn about any other active constraint.
  int num_ignored = 0;
  for (MultibodyConstraintId id : plant.GetConstraintIds()) {
    if (!plant.get_weld_constraint_specs().contains(id) &&
        plant.GetConstraintActiveStatus(*plant_context, id)) {
      ++num_ignored;
    }
  }
  if (num_ignored > 0) {
    drake::log()->warn(
        "AssembleWelds() satisfies only weld constraints. It ignored {} active "
        "constraint(s) of other kinds, which the result may violate.",
        num_ignored);
  }

  const VectorXd q_start = plant.GetPositions(*plant_context);
  const int nq = plant.num_positions();

  MathematicalProgram prog;
  const VectorXDecisionVariable q = prog.NewContinuousVariables(nq, "q");

  // Move any joint that is outside its limits to the limit it violates, and
  // normalize any quaternions. Then keep the joints within their limits and
  // the locked joints where they are, and keep the quaternions unit length.
  VectorXd q_lower = plant.GetPositionLowerLimits();
  VectorXd q_upper = plant.GetPositionUpperLimits();
  VectorXd q_in_range = q_start.cwiseMax(q_lower).cwiseMin(q_upper);
  // N.B. graph() is also marked "(Internal use only)".
  const std::vector<int>& quaternion_starts =
      plant.graph().forest().quaternion_starts();
  for (int start : quaternion_starts) {
    q_in_range.segment<4>(start).normalize();
    q_lower.segment<4>(start).setConstant(-1);
    q_upper.segment<4>(start).setConstant(1);
  }
  // Hold each locked joint where it is by narrowing both of its bounds to its
  // (in-range) position.
  VectorX<bool> is_locked = VectorX<bool>::Constant(nq, false);
  for (JointIndex index : plant.GetJointIndices()) {
    const Joint<double>& joint = plant.get_joint(index);
    if (joint.is_locked(*plant_context)) {
      const int start = joint.position_start();
      const int count = joint.num_positions();
      q_lower.segment(start, count) = q_in_range.segment(start, count);
      q_upper.segment(start, count) = q_in_range.segment(start, count);
      is_locked.segment(start, count).setConstant(true);
    }
  }
  prog.AddBoundingBoxConstraint(q_lower, q_upper, q);
  // A locked quaternion is already held at unit length.
  for (int start : quaternion_starts) {
    if (!is_locked[start]) {
      prog.AddConstraint(std::make_shared<UnitQuaternionConstraint>(),
                         q.segment<4>(start));
    }
  }

  // Look for the assembled configuration nearest the in-range one.
  prog.AddQuadraticErrorCost(MatrixXd::Identity(nq, nq), q_in_range, q);

  // A weld constraint holds frame P, fixed on body A, coincident with frame Q,
  // fixed on body B. We impose that by requiring three points R to coincide,
  // each at the same coordinates r in both P and Q: the frames' origins, and
  // points a meter along their x and y axes. When three points that are not
  // in a line coincide, so do the frames.
  //
  // Each point's coordinates are held within `tolerance` rather than exactly.
  // A weld amounts to six conditions, but in a planar mechanism three of them
  // hold automatically, so stating them all as equalities would be redundant.
  // Some solvers (IPOPT, for one) give up on a problem with more equalities
  // than unknowns; narrow inequalities like these don't trouble them.
  //
  // N.B. The public AddMultibodyPlantConstraints() would impose the welds (and
  // the other kinds of constraint) for us, but it doesn't yet suit assembly. It
  // imposes each weld exactly, including an orientation constraint whose
  // gradient vanishes where it is satisfied, so solvers close the loops less
  // precisely or fail; it ignores active status; and it throws on tendon
  // constraints. So this reads the weld frames itself, which takes
  // get_weld_constraint_specs(), marked "(Internal use only)"; MultibodyPlant
  // has no public way to ask for them yet.
  //
  // TODO(sherm1) Once AddMultibodyPlantConstraints() suits assembly (#25319),
  // use it here so that every kind of constraint is satisfied, not just welds.
  const Vector3d slack = Vector3d::Constant(tolerance);
  for (const auto& [id, weld] : plant.get_weld_constraint_specs()) {
    if (!plant.GetConstraintActiveStatus(*plant_context, id)) continue;
    const Frame<double>& A = plant.get_body(weld.body_A).body_frame();
    const Frame<double>& B = plant.get_body(weld.body_B).body_frame();
    for (const Vector3d& r :
         {Vector3d(0, 0, 0), Vector3d(1, 0, 0), Vector3d(0, 1, 0)}) {
      const Vector3d p_AR = weld.X_AP * r;  // Where R should be on body A.
      const Vector3d p_BR = weld.X_BQ * r;  // Where R is on body B.
      prog.AddConstraint(
          std::make_shared<PositionConstraint>(
              &plant, A, p_AR - slack, p_AR + slack, B, p_BR, plant_context),
          q);
    }
  }

  // Solve with IPOPT, which Drake includes unless it is built without it.
  // Left to choose, Solve() would use SNOPT instead in builds that have it.
  // Each solver searches its own way from the starting configuration, and
  // from one far from assembled, two solvers can find different assemblies.
  // Always using the same solver gives the same assembly in every build.
  const MathematicalProgramResult result =
      solvers::IpoptSolver().Solve(prog, q_in_range);
  // The constraints were evaluated using `plant_context`, so it holds whatever
  // positions were tried last. Set them explicitly either way.
  plant.SetPositions(plant_context,
                     result.is_success() ? result.GetSolution(q) : q_start);
  return result;
}

}  // namespace four_bar
}  // namespace multibody
}  // namespace examples
}  // namespace drake
