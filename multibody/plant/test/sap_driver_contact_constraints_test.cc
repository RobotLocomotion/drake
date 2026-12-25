#include <algorithm>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "drake/common/memory_file.h"
#include "drake/common/test_utilities/eigen_matrix_compare.h"
#include "drake/common/test_utilities/expect_throws_message.h"
#include "drake/geometry/in_memory_mesh.h"
#include "drake/geometry/proximity_properties.h"
#include "drake/math/rigid_transform.h"
#include "drake/math/rotation_matrix.h"
#include "drake/multibody/contact_solvers/contact_solver_utils.h"
#include "drake/multibody/contact_solvers/sap/sap_constraint_jacobian.h"
#include "drake/multibody/contact_solvers/sap/sap_contact_problem.h"
#include "drake/multibody/contact_solvers/sap/sap_friction_cone_constraint.h"
#include "drake/multibody/contact_solvers/sap/sap_hunt_crossley_constraint.h"
#include "drake/multibody/contact_solvers/sap/sap_solver.h"
#include "drake/multibody/contact_solvers/sap/sap_solver_results.h"
#include "drake/multibody/plant/compliant_contact_manager.h"
#include "drake/multibody/plant/multibody_plant.h"
#include "drake/multibody/plant/sap_driver.h"
#include "drake/multibody/plant/test/compliant_contact_manager_tester.h"
#include "drake/multibody/tree/prismatic_joint.h"

/* @file This file tests SapDriver's support for contact constraints. */

using drake::geometry::ProximityProperties;
using drake::math::RigidTransformd;
using drake::multibody::contact_solvers::internal::ContactConfiguration;
using drake::multibody::contact_solvers::internal::MergeNormalAndTangent;
using drake::multibody::contact_solvers::internal::ReducedMapping;
using drake::multibody::contact_solvers::internal::SapConstraint;
using drake::multibody::contact_solvers::internal::SapConstraintJacobian;
using drake::multibody::contact_solvers::internal::SapContactProblem;
using drake::multibody::contact_solvers::internal::SapFrictionConeConstraint;
using drake::multibody::contact_solvers::internal::SapHuntCrossleyApproximation;
using drake::multibody::contact_solvers::internal::SapHuntCrossleyConstraint;
using drake::multibody::contact_solvers::internal::SapSolver;
using drake::multibody::contact_solvers::internal::SapSolverResults;
using drake::multibody::contact_solvers::internal::SapSolverStatus;
using drake::systems::Context;
using Eigen::MatrixXd;
using Eigen::Vector3d;
using Eigen::VectorXd;

namespace drake {
namespace multibody {
namespace internal {

// Friend class used to provide access to a selection of private functions in
// SapDriver for testing purposes.
class SapDriverTest {
 public:
  static const ContactProblemCache<double>& EvalContactProblemCache(
      const SapDriver<double>& driver, const Context<double>& context) {
    return driver.EvalContactProblemCache(context);
  }
};

struct TestConfig {
  // This is a gtest test suffix; no underscores or spaces.
  std::string description;
  // Contact model approximation.
  DiscreteContactApproximation contact_approximation;
};

// This provides the suffix for each test parameter: the test config
// description.
std::ostream& operator<<(std::ostream& out, const TestConfig& c) {
  out << c.description;
  return out;
}

// Fixture that sets a MultibodyPlant model with two bodies A and B in contact.
// The purpose of this test is to verify that contact constraints are
// appropiately added by the SapDriver according to the model approximation set
// in the TestConfig.
class TwoBodiesTest : public ::testing::TestWithParam<TestConfig> {
 public:
  enum class Model { kPoint, kHydro, kMixed, kSlider };

  // Makes a model with two spherical bodies A and B in contact.
  void MakeModel(Model type = Model::kPoint) {
    systems::DiagramBuilder<double> builder;
    plant_ =
        &AddMultibodyPlantSceneGraph(&builder, 0.01 /* Discrete model */).plant;
    plant_->set_discrete_contact_approximation(
        GetParam().contact_approximation);

    // Arbitrary inertia values only used by the driver to build a valid contact
    // problem.
    const double mass = 1.5;
    const double radius = 0.1;
    const SpatialInertia<double> M_BBcm =
        SpatialInertia<double>::SolidSphereWithMass(mass, radius);

    // Both bodies have the same geometry and proximity properties.
    ProximityProperties properties = MakeProximityProperties();
    if (type != Model::kPoint) {
      geometry::AddCompliantHydroelasticProperties(0.004, 2.e7, &properties);
    }
    const geometry::Sphere shape(kRadius_);

    bodyA_ = &plant_->AddRigidBody("A", M_BBcm);
    plant_->RegisterCollisionGeometry(*bodyA_, RigidTransformd(), shape,
                                      "bodyA_collision", properties);
    bodyB_ = &plant_->AddRigidBody("B", M_BBcm);
    plant_->RegisterCollisionGeometry(*bodyB_, RigidTransformd(), shape,
                                      "bodyB_collision", properties);

    const double distance = 2 * kRadius_ - kPenetration_;
    if (type == Model::kHydro) {
      // Let the Delassus estimate determine the regularization of friction
      // at loaded samples, well above the stiction tolerance floor.
      plant_->set_stiction_tolerance(1.e-7);
    } else if (type == Model::kMixed) {
      for (const auto* body : {bodyA_, bodyB_}) {
        plant_->RegisterCollisionGeometry(
            *body, RigidTransformd(Vector3d(0., .05, 0.)), shape, "extra_hydro",
            properties);
        plant_->RegisterCollisionGeometry(
            *body, RigidTransformd(Vector3d(0., -.05, 0.)), shape, "point",
            MakeProximityProperties());
      }
      plant_->AddDistanceConstraint(*bodyA_, Vector3d::Zero(), *bodyB_,
                                    Vector3d::Zero(), distance, 1.e4, 1.);
    } else if (type == Model::kSlider) {
      plant_->set_adjacent_bodies_collision_filters(false);
      plant_->AddJoint<PrismaticJoint>("slider", *bodyA_, std::nullopt, *bodyB_,
                                       std::nullopt, Vector3d::UnitX());
    }
    plant_->Finalize();

    // Adding the manager programatically gives us access to the manager and the
    // driver.
    auto owned_contact_manager =
        std::make_unique<CompliantContactManager<double>>();
    manager_ = owned_contact_manager.get();
    plant_->SetDiscreteUpdateManager(std::move(owned_contact_manager));

    // Build Diagram with MultibodyPlant and SceneGraph connected, and create
    // context.
    diagram_ = builder.Build();
    context_ = diagram_->CreateDefaultContext();
    plant_context_ = &plant_->GetMyMutableContextFromRoot(context_.get());

    // Set the state so that the spheres are in contact.
    const RigidTransformd X_WA(Vector3d(0.0, 0.0, 0.0));
    plant_->SetFreeBodyPose(plant_context_, *bodyA_, X_WA);
    if (type == Model::kSlider) {
      plant_->GetJointByName<PrismaticJoint>("slider").set_translation(
          plant_context_, distance);
    } else {
      const RigidTransformd X_WB(Vector3d(distance, 0.0, 0.0));
      plant_->SetFreeBodyPose(plant_context_, *bodyB_, X_WB);
    }
  }

 protected:
  ProximityProperties MakeProximityProperties() const {
    ProximityProperties properties;
    geometry::AddContactMaterial(
        kHuntCrossleyDissipation_, kStiffness_,
        CoulombFriction<double>(kFriction_, kFriction_), &properties);
    properties.AddProperty(geometry::internal::kMaterialGroup,
                           geometry::internal::kRelaxationTime,
                           kRelaxationTime_);
    return properties;
  }

  const SapDriver<double>& sap_driver() const {
    return CompliantContactManagerTester::sap_driver(*manager_);
  }

  // Solve the same two-tree problem with a separate Hunt–Crossley
  // constraint for every sample. Only body A may be locked.
  void CheckAgainstPointContacts(int num_contact_constraints) const;

  std::unique_ptr<systems::Diagram<double>> diagram_;
  MultibodyPlant<double>* plant_{nullptr};
  const RigidBody<double>* bodyA_{nullptr};
  const RigidBody<double>* bodyB_{nullptr};
  CompliantContactManager<double>* manager_{nullptr};
  std::unique_ptr<Context<double>> context_;
  systems::Context<double>* plant_context_{nullptr};

  // Parameters of the problem.
  const double kRadius_{0.01};
  const double kPenetration_{1.0e-3};  // Penetration of the spheres in contact.
  const double kStiffness_{3.0e4};
  const double kHuntCrossleyDissipation_{25.0};
  const double kRelaxationTime_{0.01};
  const double kFriction_{1.2};
};

// This test verifies that the SapContactProblem built by the driver is
// consistent with the contact kinematics computed with CalcContactKinematics().
TEST_P(TwoBodiesTest, ConfirmContactConstraintProperties) {
  MakeModel();

  const ContactProblemCache<double>& problem_cache =
      SapDriverTest::EvalContactProblemCache(sap_driver(), *plant_context_);
  const SapContactProblem<double>& problem = *problem_cache.sap_problem;

  // Verify the expected number of constraints and equations for a contact.
  EXPECT_EQ(problem.num_constraints(), 1);
  EXPECT_EQ(problem.num_constraint_equations(), 3);

  // Verify it is only a single point contact.
  const DiscreteContactData<DiscreteContactPair<double>>& contact_pairs =
      manager_->EvalDiscreteContactPairs(*plant_context_);
  EXPECT_EQ(contact_pairs.size(), 1);
  EXPECT_EQ(contact_pairs.num_point_contacts(), 1);

  const DiscreteContactPair<double>& discrete_pair = contact_pairs[0];
  const SapConstraint<double>& constraint = problem.get_constraint(0);

  // Check Jacobian and number of cliques.
  ASSERT_EQ(constraint.num_cliques(), 2);  // Two floating bodies.
  EXPECT_EQ(constraint.first_clique(), discrete_pair.jacobian[0].tree);
  EXPECT_EQ(constraint.first_clique_jacobian().MakeDenseMatrix(),
            discrete_pair.jacobian[0].J.MakeDenseMatrix());
  EXPECT_EQ(constraint.second_clique(), discrete_pair.jacobian[1].tree);
  EXPECT_EQ(constraint.second_clique_jacobian().MakeDenseMatrix(),
            discrete_pair.jacobian[1].J.MakeDenseMatrix());

  const ContactConfiguration<double> expected_configuration =
      multibody::contact_solvers::internal::MakeContactConfiguration(
          discrete_pair);

  // Verify constraint type, configuration and its parameters.
  if (GetParam().contact_approximation == DiscreteContactApproximation::kSap) {
    // Constraint type.
    const auto* contact_constraint =
        dynamic_cast<const SapFrictionConeConstraint<double>*>(&constraint);
    ASSERT_NE(contact_constraint, nullptr);
    // Configuration.
    EXPECT_EQ(contact_constraint->configuration(), expected_configuration);
    // Parameters.
    EXPECT_EQ(contact_constraint->parameters().mu,
              discrete_pair.friction_coefficient);
    EXPECT_EQ(contact_constraint->parameters().stiffness,
              discrete_pair.stiffness);
    EXPECT_EQ(contact_constraint->parameters().dissipation_time_scale,
              discrete_pair.dissipation_time_scale);
    EXPECT_EQ(contact_constraint->parameters().beta,
              plant_->get_sap_near_rigid_threshold());
    // This parameter sigma is for now hard-code in the manager to these value.
    // Here we simply test they are consistent with those hard-coded values.
    EXPECT_EQ(contact_constraint->parameters().sigma, 1.0e-3);
  } else {
    // Constraint type.
    const auto* contact_constraint =
        dynamic_cast<const SapHuntCrossleyConstraint<double>*>(&constraint);
    ASSERT_NE(contact_constraint, nullptr);
    // Configuration.
    EXPECT_EQ(contact_constraint->configuration(), expected_configuration);
    // Parameters.
    const SapHuntCrossleyApproximation expected_model =
        GetParam().contact_approximation ==
                DiscreteContactApproximation::kLagged
            ? SapHuntCrossleyApproximation::kLagged
            : SapHuntCrossleyApproximation::kSimilar;
    EXPECT_EQ(contact_constraint->parameters().model, expected_model);
    EXPECT_EQ(contact_constraint->parameters().friction,
              discrete_pair.friction_coefficient);
    EXPECT_EQ(contact_constraint->parameters().stiffness,
              discrete_pair.stiffness);
    EXPECT_EQ(contact_constraint->parameters().dissipation,
              discrete_pair.damping);
    EXPECT_EQ(contact_constraint->parameters().stiction_tolerance,
              plant_->stiction_tolerance());
    // This parameter sigma is for now hard-coded in the manager to this value.
    // Here we simply test it is consistent with that hard-coded value.
    EXPECT_EQ(contact_constraint->parameters().sigma, 1.0e-3);
  }
}

void TwoBodiesTest::CheckAgainstPointContacts(
    int num_contact_constraints) const {
  SCOPED_TRACE(::testing::Message()
               << "A locked = " << bodyA_->is_locked(*plant_context_)
               << ", B mass = " << bodyB_->get_mass(*plant_context_));
  const auto& cache =
      SapDriverTest::EvalContactProblemCache(sap_driver(), *plant_context_);
  const auto& problem = *cache.sap_problem;
  const auto& pairs = manager_->EvalDiscreteContactPairs(*plant_context_);
  const auto mode = GetParam().contact_approximation;
  ASSERT_NE(mode, DiscreteContactApproximation::kSap);
  const auto model = mode == DiscreteContactApproximation::kLagged
                         ? SapHuntCrossleyApproximation::kLagged
                         : SapHuntCrossleyApproximation::kSimilar;
  const double h = plant_->time_step();
  SapContactProblem<double> expanded(h, problem.dynamics_matrix(),
                                     problem.v_star());
  expanded.set_num_objects(problem.num_objects());
  for (int i = 0; i < pairs.size(); ++i) {
    const auto& pair = pairs[i];
    const auto& blocks = pair.jacobian;
    ASSERT_EQ(blocks.size(), 2);
    SapConstraintJacobian<double> J(blocks[0].tree, blocks[0].J, blocks[1].tree,
                                    blocks[1].J);
    const SapHuntCrossleyConstraint<double>::Parameters parameters{
        model,        pair.friction_coefficient,    pair.stiffness,
        pair.damping, plant_->stiction_tolerance(), 1.e-3};
    expanded.AddConstraint(std::make_unique<SapHuntCrossleyConstraint<double>>(
        contact_solvers::internal::MakeContactConfiguration(pair), std::move(J),
        parameters));
  }
  // Keep non-contact constraints in the reference solve.
  for (int i = num_contact_constraints; i < problem.num_constraints(); ++i) {
    expanded.AddConstraint(problem.get_constraint(i).Clone());
  }

  // Remove locked columns before SAP computes each point's Delassus block.
  ASSERT_EQ(bodyA_->floating_velocities_start_in_v(), 0);
  std::vector<int> locked;
  if (bodyA_->is_locked(*plant_context_)) locked = {0, 1, 2, 3, 4, 5};
  ReducedMapping mapping;
  const auto reduced = expanded.MakeReduced(locked, {locked, {}}, &mapping);
  VectorXd guess(reduced->num_velocities());
  mapping.velocity_permutation.Apply(plant_->GetVelocities(*plant_context_),
                                     &guess);
  SapSolver<double> solver;
  SapSolverResults<double> solution, reference;
  ASSERT_EQ(solver.SolveWithGuess(*reduced, guess, &solution),
            SapSolverStatus::kSuccess);
  expanded.ExpandContactSolverResults(mapping, solution, &reference);

  const auto& result = manager_->EvalContactSolverResults(*plant_context_);
  const int n = 3 * pairs.size();
  VectorXd forces(n), velocities(n);
  MergeNormalAndTangent(result.fn, result.ft, &forces);
  MergeNormalAndTangent(result.vn, result.vt, &velocities);
  const MatrixXd J =
      CompliantContactManagerTester::CalcDenseJacobianMatrixInContactFrame(
          *manager_, pairs);
  const VectorXd expected_forces = reference.gamma.head(n) / h;
  constexpr double kTol = 1.e-10;
  EXPECT_TRUE(CompareMatrices(result.v_next, reference.v, kTol));
  EXPECT_TRUE(CompareMatrices(velocities, reference.vc.head(n), kTol));
  EXPECT_TRUE(CompareMatrices(forces, expected_forces, kTol,
                              MatrixCompareType::relative));
  EXPECT_TRUE(CompareMatrices(result.tau_contact,
                              J.transpose() * expected_forces, kTol,
                              MatrixCompareType::relative));
}

// Changing a lock or a mass on the same context must update the pointwise
// effective masses used for friction, even when the geometry does not change.
TEST_P(TwoBodiesTest, HydroelasticContactWithLockedBody) {
  MakeModel(Model::kHydro);
  // Give both body frames a nontrivial orientation in world.
  const auto R = math::RotationMatrixd::MakeXRotation(0.4);
  plant_->SetFreeBodyPose(plant_context_, *bodyA_, RigidTransformd(R));
  plant_->SetFreeBodyPose(
      plant_context_, *bodyB_,
      RigidTransformd(R, Vector3d(2 * kRadius_ - kPenetration_, 0., 0.)));
  plant_->SetFreeBodySpatialVelocity(
      plant_context_, *bodyB_,
      SpatialVelocity<double>(Vector3d(0.1, 0.2, 0.3),
                              Vector3d(-0.01, 0.001, -0.003)));
  bodyA_->Lock(plant_context_);
  const auto& cache =
      SapDriverTest::EvalContactProblemCache(sap_driver(), *plant_context_);
  const auto& pairs = manager_->EvalDiscreteContactPairs(*plant_context_);
  ASSERT_GT(pairs.num_hydro_contacts(), 2);
  ASSERT_EQ(pairs.size(), pairs.num_hydro_contacts());
  ASSERT_NE(cache.sap_problem_locked, nullptr);
  const auto& reduced = *cache.sap_problem_locked;
  EXPECT_EQ(reduced.num_velocities(), 6);
  if (GetParam().contact_approximation == DiscreteContactApproximation::kSap) {
    EXPECT_EQ(reduced.num_constraint_equations(), 3 * pairs.size());
    return;
  }
  ASSERT_EQ(reduced.num_constraints(), 1);
  EXPECT_EQ(reduced.num_constraint_equations(), 6);

  // B's translation alone contributes I / m to each Delassus block. Even
  // at the larger mass, the most heavily loaded sample must exercise the
  // mass-dependent term in the regularization ε = max(vₛ, μ σ w n₀).
  constexpr double kLargerMass = 3.0;
  const auto& point = *std::ranges::max_element(
      pairs.hydro_contact_data(), {}, &DiscreteContactPair<double>::fn0);
  const double n0 =
      plant_->time_step() * point.fn0 * (1 - point.damping * point.vn0);
  const double w_min = 1.0 / (std::sqrt(3.0) * kLargerMass);
  ASSERT_GT(point.friction_coefficient * 1.e-3 * w_min * n0,
            plant_->stiction_tolerance());

  CheckAgainstPointContacts(1);
  bodyB_->SetMass(plant_context_, kLargerMass);
  CheckAgainstPointContacts(1);
  bodyA_->Unlock(plant_context_);
  CheckAgainstPointContacts(1);

  // The plant filters contacts between two fully locked trees.
  bodyA_->Lock(plant_context_);
  bodyB_->Lock(plant_context_);
  EXPECT_EQ(manager_->EvalDiscreteContactPairs(*plant_context_).size(), 0);
}

// A point pair precedes two separate surfaces between the same bodies.
// A distance constraint follows all contact equations.
TEST_P(TwoBodiesTest, MixedContactsAndDistanceConstraint) {
  MakeModel(Model::kMixed);
  plant_->SetFreeBodySpatialVelocity(
      plant_context_, *bodyB_,
      SpatialVelocity<double>(Vector3d(0.2, 0.3, -0.05),
                              Vector3d(-0.01, 0.001, -0.003)));
  const auto& cache =
      SapDriverTest::EvalContactProblemCache(sap_driver(), *plant_context_);
  const auto& pairs = manager_->EvalDiscreteContactPairs(*plant_context_);
  ASSERT_EQ(pairs.num_point_contacts(), 1);
  ASSERT_GT(pairs.num_hydro_contacts(), 4);
  const auto& problem = *cache.sap_problem;
  if (GetParam().contact_approximation == DiscreteContactApproximation::kSap) {
    EXPECT_EQ(problem.num_constraint_equations(), 3 * pairs.size() + 1);
    return;
  }
  ASSERT_EQ(problem.num_constraints(), 4);
  EXPECT_EQ(problem.get_constraint(0).num_constraint_equations(), 3);
  EXPECT_EQ(problem.get_constraint(1).num_constraint_equations(), 6);
  EXPECT_EQ(problem.get_constraint(2).num_constraint_equations(), 6);
  EXPECT_EQ(problem.get_constraint(3).num_constraint_equations(), 1);
  CheckAgainstPointContacts(3);
}

// Locking the internal joint leaves six common degrees of freedom. The
// compressive forces remain nonzero while doing no work on the common motion.
TEST_P(TwoBodiesTest, LockedInternalSlider) {
  MakeModel(Model::kSlider);
  const auto& free_result = manager_->EvalContactSolverResults(*plant_context_);
  EXPECT_GT(free_result.fn.sum(), 0.);
  EXPECT_GT(free_result.vn.norm(), 0.);

  // Both bodies rotate together. Their angular Jacobians must cancel.
  plant_->SetFreeBodySpatialVelocity(
      plant_context_, *bodyA_,
      SpatialVelocity<double>(Vector3d(0.1, 0.2, 0.3), Vector3d::Zero()));
  plant_->GetJointByName<PrismaticJoint>("slider").Lock(plant_context_);
  const auto& cache =
      SapDriverTest::EvalContactProblemCache(sap_driver(), *plant_context_);
  const auto& pairs = manager_->EvalDiscreteContactPairs(*plant_context_);
  ASSERT_GT(pairs.num_hydro_contacts(), 2);
  ASSERT_NE(cache.sap_problem_locked, nullptr);
  const auto& reduced = *cache.sap_problem_locked;
  EXPECT_EQ(reduced.num_velocities(), 6);
  EXPECT_EQ(reduced.get_constraint(0).num_cliques(), 1);
  const bool grouped =
      GetParam().contact_approximation != DiscreteContactApproximation::kSap;
  EXPECT_EQ(reduced.num_constraint_equations(), grouped ? 6 : 3 * pairs.size());
  const auto& result = manager_->EvalContactSolverResults(*plant_context_);
  EXPECT_LT(result.vn.norm(), 1.e-12);
  EXPECT_LT(result.vt.norm(), 1.e-12);
  if (grouped) {
    EXPECT_GT(result.fn.sum(), 0.);
  }
  for (int i = 0; i < pairs.size(); ++i) {
    if (grouped) {
      EXPECT_NEAR(result.fn[i], pairs[i].fn0, 1.e-11);
    } else {
      // The friction-cone law has its own regularization. The reduced
      // Jacobian vanishes, so each point has a zero Delassus block.
      const auto& point = reduced.get_constraint(i);
      const double h = plant_->time_step();
      auto data = point.MakeData(h, Vector3d::Zero());
      point.CalcData(Vector3d::Zero(), data.get());
      VectorXd gamma(3);
      point.CalcImpulse(*data, &gamma);
      EXPECT_NEAR(result.fn[i], gamma.z() / h, 1.e-11);
    }
  }
}

// Lower a strip of three downward-facing triangles into a compliant half
// space. The lowest vertex of each triangle is 1 mm higher than the last,
// so we can choose exactly how many quadrature points are in contact.
GTEST_TEST(SapDriverContactConstraintsTest, SmallHydroelasticSurfaces) {
  systems::DiagramBuilder<double> builder;
  auto& plant = AddMultibodyPlantSceneGraph(&builder, 0.001).plant;
  plant.set_discrete_contact_approximation(
      DiscreteContactApproximation::kLagged);
  ProximityProperties ground, strip;
  const CoulombFriction<double> friction(0.5, 0.5);
  geometry::AddContactMaterial({}, {}, friction, &ground);
  geometry::AddContactMaterial({}, {}, friction, &strip);
  geometry::AddCompliantHydroelasticPropertiesForHalfSpace(0.1, 1.e6, &ground);
  geometry::AddRigidHydroelasticProperties(&strip);
  plant.RegisterCollisionGeometry(plant.world_body(), RigidTransformd(),
                                  geometry::HalfSpace(), "ground", ground);
  const auto& body = plant.AddRigidBody(
      "strip", SpatialInertia<double>::SolidSphereWithMass(1., 0.05));
  geometry::InMemoryMesh mesh;
  constexpr char kStripObj[] = R"(v 0 0 0
v 0.01 0.01 0.001
v 0.02 0 0.002
v 0.03 0.01 0.003
v 0.04 0 0.004
f 1 2 3
f 2 4 3
f 3 4 5
)";
  mesh.mesh_file = MemoryFile(kStripObj, ".obj", "strip.obj");
  plant.RegisterCollisionGeometry(
      body, RigidTransformd(), geometry::Mesh(std::move(mesh)), "strip", strip);
  plant.Finalize();
  auto manager = std::make_unique<CompliantContactManager<double>>();
  const auto& contact_manager = *manager;
  plant.SetDiscreteUpdateManager(std::move(manager));
  const auto& driver =
      CompliantContactManagerTester::sap_driver(contact_manager);
  const auto diagram = builder.Build();
  auto context = diagram->CreateDefaultContext();
  auto& plant_context = plant.GetMyMutableContextFromRoot(context.get());
  for (int n : {1, 2, 3}) {
    SCOPED_TRACE(n);
    const double depth = (n - 0.5) * 0.001;
    plant.SetFreeBodyPose(&plant_context, body,
                          RigidTransformd(Vector3d(0., 0., -depth)));
    ASSERT_EQ(contact_manager.EvalDiscreteContactPairs(plant_context)
                  .num_hydro_contacts(),
              n);
    const auto& cache =
        SapDriverTest::EvalContactProblemCache(driver, plant_context);
    EXPECT_EQ(cache.sap_problem->num_constraints(), n < 3 ? n : 1);
    EXPECT_EQ(cache.sap_problem->num_constraint_equations(), n < 3 ? 3 * n : 6);
  }
}

std::vector<TestConfig> MakeTestCases() {
  return std::vector<TestConfig>{
      {.description = "SAP",
       .contact_approximation = DiscreteContactApproximation::kSap},
      {.description = "Lagged",
       .contact_approximation = DiscreteContactApproximation::kLagged},
      {.description = "Similar",
       .contact_approximation = DiscreteContactApproximation::kSimilar},
  };
}

INSTANTIATE_TEST_SUITE_P(SapDriverContactConstraintsTests, TwoBodiesTest,
                         testing::ValuesIn(MakeTestCases()),
                         testing::PrintToStringParamName());

}  // namespace internal
}  // namespace multibody
}  // namespace drake
