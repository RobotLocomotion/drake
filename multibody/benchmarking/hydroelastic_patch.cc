#include <cmath>
#include <string>
#include <utility>

#include <Eigen/Core>
#include <benchmark/benchmark.h>
#include <fmt/format.h>

#include "drake/common/drake_assert.h"
#include "drake/common/memory_file.h"
#include "drake/geometry/in_memory_mesh.h"
#include "drake/geometry/proximity_properties.h"
#include "drake/geometry/scene_graph.h"
#include "drake/geometry/shape_specification.h"
#include "drake/math/rigid_transform.h"
#include "drake/multibody/math/spatial_algebra.h"
#include "drake/multibody/plant/contact_results.h"
#include "drake/multibody/plant/multibody_plant.h"
#include "drake/multibody/tree/spatial_inertia.h"
#include "drake/systems/framework/diagram.h"
#include "drake/systems/framework/diagram_builder.h"

namespace drake {
namespace multibody {
namespace {

using Eigen::Vector3d;
using math::RigidTransformd;

constexpr double kLength = 0.1;  // m
constexpr double kWidth = 0.04;  // m

// A rectangular strip of n downward-facing triangles. Vertices alternate
// between the two long edges. For odd n, one edge has an extra subdivision.
geometry::Mesh MakeStrip(int n) {
  DRAKE_DEMAND(n >= 2);
  std::string obj;
  for (int i = 0; i < n + 2; ++i) {
    const int edge = i % 2;
    const int segments = (n + 1 - edge) / 2;
    const double x = static_cast<double>(i / 2) / segments - 0.5;
    obj += fmt::format("v {} {} 0\n", kLength * x, kWidth * (edge - 0.5));
  }
  // OBJ indices start at one. Alternate the winding along the strip.
  for (int i = 1; i <= n; ++i) {
    obj += (i % 2 == 1) ? fmt::format("f {} {} {}\n", i, i + 1, i + 2)
                        : fmt::format("f {} {} {}\n", i, i + 2, i + 1);
  }
  return geometry::Mesh(
      geometry::InMemoryMesh{MemoryFile(std::move(obj), ".obj", "strip.obj")});
}

// NOLINTNEXTLINE(runtime/references)
void PlantStep(benchmark::State& state, DiscreteContactApproximation model) {
  const int n = state.range(0);
  systems::DiagramBuilder<double> builder;
  auto& plant = AddMultibodyPlantSceneGraph(&builder, 0.001).plant;
  plant.set_discrete_contact_approximation(model);
  plant.set_contact_model(ContactModel::kHydroelastic);

  geometry::ProximityProperties ground;
  geometry::AddContactMaterial(1.0, {}, CoulombFriction<double>(0.5, 0.5),
                               &ground);
  auto strip = ground;
  geometry::AddCompliantHydroelasticPropertiesForHalfSpace(0.1, 1.e6, &ground);
  geometry::AddRigidHydroelasticProperties(&strip);
  plant.RegisterCollisionGeometry(plant.world_body(), RigidTransformd(),
                                  geometry::HalfSpace(), "ground", ground);
  const auto& body = plant.AddRigidBody(
      "strip",
      SpatialInertia<double>::SolidBoxWithMass(2., kLength, kWidth, 0.01));
  plant.RegisterCollisionGeometry(body, RigidTransformd(), MakeStrip(n),
                                  "strip", strip);
  plant.Finalize();

  const auto diagram = builder.Build();
  auto root = diagram->CreateDefaultContext();
  auto& context = plant.GetMyMutableContextFromRoot(root.get());
  plant.SetFreeBodyPose(&context, body,
                        RigidTransformd(Vector3d(0., 0., -0.001)));
  plant.SetFreeBodySpatialVelocity(
      &context, body,
      SpatialVelocity<double>(Vector3d(0.3, -0.15, 0.8),
                              Vector3d(0.2, 0.05, -0.01)));

  // Compute the plant's full update, including its sampled outputs, without
  // advancing the initial state. Rewriting q invalidates the geometry and
  // dynamics caches on every iteration.
  auto next = context.CloneState();
  for (auto _ : state) {
    plant.SetPositions(&context, plant.GetPositions(context));
    plant.CalcForcedUnrestrictedUpdate(context, next.get());
  }

  // Check the contact surface from the last step outside the timed loop.
  context.get_mutable_state().SetFrom(*next);
  const auto& contacts =
      plant.get_contact_results_output_port().Eval<ContactResults<double>>(
          context);
  DRAKE_DEMAND(contacts.num_hydroelastic_contacts() == 1);
  const auto& surface = contacts.hydroelastic_contact_info(0).contact_surface();
  DRAKE_DEMAND(surface.num_faces() == n);
  DRAKE_DEMAND(std::abs(surface.total_area() - kLength * kWidth) < 1.e-8);
  state.counters["polygons"] = surface.num_faces();
}

void AddArgs(benchmark::Benchmark* b) {
  b->Unit(benchmark::kMicrosecond)
      ->Arg(2)
      ->Arg(3)
      ->RangeMultiplier(2)
      ->Range(4, 256);
}

BENCHMARK_CAPTURE(PlantStep, Lagged, DiscreteContactApproximation::kLagged)
    ->Apply(AddArgs);
BENCHMARK_CAPTURE(PlantStep, Similar, DiscreteContactApproximation::kSimilar)
    ->Apply(AddArgs);
BENCHMARK_CAPTURE(PlantStep, Sap, DiscreteContactApproximation::kSap)
    ->Apply(AddArgs);

}  // namespace
}  // namespace multibody
}  // namespace drake

BENCHMARK_MAIN();
