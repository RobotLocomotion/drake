#include "drake/bindings/generated_docstrings/visualization.h"
#include "drake/bindings/pydrake/common/default_scalars_pybind.h"
#include "drake/bindings/pydrake/common/ref_cycle_pybind.h"
#include "drake/bindings/pydrake/systems/builder_life_support_pybind.h"
#include "drake/bindings/pydrake/visualization/visualization_py.h"
#include "drake/visualization/inertia_visualizer.h"

namespace drake {
namespace pydrake {
namespace internal {
namespace {

template <typename T>
void DoScalarDependentDefinitions(py::module_ m, T) {
  py::tuple param = GetPyParam<T>();

  // NOLINTNEXTLINE(build/namespaces): Emulate placement in namespace.
  using namespace drake::visualization;
  constexpr auto& doc = pydrake_doc_visualization.drake.visualization;

  // InertiaVisualizer
  {
    using Class = InertiaVisualizer<T>;
    constexpr auto& cls_doc = doc.InertiaVisualizer;
    auto cls = DefineTemplateClassWithDefault<Class, systems::LeafSystem<T>>(
        m, "InertiaVisualizer", param, cls_doc.doc);
    cls  // BR
        .def(py::init<const multibody::MultibodyPlant<T>&,
                 geometry::SceneGraph<T>*>(),
            py::arg("plant"), py::arg("scene_graph"),
            // No keep_alive: the constructor does not retain either argument.
            cls_doc.ctor.doc)
        .def_static("AddToBuilder", &Class::AddToBuilder, py::arg("builder"),
            py::arg("plant"), py::arg("scene_graph"),
            // `return` and `builder` join ref cycle.
            internal::ref_cycle<0, 1>(),
            // Using builder_life_support_stash makes the builder temporarily
            // immortal (uncollectible self cycle). This will be resolved by
            // the Build() step. See BuilderLifeSupport for rationale.
            internal::builder_life_support_stash<T, 1>(), py_rvp::reference,
            cls_doc.AddToBuilder.doc)
        .def("source_id", &Class::source_id, cls_doc.source_id.doc);
  }
}

}  // namespace

void DefineVisualizationInertia(py::module_ m) {
  type_visit([m](auto dummy) { DoScalarDependentDefinitions(m, dummy); },
      CommonScalarPack{});
}

}  // namespace internal
}  // namespace pydrake
}  // namespace drake
