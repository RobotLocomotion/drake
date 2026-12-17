#include "drake/bindings/generated_docstrings/multibody_math.h"
#include "drake/bindings/pydrake/common/cpp_template_pybind.h"
#include "drake/bindings/pydrake/common/default_scalars_pybind.h"
#include "drake/bindings/pydrake/common/type_pack.h"
#include "drake/bindings/pydrake/common/value_pybind.h"
#include "drake/bindings/pydrake/pydrake_pybind.h"
#include "drake/multibody/math/spatial_algebra.h"

namespace drake {
namespace pydrake {

using math::RotationMatrix;

// Returns a read-only NumPy copy of `value`. The accessors that use this return
// by value, so a write to the array can never reach the C++ object. nanobind
// returns such copies writable, which hides a caller's mistaken expectation
// that the write would take effect, so we match pybind11 and flag the copy
// read-only.
template <typename T>
py::object ReadOnlyCopy(const Vector3<T>& value) {
  py::object array = py::cast(value);
  array.attr("flags").attr("writeable") = false;
  return array;
}

// Binds any child classes of the `SpatialVector` mixin.
template <typename T, typename PyClass>
void BindSpatialVectorMixin(PyClass* pcls) {
  constexpr auto& doc = pydrake_doc_multibody_math.drake.multibody;
  using Class = typename PyClass::Type;
  auto& cls = *pcls;
  cls  // BR
      .def(
          "__init__",
          [](Class* self) {
            // See #14086 for more details.
            new (self) Class;
            self->SetNaN();
          },
          R"""(
      Constructs to all NaNs.

      Note:
          This is different from C++, which in Release builds may leave memory
          uninitialized. In pydrake, the function call overhead already trumps
          any overhead from NAN-initialization, so we err on the side of
          safety.
      )""")
      .def(
          "rotational",
          [](const Class* self) { return ReadOnlyCopy(self->rotational()); },
          doc.SpatialVector.rotational.doc_0args_const)
      .def(
          "translational",
          [](const Class* self) { return ReadOnlyCopy(self->translational()); },
          doc.SpatialVector.translational.doc_0args_const)
      .def("SetZero", &Class::SetZero, doc.SpatialVector.SetZero.doc)
      .def(
          "get_coeffs", [](const Class& self) { return self.get_coeffs(); },
          doc.SpatialVector.get_coeffs.doc_0args_const)
      .def_static("Zero", &Class::Zero, doc.SpatialVector.Zero.doc)
      .def(-py::self)
      .def(py::self += py::self)
      .def(py::self -= py::self)
      .def(py::self *= T{})
      .def(py::self + py::self)
      .def(py::self - py::self)
      .def(py::self * T{})
      .def(T{} * py::self)
      .def(
          "Rotate",
          [](const Class& self, RotationMatrix<T>& R_FE) {
            return R_FE * self;
          },
          py::arg("R_FE"),
          R"""(
          Provides a Python-only implementation of rotating / re-expressing a
          spatial vector.

          Note:
              This is done because defining ``__rmatmul__`` on this class does
              not disambiguate against the definitions of
              ``RotationMatrix.__matmul__``.
          )""");
  DefPickle(
      &cls, [](const Class& self) { return self.get_coeffs(); },
      [](Class* self, const Vector6<T>& coeffs) { new (self) Class(coeffs); });
  DefCopyAndDeepCopy(&cls);
}

namespace {
template <typename T>
void DoScalarDependentDefinitions(py::module_ m, T) {
  py::tuple param = GetPyParam<T>();
  // NOLINTNEXTLINE(build/namespaces): Emulate placement in namespace.
  using namespace drake::multibody;
  constexpr auto& doc = pydrake_doc_multibody_math.drake.multibody;

  m.doc() = "Bindings for multibody math.";

  // N.B. Some classes define `__repr__` in `_math_extra.py`.

  // The spatial algebra classes form a dependency cycle, so we must declare all
  // of them prior to defining any of them.
  auto cls_spatial_velocity =
      DefineTemplateClassWithDefault<SpatialVelocity<T>>(
          m, "SpatialVelocity", param, doc.SpatialVelocity.doc);
  auto cls_spatial_momentum =
      DefineTemplateClassWithDefault<SpatialMomentum<T>>(
          m, "SpatialMomentum", param, doc.SpatialMomentum.doc);
  auto cls_spatial_acceleration =
      DefineTemplateClassWithDefault<SpatialAcceleration<T>>(
          m, "SpatialAcceleration", param, doc.SpatialAcceleration.doc);
  auto cls_spatial_force = DefineTemplateClassWithDefault<SpatialForce<T>>(
      m, "SpatialForce", param, doc.SpatialForce.doc);

  {
    using Class = SpatialVelocity<T>;
    constexpr auto& cls_doc = doc.SpatialVelocity;
    auto& cls = cls_spatial_velocity;
    BindSpatialVectorMixin<T>(&cls);
    cls  // BR
        .def(py::init<const Eigen::Ref<const Vector3<T>>&,
                 const Eigen::Ref<const Vector3<T>>&>(),
            py::arg("w"), py::arg("v"), cls_doc.ctor.doc_2args)
        .def(
            py::init<const Vector6<T>&>(), py::arg("V"), cls_doc.ctor.doc_1args)
        .def("ComposeWithMovingFrameVelocity",
            &Class::ComposeWithMovingFrameVelocity,
            py::arg("position_of_moving_frame"),
            py::arg("velocity_of_moving_frame"),
            cls_doc.ComposeWithMovingFrameVelocity.doc)
        .def("Shift", &Class::Shift, py::arg("offset"), cls_doc.Shift.doc)
        .def("dot",
            overload_cast_explicit<T, const SpatialForce<T>&>(&Class::dot),
            py::arg("force"), cls_doc.dot.doc_1args_force)
        .def("dot",
            overload_cast_explicit<T, const SpatialMomentum<T>&>(&Class::dot),
            py::arg("momentum"), cls_doc.dot.doc_1args_momentum);
    cls.attr("__matmul__") = cls.attr("dot");
    AddValueInstantiation<Class>(m);
    // Some ports need `Value<std::vector<Class>>`.
    AddValueInstantiation<std::vector<Class>>(m);
  }
  {
    using Class = SpatialMomentum<T>;
    constexpr auto& cls_doc = doc.SpatialMomentum;
    auto& cls = cls_spatial_momentum;
    BindSpatialVectorMixin<T>(&cls);
    cls  // BR
        .def(py::init<const Eigen::Ref<const Vector3<T>>&,
                 const Eigen::Ref<const Vector3<T>>&>(),
            py::arg("h"), py::arg("l"), cls_doc.ctor.doc_2args)
        .def(
            py::init<const Vector6<T>&>(), py::arg("L"), cls_doc.ctor.doc_1args)
        .def("Shift", &Class::Shift, py::arg("offset"), cls_doc.Shift.doc)
        .def("dot", &Class::dot, py::arg("velocity"), cls_doc.dot.doc);
    cls.attr("__matmul__") = cls.attr("dot");
    AddValueInstantiation<Class>(m);
    // Some ports need `Value<std::vector<Class>>`.
    AddValueInstantiation<std::vector<Class>>(m);
  }
  {
    using Class = SpatialAcceleration<T>;
    constexpr auto& cls_doc = doc.SpatialAcceleration;
    auto& cls = cls_spatial_acceleration;
    BindSpatialVectorMixin<T>(&cls);
    cls  // BR
        .def(py::init<const Eigen::Ref<const Vector3<T>>&,
                 const Eigen::Ref<const Vector3<T>>&>(),
            py::arg("alpha"), py::arg("a"), cls_doc.ctor.doc_2args)
        .def(
            py::init<const Vector6<T>&>(), py::arg("A"), cls_doc.ctor.doc_1args)
        .def("ShiftWithZeroAngularVelocity",
            &Class::ShiftWithZeroAngularVelocity, py::arg("offset"),
            cls_doc.ShiftWithZeroAngularVelocity.doc)
        .def("Shift",
            overload_cast_explicit<Class, const Vector3<T>&, const Vector3<T>&>(
                &Class::Shift),
            py::arg("offset"), py::arg("angular_velocity_of_this_frame"),
            cls_doc.Shift.doc)
        .def("ComposeWithMovingFrameAcceleration",
            &Class::ComposeWithMovingFrameAcceleration,
            py::arg("position_of_moving_frame"),
            py::arg("angular_velocity_of_this_frame"),
            py::arg("velocity_of_moving_frame"),
            py::arg("acceleration_of_moving_frame"),
            cls_doc.ComposeWithMovingFrameAcceleration.doc);
    AddValueInstantiation<Class>(m);
    // Some ports need `Value<std::vector<Class>>`.
    AddValueInstantiation<std::vector<Class>>(m);
  }
  {
    using Class = multibody::SpatialForce<T>;
    constexpr auto& cls_doc = doc.SpatialForce;
    auto& cls = cls_spatial_force;
    BindSpatialVectorMixin<T>(&cls);
    cls  // BR
        .def(py::init<const Eigen::Ref<const Vector3<T>>&,
                 const Eigen::Ref<const Vector3<T>>&>(),
            py::arg("tau"), py::arg("f"), cls_doc.ctor.doc_2args)
        .def(
            py::init<const Vector6<T>&>(), py::arg("F"), cls_doc.ctor.doc_1args)
        .def("Shift",
            overload_cast_explicit<Class, const Vector3<T>&>(&Class::Shift),
            py::arg("offset"), cls_doc.Shift.doc_1args)
        .def("dot",
            overload_cast_explicit<T, const SpatialVelocity<T>&>(&Class::dot),
            py::arg("velocity"), cls_doc.dot.doc);
    cls.attr("__matmul__") = cls.attr("dot");
    AddValueInstantiation<Class>(m);
    // Some ports need `Value<std::vector<Class>>`.
    AddValueInstantiation<std::vector<Class>>(m);
  }
}
}  // namespace

PYDRAKE_MODULE(math, m) {
  // NOLINTNEXTLINE(build/namespaces): Emulate placement in namespace.
  using namespace drake::multibody;

  py::module_::import_("pydrake.autodiffutils");
  py::module_::import_("pydrake.math");
  py::module_::import_("pydrake.symbolic");

  m.doc() = "Bindings for multibody math.";
  type_visit([m](auto dummy) { DoScalarDependentDefinitions(m, dummy); },
      CommonScalarPack{});

  ExecuteExtraPythonCode(m);
}

}  // namespace pydrake
}  // namespace drake
