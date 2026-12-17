#include "drake/bindings/pydrake/common/eigen_pybind.h"

namespace drake {
namespace pydrake {

PYDRAKE_MODULE(eigen_pybind_test_util, m) {
  m.doc() =
      "Example bindings that use drake::EigenPtr types and Eigen return "
      "values, for testing.";

  using T = double;

  m.def(
      "takes_returns_matrix_pointer",
      [](drake::EigenPtr<MatrixX<T>> mat) { return mat; },
      py::arg("mat").none());

  m.def("scale_matrix_ptr", [](drake::EigenPtr<MatrixX<T>> mat, T factor) {
    if (mat != nullptr) {
      *mat *= factor;
    }
  });

  m.def(
      "return_null_ptr", []() { return drake::EigenPtr<MatrixX<T>>(nullptr); });

  struct EigenGetters {
    const Vector3<T>& vector() const { return vector_; }
    const Vector3<T>* vector_pointer() const { return &vector_; }
    Vector3<T>& mutable_vector() { return vector_; }
    Vector3<T> vector_{1.0, 2.0, 3.0};
    Vector3<T> ro_member_{1.0, 2.0, 3.0};
    Vector3<T> rw_member_{1.0, 2.0, 3.0};
  };
  class_<EigenGetters>(m, "EigenGetters")
      .def(py::init<>())
      .def("vector", &EigenGetters::vector, py_rvp::reference_internal)
      .def("vector_pointer", &EigenGetters::vector_pointer,
          py_rvp::reference_internal)
      .def("mutable_vector", &EigenGetters::mutable_vector,
          py_rvp::reference_internal)
      .def_ro("ro_member", &EigenGetters::ro_member_)
      .def_rw("rw_member", &EigenGetters::rw_member_)
      .def_prop_ro("vector_prop", &EigenGetters::vector)
      .def_prop_ro("vector_prop_lambda",
          [](const EigenGetters& self) -> const Vector3<T>& {
            return self.vector();
          })
      .def(
          "vector_lambda",
          [](const EigenGetters& self) -> const Vector3<T>& {
            return self.vector();
          },
          py_rvp::reference_internal)
      .def("vector_default_policy", &EigenGetters::vector)
      .def_prop_rw("vector_prop_rw", &EigenGetters::vector,
          [](EigenGetters& self, const Vector3<T>& value) {
            self.vector_ = value;
          })
      .def("vector_by_value",
          [](const EigenGetters& self) -> Vector3<T> { return self.vector(); })
      .def(
          "vector_with_plain_reference",
          [](const EigenGetters& self) -> const Vector3<T>& {
            return self.vector();
          },
          py_rvp::reference)
      .def("vector_passthrough", &EigenGetters::vector,
          py_rvp::reference_internal, eigen_passthrough)
      .def_prop_ro(
          "vector_prop_passthrough", &EigenGetters::vector, eigen_passthrough)
      .def_rw("rw_member_passthrough", &EigenGetters::rw_member_,
          eigen_passthrough);
}

}  // namespace pydrake
}  // namespace drake
