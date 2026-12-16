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

  struct Holder {
    const Vector3<T>& vector() const { return vector_; }
    const Vector3<T>* vector_pointer() const { return &vector_; }
    Vector3<T>& mutable_vector() { return vector_; }
    Vector3<T> vector_{1.0, 2.0, 3.0};
  };
  py::class_<Holder>(m, "Holder")
      .def(py::init<>())
      .def("vector", &Holder::vector, py_rvp::reference_internal)
      .def(
          "vector_pointer", &Holder::vector_pointer, py_rvp::reference_internal)
      .def(
          "mutable_vector", &Holder::mutable_vector, py_rvp::reference_internal)
      .def("vector_by_value",
          [](const Holder& self) -> Vector3<T> { return self.vector(); })
      .def(
          "vector_with_plain_reference",
          [](const Holder& self) -> const Vector3<T>& { return self.vector(); },
          py_rvp::reference);
}

}  // namespace pydrake
}  // namespace drake
