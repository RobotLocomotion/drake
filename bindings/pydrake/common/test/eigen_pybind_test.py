import unittest

import numpy as np

from pydrake.common import _binder
import pydrake.common.test.eigen_pybind_test_util as test_util


class TestEigenPybind(unittest.TestCase):
    def test_passing_eigen_ptr(self):
        m0 = np.ones(shape=(2, 3), order="F")
        m1 = test_util.takes_returns_matrix_pointer(m0)
        np.testing.assert_allclose(m0, m1)

    def test_manipulating_eigen_ptr(self):
        """
        Test on a matrix created with numpy
        Matrix values modified in-place,
        but still check the returned matrix
        to validate the C++ -> Python conversion
        """
        m = np.ones(shape=(2, 3), order="F")
        np.testing.assert_allclose(m, 1)

        test_util.scale_matrix_ptr(m, 2.0)
        np.testing.assert_allclose(m, 2.0)

        test_util.scale_matrix_ptr(m, 3.0)
        np.testing.assert_allclose(m, 6.0)

        test_util.scale_matrix_ptr(m, 4.0)
        np.testing.assert_allclose(m, 24.0)

    def test_null_eigen_ptr(self):
        m = test_util.takes_returns_matrix_pointer(None)
        self.assertIsNone(m)
        m = test_util.return_null_ptr()
        self.assertIsNone(m)

    def test_invalid_eigen_ptr(self):
        with self.assertRaises(TypeError):
            test_util.takes_returns_matrix_pointer("drake")

        with self.assertRaises(TypeError):
            test_util.takes_returns_matrix_pointer([0, 1, 2])

    def test_const_reference_return_is_read_only(self):
        getters = test_util.EigenGetters()

        for getter in [
            "vector",
            "vector_pointer",
            "vector_with_plain_reference",
            "vector_lambda",
        ]:
            with self.subTest(getter=getter):
                vector = getattr(getters, getter)()
                self.assertFalse(vector.flags.writeable)
                with self.assertRaises(ValueError):
                    vector[0] = 10.0

    def test_mutable_reference_return_is_writable(self):
        getters = test_util.EigenGetters()

        getters.mutable_vector()[0] = 10.0
        np.testing.assert_array_equal(getters.vector(), [10.0, 2.0, 3.0])

    def test_return_by_value_is_writable(self):
        getters = test_util.EigenGetters()

        copy = getters.vector_by_value()
        copy[0] = 10.0
        np.testing.assert_array_equal(getters.vector(), [1.0, 2.0, 3.0])

    def test_const_property_is_read_only(self):
        getters = test_util.EigenGetters()
        for name in ["ro_member", "vector_prop", "vector_prop_lambda"]:
            with self.subTest(name=name):
                vector = getattr(getters, name)
                self.assertFalse(vector.flags.writeable)

    def test_default_policy_copies_so_array_is_writable(self):
        # Without a reference policy, nanobind copies the value, so there is
        # no view of the C++ object to protect.
        getters = test_util.EigenGetters()
        copy = getters.vector_default_policy()
        copy[0] = 10.0
        np.testing.assert_array_equal(getters.vector(), [1.0, 2.0, 3.0])

    def test_read_write_property_getter_is_read_only_but_assignable(self):
        getters = test_util.EigenGetters()
        self.assertFalse(getters.vector_prop_rw.flags.writeable)
        getters.vector_prop_rw = [10.0, 2.0, 3.0]
        np.testing.assert_array_equal(getters.vector(), [10.0, 2.0, 3.0])

    def test_read_write_member_array_is_read_only_but_assignable(self):
        getters = test_util.EigenGetters()
        self.assertFalse(getters.rw_member.flags.writeable)
        getters.rw_member = [10.0, 2.0, 3.0]
        np.testing.assert_array_equal(getters.rw_member, [10.0, 2.0, 3.0])

    @unittest.skipIf(_binder == "pybind11", "eigen_passthrough is a no-op")
    def test_passthrough_leaves_nanobind_behavior_unchanged(self):
        # With `eigen_passthrough`, nanobind casts away const, so the array is
        # writable.
        getters = test_util.EigenGetters()
        for name, is_method in [
            ("vector_passthrough", True),
            ("vector_prop_passthrough", False),
            ("rw_member_passthrough", False),
        ]:
            with self.subTest(name=name):
                value = getattr(getters, name)
                if is_method:
                    value = value()
                self.assertTrue(value.flags.writeable)
