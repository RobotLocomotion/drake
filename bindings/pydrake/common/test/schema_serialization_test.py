import pydrake.common.schema as mut  # ruff: isort: skip

import dataclasses as dc
import math
from textwrap import dedent
import unittest

import numpy as np
from numpy.testing import assert_allclose

from pydrake.common.yaml import yaml_dump_typed, yaml_load, yaml_load_typed
from pydrake.math import RollPitchYaw


@dc.dataclass
class StochasticSingular:
    deterministic: mut.Deterministic | None = None
    gaussian: mut.Gaussian | None = None
    uniform: mut.Uniform | None = None
    discrete: mut.UniformDiscrete | None = None


@dc.dataclass
class StochasticVectors:
    deterministic: mut.DeterministicVectorX | None = None
    gaussian: mut.GaussianVectorX | None = None
    uniform: mut.UniformVectorX | None = None


class BaseTest(unittest.TestCase):
    def _check_yaml_semantic_equality(
        self, expected_yaml_string, actual_yaml_string
    ):
        """Given two yaml strings, parses them into dictionaries (i.e., do not
        deserialize into pydrake types) and then compares them for equality.
        """
        self.maxDiff = None
        expected_yaml = yaml_load(data=expected_yaml_string)
        actual_yaml = yaml_load(data=actual_yaml_string)
        self.assertEqual(expected_yaml, actual_yaml)


class TestStochasticSerialization(BaseTest):
    """Serialization tests related to schema/stochastic.h"""

    def test_singular_types(self):
        data = dedent("""
        deterministic: { value: 5.0 }
        gaussian: { mean: 2.0, stddev: 4.0 }
        uniform: { min: 1.0, max: 5.0 }
        discrete: { values: [1, 1.5, 2] }
        """)
        x = yaml_load_typed(schema=StochasticSingular, data=data)
        self.assertEqual(x.deterministic.value, 5.0)
        self.assertEqual(x.gaussian.mean, 2.0)
        self.assertEqual(x.gaussian.stddev, 4.0)
        self.assertEqual(x.uniform.min, 1.0)
        self.assertEqual(x.uniform.max, 5.0)
        self.assertEqual(x.discrete.values, [1, 1.5, 2])
        self._check_yaml_semantic_equality(yaml_dump_typed(x), data)

    def test_vector_types(self):
        data = dedent("""
        deterministic: { value: [3.0, 4.0, 5.0] }
        gaussian: { mean: [2.1, 2.2, 2.3, 2.4], stddev: [1.0] }
        uniform: { min: [10, 20], max: [11, 22] }
        """)
        x = yaml_load_typed(schema=StochasticVectors, data=data)
        self.assertEqual(len(x.deterministic.value), 3)
        self.assertEqual(len(x.gaussian.mean), 4)
        self.assertEqual(len(x.gaussian.stddev), 1)
        self.assertEqual(len(x.uniform.min), 2.0)
        self.assertEqual(len(x.uniform.max), 2.0)
        self._check_yaml_semantic_equality(yaml_dump_typed(x), data)


class TestRotationSerialization(BaseTest):
    """Serialization tests related to schema/rotation.h"""

    def test_rpy(self):
        data = "value: !Rpy { deg: [10.0, 20.0, 30.0] }"
        x = yaml_load_typed(schema=mut.Rotation, data=data)
        self.assertTrue(x.IsDeterministic())
        rpy = RollPitchYaw(x.GetDeterministicValue())
        rpy_deg = np.array([math.degrees(z) for z in rpy.vector()])
        expected = np.array([10.0, 20.0, 30.0])
        assert_allclose(rpy_deg, expected)
        self._check_yaml_semantic_equality(yaml_dump_typed(x), data)

    def test_angle_axis(self):
        data = "value: !AngleAxis { angle_deg: 10.0, axis: [0, 1, 0] }"
        x = yaml_load_typed(schema=mut.Rotation, data=data)
        self.assertTrue(x.IsDeterministic())
        aa = x.GetDeterministicValue().ToAngleAxis()
        self.assertAlmostEqual(math.degrees(aa.angle()), 10.0)
        assert_allclose(aa.axis(), [0.0, 1.0, 0.0])
        self._check_yaml_semantic_equality(yaml_dump_typed(x), data)

    def test_uniform(self):
        data = "value: !Uniform {}"
        x = yaml_load_typed(schema=mut.Rotation, data=data)
        self.assertFalse(x.IsDeterministic())
        x.ToSymbolic()
        self._check_yaml_semantic_equality(yaml_dump_typed(x), data)

    def test_rpy_uniform(self):
        data = dedent("""
        value: !Rpy
          deg: !UniformVector
            min: [0, 10, 20]
            max: [30, 40, 50]
        """)
        x = yaml_load_typed(schema=mut.Rotation, data=data)
        self.assertFalse(x.IsDeterministic())
        self._check_yaml_semantic_equality(yaml_dump_typed(x), data)


class TestTransformSerialization(BaseTest):
    """Serialization tests related to schema/transform.h"""

    def test_deterministic(self):
        data = dedent("""
        base_frame: foo
        translation: [1.0, 2.0, 3.0]
        rotation: !Rpy { deg: [10, 20, 30] }
        """)
        x = yaml_load_typed(schema=mut.Transform, data=data)
        self.assertEqual(x.base_frame, "foo")
        assert_allclose(x.translation, [1.0, 2.0, 3.0])
        assert_allclose(x.rotation.value.deg, [10, 20, 30])
        self._check_yaml_semantic_equality(yaml_dump_typed(x), data)

    def test_random(self):
        data = dedent("""
        base_frame: bar
        translation: !UniformVector
          min: [1.0, 2.0, 3.0]
          max: [4.0, 5.0, 6.0]
        rotation: !Uniform {}
        """)
        x = yaml_load_typed(schema=mut.Transform, data=data)
        self.assertEqual(x.base_frame, "bar")
        assert_allclose(x.translation.min, [1.0, 2.0, 3.0])
        assert_allclose(x.translation.max, [4.0, 5.0, 6.0])
        self.assertEqual(type(x.rotation.value), mut.Rotation.Uniform)
        self._check_yaml_semantic_equality(yaml_dump_typed(x), data)

    def test_random_bounded(self):
        data = dedent("""
        base_frame: baz
        translation: !UniformVector
          min: [1.0, 2.0, 3.0]
          max: [4.0, 5.0, 6.0]
        rotation: !Rpy
          deg: !UniformVector
            min: [380, -0.25, -1.0]
            max: [400,  0.25,  1.0]
        """)
        x = yaml_load_typed(schema=mut.Transform, data=data)
        self.assertEqual(x.base_frame, "baz")
        assert_allclose(x.translation.min, [1.0, 2.0, 3.0])
        assert_allclose(x.translation.max, [4.0, 5.0, 6.0])
        assert_allclose(x.rotation.value.deg.min, [380, -0.25, -1.0])
        assert_allclose(x.rotation.value.deg.max, [400, 0.25, 1.0])
        self._check_yaml_semantic_equality(yaml_dump_typed(x), data)

    def test_random_angle_axis(self):
        data = dedent("""
        base_frame: quux
        translation: [-1, -2, -3]
        rotation: !AngleAxis
          angle_deg: !Uniform
            min: 10
            max: 20
          axis: !UniformVector
            min: [1, 2, 3]
            max: [4, 5, 6]
        """)
        x = yaml_load_typed(schema=mut.Transform, data=data)
        self.assertEqual(x.base_frame, "quux")
        self.assertEqual(x.rotation.value.angle_deg.min, 10)
        self.assertEqual(x.rotation.value.angle_deg.max, 20)
        assert_allclose(x.rotation.value.axis.min, [1, 2, 3])
        assert_allclose(x.rotation.value.axis.max, [4, 5, 6])
        self._check_yaml_semantic_equality(yaml_dump_typed(x), data)

    def test_merge_into_defaults(self):
        # Like C++, a rotation whose tag matches the default's merges into it.
        defaults = mut.Transform()
        defaults.rotation = mut.Rotation.AngleAxis(
            angle_deg=5.0, axis=[1.0, 0.0, 0.0]
        )
        x = yaml_load_typed(
            schema=mut.Transform,
            data="rotation: !AngleAxis { angle_deg: 10 }",
            defaults=defaults,
        )
        self.assertEqual(x.rotation.value.angle_deg, 10)
        assert_allclose(x.rotation.value.axis, [1.0, 0.0, 0.0])


@dc.dataclass
class HasUnchanged:
    value: int | mut.Unchanged = 0


class TestUnchangedSerialization(BaseTest):
    """Serialization tests related to schema/unchanged.h"""

    def test_standalone(self):
        data = "{}"
        x = yaml_load_typed(schema=mut.Unchanged, data=data)
        self._check_yaml_semantic_equality(yaml_dump_typed(x), data)

    def test_nested(self):
        data = dedent("""
        value: 22
        """)
        x = yaml_load_typed(schema=HasUnchanged, data=data)
        self.assertEqual(x.value, 22)
        self._check_yaml_semantic_equality(yaml_dump_typed(x), data)

        data = dedent("""
        value: !Unchanged {}
        """)
        x = yaml_load_typed(schema=HasUnchanged, data=data)
        self.assertIsInstance(x.value, mut.Unchanged)
        self._check_yaml_semantic_equality(yaml_dump_typed(x), data)
