import os
from textwrap import dedent
import unittest

import yaml

from pydrake.common.schema import UniformVectorX
from pydrake.common.yaml import (
    yaml_dump,
    yaml_load,
    yaml_load_data,
    yaml_load_file,
)


class TestYaml(unittest.TestCase):
    """Tests for the untyped yaml_load / yaml_dump functions."""

    def test_via_file(self):
        filename = os.path.join(os.environ["TEST_TMPDIR"], "foo.yaml")
        with open(filename, "w") as f:
            f.write("{foo: bar}\n")
        for func in yaml_load, yaml_load_file:
            actual = func(filename=filename)
            self.assertDictEqual(actual, {"foo": "bar"})

    def test_via_str(self):
        for func in yaml_load, yaml_load_data:
            self.assertIsNone(func(data=""))
            actual = func(data="{foo: bar}")
            self.assertDictEqual(actual, {"foo": "bar"})

    def test_load_merge_keys(self):
        """Sanity check support for merge keys."""
        # See https://yaml.org/type/merge.html for details; pyyaml already
        # supports this feature natively, Anzu doesn't need anything special.
        data = """
        _template: &template
          foo: 1.0
        doc:
          value:
            << : *template
            bar: 2.0
        """
        parsed = yaml_load_data(data)
        self.assertDictEqual(
            parsed["doc"],
            {
                "value": {
                    "foo": 1.0,
                    "bar": 2.0,
                }
            },
        )

    def test_stochastic(self):
        # Per the variant types in stochastic.h.
        data = """
        doc: [ !Deterministic { value: 5.0 },
               !Gaussian { mean: 2.0, std: 4.0 },
               !GaussianVector { mean: [1.1, 1.2, 1.3], std: [0.1, 0.2, 0.3] },
               !Uniform { min: 1.0, max: 5.0 },
               !UniformDiscrete { values: [1, 1.5, 2] },
               !UniformVector { min: [10, 20], max: [11, 22] },
        ]
        """
        doc = yaml_load(data=data)["doc"]
        self.assertDictEqual(
            doc[0],
            {
                "_tag": "!Deterministic",
                "value": 5.0,
            },
        )
        self.assertDictEqual(
            doc[1],
            {
                "_tag": "!Gaussian",
                "mean": 2.0,
                "std": 4.0,
            },
        )
        self.assertDictEqual(
            doc[2],
            {
                "_tag": "!GaussianVector",
                "mean": [1.1, 1.2, 1.3],
                "std": [0.1, 0.2, 0.3],
            },
        )
        self.assertDictEqual(
            doc[3],
            {
                "_tag": "!Uniform",
                "min": 1.0,
                "max": 5.0,
            },
        )
        self.assertDictEqual(
            doc[4],
            {
                "_tag": "!UniformDiscrete",
                "values": [1, 1.5, 2],
            },
        )
        self.assertDictEqual(
            doc[5],
            {
                "_tag": "!UniformVector",
                "min": [10, 20],
                "max": [11, 22],
            },
        )

        actual_str = yaml_dump({"doc": doc})
        expected_str = dedent(
            r"""
            doc:
            - !Deterministic {value: 5.0}
            - !Gaussian {mean: 2.0, std: 4.0}
            - !GaussianVector
              mean: [1.1, 1.2, 1.3]
              std: [0.1, 0.2, 0.3]
            - !Uniform {max: 5.0, min: 1.0}
            - !UniformDiscrete
              values: [1, 1.5, 2]
            - !UniformVector
              max: [11, 22]
              min: [10, 20]
            """
        ).lstrip()
        self.assertEqual(expected_str, actual_str)

    def test_dump_misuse_error(self):
        with self.assertRaisesRegex(Exception, "use yaml_dump_typed"):
            yaml_dump(UniformVectorX(min=[-1], max=[1]))
        with self.assertRaisesRegex(Exception, "cannot represent"):
            yaml_dump(os)

    def test_transform_uniform(self):
        # Per the variant types in transform.h.
        data = """
        rotation: !Uniform {}
        """
        rotation = yaml_load(data=data)["rotation"]
        self.assertDictEqual(
            rotation,
            {
                "_tag": "!Uniform",
            },
        )

    def test_transform_angle_axis(self):
        # Per the variant types in transform.h.
        data = """
        rotation: !AngleAxis
          angle_deg: !Uniform { min: -10, max: 10 }
          axis: [0, 0, 1]
        """
        rotation = yaml_load(data=data)["rotation"]
        self.assertDictEqual(
            rotation,
            {
                "_tag": "!AngleAxis",
                "angle_deg": {"_tag": "!Uniform", "max": 10, "min": -10},
                "axis": [0, 0, 1],
            },
        )

    def test_transform_rpy(self):
        # Per the variant types in transform.h.
        data = """
        rotation: !Rpy
          deg: !UniformVector
            min: [80, -0.25, -1.]
            max: [100, 0.25,  1.]
        """
        rotation = yaml_load(data=data)["rotation"]
        self.assertDictEqual(
            rotation,
            {
                "_tag": "!Rpy",
                "deg": {
                    "_tag": "!UniformVector",
                    "min": [80, -0.25, -1.0],
                    "max": [100, 0.25, 1.0],
                },
            },
        )

    def test_unknown_tag(self):
        data = """
        foo: !Bar
          detail: 22
        """
        bar = yaml_load(data=data)["foo"]
        self.assertDictEqual(
            bar,
            {
                "_tag": "!Bar",
                "detail": 22,
            },
        )

    def test_standard_tag(self):
        data = """
        foo: !!str bar
        """
        bar = yaml_load(data=data)["foo"]
        self.assertEqual(bar, "bar")

    def test_using_template(self):
        data = """
        _template: &template
          value:
            foo: 1.0
            bar: 2.0
        name1:
          <<: *template
          seed: 1
        name2:
          <<: *template
          seed: 2
        """
        expected = {
            "name1": {
                "seed": 1,
                "value": {
                    "foo": 1.0,
                    "bar": 2.0,
                },
            },
            "name2": {
                "seed": 2,
                "value": {
                    "foo": 1.0,
                    "bar": 2.0,
                },
            },
        }
        self.assertDictEqual(yaml_load_data(data), expected)

        # Test again, asking to keep the template around.
        expected["_template"] = {
            "value": {
                "foo": 1.0,
                "bar": 2.0,
            }
        }
        self.assertDictEqual(yaml_load_data(data, private=True), expected)

    def test_load_non_string_keys(self):
        """The root-level private key removal must only consider str keys; the
        raw (untyped) data may have keys of other types.
        """
        data = """
        1: one
        2.5: two-and-a-half
        _private: hidden
        name: value
        """
        expected = {1: "one", 2.5: "two-and-a-half", "name": "value"}
        self.assertDictEqual(yaml_load_data(data), expected)
        expected["_private"] = "hidden"
        self.assertDictEqual(yaml_load_data(data, private=True), expected)

    def test_aliases_are_copied(self):
        """Anchors and aliases (and merge keys) must not leave the caller with
        objects that share storage, i.e., each use of an anchored node is an
        independent copy, as when loading in C++.
        """
        data = """
        _template: &template
          value:
            foo: 1.0
        a: &a
          list: [1, 2]
          map: {x: 1}
        b: *a
        c:
          <<: *template
        d:
          <<: *template
        """
        parsed = yaml_load_data(data)
        self.assertEqual(parsed["a"], parsed["b"])
        self.assertIsNot(parsed["a"], parsed["b"])
        self.assertIsNot(parsed["a"]["list"], parsed["b"]["list"])
        self.assertIsNot(parsed["a"]["map"], parsed["b"]["map"])
        self.assertIsNot(parsed["c"]["value"], parsed["d"]["value"])

        # Mutating one copy does not affect the other, and dumping does not
        # introduce yaml anchors.
        parsed["a"]["map"]["x"] = 2
        parsed["a"]["list"].append(3)
        self.assertEqual(parsed["b"], {"list": [1, 2], "map": {"x": 1}})
        self.assertEqual(
            yaml_dump(parsed),
            dedent(
                """\
                a:
                  list: [1, 2, 3]
                  map: {x: 2}
                b:
                  list: [1, 2]
                  map: {x: 1}
                c:
                  value: {foo: 1.0}
                d:
                  value: {foo: 1.0}
                """
            ),
        )

        # A variant-like tag on an aliased node is preserved.
        parsed = yaml_load_data("a: &a !Foo {x: 1}\nb: *a\n")
        self.assertEqual(parsed["a"], {"_tag": "!Foo", "x": 1})
        self.assertEqual(parsed["b"], {"_tag": "!Foo", "x": 1})
        self.assertIsNot(parsed["a"], parsed["b"])

    def test_recursive_aliases(self):
        for data in ["a: &a {b: *a}", "a: &a [[*a, 2], 3]"]:
            with self.assertRaisesRegex(
                yaml.composer.ComposerError, "recursive aliases"
            ):
                yaml_load_data(data)

    def test_bad_args(self):
        with self.assertRaisesRegex(Exception, "both were None"):
            yaml_load()
        with self.assertRaisesRegex(Exception, "both were non-None"):
            yaml_load(data="", filename="/some/file")
