"""Unit tests for fix_inertia."""

import os
from pathlib import Path
import shutil
import subprocess
import unittest

from pydrake.common import (
    FindResourceOrThrow,
    temp_directory,
)
from pydrake.common.test_utilities import numpy_compare
from pydrake.geometry import Role, SceneGraph
from pydrake.multibody._inertia_fixer import (
    GEOM_INERTIA_ROLE_ORDER_DEFAULT,
    InertiaFixer,
    fix_inertia_from_string,
)
from pydrake.multibody.parsing import Parser
from pydrake.multibody.plant import MultibodyPlant


class TestFixInertiaFromString(unittest.TestCase):
    def setUp(self):
        self.maxDiff = None  # no limit to diff output.

    def test_min_urdf(self):
        input_text = '<robot name="a"/>'
        output = fix_inertia_from_string(input_text, "urdf")
        self.assertEqual(output, input_text)

    def test_min_sdf(self):
        input_text = """\
<sdf version="1.6"><model name="a"><link name="b"/></model></sdf>"""
        output = fix_inertia_from_string(input_text, "sdf")
        self.assertEqual(output, input_text)

    def test_sphere_sdf(self):
        input_text = """\
<sdf version="1.6">
  <model name="a">
    <link name="b">
      <inertial>
        <mass>1</mass>
      </inertial>
      <collision name="sphere">
        <geometry>
          <sphere>
            <radius>0.1</radius>
          </sphere>
        </geometry>
      </collision>
    </link>
  </model>
</sdf>"""

        expected_text = """\
<sdf version="1.6">
  <model name="a">
    <link name="b">
      <inertial>
        <inertia>
          <ixx>0.004</ixx>
          <ixy>0</ixy>
          <ixz>0</ixz>
          <iyy>0.004</iyy>
          <iyz>0</iyz>
          <izz>0.004</izz>
        </inertia>
        <pose>0 0 0 0 0 0</pose>
        <mass>1</mass>
      </inertial>
      <collision name="sphere">
        <geometry>
          <sphere>
            <radius>0.1</radius>
          </sphere>
        </geometry>
      </collision>
    </link>
  </model>
</sdf>"""
        output = fix_inertia_from_string(input_text, "sdf")
        self.assertEqual(expected_text, output)

    def test_massless_sphere_sdf(self):
        # The SDFormat specification documents the default mass (if not given)
        # to be 1. Since Drake's parser uses (in part) the official sdformat
        # library, this behavior is also seen here. See:
        # http://sdformat.org/spec?ver=1.10&elem=link
        input_text = """\
<sdf version="1.6">
  <model name="a">
    <link name="b">
      <collision name="sphere">
        <geometry>
          <sphere>
            <radius>0.1</radius>
          </sphere>
        </geometry>
      </collision>
    </link>
  </model>
</sdf>"""

        expected_text = """\
<sdf version="1.6">
  <model name="a">
    <link name="b">
      <inertial>
        <inertia>
          <ixx>0.004</ixx>
          <ixy>0</ixy>
          <ixz>0</ixz>
          <iyy>0.004</iyy>
          <iyz>0</iyz>
          <izz>0.004</izz>
        </inertia>
        <mass>1</mass>
        <pose>0 0 0 0 0 0</pose>
      </inertial>
      <collision name="sphere">
        <geometry>
          <sphere>
            <radius>0.1</radius>
          </sphere>
        </geometry>
      </collision>
    </link>
  </model>
</sdf>"""
        output = fix_inertia_from_string(input_text, "sdf")
        self.assertEqual(expected_text, output)

    def test_bad_inertia_sphere_sdf(self):
        input_text = """\
<sdf version="1.6">
  <model name="a">
    <link name="b">
      <inertial>
        <inertia>
          <ixx>0.0</ixx>
          <ixy>0.0</ixy>
          <ixz>0.0</ixz>
          <iyy>22.0</iyy>
          <iyz>0.0</iyz>
          <izz>0.0</izz>
        </inertia>
        <mass>1.0</mass>
        <pose>0.0 0.0 0.0 0.0 0.0 0.0</pose>
      </inertial>
      <collision name="sphere">
        <geometry>
          <sphere>
            <radius>0.1</radius>
          </sphere>
        </geometry>
      </collision>
    </link>
  </model>
</sdf>"""

        expected_text = """\
<sdf version="1.6">
  <model name="a">
    <link name="b">
      <inertial>
        <inertia>
          <ixx>0.004</ixx>
          <ixy>0</ixy>
          <ixz>0</ixz>
          <iyy>0.004</iyy>
          <iyz>0</iyz>
          <izz>0.004</izz>
        </inertia>
        <mass>1</mass>
        <pose>0 0 0 0 0 0</pose>
      </inertial>
      <collision name="sphere">
        <geometry>
          <sphere>
            <radius>0.1</radius>
          </sphere>
        </geometry>
      </collision>
    </link>
  </model>
</sdf>"""
        output = fix_inertia_from_string(input_text, "sdf")
        self.assertEqual(expected_text, output)

    def test_nested_model_after_link_sdf(self):
        # Drake adds the bodies of nested models before the bodies of the
        # enclosing model, so here the body index order differs from the
        # document order.
        input_text = """\
<sdf version="1.8">
  <model name="outer">
    <link name="a">
      <inertial>
        <mass>1.0</mass>
      </inertial>
      <collision name="sphere">
        <geometry>
          <sphere>
            <radius>0.1</radius>
          </sphere>
        </geometry>
      </collision>
    </link>
    <model name="inner">
      <link name="b">
        <inertial>
          <mass>2.0</mass>
        </inertial>
        <collision name="sphere">
          <geometry>
            <sphere>
              <radius>0.2</radius>
            </sphere>
          </geometry>
        </collision>
      </link>
    </model>
  </model>
</sdf>"""

        expected_text = """\
<sdf version="1.8">
  <model name="outer">
    <link name="a">
      <inertial>
        <inertia>
          <ixx>0.004</ixx>
          <ixy>0</ixy>
          <ixz>0</ixz>
          <iyy>0.004</iyy>
          <iyz>0</iyz>
          <izz>0.004</izz>
        </inertia>
        <pose>0 0 0 0 0 0</pose>
        <mass>1</mass>
      </inertial>
      <collision name="sphere">
        <geometry>
          <sphere>
            <radius>0.1</radius>
          </sphere>
        </geometry>
      </collision>
    </link>
    <model name="inner">
      <link name="b">
        <inertial>
          <inertia>
            <ixx>0.032</ixx>
            <ixy>0</ixy>
            <ixz>0</ixz>
            <iyy>0.032</iyy>
            <iyz>0</iyz>
            <izz>0.032</izz>
          </inertia>
          <pose>0 0 0 0 0 0</pose>
          <mass>2</mass>
        </inertial>
        <collision name="sphere">
          <geometry>
            <sphere>
              <radius>0.2</radius>
            </sphere>
          </geometry>
        </collision>
      </link>
    </model>
  </model>
</sdf>"""
        output = fix_inertia_from_string(input_text, "sdf")
        self.assertEqual(expected_text, output)

    def test_sphere_urdf(self):
        input_text = """\
<robot name="a">
  <link name="world"/>
  <link name="b">
    <inertial>
      <mass value="1"/>
    </inertial>
    <collision name="sphere">
      <geometry>
        <sphere radius="0.1"/>
      </geometry>
    </collision>
  </link>
</robot>"""

        expected_text = """\
<robot name="a">
  <link name="world"/>
  <link name="b">
    <inertial>
      <inertia ixx="0.004" ixy="0" ixz="0" iyy="0.004" iyz="0" izz="0.004"/>
      <origin rpy="0 0 0" xyz="0 0 0"/>
      <mass value="1"/>
    </inertial>
    <collision name="sphere">
      <geometry>
        <sphere radius="0.1"/>
      </geometry>
    </collision>
  </link>
</robot>"""
        output = fix_inertia_from_string(input_text, "urdf")
        self.assertEqual(expected_text, output)

    def test_density_urdf(self):
        # With a density, the mass comes from the geometry, not the file; here
        # the file mass (1) is ignored. Sphere volume = 4/3 pi r^3, so with
        # r = 0.1 and density = 1000, mass = 4.18879 kg. Moment of inertia is
        # 2/5 m r^2 = 0.016755.
        input_text = """\
<robot name="a">
  <link name="world"/>
  <link name="b">
    <inertial>
      <mass value="1"/>
    </inertial>
    <collision name="sphere">
      <geometry>
        <sphere radius="0.1"/>
      </geometry>
    </collision>
  </link>
</robot>"""

        expected_text = """\
<robot name="a">
  <link name="world"/>
  <link name="b">
    <inertial>
      <inertia ixx="0.016755" ixy="0" ixz="0" iyy="0.016755" iyz="0" \
izz="0.016755"/>
      <origin rpy="0 0 0" xyz="0 0 0"/>
      <mass value="4.1888"/>
    </inertial>
    <collision name="sphere">
      <geometry>
        <sphere radius="0.1"/>
      </geometry>
    </collision>
  </link>
</robot>"""
        output = fix_inertia_from_string(input_text, "urdf", density=1000.0)
        self.assertEqual(expected_text, output)

    def test_density_multiple_geometries_urdf(self):
        # The mass is density times the sum of the geometry volumes:
        # 1000 * (0.1^3 + 0.2^3) = 9 kg.
        input_text = """\
<robot name="a">
  <link name="world"/>
  <link name="b">
    <collision name="small">
      <geometry>
        <box size="0.1 0.1 0.1"/>
      </geometry>
    </collision>
    <collision name="big">
      <origin xyz="1 0 0"/>
      <geometry>
        <box size="0.2 0.2 0.2"/>
      </geometry>
    </collision>
  </link>
</robot>"""
        output = fix_inertia_from_string(input_text, "urdf", density=1000.0)
        self.assertIn('<mass value="9"/>', output)

    def test_density_massless_sdf(self):
        # Density also supplies a mass when the file has none.
        input_text = """\
<sdf version="1.9">
  <model name="a">
    <link name="b">
      <collision name="sphere">
        <geometry>
          <sphere>
            <radius>0.1</radius>
          </sphere>
        </geometry>
      </collision>
    </link>
  </model>
</sdf>"""
        output = fix_inertia_from_string(input_text, "sdf", density=1000.0)
        self.assertIn("<mass>4.1888</mass>", output)

    def test_density_must_be_positive(self):
        input_text = """\
<robot name="a">
  <link name="world"/>
</robot>"""
        for bad in [0.0, -1.0, float("nan"), float("inf")]:
            with self.assertRaisesRegex(RuntimeError, "must be positive"):
                fix_inertia_from_string(input_text, "urdf", density=bad)

    def test_massless_sphere_urdf(self):
        # The URDF specification states that the default for mass is 0. See:
        # https://wiki.ros.org/urdf/XML/link
        input_text = """\
<robot name="a">
  <link name="world"/>
  <link name="b">
    <collision name="sphere">
      <geometry>
        <sphere radius="0.1"/>
      </geometry>
    </collision>
  </link>
</robot>"""

        expected_text = """\
<robot name="a">
  <link name="world"/>
  <link name="b">
    <inertial>
      <inertia ixx="0" ixy="0" ixz="0" iyy="0" iyz="0" izz="0"/>
      <mass value="0"/>
      <origin rpy="0 0 0" xyz="0 0 0"/>
    </inertial>
    <collision name="sphere">
      <geometry>
        <sphere radius="0.1"/>
      </geometry>
    </collision>
  </link>
</robot>"""
        output = fix_inertia_from_string(input_text, "urdf")
        self.assertEqual(expected_text, output)

    def test_geometry_required_urdf(self):
        # Only links with geometry have their inertia modified. Link b has
        # geometry and is rewritten; link c has none and is left untouched,
        # despite having an odd (but valid) inertia.
        input_text = """\
<robot name="a">
  <link name="world"/>
  <link name="b">
    <inertial>
      <mass value="1"/>
    </inertial>
    <collision name="sphere">
      <geometry>
        <sphere radius="0.1"/>
      </geometry>
    </collision>
  </link>
  <link name="c">
    <inertial>
      <origin rpy="0.1 0.2 0.3" xyz="1 2 3"/>
      <mass value="2.5"/>
      <inertia ixx="1" ixy="0" ixz="0" iyy="2" iyz="0" izz="2.5"/>
    </inertial>
  </link>
</robot>"""

        expected_text = """\
<robot name="a">
  <link name="world"/>
  <link name="b">
    <inertial>
      <inertia ixx="0.004" ixy="0" ixz="0" iyy="0.004" iyz="0" izz="0.004"/>
      <origin rpy="0 0 0" xyz="0 0 0"/>
      <mass value="1"/>
    </inertial>
    <collision name="sphere">
      <geometry>
        <sphere radius="0.1"/>
      </geometry>
    </collision>
  </link>
  <link name="c">
    <inertial>
      <origin rpy="0.1 0.2 0.3" xyz="1 2 3"/>
      <mass value="2.5"/>
      <inertia ixx="1" ixy="0" ixz="0" iyy="2" iyz="0" izz="2.5"/>
    </inertial>
  </link>
</robot>"""
        output = fix_inertia_from_string(input_text, "urdf")
        self.assertEqual(expected_text, output)

    def test_offset_box_urdf(self):
        input_text = """\
<robot name="a">
  <link name="world"/>
  <link name="b">
    <inertial>
      <mass value="1"/>
    </inertial>
    <collision name="box">
      <origin rpy="0.7 0.8 0.9" xyz="0.4 0.5 0.6"/>
      <geometry>
        <box size="0.1 0.2 0.3"/>
      </geometry>
    </collision>
  </link>
</robot>"""

        expected_text = """\
<robot name="a">
  <link name="world"/>
  <link name="b">
    <inertial>
      <inertia ixx="0.0058223" ixy="0.00048753" ixz="-0.0026544"\
 iyy="0.0090744" iyz="-0.0010439" izz="0.0084367"/>
      <origin rpy="0 0 0" xyz="0.4 0.5 0.6"/>
      <mass value="1"/>
    </inertial>
    <collision name="box">
      <origin rpy="0.7 0.8 0.9" xyz="0.4 0.5 0.6"/>
      <geometry>
        <box size="0.1 0.2 0.3"/>
      </geometry>
    </collision>
  </link>
</robot>"""
        output = fix_inertia_from_string(input_text, "urdf")
        self.assertEqual(expected_text, output)

    def test_combined_boxes_urdf(self):
        input_text = """\
<robot name="a">
  <link name="world"/>
  <link name="b">
    <inertial>
      <mass value="1"/>
    </inertial>
    <collision name="box1">
      <origin rpy="0.0 0.0 0.0" xyz="0.0 0.0 0.0"/>
      <geometry>
        <box size="0.1 0.2 0.3"/>
      </geometry>
    </collision>
    <collision name="box2">
      <origin rpy="0.0 0.0 0.0" xyz="0.4 0.5 0.6"/>
      <geometry>
        <box size="0.1 0.2 0.3"/>
      </geometry>
    </collision>
  </link>
</robot>"""

        expected_text = """\
<robot name="a">
  <link name="world"/>
  <link name="b">
    <inertial>
      <inertia ixx="0.16333" ixy="-0.05" ixz="-0.06"\
 iyy="0.13833" iyz="-0.075" izz="0.10667"/>
      <origin rpy="0 0 0" xyz="0.2 0.25 0.3"/>
      <mass value="1"/>
    </inertial>
    <collision name="box1">
      <origin rpy="0.0 0.0 0.0" xyz="0.0 0.0 0.0"/>
      <geometry>
        <box size="0.1 0.2 0.3"/>
      </geometry>
    </collision>
    <collision name="box2">
      <origin rpy="0.0 0.0 0.0" xyz="0.4 0.5 0.6"/>
      <geometry>
        <box size="0.1 0.2 0.3"/>
      </geometry>
    </collision>
  </link>
</robot>"""
        output = fix_inertia_from_string(input_text, "urdf")
        self.assertEqual(expected_text, output)

    def test_geom_inertia_role_order(self):
        """
        Tests using geom_inertia_role_order for a body with two very different
        visual geometries.

        Note that the sizes are different between the visual (illustration)
        and collision (proximity) geometries, and that is reflected by the
        resulant computed inertia.
        """
        input_text = """\
<robot name="a">
  <link name="world"/>
  <link name="b">
    <inertial>
      <mass value="1"/>
    </inertial>
    <visual name="visual">
      <geometry>
        <!-- Large box -->
        <box size="1.0 1.0 1.0"/>
      </geometry>
    </visual>
    <collision name="collision">
      <geometry>
        <!-- Small box -->
        <box size="0.1 0.1 0.1"/>
      </geometry>
    </collision>
  </link>
</robot>"""

        expected_text_illustration = """\
<robot name="a">
  <link name="world"/>
  <link name="b">
    <inertial>
      <inertia ixx="0.16667" ixy="0" ixz="0" iyy="0.16667" iyz="0" \
izz="0.16667"/>
      <origin rpy="0 0 0" xyz="0 0 0"/>
      <mass value="1"/>
    </inertial>
    <visual name="visual">
      <geometry>
        <!-- Large box -->
        <box size="1.0 1.0 1.0"/>
      </geometry>
    </visual>
    <collision name="collision">
      <geometry>
        <!-- Small box -->
        <box size="0.1 0.1 0.1"/>
      </geometry>
    </collision>
  </link>
</robot>"""
        output_illustration = fix_inertia_from_string(
            input_text,
            "urdf",
            geom_inertia_role_order=[Role.kIllustration],
        )
        self.assertEqual(expected_text_illustration, output_illustration)

        expected_text_proximity = """\
<robot name="a">
  <link name="world"/>
  <link name="b">
    <inertial>
      <inertia ixx="0.0016667" ixy="0" ixz="0" iyy="0.0016667" iyz="0" \
izz="0.0016667"/>
      <origin rpy="0 0 0" xyz="0 0 0"/>
      <mass value="1"/>
    </inertial>
    <visual name="visual">
      <geometry>
        <!-- Large box -->
        <box size="1.0 1.0 1.0"/>
      </geometry>
    </visual>
    <collision name="collision">
      <geometry>
        <!-- Small box -->
        <box size="0.1 0.1 0.1"/>
      </geometry>
    </collision>
  </link>
</robot>"""
        output_proximity = fix_inertia_from_string(
            input_text,
            "urdf",
            geom_inertia_role_order=[Role.kProximity],
        )
        self.assertEqual(expected_text_proximity, output_proximity)


class FileHandlingFixture(unittest.TestCase):
    def setUp(self):
        self._temp_dir = Path(temp_directory())
        self._box_urdf = FindResourceOrThrow("drake/multibody/models/box.urdf")

    def assert_files_equal(self, dut_path, ref_path):
        with open(dut_path) as dut, open(ref_path) as ref:
            self.assertEqual(dut.read(), ref.read())


class TestInertiaFixer(FileHandlingFixture):
    def test_simple_valid_invocation(self):
        """Smoke tests that a straightforward invocation works."""
        result = self._temp_dir / "result.urdf"
        dut = InertiaFixer(input_file=self._box_urdf, output_file=result)
        dut.fix_inertia()

        # Parse again and check that inertia is valid.
        plant = MultibodyPlant(time_step=0.0)
        scene_graph = SceneGraph()
        plant.RegisterAsSourceForSceneGraph(scene_graph)
        parser = Parser(plant)
        parser.package_map().PopulateFromRosPackagePath()
        parser.AddModels(str(result))
        body = plant.GetRigidBodyByName("box")
        spatial_inertia = body.default_spatial_inertia()
        self.assertTrue(spatial_inertia.IsPhysicallyValid())
        self.assertEqual(spatial_inertia.get_mass(), 1.0)
        numpy_compare.assert_float_equal(
            spatial_inertia.get_com(), [0.0, 0.0, 0.0]
        )

    def test_density_invocation(self):
        """Tests that density is applied and validated."""
        result = self._temp_dir / "result.urdf"
        InertiaFixer(
            input_file=self._box_urdf, output_file=result, density=500.0
        ).fix_inertia()
        plant = MultibodyPlant(time_step=0.0)
        scene_graph = SceneGraph()
        plant.RegisterAsSourceForSceneGraph(scene_graph)
        Parser(plant).AddModels(str(result))
        M_box = plant.GetRigidBodyByName("box").default_spatial_inertia()
        # The box in box.urdf is 0.1 x 0.2 x 0.3 m, so its volume is 0.006 m³.
        self.assertAlmostEqual(M_box.get_mass(), 500.0 * 0.006, places=4)

        with self.assertRaisesRegex(RuntimeError, "must be positive"):
            InertiaFixer(input_file=self._box_urdf, density=0.0)

    def test_in_place_invocation(self):
        """Smoke tests that an in-place editing invocation works."""
        copied = self._temp_dir / "copied.urdf"
        shutil.copyfile(self._box_urdf, copied)
        dut = InertiaFixer(input_file=copied, in_place=True)
        dut.fix_inertia()

        # In-place edited file has inertia text.
        self.assertIn("inertial", copied.read_text())
        # It has changed from the original.
        with open(self._box_urdf) as orig, open(copied) as edited:
            self.assertNotEqual(orig.read(), edited.read())


class TestFixInertiaProcess(FileHandlingFixture):
    """
    Tests the command-line tool fix_inertia by invoking the process
    directly.

    The above tests on the underlying class confirm correctness of the SDFormat
    file and logic for processing parameters. For these tests, we need to
    confirm that command-line parameters are passed as expected.

    We'll simply create two output files, one via subprocess and one via
    direct calls to InertiaFixer and compare the files.
    """

    def setUp(self):
        super().setUp()
        self._dut = FindResourceOrThrow(
            "drake/bindings/pydrake/multibody/fix_inertia"
        )
        self._old_env = os.environ.copy()

    def tearDown(self):
        # os.environ is not actually a dict(), but the copy made previously is
        # a dict(). Therefore, restore things piecewise to preserve
        # os.environ's additional behavior.
        assert isinstance(self._old_env, dict)
        assert not isinstance(os.environ, dict)
        added = set(os.environ.keys()) - set(self._old_env.keys())
        for k in added:
            del os.environ[k]
        for k in self._old_env:
            os.environ[k] = self._old_env[k]
        super().tearDown()

    def subprocess_fix_inertia(
        self, input_path, output_path, *, extra_args=None
    ):
        subprocess.run(
            [self._dut, input_path, output_path] + (extra_args or []),
            check=True,
        )

    def do_test_model(
        self,
        resource,
        geom_inertia_role_order=GEOM_INERTIA_ROLE_ORDER_DEFAULT,
        geom_inertia_role_order_args=None,
        density=None,
    ):
        model_file = FindResourceOrThrow(resource)
        file_type = Path(model_file).suffix
        direct_result = self._temp_dir / "direct"
        InertiaFixer(
            input_file=model_file,
            output_file=direct_result,
            geom_inertia_role_order=geom_inertia_role_order,
            density=density,
        ).fix_inertia()
        self.assertIn("inertial", direct_result.read_text())

        subprocess_result = self._temp_dir / f"subprocess{file_type}"
        extra_args = []
        if geom_inertia_role_order_args is not None:
            extra_args = [
                "--geom_inertia_role_order"
            ] + geom_inertia_role_order_args
        if density is not None:
            extra_args += ["--density", str(density)]
        self.subprocess_fix_inertia(
            model_file, subprocess_result, extra_args=extra_args
        )
        self.assertIn("inertial", subprocess_result.read_text())

        # Direct invocation and subprocess invocation give the same result.
        self.assert_files_equal(direct_result, subprocess_result)

        repeat_result = self._temp_dir / "repeat"
        self.subprocess_fix_inertia(
            subprocess_result,
            repeat_result,
            extra_args=extra_args if density is not None else None,
        )
        self.assertIn("inertial", repeat_result.read_text())

        # Repeated processing of the output gives the same result. This step
        # also ensures XML well-formed-ness and Drake parsing compatibility.
        self.assert_files_equal(direct_result, repeat_result)

    def test_urdf(self):
        self.do_test_model("drake/multibody/models/box.urdf")

    def test_urdf_no_inertia_link(self):
        # Contains a non-ignored link with no inertial properties.
        self.do_test_model("drake/examples/acrobot/Acrobot.urdf")

    def test_sdf(self):
        self.do_test_model("drake/multibody/benchmarks/acrobot/acrobot.sdf")

    def test_sdf_unicode(self):
        # Contains unicode characters in comments; tests the proper use
        # of byte (vs. string) indexing for file edits.
        self.do_test_model(
            "drake/examples/multibody/four_bar/four_bar_with_bushing.sdf"
        )

    def test_urdf_unicode(self):
        # Contains unicode characters in comments; tests the proper use
        # of byte (vs. string) indexing for file edits.
        self.do_test_model(
            "drake/bindings/pydrake/multibody/test/Acrobot_unicode.urdf"
        )

    def test_sdf_no_geom(self):
        # Contains links without geometry.
        self.do_test_model(
            "drake/bindings/pydrake/multibody/test/pendulum_on_rail.sdf"
        )

    def test_sdf_no_inertia_link(self):
        # Contains a non-ignored link with no inertial properties.
        self.do_test_model("drake/examples/acrobot/Acrobot.sdf")

    def test_sdf_nested_models(self):
        # Contains nested models.
        self.do_test_model(
            "drake/manipulation/util/test/simple_nested_model.sdf"
        )

    def test_package_xml(self):
        """Verify we can access geometry via a package."""
        package_xml = FindResourceOrThrow(
            "drake/multibody/parsing/test/box_package/package.xml"
        )
        os.environ["ROS_PACKAGE_PATH"] = str(Path(package_xml).parent)
        self.do_test_model(
            "drake/multibody/parsing/test/box_package/urdfs/box.urdf"
        )

    def test_density(self):
        self.do_test_model("drake/multibody/models/box.urdf", density=250.0)

    def test_density_no_geom(self):
        # Contains links without geometry, which keep their mass.
        self.do_test_model(
            "drake/bindings/pydrake/multibody/test/pendulum_on_rail.sdf",
            density=250.0,
        )

    def test_density_invalid(self):
        # Out-of-domain values are unit-tested elsewhere; here we only need
        # to check the string-to-float step.
        result = subprocess.run(
            [self._dut, self._box_urdf, "--density", "abc"],
            check=False,
            capture_output=True,
            text=True,
        )
        self.assertEqual(result.returncode, 2)
        self.assertIn("invalid density", result.stderr)

    def test_geom_inertia_role_order(self):
        self.do_test_model(
            "drake/multibody/benchmarks/acrobot/acrobot.sdf",
            geom_inertia_role_order=[Role.kIllustration],
            geom_inertia_role_order_args=["illustration"],
        )
