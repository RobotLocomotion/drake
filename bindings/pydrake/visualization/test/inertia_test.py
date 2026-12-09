import pydrake.visualization as mut  # ruff: isort: skip

import gc
import unittest
import weakref

from pydrake.common.test_utilities import numpy_compare
from pydrake.geometry import SourceId
from pydrake.multibody.plant import (
    AddMultibodyPlantSceneGraph,
)
from pydrake.multibody.tree import (
    SpatialInertia,
)
from pydrake.systems.framework import (
    DiagramBuilder,
    DiagramBuilder_,
    LeafSystem_,
)


class TestInertia(unittest.TestCase):
    def _make_plant(self, builder):
        plant, scene_graph = AddMultibodyPlantSceneGraph(builder, 0.0)
        plant.AddRigidBody(
            name="body",
            M_BBo_B=SpatialInertia.SolidSphereWithDensity(1.0, 0.1),
        )
        plant.Finalize()
        return plant, scene_graph

    def test_construction(self):
        builder = DiagramBuilder()
        plant, scene_graph = self._make_plant(builder)
        dut = mut.InertiaVisualizer(plant=plant, scene_graph=scene_graph)
        self.assertIsInstance(dut.source_id(), SourceId)
        self.assertEqual(dut.get_input_port().get_name(), "plant_geometry_pose")
        self.assertEqual(dut.get_output_port().get_name(), "geometry_pose")

    def test_add_to_builder(self):
        builder = DiagramBuilder()
        plant, scene_graph = self._make_plant(builder)
        dut = mut.InertiaVisualizer.AddToBuilder(
            builder=builder, plant=plant, scene_graph=scene_graph
        )
        self.assertIsInstance(dut, mut.InertiaVisualizer)
        diagram = builder.Build()
        context = diagram.CreateDefaultContext()
        poses = dut.get_output_port().Eval(dut.GetMyContextFromRoot(context))
        self.assertEqual(poses.size(), 1)

    def test_add_to_builder_lifetime(self):
        """The returned system keeps the builder (and then the built diagram)
        alive, so it is safe to use after the other owners are gone. Once the
        system is released, everything is collectible, even if the builder
        stores the system.
        """
        builder = DiagramBuilder()
        plant, scene_graph = self._make_plant(builder)
        dut = mut.InertiaVisualizer.AddToBuilder(
            builder=builder, plant=plant, scene_graph=scene_graph
        )
        builder.held = dut  # Creates a cycle through the builder.
        builder_ref = weakref.ref(builder)
        diagram = builder.Build()
        diagram_ref = weakref.ref(diagram)
        del diagram, builder, plant, scene_graph
        gc.collect()
        self.assertIsNotNone(builder_ref())
        self.assertIsNotNone(diagram_ref())
        # Touching the system must not crash.
        self.assertEqual(dut.get_output_port().get_name(), "geometry_pose")
        del dut
        gc.collect()
        self.assertIsNone(builder_ref())
        self.assertIsNone(diagram_ref())

    @numpy_compare.check_all_types
    def test_scalar_types(self, T):
        builder = DiagramBuilder_[T]()
        plant, scene_graph = AddMultibodyPlantSceneGraph(builder, 0.0)
        plant.AddRigidBody(
            name="body",
            M_BBo_B=SpatialInertia.SolidSphereWithDensity(1.0, 0.1),
        )
        plant.Finalize()
        dut = mut.InertiaVisualizer_[T](plant=plant, scene_graph=scene_graph)
        self.assertIsInstance(dut, LeafSystem_[T])
        self.assertIsInstance(dut.source_id(), SourceId)
