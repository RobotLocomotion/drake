import unittest

from pydrake.multibody.benchmarks.acrobot import (
    AcrobotParameters,
    MakeAcrobotPlant,
)
from pydrake.multibody.jupyter_widgets import (
    MakeJointSlidersThatPublishOnCallback,
)
from pydrake.systems.framework import DiagramBuilder, LeafSystem


class TestJupyterWidgets(unittest.TestCase):
    def test_publish_on_slider_change(self):
        builder = DiagramBuilder()
        plant = builder.AddSystem(MakeAcrobotPlant(AcrobotParameters(), True))
        publisher = builder.AddSystem(LeafSystem())
        events = []
        publisher.DeclareForcedPublishEvent(
            lambda context: events.append("publish")
        )
        diagram = builder.Build()
        context = diagram.CreateDefaultContext()

        def on_change(plant_context):
            events.append(plant.GetPositions(plant_context).tolist())

        sliders = MakeJointSlidersThatPublishOnCallback(
            plant, publisher, context, my_callback=on_change
        )
        self.assertEqual(events, ["publish", [0.0, 0.0]])
        events.clear()
        sliders[1].value = 0.5
        self.assertEqual(events, ["publish", [0.0, 0.5]])
