import unittest

from pydrake.examples import (
    AcrobotGeometry,
    AcrobotInput,
    AcrobotParams,
    AcrobotPlant,
    AcrobotSpongController,
    AcrobotState,
    AcrobotWEncoder,
    SpongControllerParams,
)
from pydrake.geometry import SceneGraph
from pydrake.systems.analysis import Simulator
from pydrake.systems.framework import DiagramBuilder


class TestAcrobot(unittest.TestCase):
    def test_input(self):
        input = AcrobotInput()
        input.set_tau(1.0)
        self.assertEqual(input.tau(), 1.0)

    def test_params(self):
        params = AcrobotParams()
        params.set_m1(1.0)
        params.set_m2(2.0)
        params.set_l1(3.0)
        params.set_Ic1(4.0)
        params.set_Ic2(5.0)
        params.set_b1(6.0)
        params.set_b2(7.0)
        params.set_gravity(8.0)
        self.assertEqual(params.m1(), 1.0)
        self.assertEqual(params.m2(), 2.0)
        self.assertEqual(params.l1(), 3.0)
        self.assertEqual(params.Ic1(), 4.0)
        self.assertEqual(params.Ic2(), 5.0)
        self.assertEqual(params.b1(), 6.0)
        self.assertEqual(params.b2(), 7.0)
        self.assertEqual(params.gravity(), 8.0)

    def test_state(self):
        state = AcrobotState()
        state.set_theta1(1.0)
        state.set_theta1dot(2.0)
        state.set_theta2(3.0)
        state.set_theta2dot(4.0)
        self.assertEqual(state.theta1(), 1.0)
        self.assertEqual(state.theta1dot(), 2.0)
        self.assertEqual(state.theta2(), 3.0)
        self.assertEqual(state.theta2dot(), 4.0)

    def test_get_state_returns_reference(self):
        acrobot = AcrobotPlant()
        context = acrobot.CreateDefaultContext()
        state = acrobot.get_state(context=context)
        context.SetContinuousState([0.25, 0.0, 0.0, 0.0])
        self.assertEqual(state.theta1(), 0.25)

    def test_geometry(self):
        builder = DiagramBuilder()
        plant = builder.AddSystem(AcrobotPlant())
        scene_graph = builder.AddSystem(SceneGraph())
        geom = AcrobotGeometry.AddToBuilder(
            builder=builder,
            acrobot_state_port=plant.get_output_port(0),
            scene_graph=scene_graph,
        )
        builder.Build()
        self.assertIsInstance(geom, AcrobotGeometry)

    def test_geometry_with_params(self):
        builder = DiagramBuilder()
        plant = builder.AddSystem(AcrobotPlant())
        scene_graph = builder.AddSystem(SceneGraph())
        geom = AcrobotGeometry.AddToBuilder(
            builder=builder,
            acrobot_state_port=plant.get_output_port(0),
            acrobot_params=AcrobotParams(),
            scene_graph=scene_graph,
        )
        builder.Build()
        self.assertIsInstance(geom, AcrobotGeometry)

    def test_simulation(self):
        # Basic constant-torque acrobot simulation.
        acrobot = AcrobotPlant()

        # Create the simulator.
        simulator = Simulator(acrobot)
        context = simulator.get_mutable_context()

        # Set an input torque.
        input = AcrobotInput()
        input.set_tau(1.0)
        acrobot.GetInputPort("elbow_torque").FixValue(context, input)

        # Set the initial state.
        state = context.get_mutable_continuous_state_vector()
        state.set_theta1(1.0)
        state.set_theta1dot(0.0)
        state.set_theta2(0.0)
        state.set_theta2dot(0.0)

        self.assertIsInstance(acrobot.get_state(context=context), AcrobotState)
        self.assertIsInstance(
            acrobot.get_mutable_state(context=context), AcrobotState
        )
        # We want to test the return value policy of the get_*_state() methods
        # (values changed on the "mutable" state are visible via the context
        # and "non-mutable" instance).
        #
        # We can't use the original context; the bindings library can subvert
        # the return value policy for an object that has already been accessed
        # (i.e., via context.get_mutable_continuous_state_vector() above).
        # So, we start with a fresh context.
        fresh_context = acrobot.CreateDefaultContext()
        mutable_state = acrobot.get_mutable_state(context=fresh_context)
        mutable_state.set_theta1(0.25)
        self.assertEqual(
            acrobot.get_state(context=fresh_context).theta1(), 0.25
        )
        self.assertEqual(fresh_context.get_continuous_state_vector()[0], 0.25)
        self.assertIsInstance(
            acrobot.get_parameters(context=context), AcrobotParams
        )
        self.assertIsInstance(
            acrobot.get_mutable_parameters(context=context), AcrobotParams
        )

        self.assertTrue(acrobot.DynamicsBiasTerm(context).shape == (2,))
        self.assertTrue(acrobot.MassMatrix(context).shape == (2, 2))
        initial_potential_energy = acrobot.EvalPotentialEnergy(context)
        initial_kinetic_energy = acrobot.EvalKineticEnergy(context)
        initial_total_energy = initial_potential_energy + initial_kinetic_energy

        # Simulate (and make sure the energy actually changes).
        simulator.AdvanceTo(1.0)

        self.assertLessEqual(
            acrobot.EvalPotentialEnergy(context)
            + acrobot.EvalKineticEnergy(context),
            initial_total_energy,
        )

    def test_acrobot_w_encoder(self):
        acrobot_w_encoder = AcrobotWEncoder()
        self.assertEqual(acrobot_w_encoder.num_output_ports(), 1)
        acrobot_w_encoder = AcrobotWEncoder(acrobot_state_as_second_output=True)
        self.assertEqual(acrobot_w_encoder.num_output_ports(), 2)
        self.assertIsInstance(acrobot_w_encoder.acrobot_plant(), AcrobotPlant)
        context = acrobot_w_encoder.CreateDefaultContext()
        self.assertIsInstance(
            acrobot_w_encoder.get_mutable_acrobot_state(context=context),
            AcrobotState,
        )


class TestAcrobotSpongController(unittest.TestCase):
    def test_default_parameters(self):
        controller = AcrobotSpongController()
        context = controller.CreateDefaultContext()
        expected_parameters = SpongControllerParams()
        actual_parameters = controller.get_parameters(context)
        self.assertEqual(actual_parameters.k_e(), expected_parameters.k_e())
        self.assertEqual(actual_parameters.k_p(), expected_parameters.k_p())
        self.assertEqual(actual_parameters.k_d(), expected_parameters.k_d())
        self.assertEqual(
            actual_parameters.balancing_threshold(),
            expected_parameters.balancing_threshold(),
        )

    def test_param_accessors(self):
        controller = AcrobotSpongController()
        context = controller.CreateDefaultContext()
        controller.get_mutable_parameters(context).set_k_e(1.0)
        actual_parameters = controller.get_parameters(context)
        self.assertEqual(actual_parameters.k_e(), 1.0)


class TestSpongControllerParams(unittest.TestCase):
    def test_param_accessors(self):
        params = SpongControllerParams()
        params.set_k_e(1.0)
        params.set_k_p(2.0)
        params.set_k_d(3.0)
        params.set_balancing_threshold(4.0)
        self.assertEqual(params.k_e(), 1.0)
        self.assertEqual(params.k_p(), 2.0)
        self.assertEqual(params.k_d(), 3.0)
        self.assertEqual(params.balancing_threshold(), 4.0)

    def test_param_defaults(self):
        params = SpongControllerParams()
        self.assertEqual(params.k_e(), 5.0)
        self.assertEqual(params.k_p(), 50.0)
        self.assertEqual(params.k_d(), 5.0)
        self.assertEqual(params.balancing_threshold(), 1000.0)
