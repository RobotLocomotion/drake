import unittest

from pydrake.examples import (
    PendulumGeometry,
    PendulumInput,
    PendulumParams,
    PendulumPlant,
    PendulumState,
)
from pydrake.geometry import SceneGraph
from pydrake.systems.analysis import Simulator
from pydrake.systems.framework import DiagramBuilder


class TestPendulum(unittest.TestCase):
    def test_plant(self):
        pendulum = PendulumPlant()
        self.assertEqual(pendulum.get_input_port(), pendulum.get_input_port(0))
        self.assertEqual(
            pendulum.get_state_output_port(), pendulum.get_output_port(0)
        )
        context = pendulum.CreateDefaultContext()
        self.assertIsInstance(
            pendulum.get_state(context=context), PendulumState
        )
        self.assertIsInstance(
            pendulum.get_mutable_state(context=context), PendulumState
        )
        # We want to test the return value policy of the get_*_state() methods
        # (values changed on the "mutable" state are visible via the context
        # and "non-mutable" instance).
        #
        # We can't use the original context; the bindings library can subvert
        # the return value policy for an object that has already been accessed.
        # So, we start with a fresh context.
        fresh_context = pendulum.CreateDefaultContext()
        mutable_state = pendulum.get_mutable_state(context=fresh_context)
        mutable_state.set_theta(0.25)
        self.assertEqual(
            pendulum.get_state(context=fresh_context).theta(), 0.25
        )
        self.assertEqual(fresh_context.get_continuous_state_vector()[0], 0.25)
        self.assertIsInstance(
            pendulum.get_parameters(context=context), PendulumParams
        )
        self.assertIsInstance(
            pendulum.get_mutable_parameters(context=context), PendulumParams
        )

    def test_input(self):
        input = PendulumInput()
        input.set_tau(tau=1.0)
        self.assertEqual(input.tau(), 1.0)
        input_tau = input.with_tau(tau=2.0)
        self.assertEqual(input_tau.tau(), 2.0)

    def test_params(self):
        params = PendulumParams()
        params.set_mass(mass=1.0)
        params.set_length(length=2.0)
        params.set_damping(damping=3.0)
        params.set_gravity(gravity=4.0)
        self.assertEqual(params.mass(), 1.0)
        self.assertEqual(params.length(), 2.0)
        self.assertEqual(params.damping(), 3.0)
        self.assertEqual(params.gravity(), 4.0)
        params_mass = params.with_mass(mass=5.0)
        params_length = params.with_length(length=6.0)
        params_damping = params.with_damping(damping=7.0)
        params_gravity = params.with_gravity(gravity=8.0)
        self.assertEqual(params_mass.mass(), 5.0)
        self.assertEqual(params_length.length(), 6.0)
        self.assertEqual(params_damping.damping(), 7.0)
        self.assertEqual(params_gravity.gravity(), 8.0)

    def test_state(self):
        state = PendulumState()
        state.set_theta(theta=1.0)
        state.set_thetadot(thetadot=2.0)
        self.assertEqual(state.theta(), 1.0)
        self.assertEqual(state.thetadot(), 2.0)
        state_theta = state.with_theta(theta=3.0)
        state_thetadot = state.with_thetadot(thetadot=4.0)
        self.assertEqual(state_theta.theta(), 3.0)
        self.assertEqual(state_thetadot.thetadot(), 4.0)

    def test_get_state_returns_reference(self):
        pendulum = PendulumPlant()
        context = pendulum.CreateDefaultContext()
        state = pendulum.get_state(context=context)
        context.SetContinuousState([0.25, 0.0])
        self.assertEqual(state.theta(), 0.25)

    def test_geometry(self):
        builder = DiagramBuilder()
        plant = builder.AddSystem(PendulumPlant())
        scene_graph = builder.AddSystem(SceneGraph())
        geom = PendulumGeometry.AddToBuilder(
            builder=builder,
            pendulum_state_port=plant.get_output_port(0),
            scene_graph=scene_graph,
        )
        builder.Build()
        self.assertIsInstance(geom, PendulumGeometry)

    def test_simulation(self):
        # Basic constant-torque pendulum simulation.
        pendulum = PendulumPlant()

        # Create the simulator.
        simulator = Simulator(pendulum)
        context = simulator.get_mutable_context()

        # Set an input torque.
        input = PendulumInput()
        input.set_tau(1.0)
        pendulum.get_input_port().FixValue(context, input)

        # Set the initial state.
        state = context.get_mutable_continuous_state_vector()
        state.set_theta(1.0)
        state.set_thetadot(0.0)

        # Simulate (and make sure the state actually changes).
        initial_state = state.CopyToVector()
        simulator.AdvanceTo(1.0)
        self.assertFalse((state.CopyToVector() == initial_state).any())
