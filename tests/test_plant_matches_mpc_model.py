"""The simulated plant and the MPC prediction model must agree on physics."""

import numpy as np
import pytest

from controller.configs.simulation_config import SimulationConfig
from controller.shared.python.control_common.mpc_controller import MPCController
from controller.shared.python.simulation.cpp_backend import CppSatelliteSimulator


def _config(two_body: bool):
    cfg = SimulationConfig.create_default().clone().app_config
    cfg.physics.use_two_body_gravity = two_body
    cfg.physics.use_realistic_physics = False
    return cfg


def _drift(two_body: bool, position, velocity, duration_s: int) -> np.ndarray:
    """Unforced relative motion from rest attitude; returns the final position."""
    sim = CppSatelliteSimulator(_config(two_body))
    sim.position = np.array(position, dtype=float)
    sim.velocity = np.array(velocity, dtype=float)
    sim.update_physics_batch(duration_s, 1.0)
    return sim.position.copy()


def test_plant_step_matches_mpc_prediction():
    """With the CW model, one plant step equals the MPC's discrete dynamics."""
    codegen = pytest.importorskip(
        "controller.shared.python.control_common.codegen.satellite_dynamics"
    )
    cfg = _config(two_body=False)
    controller = MPCController(cfg)
    sim = CppSatelliteSimulator(cfg)
    model = codegen.SatelliteDynamicsSymbolic(
        num_thrusters=controller.num_thrusters, num_rw=controller.num_rw_axes
    )
    params = np.asarray(controller._casadi_params, dtype=float)
    limits = np.array(controller.rw_torque_limits, dtype=float)
    rng = np.random.default_rng(0)
    dt = 0.01

    for _ in range(20):
        quat = rng.normal(size=4)
        x = np.concatenate(
            [
                rng.uniform(-50, 50, 3),
                quat / np.linalg.norm(quat),
                rng.uniform(-0.5, 0.5, 3),
                rng.uniform(-0.2, 0.2, 3),
                rng.uniform(-100, 100, 3),
                [0.0],
            ]
        )
        rw = rng.uniform(-1, 1, 3)
        thrusters = rng.uniform(0, 1, controller.num_thrusters)
        predicted = np.asarray(
            model.f_discrete(x, np.concatenate([rw, thrusters, [0.0]]), params, dt)
        ).ravel()

        sim.engine.reset(x[:16])
        sim.engine.step(dt, thrusters, rw * limits)

        np.testing.assert_allclose(sim.engine.get_state(), predicted[:16], atol=1e-6)


@pytest.mark.parametrize(
    ("position", "velocity"),
    [((10, 0, 0), (0, 0, 0)), ((0, 10, 0), (0, 0, 0)), ((10, 0, 5), (0.01, 0, 0))],
)
def test_two_body_and_cw_modes_share_a_frame(position, velocity):
    """Near the target, CW is the linearization of two-body motion for a full orbit."""
    two_body = _drift(True, position, velocity, 5545)
    cw = _drift(False, position, velocity, 5545)

    assert np.linalg.norm(two_body - cw) < 0.05


def test_gravity_setting_reaches_the_engine():
    """Far from the target, the two gravity modes must differ."""
    two_body = _drift(True, (20_000, 0, 0), (0, 0, 0), 1000)
    cw = _drift(False, (20_000, 0, 0), (0, 0, 0), 1000)

    assert np.linalg.norm(two_body - cw) > 1.0
