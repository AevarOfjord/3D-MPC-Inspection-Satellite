"""Noise, disturbances and thruster delay are on by default and act on the run."""

import numpy as np
import pytest

from controller.configs.simulation_config import SimulationConfig
from controller.shared.python.physics.disturbance import RandomDisturbance
from controller.shared.python.runtime.thruster_manager import ThrusterManager
from controller.shared.python.simulation.cpp_backend import CppSatelliteSimulator
from controller.shared.python.simulation.state_validator import (
    SimulationStateValidator,
)

REST_STATE = np.array([1, 2, 3, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0], dtype=float)


def _config(**physics):
    cfg = SimulationConfig.create_default().clone().app_config
    for name, value in physics.items():
        setattr(cfg.physics, name, value)
    return cfg


def _state_after(cfg, steps=200):
    sim = CppSatelliteSimulator(cfg)
    for _ in range(steps):
        sim.update_physics(0.05)
    return sim.engine.get_state()


def _outputs(manager, command, times):
    result = []
    for t in times:
        if t == times[0]:
            manager.set_thruster_pattern(np.full(6, command), t)
        manager.process_command_queue(t, 0.05, 0.0, 0.001)
        result.append(manager.get_actual_output()[0])
    return np.array(result)


def test_realistic_effects_are_on_by_default():
    physics = SimulationConfig.create_default().app_config.physics

    assert physics.use_realistic_physics
    assert physics.random_disturbances_enabled
    for name in (
        "position_noise_std",
        "velocity_noise_std",
        "angle_noise_std",
        "angular_velocity_noise_std",
        "thruster_valve_delay",
        "thruster_rampup_time",
        "thrust_force_noise_percent",
        "disturbance_force_std",
        "disturbance_torque_std",
    ):
        assert getattr(physics, name) > 0, name


def test_disturbance_moves_the_satellite():
    disturbed = _state_after(_config())
    calm = _state_after(_config(random_disturbances_enabled=False))

    assert np.linalg.norm(calm[:3]) == pytest.approx(0.0, abs=1e-12)
    assert np.linalg.norm(disturbed[:3]) > 1e-5
    assert np.linalg.norm(disturbed[10:13]) > 1e-6


def test_disturbance_has_the_configured_size():
    disturbance = RandomDisturbance(force_std=2.0, torque_std=0.5, seed=1)
    samples = []
    for _ in range(5000):
        samples.append(np.concatenate(disturbance.sample()))
        disturbance.advance(60.0)

    np.testing.assert_allclose(np.std(samples, axis=0), [2.0] * 3 + [0.5] * 3, rtol=0.1)


def test_seed_controls_repeatability():
    first, second = _state_after(_config()), _state_after(_config())
    other = _state_after(_config(random_seed=1))

    np.testing.assert_array_equal(first, second)
    assert not np.allclose(first, other, atol=1e-9)


def test_sensor_noise_reaches_the_controller_state():
    noisy = SimulationStateValidator(app_config=_config()).apply_sensor_noise(
        REST_STATE
    )

    assert 0 < np.linalg.norm(noisy[:3] - REST_STATE[:3]) < 0.02
    assert np.linalg.norm(noisy[3:7]) == pytest.approx(1.0)


def test_continuous_thrusters_have_delay_and_ramp():
    manager = ThrusterManager(
        valve_delay=0.04,
        thrust_rampup_time=0.01,
        use_realistic_physics=True,
        thruster_type="CON",
    )
    outputs = _outputs(manager, 0.5, [i * 0.001 for i in range(60)])

    assert np.all(outputs[:40] == 0.0)
    assert 0.0 < outputs[41] < 0.5
    assert outputs[50] == pytest.approx(0.5)


def test_command_sent_before_the_previous_one_acts_is_not_lost():
    manager = ThrusterManager(
        valve_delay=0.04, use_realistic_physics=True, thruster_type="CON"
    )
    manager.set_thruster_pattern(np.full(6, 0.5), 0.0)
    manager.set_thruster_pattern(np.zeros(6), 0.02)

    manager.process_command_queue(0.05, 0.05, 0.0, 0.001)
    assert manager.get_actual_output()[0] == pytest.approx(0.5)
    manager.process_command_queue(0.07, 0.05, 0.0, 0.001)
    assert manager.get_actual_output()[0] == pytest.approx(0.0)
