"""The Kalman filter must beat raw measurements and follow the real plant."""

import numpy as np
import pytest

from controller.configs.simulation_config import SimulationConfig
from controller.shared.python.runtime.mpc_runner import MPCRunner
from controller.shared.python.runtime.state_estimator import StateEstimator
from controller.shared.python.runtime.thruster_manager import ThrusterManager
from controller.shared.python.simulation.cpp_backend import CppSatelliteSimulator
from controller.shared.python.simulation.state_validator import (
    SimulationStateValidator,
)

CONTROL_DT = 0.05
SIM_DT = 0.001


def _config(**physics):
    config = SimulationConfig.create_default().clone()
    for name, value in physics.items():
        setattr(config.app_config.physics, name, value)
    return config


def _angle_deg(a, b):
    return np.degrees(2 * np.arccos(np.clip(abs(a @ b), 0.0, 1.0)))


def _errors(config, steps=600, thrust_scale=0.5):
    """Fly random commands; return per-step (raw, filtered) state errors."""
    cfg = config.app_config
    physics = cfg.physics
    sim = CppSatelliteSimulator(cfg)
    sensors = SimulationStateValidator(app_config=cfg)
    estimator = StateEstimator(cfg)
    thrusters = ThrusterManager(
        num_thrusters=6,
        valve_delay=physics.thruster_valve_delay,
        thrust_rampup_time=physics.thruster_rampup_time,
        use_realistic_physics=True,
        thruster_type="CON",
        thrust_noise_std=physics.thrust_force_noise_percent / 100.0,
        seed=physics.random_seed,
    )
    rng = np.random.default_rng(5)
    raw, filtered = [], []
    time_s = 0.0
    for step in range(steps):
        true = sim.engine.get_state()
        measured = sensors.apply_sensor_noise(true)
        estimate = estimator.update(time_s, measured)
        for state, out in ((measured, raw), (estimate, filtered)):
            out.append(
                [
                    np.linalg.norm(state[0:3] - true[0:3]),
                    np.linalg.norm(state[7:10] - true[7:10]),
                    _angle_deg(state[3:7], true[3:7]),
                    np.linalg.norm(state[10:13] - true[10:13]),
                ]
            )
        if step % 10 == 0:
            command = thrust_scale * rng.uniform(0, 1, 6)
            torque = rng.uniform(-0.005, 0.005, 3)
        thrusters.set_thruster_pattern(command, time_s)
        sim.set_reaction_wheel_torque(torque)
        estimator.record_command(time_s, command, torque)
        for _ in range(round(CONTROL_DT / SIM_DT)):
            thrusters.process_command_queue(time_s, CONTROL_DT, time_s, SIM_DT, sim)
            sim.update_physics(SIM_DT)
            time_s += SIM_DT
    settled = steps // 4
    return (
        np.sqrt(np.mean(np.square(raw[settled:]), axis=0)),
        np.sqrt(np.mean(np.square(filtered[settled:]), axis=0)),
    )


def test_filter_halves_every_measurement_error():
    raw, filtered = _errors(_config())

    assert np.all(filtered < 0.5 * raw), (raw, filtered)


def test_prediction_matches_the_plant_when_nothing_is_random():
    """With exact sensors and actuators, model and plant must agree."""
    _, filtered = _errors(
        _config(
            position_noise_std=0.0,
            velocity_noise_std=0.0,
            angle_noise_std=0.0,
            angular_velocity_noise_std=0.0,
            thrust_force_noise_percent=0.0,
            random_disturbances_enabled=False,
        )
    )

    assert np.all(filtered < 1e-4), filtered


def test_filter_ignores_the_sign_of_the_quaternion():
    estimator = StateEstimator(_config().app_config)
    state = np.zeros(16)
    state[3] = 1.0
    estimator.update(0.0, state)

    flipped = state.copy()
    flipped[3:7] *= -1
    estimate = estimator.update(CONTROL_DT, flipped)

    assert _angle_deg(estimate[3:7], state[3:7]) == pytest.approx(0.0, abs=1e-6)


@pytest.mark.parametrize(
    ("settings", "expected"),
    [
        ({}, True),
        ({"use_state_estimator": False}, False),
        ({"use_realistic_physics": False}, False),
    ],
)
def test_runner_uses_the_filter_only_when_configured(settings, expected):
    class _Controller:
        num_thrusters = 6
        num_rw_axes = 3

    config = _config(**settings)
    runner = MPCRunner(
        _Controller(),
        config=config.app_config,
        state_validator=SimulationStateValidator(app_config=config.app_config),
    )

    assert (runner.state_estimator is not None) is expected
