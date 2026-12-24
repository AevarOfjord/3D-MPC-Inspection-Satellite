"""Regression tests for path tracking accuracy and thruster smoothness."""

import numpy as np
import pytest

from controller.configs.simulation_config import SimulationConfig
from controller.shared.python.control_common.mpc_controller import MPCController
from controller.shared.python.simulation.cpp_backend import CppSatelliteSimulator


def _controller(path, mpc=None):
    cfg = SimulationConfig.create_with_overrides({"mpc": mpc or {}})
    controller = MPCController(cfg.app_config)
    controller.set_path(path)
    return controller, cfg


def _state_at(position):
    state = np.zeros(16)
    state[:3] = position
    state[3] = 1.0
    return state


def _fly(controller, cfg, start, steps):
    """Closed loop from rest at start. Returns path lags and thruster commands."""
    sim = CppSatelliteSimulator(app_config=cfg.app_config)
    sim.position = np.array(start, dtype=np.float64)
    limits = np.array(controller.rw_torque_limits)
    lags, commands = [], []
    previous = np.zeros(controller.num_thrusters)
    for _ in range(steps):
        state = np.concatenate(
            [
                sim.position,
                sim.quaternion,
                sim.velocity,
                sim.angular_velocity,
                sim.wheel_speeds,
            ]
        )
        u, info = controller.get_control_action(state, previous)
        assert info["solver_success"]
        wheels, previous = controller.split_control(u)
        sim.set_reaction_wheel_torque(wheels * limits)
        sim.apply_force(list(previous))
        sim.update_physics(controller.dt)
        lags.append(info["path_s"] - info["path_s_proj"])
        commands.append(previous)
    return np.array(lags), np.array(commands)


@pytest.mark.parametrize("offset", [(0.0, 0.0, 0.0), (-2.2, 6.9, 0.0)])
def test_no_thrust_at_rest_on_the_path_end(offset):
    """The terminal cost must not pull the satellite towards the frame origin."""
    end = np.array(offset)
    controller, _ = _controller([tuple(end - [2.0, 0.0, 0.0]), tuple(end)])
    controller.set_runtime_mode("HOLD")
    controller.set_current_path_s(2.0)

    for _ in range(5):
        u, info = controller.get_control_action(_state_at(end))
    _, thrusters = controller.split_control(u)

    assert info["solver_success"]
    assert np.max(thrusters) < 0.01


def test_plan_does_not_depend_on_distance_from_the_origin():
    """The solver must be as accurate far from the frame origin as next to it."""
    first_controls = []
    for offset in (0.0, 50.0):
        start = np.array([0.0, offset, 0.0])
        controller, _ = _controller([tuple(start), tuple(start + [3.0, 0.0, 0.0])])
        u, info = controller.get_control_action(_state_at(start))
        assert info["solver_success"]
        first_controls.append(u)
    np.testing.assert_allclose(first_controls[0], first_controls[1], atol=0.02)


def test_leaving_out_zero_dynamics_entries_does_not_change_the_control():
    """The sparse problem must be the same problem as the dense one."""
    state = _state_at((0.0, 0.05, -0.03))
    state[7:13] = [0.02, 0.01, -0.01, 0.01, -0.02, 0.005]
    path = [(0.0, 0.0, 0.0), (3.0, 0.0, 0.0)]
    sparse, _ = _controller(path)
    dense, _ = _controller(path)
    dense._cpp.set_dynamics_sparsity(
        np.ones((17, 17), dtype=bool), np.ones((17, 10), dtype=bool)
    )
    for _ in range(3):
        u_sparse, info_sparse = sparse.get_control_action(state)
        u_dense, info_dense = dense.get_control_action(state)
        assert info_sparse["solver_success"] and info_dense["solver_success"]
    np.testing.assert_allclose(u_sparse, u_dense, atol=0.02)


def test_first_solves_are_cheap():
    """A cold start must fit in the time limit on slower machines too."""
    controller, _ = _controller([(0.0, 0.0, 0.0), (3.0, 0.0, 0.0)])
    iterations = []
    for _ in range(3):
        _, info = controller.get_control_action(_state_at((0.0, 0.0, 0.0)))
        assert info["solver_success"]
        iterations.append(info["iterations"])
    assert max(iterations) <= 150


def test_reference_waits_for_the_satellite():
    """From rest, the reference must not run ahead of what the thrusters can do."""
    controller, cfg = _controller([(0.0, 0.0, 0.0), (3.0, 0.0, 0.0)])
    lags, _ = _fly(controller, cfg, (0.0, 0.0, 0.0), steps=60)
    assert np.max(np.abs(lags)) < 0.02


def test_smoothness_starts_from_the_applied_command():
    """Q_smooth must hold the first command near the last applied thrust."""
    state = _state_at((0.0, 0.0, 0.0))

    def first_command(previous, coupled):
        controller, _ = _controller(
            [(0.0, 0.0, 0.0), (3.0, 0.0, 0.0)],
            {"enable_delta_u_coupling": coupled, "Q_smooth": 1000.0},
        )
        u, _ = controller.get_control_action(state, previous)
        return controller.split_control(u)[1]

    previous = np.full(6, 0.4)
    np.testing.assert_allclose(first_command(previous, True), previous, atol=0.15)
    assert np.max(first_command(previous, False)) < 0.15


def test_first_solve_starts_from_the_nearest_path_point():
    """A start part-way along the path must not steer back to the path start."""
    controller, _ = _controller([(0.0, 0.0, 0.0), (10.0, 0.0, 0.0)])
    _, info = controller.get_control_action(_state_at((6.0, 0.0, 0.0)))
    assert info["solver_success"]
    assert info["path_s"] == pytest.approx(6.0, abs=0.05)
