"""The end-of-run summary must report 3D errors."""

from types import SimpleNamespace

import numpy as np
import pytest

from controller.shared.python.visualization import simulation_visualization as sv


def _manager(monkeypatch, state, reference, endpoint_error):
    monkeypatch.setattr(
        sv,
        "get_path_completion_status",
        lambda _sim: {"endpoint_error": endpoint_error},
    )
    controller = SimpleNamespace(
        satellite=None, simulation_config=None, get_current_state=lambda: state
    )
    manager = sv.SimulationVisualizationManager(controller)
    manager.reference_state = reference
    return manager


def _state(position, quat):
    return np.concatenate([position, quat, np.zeros(6)]).astype(float)


def test_position_error_is_distance_to_path_end(monkeypatch):
    """The reference can stop short of the path end, so it must not hide the error."""
    state = _state([0, 0, 0.068], [1, 0, 0, 0])
    manager = _manager(monkeypatch, state, state.copy(), endpoint_error=0.068)

    assert manager._final_errors()[0] == pytest.approx(0.068)


def test_position_error_without_path_includes_z(monkeypatch):
    state = _state([0, 0, 0.5], [1, 0, 0, 0])
    reference = _state([0, 0, 0], [1, 0, 0, 0])
    manager = _manager(monkeypatch, state, reference, endpoint_error=float("inf"))

    assert manager._final_errors()[0] == pytest.approx(0.5)


def test_attitude_error_is_not_yaw_only(monkeypatch):
    # Same attitude at 90 deg pitch, where yaw alone is singular.
    half = np.sqrt(0.5)
    same = _manager(
        monkeypatch,
        _state([0, 0, 0], [half, -1e-9, half, 1e-9]),
        _state([0, 0, 0], [half, 1e-9, half, -1e-9]),
        endpoint_error=0.0,
    )
    assert same._final_errors()[1] == pytest.approx(0.0, abs=1e-6)

    # A pure 90 deg roll has no yaw component at all.
    rolled = _manager(
        monkeypatch,
        _state([0, 0, 0], [half, half, 0, 0]),
        _state([0, 0, 0], [1, 0, 0, 0]),
        endpoint_error=0.0,
    )
    assert rolled._final_errors()[1] == pytest.approx(np.pi / 2)
