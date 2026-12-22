"""A solve that runs out of time must not lose the place on the path."""

import numpy as np
import pytest

from controller.configs.simulation_config import SimulationConfig
from controller.factory import create_controller


def test_failed_solve_keeps_path_position():
    cfg = SimulationConfig.create_default().app_config.model_copy(deep=True)
    cfg.mpc.solver_time_limit = 1e-9  # Every solve times out.
    controller = create_controller(cfg)
    controller.set_path([(0.0, 0.0, 0.0), (5.0, 0.0, 0.0)])
    controller.set_current_path_s(2.0)
    state = np.zeros(16)
    state[0] = 2.0
    state[3] = 1.0

    for _ in range(3):
        _, info = controller.get_control_action(state)
        assert info["solver_fallback"]
        assert controller.s == pytest.approx(2.0)
        assert info["path_s"] == pytest.approx(2.0)
        assert info["path_endpoint_error"] == pytest.approx(3.0, abs=1e-3)
