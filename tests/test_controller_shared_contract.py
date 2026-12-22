"""MPC baseline and effective parameter contract tests."""

import pytest

from controller.configs.simulation_config import SimulationConfig
from controller.factory import create_controller


def test_shared_contract_is_immutable():
    hybrid = create_controller(SimulationConfig.create_default().app_config)
    with pytest.raises(TypeError):
        hybrid.shared_contract.mpc["Q_contour"] = 1.0


def test_effective_contract_changes_only_with_profile_overrides():
    base_cfg = SimulationConfig.create_default().app_config.model_copy(deep=True)
    baseline = create_controller(base_cfg)

    tuned_cfg = base_cfg.model_copy(deep=True)
    tuned_cfg.shared.parameters = False
    tuned_cfg.mpc_profile_overrides.cpp_hybrid_rti_osqp.base_overrides["Q_contour"] = (
        float(tuned_cfg.mpc.Q_contour) + 111.0
    )
    tuned_cfg.mpc_profile_overrides.cpp_hybrid_rti_osqp.profile_specific[
        "allow_stale_stage_reuse"
    ] = False
    tuned = create_controller(tuned_cfg)

    # The baseline is unchanged by overrides.
    assert (
        baseline.get_shared_contract_signature()
        == tuned.get_shared_contract_signature()
    )
    # Effective contract must change when explicit deltas are applied.
    assert (
        baseline.get_effective_contract_signature()
        != tuned.get_effective_contract_signature()
    )
    assert tuned.profile_override_diff["Q_contour"] == pytest.approx(
        float(tuned_cfg.mpc.Q_contour) + 111.0
    )
