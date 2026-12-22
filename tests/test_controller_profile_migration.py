"""Tests for legacy controller_backend -> controller_profile migration."""

from pathlib import Path

import pytest
from pydantic import ValidationError

from controller.configs.simulation_config import SimulationConfig
from controller.registry import REMOVED_CONTROLLER_PROFILES
from controller.shared.python.dashboard.runner_manager import RunnerManager


def test_runner_migrates_legacy_controller_backend_to_profile():
    manager = RunnerManager()
    envelope = manager._normalize_to_envelope(  # noqa: SLF001 - intentional private API test
        {
            "app_config": {
                "mpc_core": {
                    "controller_backend": "v1",
                    "solver_backend": "OSQP",
                },
                "simulation": {"dt": 0.001, "control_dt": 0.05, "max_duration": 0.0},
            }
        }
    )

    app_config = envelope["app_config"]
    mpc_core = app_config["mpc_core"]
    assert mpc_core["controller_profile"] == "cpp_hybrid_rti_osqp"
    assert "controller_backend" not in mpc_core


def test_runner_preset_save_drops_legacy_controller_backend(tmp_path: Path):
    manager = RunnerManager()
    manager._presets_path = tmp_path / "runner_presets.json"  # noqa: SLF001
    saved = manager.save_preset(
        "legacy-backend",
        {
            "app_config": {
                "mpc_core": {
                    "controller_backend": "v2",
                    "solver_backend": "OSQP",
                },
                "simulation": {"dt": 0.001, "control_dt": 0.05, "max_duration": 0.0},
            }
        },
    )

    mpc_core = saved["config"]["app_config"]["mpc_core"]
    assert mpc_core["controller_profile"] == "cpp_hybrid_rti_osqp"
    assert "controller_backend" not in mpc_core


def test_runner_preserves_profile_overrides_on_save(tmp_path: Path):
    manager = RunnerManager()
    manager._presets_path = tmp_path / "runner_presets.json"  # noqa: SLF001

    saved = manager.save_preset(
        "profile-overrides",
        {
            "app_config": {
                "shared": {"parameters": False},
                "mpc_core": {
                    "controller_profile": "cpp_hybrid_rti_osqp",
                    "solver_backend": "OSQP",
                },
                "mpc_profile_overrides": {
                    "cpp_hybrid_rti_osqp": {
                        "base_overrides": {"Q_contour": 4321.0},
                        "profile_specific": {"allow_stale_stage_reuse": False},
                    }
                },
                "simulation": {"dt": 0.001, "control_dt": 0.05, "max_duration": 0.0},
            }
        },
    )

    profile = saved["config"]["app_config"]["mpc_profile_overrides"][
        "cpp_hybrid_rti_osqp"
    ]
    assert profile["base_overrides"]["Q_contour"] == 4321.0
    assert profile["profile_specific"]["allow_stale_stage_reuse"] is False


@pytest.mark.parametrize("profile", sorted(REMOVED_CONTROLLER_PROFILES | {"hybrid"}))
def test_runner_migrates_old_profiles_to_hybrid(profile: str):
    """Presets saved with a removed profile must still load and validate."""
    manager = RunnerManager()
    envelope = manager._normalize_to_envelope(  # noqa: SLF001 - intentional private API test
        {
            "app_config": {
                "mpc_core": {"controller_profile": profile, "solver_backend": "OSQP"},
                "shared": {
                    "parameters": False,
                    "profile_parameter_files": {profile: "old/params.json"},
                },
                "mpc_profile_overrides": {
                    profile: {"base_overrides": {"Q_contour": 4321.0}}
                },
            }
        }
    )
    app_config = envelope["app_config"]
    assert app_config["mpc_core"]["controller_profile"] == "cpp_hybrid_rti_osqp"
    assert profile not in app_config["mpc_profile_overrides"]
    assert profile not in app_config["shared"]["profile_parameter_files"]
    SimulationConfig.create_with_overrides(app_config)


@pytest.mark.parametrize("profile", ["nonlinear", "cpp_nonlinear_rti_osqp"])
def test_direct_runtime_rejects_removed_profile(profile: str):
    with pytest.raises(ValidationError):
        SimulationConfig.create_with_overrides(
            {"mpc_core": {"controller_profile": profile}}
        )
