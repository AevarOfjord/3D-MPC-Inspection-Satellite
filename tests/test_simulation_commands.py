"""The commands that launch simulations must be ones the CLI accepts."""

import subprocess
from types import SimpleNamespace

from typer.testing import CliRunner

from controller.cli import app
from controller.configs.paths import MISSIONS_DIR
from controller.shared.python.benchmarks import mpc_quality
from controller.shared.python.simulation import engine


def test_quality_suite_uses_a_valid_cli_command(monkeypatch):
    commands = []

    def fake_run(command, **_kwargs):
        commands.append(command)
        return SimpleNamespace(returncode=0, stdout="", stderr="")

    monkeypatch.setattr(subprocess, "run", fake_run)
    monkeypatch.setattr(mpc_quality, "_resolve_run_dir", lambda *_: None)

    mpc_quality.run_mpc_quality_suite()

    assert commands
    # Drop the interpreter and script; --help stops before anything runs.
    result = CliRunner().invoke(app, [*commands[0][2:], "--help"])
    assert result.exit_code == 0, result.output


def _run_cli_and_capture_simulation(monkeypatch, *args):
    """Run the CLI with the simulation replaced, and return what it was given."""
    created = {}

    class FakeSimulation:
        max_simulation_time = 0.0

        def __init__(self, **kwargs):
            created.update(kwargs)

        def run_simulation(self, **_kwargs):
            pass

        def close(self):
            pass

    monkeypatch.setattr(engine, "SatelliteMPCLinearizedSimulation", FakeSimulation)
    # The CLI sets these for the run; setting them here restores them afterwards.
    for name in ("SATCTRL_RUNNER_MISSION_NAME", "SATCTRL_RUNNER_MISSION_PATH"):
        monkeypatch.setenv(name, "")
    result = CliRunner().invoke(app, ["run", *args])
    assert result.exit_code == 0, result.output
    return created["simulation_config"].mission_state.path_length


def test_auto_flies_the_given_mission(monkeypatch):
    mission = str(MISSIONS_DIR / "StraightLine.json")
    default_path = _run_cli_and_capture_simulation(monkeypatch, "--auto")
    chosen = _run_cli_and_capture_simulation(monkeypatch, "--mission", mission)
    auto = _run_cli_and_capture_simulation(monkeypatch, "--auto", "--mission", mission)
    assert auto == chosen
    assert auto != default_path
