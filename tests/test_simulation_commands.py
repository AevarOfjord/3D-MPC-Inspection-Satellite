"""The commands that launch simulations must be ones the CLI accepts."""

import subprocess
from types import SimpleNamespace

from typer.testing import CliRunner

from controller.cli import app
from controller.shared.python.benchmarks import mpc_quality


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
