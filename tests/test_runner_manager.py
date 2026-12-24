"""The web app's Run button: start, stream output, finish, stop."""

import asyncio

import pytest
from fastapi.testclient import TestClient

from controller.shared.python.dashboard import runner_manager as runner_module
from controller.shared.python.dashboard.app import app
from controller.shared.python.dashboard.runner_manager import (
    RunnerManager,
    SimulationAlreadyRunningError,
)

MISSION = "StraightLine.json"


class FakeWebSocket:
    def __init__(self):
        self.text = ""

    async def accept(self):
        pass

    async def send_text(self, text):
        self.text += text

    async def wait_for(self, expected, timeout=15.0):
        async def poll():
            while expected not in self.text:
                await asyncio.sleep(0.02)

        await asyncio.wait_for(poll(), timeout)


@pytest.fixture
def use_script(tmp_path, monkeypatch):
    """Swap the simulation for a short script."""

    def _use(body):
        script = tmp_path / "run_simulation.py"
        script.write_text(body, encoding="utf-8")
        monkeypatch.setattr(runner_module, "SIMULATION_SCRIPT", script)

    return _use


async def _connected_manager():
    manager = RunnerManager()
    socket = FakeWebSocket()
    await manager.connect(socket)
    return manager, socket


def test_run_streams_output_until_it_finishes(use_script):
    use_script(
        "import sys\nprint('ARGS', *sys.argv[1:])\nprint('on stderr', file=sys.stderr)\n"
    )

    async def scenario():
        manager, socket = await _connected_manager()
        await manager.start_simulation(MISSION)
        await socket.wait_for("Simulation finished with return code 0")
        await socket.wait_for("on stderr")
        await socket.wait_for("ARGS run --mission")
        assert MISSION in socket.text
        assert "Error starting simulation" not in socket.text

    asyncio.run(scenario())


def test_run_without_a_mission_does_not_wait_for_input(use_script):
    use_script("import sys\nprint('ARGS', *sys.argv[1:])\n")

    async def scenario():
        manager, socket = await _connected_manager()
        await manager.start_simulation()
        await socket.wait_for("ARGS run --auto")
        await socket.wait_for("Simulation finished")

    asyncio.run(scenario())


def test_stop_ends_the_process_and_second_start_is_refused(use_script):
    use_script("import time\nprint('ready', flush=True)\ntime.sleep(60)\n")

    async def scenario():
        manager, socket = await _connected_manager()
        await manager.start_simulation(MISSION)
        await socket.wait_for("ready")
        with pytest.raises(SimulationAlreadyRunningError):
            await manager.start_simulation(MISSION)
        await manager.stop_simulation()
        assert manager.process.returncode is not None
        assert "Simulation stopped by user" in socket.text

    asyncio.run(scenario())


def test_start_route_reports_an_unknown_mission():
    response = TestClient(app).post(
        "/runner/start", json={"mission_name": "no-such-mission.json"}
    )
    assert response.status_code == 404
