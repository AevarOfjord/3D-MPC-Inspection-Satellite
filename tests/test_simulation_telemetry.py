"""Playback telemetry must stay small and readable for long or unfinished runs."""

from fastapi import FastAPI
from fastapi.testclient import TestClient

from controller.shared.python.dashboard.routes import simulations

COLUMNS = ["Time", "Current_X", "Reference_X", "Current_QW", "Reference_QW"]


def _client(tmp_path, monkeypatch, rows: int, tail: str = "") -> TestClient:
    run_dir = tmp_path / "run"
    run_dir.mkdir()
    lines = [",".join(COLUMNS)]
    lines += [f"{i * 0.001},{i},{i},1,1" for i in range(rows)]
    (run_dir / "physics_data.csv").write_text("\n".join(lines) + "\n" + tail)
    monkeypatch.setattr(simulations, "_data_dir", tmp_path)
    app = FastAPI()
    app.include_router(simulations.router)
    return TestClient(app)


def test_max_samples_limits_a_long_run(tmp_path, monkeypatch):
    client = _client(tmp_path, monkeypatch, rows=1000)

    body = client.get("/simulations/run/telemetry?max_samples=100").json()

    assert len(body["telemetry"]) == 100
    assert [s["position"][0] for s in body["telemetry"][:3]] == [0.0, 10.0, 20.0]


def test_every_row_is_kept_by_default(tmp_path, monkeypatch):
    client = _client(tmp_path, monkeypatch, rows=120)

    body = client.get("/simulations/run/telemetry").json()

    assert len(body["telemetry"]) == 120


def test_half_written_last_row_is_ignored(tmp_path, monkeypatch):
    client = _client(tmp_path, monkeypatch, rows=5, tail="0.005,5")

    body = client.get("/simulations/run/telemetry").json()

    assert len(body["telemetry"]) == 5
