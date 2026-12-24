# Orbital Inspector Satellite Control

3D inspection-satellite software for designing, simulating, and evaluating autonomous inspection missions around stationary space objects.

This project continues the same inspection-satellite idea as my master's project on a planar 2D testbed, but moves the problem into full 3D. Instead of authoring paths on a flat floor, the software stack now supports mission design around orbital targets, simulation playback, telemetry, and sweep-based MPC tuning.

The current showcase mission uses a Starlink satellite model as the inspection target. The repo is simulation-first and intended as a public research/demo project rather than as flight software.

## Showcase

Overview of the Mission Studio workspace and authoring tools:

![Studio overview](docs/assets/readme/Studio-overview.png)

Overview of the Viewer workspace and mission playback controls:

![Viewer overview](docs/assets/readme/Viewer-overview.png)

## What This Repo Is

- A local-first mission control and simulation stack for 3D orbital inspection scenarios
- A browser-based Mission Studio for authoring paths, connections, holds, and target-relative inspection geometry
- One real-time MPC controller (RTI-SQP with an OSQP QP solver in C++) and tools to tune and benchmark it
- A telemetry and playback workflow for inspecting solve time, trajectory quality, and actuator behavior
- A research/demo codebase for experimenting with inspection autonomy around stationary orbital targets

## What This Repo Is Not

- Not flight software
- Not a packaged end-user product

## Quick Start

### Requirements

- Python 3.11 (exactly; 3.12 is not supported)
- Node.js 20+
- CMake 3.20+ and a C++ compiler. `make install` gets Ninja for you.

FFmpeg is optional. If it is not on your PATH, the copy that comes with the Python packages is used for run videos.

### Recommended first run

```bash
make install
make ui-build
make run-app
```

Open `http://127.0.0.1:8000`. The install takes about a minute, mostly for the C++ build, and the app works offline once it is built.

### Fly your first mission

1. Open the **Runner** tab, pick `StraightLine`, and press **Run**. The console shows the simulation as it runs, and it takes under a minute.
2. Open the **Viewer** tab and select the run to play it back with its telemetry.
3. Open the **Data** tab to browse the plots, CSV files, and reports that the run saved.

`Starlink`, `Starlink-Scan` and `Starlink-FullScan` are the inspection showcases. They cover more than ten minutes of simulated time, so they take longer.

### From the command line

```bash
.venv311/bin/python -m controller.cli run -m missions/StraightLine.json
```

Add `--auto` to skip all prompts. Without `--mission` it flies a short default path. `--help` lists the other options. Results go to `data/simulation_data/`, the same folder the app reads.

### Useful commands

```bash
make run          # backend + frontend dev servers
make run-app      # backend serving prebuilt ui/dist
make stop         # stop the servers
make sim          # interactive CLI simulation run
make sweep        # 10x10 dt/horizon MPC sweep with saved winners
make test         # backend pytest suite
make test-ui      # frontend unit tests
make test-ui-e2e  # frontend browser tests
make lint         # backend + frontend + docs checks
make help         # everything else, including packaging
```

## Project Highlights

### Mission Studio

The UI includes a Mission Studio for constructing inspection routes around a target object. You can place the inspector, create spiral paths, connect path segments, add holds, and validate the route before execution.

### Simulation and Playback

The backend runs the mission through the satellite dynamics and controller stack, writes simulation artifacts under `data/simulation_data/`, and serves playback data back into the viewer for inspection.

### MPC Controller

The controller profile is `cpp_hybrid_rti_osqp`: CasADi linearizes the dynamics at each horizon stage and a C++ core solves the resulting QP with OSQP. The formulation is documented in [MATH/cpp_hybrid_rti_osqp.md](MATH/cpp_hybrid_rti_osqp.md).

Earlier versions had five more profiles (two OSQP variants, IPOPT, and two acados ones). They were removed and remain in the git history. Saved configs that name one of them load with the hybrid controller, and that profile's own settings are ignored.

### Sweep-Based Tuning

`make sweep` runs a 10x10 grid over controller interval and horizon length, records the results, and saves the best setup when an eligible winner exists.

## Public Demo Caveat

This repository is set up for reproducible local experimentation, but the public demo story is intentionally narrower than the total internal development surface:

- the Starlink mission is a showcase scenario
- the current public framing is inspection of stationary objects
- the repo mixes simulation, controller research, UI tooling, and packaging support

Future work is aimed at extending the inspection problem from stationary targets to moving spacecraft in Earth orbit, where the inspector first has to catch up to the object before carrying out the inspection route.

## Repository Layout

- `controller/` backend package, simulation runtime, the MPC controller, and config models
- `ui/` frontend application and Mission Studio
- `missions/` sample mission payloads including `Starlink-FullScan.json`
- `scripts/` benchmark, packaging, and operational helpers
- `data/assets/model_files/` canonical 3D assets used by the UI and simulation
- `tests/` backend tests
- `MATH/` controller mathematics

## Additional Docs

- [ARCHITECTURE.md](ARCHITECTURE.md)
- [PHYSICS-ENGINE.md](PHYSICS-ENGINE.md)
- [MATH/README.md](MATH/README.md)
- [docs/MIGRATION.md](docs/MIGRATION.md) for old and new mission API endpoints

## Contributing & Policies

- [CONTRIBUTING.md](CONTRIBUTING.md)
- [CODE_OF_CONDUCT.md](CODE_OF_CONDUCT.md)
- [SECURITY.md](SECURITY.md)
