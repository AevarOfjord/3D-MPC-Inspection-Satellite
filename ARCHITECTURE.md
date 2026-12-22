# Architecture

This document describes the current controller, runtime, and documentation architecture rooted under the top-level `controller/` package.

## 1. Repository Shape

```text
controller/
  factory.py
  registry.py
  configs/
  hybrid/
  shared/
    cpp/
    python/

ui/
tests/
scripts/
docs/
MATH/
```

## 2. Controller Profile

There is one controller. `AppConfig.mpc_core.controller_profile` names it, and the ID is defined in `controller/registry.py`.

| Profile ID | Python entrypoint | Solver family | Main role |
| --- | --- | --- | --- |
| `cpp_hybrid_rti_osqp` | `controller.hybrid.python.controller.HybridMPCController` | RTI-SQP + OSQP | real-time path following |

The registry also handles old names. The `hybrid` alias and the IDs of the five removed profiles are rewritten to `cpp_hybrid_rti_osqp` when the dashboard loads a saved config, and settings stored for a removed profile are dropped with a warning. Building a config directly with a removed ID is an error.

## 3. Baseline and Override Parameters

- `app_config.mpc` is the baseline parameter block.
- `shared.parameters=true` means only the baseline is used.
- `shared.parameters=false` applies overrides on top of it from:
  - `shared.profile_parameter_files.<profile>`
  - `mpc_profile_overrides.<profile>.base_overrides`
  - `mpc_profile_overrides.<profile>.profile_specific`

Overrides are resolved in:

- `controller/shared/python/control_common/parameter_policy.py`
- `controller/shared/python/control_common/profile_params.py`

Every run records signatures of the baseline and effective parameters, so two runs can be checked for matching settings.

## 4. Runtime Flow

1. Config and mission data are loaded through `controller.configs.*` and `controller.shared.python.mission.*`.
2. `controller.factory.create_controller()` checks the profile ID and creates the controller.
3. Shared runtime logic in `controller.shared.python.runtime.*` handles mode switching, fallback behavior, and contract checks.
4. Shared simulation logic in `controller.shared.python.simulation.*` propagates the plant and records telemetry.
5. Dashboard and CLI entrypoints expose the same underlying configuration and runtime stack.

## 5. Native Runtime Pieces

Compiled extensions are loaded through `controller/shared/python/cpp/__init__.py`.

Available modules:

- `_cpp_mpc` for the SQP core that builds and solves the QP (`controller/hybrid/cpp`)
- `_cpp_sim` and `_cpp_physics` for plant propagation and orbital utilities

## 6. UI and API

The UI and backend both preserve the same controller-config shape:

- baseline under `mpc`
- baseline-only switch under `shared.parameters`
- overrides under `mpc_profile_overrides`

The main editor lives in:

- `ui/src/components/MPCSettingsView.tsx`
- `ui/src/components/mpc-settings/`

## 7. Documentation Map

Use these files as the primary references:

- `README.md` for setup and workflow
- `PHYSICS-ENGINE.md` for the runtime plant model
- `MATH/README.md` for the path-following problem
- `MATH/cpp_hybrid_rti_osqp.md` for how the controller solves it
