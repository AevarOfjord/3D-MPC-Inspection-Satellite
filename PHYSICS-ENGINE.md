# Physics Engine Mathematics (Code-Accurate)

This document describes the physics that is currently implemented in:

- `controller/shared/cpp/sim/simulation_engine.cpp`
- `controller/shared/cpp/sim/orbital_dynamics.cpp`
- `controller/shared/python/runtime/thruster_manager.py`
- `controller/shared/python/simulation/cpp_backend.py`

It is intentionally implementation-specific.

## 1. Runtime Physics Path

The runtime plant is the C++ simulation engine (`cpp._cpp_sim`), wrapped by `CppSatelliteSimulator`.

- Python computes actuator commands.
- `ThrusterManager` converts commanded thruster pattern to actual per-thruster output.
- C++ `SimulationEngine` propagates the 16-state plant with RK4.

`controller/shared/python/physics/orbital_dynamics.py` is not the active runtime integrator path for this engine.

## 2. State and Inputs

The propagated C++ state is:

```text
x = [r(3), q(4), v(3), w(3), wr(3)]
  = [x,y,z, qw,qx,qy,qz, vx,vy,vz, wx,wy,wz, wrx,wry,wrz]
```

- `r`: relative position
- `q`: quaternion, scalar-first `[w,x,y,z]`
- `v`: relative velocity
- `w`: body angular velocity
- `wr`: reaction-wheel speeds (3 channels in plant state)

Step inputs:

- `thruster_cmds[i]` (one value per configured thruster, typically in `[0,1]`)
- `rw_torques[i]` (N.m, only first 3 channels used by plant torque/speed equations)

## 3. Continuous-Time Dynamics

## 3.1 Kinematics

```text
r_dot = v
```

Quaternion derivative (scalar-first convention):

```text
qw_dot = -0.5*(qx*wx + qy*wy + qz*wz)
qx_dot =  0.5*(qw*wx + qy*wz - qz*wy)
qy_dot =  0.5*(qw*wy - qx*wz + qz*wx)
qz_dot =  0.5*(qw*wz + qx*wy - qy*wx)
```

## 3.2 Translation

```text
v_dot = a_gravity + a_thrust
```

Body-frame thruster force sum:

```text
F_body = sum_i (d_i * F_i * u_i)
```

Rotate to inertial/relative frame:

```text
F_world = R(q) * F_body
a_thrust = F_world / m
```

where:

- `d_i`: configured thruster direction vector
- `F_i`: configured max force
- `u_i`: actual thruster output level from `ThrusterManager`

## 3.3 Rotation

Thruster torque:

```text
tau_thr = sum_i (r_i - r_com) x (d_i * F_i * u_i)
```

Reaction torque from wheels (plant implementation):

```text
tau_body(i) += -rw_torques(i),  i = 0..min(2, rw_torques.size-1)
```

Rigid-body angular dynamics:

```text
I w_dot + w x (I w + h_rw) = tau_body
w_dot = I^{-1}(tau_body - w x (I w + h_rw))
```

where `h_rw,i = I_rw,i * wr,i` is the wheel momentum about body axis `i`,

with diagonal inertia from config.

## 3.4 Wheel-Speed Dynamics (Plant)

For plant state indices `13..15`:

```text
wr_dot,i = rw_torque(i) / I_rw,i
```

Implementation details:

- Computed for `i=0,1,2` only.
- If configured `rw_inertia[i]` is missing or too small, fallback inertia `1e-3` is used.

## 4. Gravity Models

`SimulationEngine` supports two gravity modes. Both use the rotating LVLH frame (`x` radial, `y` along-track, `z` cross-track) that the MPC predicts in, so CW is the linearization of the two-body mode. The target is on a circular orbit.

## 4.1 Two-body relative motion (`use_nonlinear = true`)

Absolute gravity:

```text
a(r) = -mu * r / |r|^3
```

Relative acceleration, with the target fixed at `r_target = [R, 0, 0]`:

```text
a_diff = a(r_target + r_rel) - a(r_target)
ax = a_diff,x + 2 n vy + n^2 x
ay = a_diff,y - 2 n vx + n^2 y
az = a_diff,z
```

## 4.2 CW/Hill (`use_nonlinear = false`)

```text
ax =  3 n^2 x + 2 n vy
ay = -2 n vx
az = -n^2 z
```

## 4.3 Default runtime setting

`CppSatelliteSimulator` passes `physics.use_two_body_gravity`, `mu`, the target radius, and the mean motion to the engine:

- `use_two_body_gravity` defaults to `true` (two-body mode),
- missions loaded through `runtime_loader.py` set it to `false` (CW mode),
- the orbit comes from `OrbitalConfig`, which the MPC also uses.

## 5. Numerical Integration

The C++ engine uses fixed-step RK4:

```text
k1 = f(x_k)
k2 = f(x_k + dt/2 * k1)
k3 = f(x_k + dt/2 * k2)
k4 = f(x_k + dt   * k3)
x_{k+1} = x_k + dt/6 * (k1 + 2k2 + 2k3 + k4)
```

Quaternion normalization is applied at:

- intermediate RK states (`s2`, `s3`, `s4`),
- final updated state.

## 6. Thruster Command-to-Output Model (`ThrusterManager`)

## 6.1 PWM mode (`thruster_type == "PWM"`)

Within each control interval `T_ctrl`, duty command `d` is converted to a binary pulse:

```text
T_pulse_raw = d * T_ctrl
steps = round(T_pulse_raw / dt_sim)
T_pulse = steps * dt_sim
```

If `d > 0.01` and `steps == 0`, one minimum physics step is enforced.

Binary on/off then passes through valve-delay and optional ramp-up logic:

```text
t_open_valve  = t_open_cmd  + VALVE_DELAY
t_close_valve = t_close_cmd + VALVE_DELAY
```

When valve has opened:

```text
output = min(1, (t - t_open_valve)/THRUST_RAMPUP_TIME)   (if realistic physics and ramp > 0)
output = 1                                                (otherwise)
```

## 6.2 Continuous mode (`thruster_type == "CON"`)

With realistic physics (the default), each command takes effect `VALVE_DELAY` after it is sent, and the output then moves toward it by at most `dt_sim / THRUST_RAMPUP_TIME` per step. Without it, the output equals the command.

## 6.3 Realistic effects and their defaults

`physics.use_realistic_physics` (default `true`) turns on everything in this table. `physics.random_disturbances_enabled` can turn off the disturbance alone.

| Effect | Default | Model |
|---|---|---|
| Position / velocity noise | 2 mm / 1 mm/s std | Independent per control step, on the state the MPC sees |
| Attitude / rate noise | 0.05 deg / 0.01 deg/s std | Independent per control step, on the state the MPC sees |
| Thruster delay / ramp-up | 40 ms / 10 ms | On actual thrust |
| Thrust error | 2 % std | Per thruster, redrawn for each command |
| Disturbance force / torque | 0.1 mN / 0.01 mN*m std | First-order Gauss-Markov, 60 s correlation time |

The MPC model includes none of these directly. The values are engineering estimates, not measurements of specific hardware.

### State estimator

With realistic physics, `controller/shared/python/runtime/state_estimator.py` filters every measurement before the MPC sees it. It is an error-state Kalman filter over position, velocity, attitude and body rate:

- It predicts with the nominal plant model and the commands already sent, including the known valve delay (plus half the ramp-up time).
- It corrects the prediction with the noisy measurement, using the configured noise levels to set the gain.
- Wheel speeds pass through, because no noise is modelled on them.

The filter only smooths what the MPC receives. Mission progress, completion checks and logs still use the true state. Set `physics.use_state_estimator` to `false` to feed raw measurements to the MPC.

`physics.random_seed` (default `0`) makes runs repeatable, so controllers can be compared on the same noise. Set it to `null` for new values each run. `scripts/configs/thesis_fairness_baseline.json` turns all of these effects off.

## 7. Stack Consistency

- MPC/controller computes commanded actuators.
- `ThrusterManager` computes actual per-thruster output.
- `CppSatelliteSimulator` writes those levels into C++ engine commands.
- `SimulationEngine` computes force/torque from configured geometry and propagates state with RK4.

## 8. Important Implementation Limits

- Attitude kinematics neglect the LVLH frame rate (about 0.065 deg/s in LEO), in both the plant and the MPC.
- Plant state is fixed to 16 elements with 3 wheel-speed states.
- Plant torque reaction currently uses first 3 RW torque channels directly in body XYZ (no arbitrary RW-axis projection in simulation engine).
- MPC linearization/controller may model richer RW geometry, but simulation plant follows the implementation above.
