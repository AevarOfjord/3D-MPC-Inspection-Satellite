# Controller Mathematics

This folder describes the satellite path-following problem and how the controller solves it. It is written from the implementation in `controller/`.

Files:

- [cpp_hybrid_rti_osqp.md](./cpp_hybrid_rti_osqp.md)

## Shared Path-Following Optimal Control Problem

The controller solves one guidance and control task: push an inspection satellite along a prescribed spatial path while keeping translational, rotational, and actuator behavior well behaved.

At the conceptual level, the finite-horizon problem is

```text
min_{x_0,...,x_N, u_0,...,u_{N-1}}  sum_{k=0}^{N-1} ell_k(x_k, u_k; ref_k) + ell_N(x_N; ref_N)
```

subject to

```text
x_{k+1} = f_d(x_k, u_k),    k = 0,...,N-1
x_0 = x_meas
u_k in U,   x_k in X
```

where the path reference depends on the virtual path coordinate `s` carried inside the state.

## Common Notation

State:

```text
x = [p, q, v, omega, omega_rw, s]
```

with

- `p in R^3`: satellite position in the LVLH/inertial working frame
- `q in R^4`: scalar-first quaternion `[q_w, q_x, q_y, q_z]`
- `v in R^3`: translational velocity
- `omega in R^3`: body angular velocity
- `omega_rw in R^3`: reaction-wheel speeds
- `s in R`: virtual path progress coordinate

Control:

```text
u = [tau_rw, u_thr, v_s]
```

with

- `tau_rw`: reaction-wheel torque commands
- `u_thr`: thruster commands or duty cycles
- `v_s`: virtual path-speed command

Path reference:

```text
p_ref(s), t_ref(s), q_ref(s)
```

with

- `p_ref(s)`: reference point on the path
- `t_ref(s)`: unit tangent to the path
- `q_ref(s)`: reference attitude, primarily built by aligning body `+X` with the tangent

## Shared Dynamics Summary

The shared symbolic dynamics are defined in [`controller/shared/python/control_common/codegen/satellite_dynamics.py`](../controller/shared/python/control_common/codegen/satellite_dynamics.py).

### Translational Dynamics

The common model uses Clohessy-Wiltshire relative-orbit dynamics:

```text
a_grav =
[ 3 n^2 x + 2 n v_y,
 -2 n v_x,
 -n^2 z ]
```

where `n = sqrt(mu / R^3)` is the orbital mean motion.

Thruster forces are accumulated in the body frame, rotated into the world frame through the quaternion, and divided by mass.

### Quaternion Kinematics

The quaternion dynamics are

```text
q_dot = 0.5 Xi(q) omega
```

with `Xi(q)` in scalar-first convention.

### Rotational Dynamics with Reaction Wheels

The rigid-body rotational dynamics include reaction-wheel angular momentum:

```text
I omega_dot + omega x (I omega + h_rw) = tau_thr + tau_rw
```

and the wheel-speed dynamics are driven by the wheel torques.

### Progress-State Update

The augmented progress state advances through the virtual path-speed input:

```text
s_{k+1} = s_k + dt * v_s,k
```

This is the mechanism that lets the optimizer decide how aggressively to move along the path while still tracking the geometric path itself.

## Shared Objective Summary

The full symbolic cost library lives in [`controller/shared/python/control_common/codegen/cost_functions.py`](../controller/shared/python/control_common/codegen/cost_functions.py). Across the controller family, the intended cost ingredients are:

- Contouring error: penalize cross-track displacement from the path
- Lag error: penalize along-track mismatch relative to the path parameterization
- Progress tracking: regulate `v_s` toward the desired path speed
- Progress reward: optionally bias forward motion
- Velocity alignment: keep velocity aligned with the path tangent
- Attitude tracking: align the spacecraft attitude with the path-based reference
- Angular-rate damping: suppress excessive body rotation
- Control effort: penalize wheel torque and thruster effort
- Smoothness: penalize control increments
- Thruster-pair penalty: discourage wasteful co-firing of opposing thrusters
- Fuel bias: linear penalty on thruster usage
- Terminal terms: endpoint position, progress, attitude, velocity, angular-rate, and optionally DARE-style terminal shaping

## How the Implementation Differs From This Problem

The controller solves a sparse quadratic program built from affine discrete dynamics. It does not solve the full nonlinear program directly.

In the C++ runtime, contouring and lag are collapsed into a combined position quadratic around `p_ref(s)`, linearised in `s`, progress anchoring is handled through `s`, control-horizon tying is explicit, and terminal DARE shaping can be added. This is not identical to the most general symbolic MPCC cost expression.
