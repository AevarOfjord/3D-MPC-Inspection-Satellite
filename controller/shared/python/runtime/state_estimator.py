"""Kalman filter that turns noisy measurements into the state the MPC uses.

Prediction runs the nominal plant model (CW orbit, rigid body, wheels) with the
commands already sent, including the known valve delay. It knows nothing about
the actual noise, thrust error or disturbance.

Noise is the same on all three axes, so one 2x2 covariance describes every
translation axis (position, velocity) and one describes every rotation axis
(attitude error, body rate).
"""

from __future__ import annotations

import math
from typing import Any

import numpy as np

from controller.shared.python.simulation.cpp_backend import (
    SimulationEngine,
    create_satellite_params,
)

# Acceleration the model may miss for reasons not in the configuration. Keeps
# the filter from trusting its own prediction too much.
MODEL_ACCEL_STD = 5e-4  # m/s^2
MODEL_ANGULAR_ACCEL_STD = 5e-4  # rad/s^2
# A zero variance would make the filter gain undefined.
MIN_NOISE_STD = 1e-9


class _AxisFilter:
    """Covariance and gain of a (value, rate) pair with both parts measured."""

    def __init__(self, value_std: float, rate_std: float, accel_std: float):
        self._r = np.diag(
            [max(value_std, MIN_NOISE_STD) ** 2, max(rate_std, MIN_NOISE_STD) ** 2]
        )
        self._accel_var = accel_std**2
        self._p = self._r.copy()

    def gain(self, dt: float) -> np.ndarray:
        """Advance the covariance by dt, include one measurement, return the gain."""
        f = np.array([[1.0, dt], [0.0, 1.0]])
        g = np.array([0.5 * dt * dt, dt])
        prior = f @ self._p @ f.T + self._accel_var * np.outer(g, g)
        gain = prior @ np.linalg.inv(prior + self._r)
        self._p = (np.eye(2) - gain) @ prior
        return gain


def _quat_multiply(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Hamilton product, scalar first."""
    vector = a[0] * b[1:] + b[0] * a[1:] + np.cross(a[1:], b[1:])
    return np.array([a[0] * b[0] - a[1:] @ b[1:], *vector])


def _rotation_between(start: np.ndarray, end: np.ndarray) -> np.ndarray:
    """Small rotation vector, in the body frame of `start`, that leads to `end`."""
    inverse = start * np.array([1.0, -1.0, -1.0, -1.0])
    delta = _quat_multiply(inverse, end)
    # q and -q are the same attitude; take the short way round.
    return 2.0 * math.copysign(1.0, delta[0]) * delta[1:]


class StateEstimator:
    """Estimate [position, quaternion, velocity, body rate, wheel speeds]."""

    def __init__(self, app_config: Any):
        physics = app_config.physics
        params = create_satellite_params(app_config)
        self._engine = SimulationEngine(
            params,
            params.orbital_mean_motion,
            params.orbital_mu,
            params.orbital_radius,
            False,
        )
        # A linear ramp has the same impulse as a step halfway through it.
        self._delay = physics.thruster_valve_delay + 0.5 * physics.thruster_rampup_time

        thrust_error = physics.thrust_force_noise_percent / 100.0
        forces = np.array(params.thruster_forces)
        arms = [
            np.linalg.norm(np.cross(position - params.com_offset, direction))
            for position, direction in zip(
                params.thruster_positions, params.thruster_directions, strict=True
            )
        ]
        disturbed = float(physics.random_disturbances_enabled)
        accel_std = math.hypot(
            thrust_error * forces.max() / params.mass,
            disturbed * physics.disturbance_force_std / params.mass,
            MODEL_ACCEL_STD,
        )
        inertia = float(np.min(params.inertia))
        angular_accel_std = math.hypot(
            thrust_error * float(np.max(forces * arms)) / inertia,
            disturbed * physics.disturbance_torque_std / inertia,
            MODEL_ANGULAR_ACCEL_STD,
        )
        self._translation = _AxisFilter(
            physics.position_noise_std, physics.velocity_noise_std, accel_std
        )
        # The configured angle is about one random axis, so each axis sees a third
        # of its variance.
        self._rotation = _AxisFilter(
            physics.angle_noise_std / math.sqrt(3.0),
            physics.angular_velocity_noise_std,
            angular_accel_std,
        )

        self._state: np.ndarray | None = None
        self._time = 0.0
        # (time the thrust changes, levels), oldest first
        self._thrust_changes: list[tuple[float, np.ndarray]] = []
        self._thrust = np.zeros(params.num_thrusters)
        self._wheel_torque = np.zeros(3)

    def record_command(
        self, time_s: float, thrusters: np.ndarray, wheel_torque: np.ndarray
    ) -> None:
        """Store the command sent at time_s: levels [0-1] and wheel torque [N·m]."""
        self._thrust_changes.append((time_s + self._delay, np.array(thrusters)))
        self._wheel_torque = np.zeros(3)
        used = min(3, len(wheel_torque))
        self._wheel_torque[:used] = wheel_torque[:used]

    def update(self, time_s: float, measured: np.ndarray) -> np.ndarray:
        """Return the estimate at time_s, given a 16-element measurement."""
        measured = np.asarray(measured, dtype=float)
        dt = time_s - self._time
        if self._state is None or dt <= 0.0:
            self._state = measured.copy()
            self._time = time_s
            return self._state.copy()

        state = self._predict(time_s)

        gain = self._translation.gain(dt)
        error = np.stack([measured[0:3] - state[0:3], measured[7:10] - state[7:10]])
        position_fix, velocity_fix = gain @ error
        state[0:3] += position_fix
        state[7:10] += velocity_fix

        gain = self._rotation.gain(dt)
        error = np.stack(
            [
                _rotation_between(state[3:7], measured[3:7]),
                measured[10:13] - state[10:13],
            ]
        )
        attitude_fix, rate_fix = gain @ error
        quat = _quat_multiply(state[3:7], np.array([1.0, *(0.5 * attitude_fix)]))
        state[3:7] = quat / np.linalg.norm(quat)
        state[10:13] += rate_fix

        state[13:16] = measured[13:16]  # Wheel speeds carry no noise.
        self._state = state
        return state.copy()

    def _predict(self, time_s: float) -> np.ndarray:
        """Run the nominal model from the last estimate to time_s."""
        self._engine.reset(self._state)
        while self._time < time_s:
            while self._thrust_changes and self._thrust_changes[0][0] <= self._time:
                self._thrust = self._thrust_changes.pop(0)[1]
            end = time_s
            if self._thrust_changes:
                end = min(end, self._thrust_changes[0][0])
            self._engine.step(end - self._time, self._thrust, self._wheel_torque)
            self._time = end
        return np.array(self._engine.get_state())
