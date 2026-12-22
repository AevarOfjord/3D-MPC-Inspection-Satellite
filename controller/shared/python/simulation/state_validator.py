"""
Simulation State Validation Module

Centralized state validation, bounds checking, and tolerance verification for simulations.
Provides consistent validation logic across the simulation system.

Validation capabilities:
- State vector format and dimension checking
- Target reached verification with configurable tolerances
- Position, angle, and velocity tolerance checking
- State bounds validation (workspace limits, velocity limits)
- Physical constraint validation (NaN/Inf detection)

Utility functions:
- Angle normalization to [-π, π] range
- Shortest-path angle difference calculation
- Sensor noise simulation for realistic testing
- State component extraction and validation

Key features:
- Configurable tolerance levels for different mission phases
- Separate position and orientation tolerance checking
- Velocity stabilization verification
- Physical plausibility checks
- Integration with navigation_utils for consistency
"""

import math
from typing import Any

import numpy as np

from controller.configs.constants import Constants
from controller.configs.models import AppConfig
from controller.configs.simulation_config import SimulationConfig
from controller.shared.python.utils.navigation_utils import (
    angle_difference as _angle_difference,
)
from controller.shared.python.utils.navigation_utils import (
    normalize_angle as _normalize_angle,
)
from controller.shared.python.utils.seeding import make_rng


class SimulationStateValidator:
    """
    Validates and checks satellite state vectors for simulation.

    This class centralizes all state validation logic for the simulation system.
    """

    def __init__(
        self,
        position_tolerance: float = 0.05,
        angle_tolerance: float = 0.05,
        velocity_tolerance: float = 0.01,
        angular_velocity_tolerance: float = 0.01,
        position_hold_exit_tolerance: float | None = None,
        angle_hold_exit_tolerance: float | None = None,
        velocity_hold_exit_tolerance: float | None = None,
        angular_velocity_hold_exit_tolerance: float | None = None,
        position_bounds: float | None = None,
        max_velocity: float | None = None,
        max_angular_velocity: float | None = None,
        app_config: AppConfig | None = None,
    ):
        """
        Initialize state validator with tolerances and bounds.

        Args:
            position_tolerance: Position error tolerance in meters
            angle_tolerance: Angle error tolerance in radians
            velocity_tolerance: Velocity error tolerance in m/s
            angular_velocity_tolerance: Angular velocity tolerance in rad/s
            position_bounds: Maximum position value (default: from app_config or Config)
            max_velocity: Maximum linear velocity (default: from app_config or Config)
            max_angular_velocity: Maximum angular velocity (default: from app_config or Config)
            app_config: Optional AppConfig for accessing MPC parameters (v3.0.0)
        """
        self.position_tolerance = position_tolerance
        self.angle_tolerance = angle_tolerance
        self.velocity_tolerance = velocity_tolerance
        self.angular_velocity_tolerance = angular_velocity_tolerance
        self.position_hold_exit_tolerance = max(
            float(self.position_tolerance),
            float(
                position_hold_exit_tolerance
                if position_hold_exit_tolerance is not None
                else 0.12
            ),
        )
        self.angle_hold_exit_tolerance = max(
            float(self.angle_tolerance),
            float(
                angle_hold_exit_tolerance
                if angle_hold_exit_tolerance is not None
                else np.deg2rad(2.5)
            ),
        )
        self.velocity_hold_exit_tolerance = max(
            float(self.velocity_tolerance),
            float(
                velocity_hold_exit_tolerance
                if velocity_hold_exit_tolerance is not None
                else 0.06
            ),
        )
        self.angular_velocity_hold_exit_tolerance = max(
            float(self.angular_velocity_tolerance),
            float(
                angular_velocity_hold_exit_tolerance
                if angular_velocity_hold_exit_tolerance is not None
                else np.deg2rad(2.5)
            ),
        )
        self.app_config = app_config

        if position_bounds is None:
            self.position_bounds = 5.0
        else:
            self.position_bounds = position_bounds

        if max_velocity is None:
            self.max_velocity = 1.0
        else:
            self.max_velocity = max_velocity

        if max_angular_velocity is None:
            self.max_angular_velocity = np.pi
        else:
            self.max_angular_velocity = max_angular_velocity

    def validate_state_format(self, state: np.ndarray) -> bool:
        """
        Validate that state vector has correct format.

        Expected format: [x, y, z, qw, qx, qy, qz, vx, vy, vz, wx, wy, wz, (wrx, wry, wrz)]
        Can be 13 (legacy) or 16 (with reaction wheels) elements.

        Args:
            state: State vector to validate

        Returns:
            True if state format is valid

        Raises:
            ValueError: If state format is invalid
        """
        if not isinstance(state, np.ndarray):
            raise ValueError(f"State must be numpy array, got {type(state)}")

        if state.shape != (13,) and state.shape != (16,):
            raise ValueError(f"State must have shape (13,) or (16,), got {state.shape}")

        if not np.all(np.isfinite(state)):
            raise ValueError(f"State contains non-finite values: {state}")

        return True

    def check_position_bounds(self, position: np.ndarray) -> tuple[bool, str | None]:
        """
        Check if position is within bounds.

        Args:
            position: Position vector [x, y]

        Returns:
            Tuple of (is_valid, error_message)
        """
        if abs(position[0]) > self.position_bounds:
            return (
                False,
                f"X position {position[0]:.3f} exceeds bounds ±{self.position_bounds}",
            )

        if abs(position[1]) > self.position_bounds:
            return (
                False,
                f"Y position {position[1]:.3f} exceeds bounds ±{self.position_bounds}",
            )

        if len(position) > 2 and abs(position[2]) > self.position_bounds:
            return (
                False,
                f"Z position {position[2]:.3f} exceeds bounds ±{self.position_bounds}",
            )

        return True, None

    def check_velocity_bounds(self, velocity: np.ndarray) -> tuple[bool, str | None]:
        """
        Check if velocity is within bounds.

        Args:
            velocity: Velocity vector [vx, vy]

        Returns:
            Tuple of (is_valid, error_message)
        """
        vel_magnitude = np.linalg.norm(velocity)

        if vel_magnitude > self.max_velocity:
            return (
                False,
                f"Velocity magnitude {vel_magnitude:.3f} exceeds max {self.max_velocity}",
            )

        return True, None

    def check_angular_velocity_bounds(
        self, angular_velocity: float
    ) -> tuple[bool, str | None]:
        """
        Check if angular velocity is within bounds.

        Args:
            angular_velocity: Angular velocity in rad/s

        Returns:
            Tuple of (is_valid, error_message)
        """
        if abs(angular_velocity) > self.max_angular_velocity:
            return (
                False,
                f"Angular velocity {angular_velocity:.3f} exceeds max {self.max_angular_velocity}",
            )

        return True, None

    def check_all_bounds(self, state: np.ndarray) -> tuple[bool, list]:
        """
        Check all state bounds.

        Args:
            state: State vector [pos(3), quat(4), vel(3), w(3)]

        Returns:
            Tuple of (all_valid, list_of_errors)
        """
        errors = []

        # Check position
        pos_valid, pos_error = self.check_position_bounds(state[:3])
        if not pos_valid:
            errors.append(pos_error)

        # Check velocity
        vel_valid, vel_error = self.check_velocity_bounds(state[7:10])
        if not vel_valid:
            errors.append(vel_error)

        # Check angular velocity (norm of vector)
        ang_vel_mag = np.linalg.norm(state[10:13])
        angvel_valid, angvel_error = self.check_angular_velocity_bounds(ang_vel_mag)
        if not angvel_valid:
            errors.append(angvel_error)

        return len(errors) == 0, errors

    def normalize_angle(self, angle: float) -> float:
        """Normalize angle to [-pi, pi] range."""
        return _normalize_angle(angle)

    def angle_difference(self, reference_angle: float, current_angle: float) -> float:
        """Compute shortest angular difference between reference and current."""
        return _angle_difference(reference_angle, current_angle)

    def check_reference_reached(
        self, current_state: np.ndarray, reference_state: np.ndarray
    ) -> bool:
        """
        Check if satellite has reached the reference within tolerances.

        Args:
            current_state: Current state [pos(3), quat(4), vel(3), w(3)]
            reference_state: Reference state [pos(3), quat(4), vel(3), w(3)]

        Returns:
            True if reference reached within all tolerances
        """
        # Position error (3D)
        pos_error = np.linalg.norm(current_state[:3] - reference_state[:3])
        if pos_error > self.position_tolerance:
            return False

        # Velocity error (3D)
        vel_error = np.linalg.norm(current_state[7:10] - reference_state[7:10])
        if vel_error > self.velocity_tolerance:
            return False

        # Angle error (Quaternion dot prod)
        q1 = current_state[3:7]
        q2 = reference_state[3:7]
        dot = np.abs(np.dot(q1, q2))
        dot = min(1.0, max(-1.0, dot))
        ang_error = 2.0 * np.arccos(dot)

        if ang_error > self.angle_tolerance:
            return False

        # Angular velocity error (3D)
        angvel_error = np.linalg.norm(current_state[10:13] - reference_state[10:13])
        if angvel_error > self.angular_velocity_tolerance:
            return False

        return True

    def compute_state_errors(
        self, current_state: np.ndarray, reference_state: np.ndarray
    ) -> dict[str, float]:
        """
        Compute all state errors.

        Args:
            current_state: Current state [pos(3), quat(4), vel(3), w(3)]
            reference_state: Reference state [pos(3), quat(4), vel(3), w(3)]

        Returns:
            Dictionary with error values
        """
        pos_error = np.linalg.norm(current_state[:3] - reference_state[:3])
        vel_error = np.linalg.norm(current_state[7:10] - reference_state[7:10])

        q1 = current_state[3:7]
        q2 = reference_state[3:7]
        # dot product ensures shortest path
        dot = np.abs(np.dot(q1, q2))
        dot = min(1.0, max(-1.0, dot))
        ang_error = 2.0 * np.arccos(dot)

        angvel_error = np.linalg.norm(current_state[10:13] - reference_state[10:13])

        return {
            "position_error": float(pos_error),
            "velocity_error": float(vel_error),
            "angle_error": float(ang_error),
            "angular_velocity_error": float(angvel_error),
            "position_error_x": float(current_state[0] - reference_state[0]),
            "position_error_y": float(current_state[1] - reference_state[1]),
            "position_error_z": float(current_state[2] - reference_state[2]),
        }

    def check_within_tolerances(
        self,
        current_state: np.ndarray,
        reference_state: np.ndarray,
        *,
        hysteresis_mode: str = "enter",
    ) -> dict[str, bool]:
        """
        Check which state components are within tolerance.

        Args:
            current_state: Current state [pos(3), quat(4), vel(3), w(3)]
            reference_state: Reference state [pos(3), quat(4), vel(3), w(3)]

        Returns:
            Dictionary indicating which components are within tolerance
        """
        errors = self.compute_state_errors(current_state, reference_state)
        mode = str(hysteresis_mode or "enter").strip().lower()
        use_hold_exit = mode in {"hold", "exit", "maintain"}
        position_threshold = (
            self.position_hold_exit_tolerance
            if use_hold_exit
            else self.position_tolerance
        )
        velocity_threshold = (
            self.velocity_hold_exit_tolerance
            if use_hold_exit
            else self.velocity_tolerance
        )
        angle_threshold = (
            self.angle_hold_exit_tolerance if use_hold_exit else self.angle_tolerance
        )
        angular_velocity_threshold = (
            self.angular_velocity_hold_exit_tolerance
            if use_hold_exit
            else self.angular_velocity_tolerance
        )

        return {
            "position": errors["position_error"] <= position_threshold,
            "velocity": errors["velocity_error"] <= velocity_threshold,
            "angle": errors["angle_error"] <= angle_threshold,
            "angular_velocity": errors["angular_velocity_error"]
            <= angular_velocity_threshold,
        }

    def apply_sensor_noise(
        self,
        true_state: np.ndarray,
        use_realistic_physics: bool | None = None,
    ) -> np.ndarray:
        """
        Add realistic sensor noise to state measurements.

        Models OptiTrack measurement uncertainty and velocity estimation errors.

        Args:
            true_state: True state [pos(3), quat(4), vel(3), w(3)]
            use_realistic_physics: Override for USE_REALISTIC_PHYSICS config

        Returns:
            Noisy state with measurement errors added
        """
        if use_realistic_physics is None:
            if self.app_config and self.app_config.physics:
                use_realistic_physics = self.app_config.physics.use_realistic_physics
            else:
                default_config = SimulationConfig.create_default()
                use_realistic_physics = (
                    default_config.app_config.physics.use_realistic_physics
                )

        if not use_realistic_physics:
            return true_state

        noisy_state = true_state.copy()

        # Cache noise parameters on first call to avoid repeated getattr
        if not hasattr(self, "_noise_params_cached"):
            if self.app_config and self.app_config.physics:
                physics = self.app_config.physics
            else:
                default_config = SimulationConfig.create_default()
                physics = default_config.app_config.physics
            self._noise_pos_std = float(getattr(physics, "position_noise_std", 0.0))
            self._noise_vel_std = float(getattr(physics, "velocity_noise_std", 0.0))
            self._noise_ang_std = float(getattr(physics, "angle_noise_std", 0.0))
            self._noise_angvel_std = float(
                getattr(physics, "angular_velocity_noise_std", 0.0)
            )
            self._noise_rng = make_rng(getattr(physics, "random_seed", None), "sensors")
            self._noise_params_cached = True

        position_noise_std = self._noise_pos_std
        velocity_noise_std = self._noise_vel_std
        angle_noise_std = self._noise_ang_std
        angular_velocity_noise_std = self._noise_angvel_std

        # Position noise — single vectorized call for 3 components
        if position_noise_std > 0.0:
            noisy_state[0:3] += self._noise_rng.normal(0, position_noise_std, 3)

        # Velocity noise — single vectorized call for 3 components
        if velocity_noise_std > 0.0:
            noisy_state[7:10] += self._noise_rng.normal(0, velocity_noise_std, 3)

        # Orientation noise (small random 3D rotation)
        if angle_noise_std > 0.0:
            angle_noise = self._noise_rng.normal(0, angle_noise_std)
            if abs(angle_noise) > 0.0:
                axis = self._noise_rng.normal(0.0, 1.0, 3)
                axis_norm = math.sqrt(
                    axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]
                )
                if axis_norm > 1e-12:
                    axis /= axis_norm
                    half = angle_noise / 2.0
                    sin_half = np.sin(half)
                    dq = np.array(
                        [
                            np.cos(half),
                            axis[0] * sin_half,
                            axis[1] * sin_half,
                            axis[2] * sin_half,
                        ]
                    )
                    # q_new = dq ⊗ q (Hamilton product), q = [w, x, y, z]
                    qw, qx, qy, qz = (
                        noisy_state[3],
                        noisy_state[4],
                        noisy_state[5],
                        noisy_state[6],
                    )
                    dw, dx, dy, dz = dq[0], dq[1], dq[2], dq[3]
                    nw = dw * qw - dx * qx - dy * qy - dz * qz
                    nx = dw * qx + dx * qw + dy * qz - dz * qy
                    ny = dw * qy - dx * qz + dy * qw + dz * qx
                    nz = dw * qz + dx * qy - dy * qx + dz * qw
                    norm = np.sqrt(nw * nw + nx * nx + ny * ny + nz * nz)
                    if norm > 0.0:
                        noisy_state[3:7] = np.array([nw, nx, ny, nz]) / norm

        # Angular velocity noise — single vectorized call for 3 components
        if angular_velocity_noise_std > 0.0:
            noisy_state[10:13] += self._noise_rng.normal(
                0, angular_velocity_noise_std, 3
            )

        return noisy_state

    def get_tolerance_summary(self) -> dict[str, float]:
        """
        Get summary of all tolerances.

        Returns:
            Dictionary with tolerance values
        """
        return {
            "position_tolerance": self.position_tolerance,
            "angle_tolerance": self.angle_tolerance,
            "velocity_tolerance": self.velocity_tolerance,
            "angular_velocity_tolerance": self.angular_velocity_tolerance,
            "position_hold_exit_tolerance": self.position_hold_exit_tolerance,
            "angle_hold_exit_tolerance": self.angle_hold_exit_tolerance,
            "velocity_hold_exit_tolerance": self.velocity_hold_exit_tolerance,
            "angular_velocity_hold_exit_tolerance": (
                self.angular_velocity_hold_exit_tolerance
            ),
        }

    def get_bounds_summary(self) -> dict[str, float]:
        """
        Get summary of all bounds.

        Returns:
            Dictionary with bound values
        """
        return {
            "position_bounds": self.position_bounds,
            "max_velocity": self.max_velocity,
            "max_angular_velocity": self.max_angular_velocity,
        }

    def validate_state_trajectory(
        self,
        state_history: list,
        check_continuity: bool = True,
        max_position_jump: float = 0.5,
        max_velocity_jump: float = 0.2,
    ) -> tuple[bool, list]:
        """
        Validate a sequence of states for continuity and bounds.

        Args:
            state_history: List of state vectors
            check_continuity: Whether to check for discontinuous jumps
            max_position_jump: Maximum allowed position jump between steps
            max_velocity_jump: Maximum allowed velocity jump between steps

        Returns:
            Tuple of (is_valid, list_of_errors)
        """
        errors = []

        if len(state_history) == 0:
            return True, []

        # Check first state format
        try:
            self.validate_state_format(state_history[0])
        except ValueError as e:
            errors.append(f"Invalid state format at step 0: {e}")
            return False, errors

        # Check each state
        for i, state in enumerate(state_history):
            # Format validation
            try:
                self.validate_state_format(state)
            except ValueError as e:
                errors.append(f"Invalid state format at step {i}: {e}")
                continue

            # Bounds validation
            all_valid, bounds_errors = self.check_all_bounds(state)
            if not all_valid:
                for error in bounds_errors:
                    errors.append(f"Step {i}: {error}")

            # Continuity check
            if check_continuity and i > 0:
                prev_state = state_history[i - 1]

                # Position jump (3D)
                pos_jump = np.linalg.norm(state[:3] - prev_state[:3])
                if pos_jump > max_position_jump:
                    errors.append(f"Step {i}: Large position jump {pos_jump:.3f}m")

                # Velocity jump
                vel_jump = np.linalg.norm(state[7:10] - prev_state[7:10])
                if vel_jump > max_velocity_jump:
                    errors.append(f"Step {i}: Large velocity jump {vel_jump:.3f}m/s")

        return len(errors) == 0, errors


def create_state_validator_from_config(
    config: dict[str, Any] | None = None,
    app_config: AppConfig | None = None,
) -> SimulationStateValidator:
    """
    Factory function to create state validator from Config.

    Args:
        config: Optional configuration dictionary with overrides
        app_config: Optional AppConfig for accessing MPC parameters (v3.0.0)

    Returns:
        Configured SimulationStateValidator instance
    """
    if config is None:
        config = {}

    # Get tolerances from controller.configs.dict, app_config, or fallback to constants
    if app_config and app_config.mpc:
        # Use constants from Constants (v4.0.0)
        position_tolerance = config.get(
            "position_tolerance", Constants.POSITION_TOLERANCE
        )
        angle_tolerance = config.get("angle_tolerance", Constants.ANGLE_TOLERANCE)
        # Note: velocity_tolerance and angular_velocity_tolerance not in MPCParams
        velocity_tolerance = config.get(
            "velocity_tolerance", Constants.VELOCITY_TOLERANCE
        )
        angular_velocity_tolerance = config.get(
            "angular_velocity_tolerance", Constants.ANGULAR_VELOCITY_TOLERANCE
        )
        position_hold_exit_tolerance = config.get("position_hold_exit_tolerance", 0.12)
        angle_hold_exit_tolerance = config.get(
            "angle_hold_exit_tolerance", np.deg2rad(2.5)
        )
        velocity_hold_exit_tolerance = config.get("velocity_hold_exit_tolerance", 0.06)
        angular_velocity_hold_exit_tolerance = config.get(
            "angular_velocity_hold_exit_tolerance", np.deg2rad(2.5)
        )
    else:
        position_tolerance = config.get(
            "position_tolerance", Constants.POSITION_TOLERANCE
        )
        angle_tolerance = config.get("angle_tolerance", Constants.ANGLE_TOLERANCE)
        velocity_tolerance = config.get(
            "velocity_tolerance", Constants.VELOCITY_TOLERANCE
        )
        angular_velocity_tolerance = config.get(
            "angular_velocity_tolerance",
            Constants.ANGULAR_VELOCITY_TOLERANCE,
        )
        position_hold_exit_tolerance = config.get("position_hold_exit_tolerance", 0.12)
        angle_hold_exit_tolerance = config.get(
            "angle_hold_exit_tolerance", np.deg2rad(2.5)
        )
        velocity_hold_exit_tolerance = config.get("velocity_hold_exit_tolerance", 0.06)
        angular_velocity_hold_exit_tolerance = config.get(
            "angular_velocity_hold_exit_tolerance", np.deg2rad(2.5)
        )

    position_bounds = config.get("position_bounds", 5.0)
    max_velocity = config.get("max_velocity", 1.0)
    max_angular_velocity = config.get("max_angular_velocity", np.pi)

    return SimulationStateValidator(
        position_tolerance=position_tolerance,
        angle_tolerance=angle_tolerance,
        velocity_tolerance=velocity_tolerance,
        angular_velocity_tolerance=angular_velocity_tolerance,
        position_hold_exit_tolerance=position_hold_exit_tolerance,
        angle_hold_exit_tolerance=angle_hold_exit_tolerance,
        velocity_hold_exit_tolerance=velocity_hold_exit_tolerance,
        angular_velocity_hold_exit_tolerance=angular_velocity_hold_exit_tolerance,
        position_bounds=position_bounds,
        max_velocity=max_velocity,
        max_angular_velocity=max_angular_velocity,
        app_config=app_config,
    )


if __name__ == "__main__":
    # Quick test
    print("SimulationStateValidator Module")
    print("=" * 70)

    validator = create_state_validator_from_config()

    print("\nValidator Configuration:")
    print(f"  Tolerances: {validator.get_tolerance_summary()}")
    print(f"  Bounds: {validator.get_bounds_summary()}")

    # Test state validation
    test_state = np.zeros(13)
    test_state[0:3] = np.array([0.5, 0.5, 0.0])
    test_state[3:7] = np.array([1.0, 0.0, 0.0, 0.0])
    test_state[7:10] = np.array([0.1, 0.1, 0.0])
    test_state[10:13] = np.array([0.0, 0.0, 0.05])
    reference_state = np.zeros(13)
    reference_state[3:7] = np.array([1.0, 0.0, 0.0, 0.0])

    print("\nTest State Validation:")
    print(f"  State: {test_state}")
    print(f"  Format valid: {validator.validate_state_format(test_state)}")

    errors = validator.compute_state_errors(test_state, reference_state)
    print(f"\n  Errors: {errors}")

    tolerances = validator.check_within_tolerances(test_state, reference_state)
    print(f"  Within tolerances: {tolerances}")

    reached = validator.check_reference_reached(test_state, reference_state)
    print(f"  Reference reached: {reached}")

    print("\n" + "=" * 70)
