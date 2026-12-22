"""Factory for building the MPC controller from AppConfig."""

from __future__ import annotations

from controller.configs.models import AppConfig
from controller.hybrid.python.controller import HybridMPCController
from controller.registry import normalize_controller_profile
from controller.shared.python.control_common.base import Controller


def create_controller(cfg: AppConfig) -> Controller:
    """Build the controller for the profile selected in AppConfig."""
    resolve_controller_profile(cfg)  # Raises if the profile is not supported.
    return HybridMPCController(cfg)


def resolve_controller_profile(cfg: AppConfig) -> str:
    """Resolve effective profile string for telemetry and diagnostics."""
    mpc_core = getattr(cfg, "mpc_core", None)
    return normalize_controller_profile(getattr(mpc_core, "controller_profile", None))


__all__ = ["create_controller", "resolve_controller_profile"]
