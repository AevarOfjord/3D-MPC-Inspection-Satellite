"""Controller profile identifier and compatibility with older saved configs."""

from __future__ import annotations

import logging
from typing import Final

logger = logging.getLogger(__name__)

HYBRID_PROFILE: Final[str] = "cpp_hybrid_rti_osqp"

# Short alias still found in older presets and configs.
_HYBRID_ALIAS: Final[str] = "hybrid"

# Profiles that used to exist. Saved presets and configs may still name them.
REMOVED_CONTROLLER_PROFILES: Final[frozenset[str]] = frozenset(
    {
        "cpp_nonlinear_rti_osqp",
        "cpp_linearized_rti_osqp",
        "cpp_nonlinear_fullnlp_ipopt",
        "cpp_nonlinear_rti_hpipm",
        "cpp_nonlinear_sqp_hpipm",
        "nonlinear",
        "linear",
        "nmpc",
        "acados_rti",
        "acados_sqp",
    }
)


def rewrite_legacy_controller_profile(profile: str | None) -> str | None:
    """Map the old alias and removed profiles to the hybrid profile."""
    if not isinstance(profile, str):
        return profile
    normalized = profile.strip().lower()
    if normalized == _HYBRID_ALIAS:
        return HYBRID_PROFILE
    if normalized in REMOVED_CONTROLLER_PROFILES:
        logger.warning(
            "Controller profile %r was removed; using %s instead.",
            profile,
            HYBRID_PROFILE,
        )
        return HYBRID_PROFILE
    return profile


def migrate_profile_keys(section: object) -> None:
    """Rename the old alias key and drop removed profiles from a per-profile map."""
    if not isinstance(section, dict):
        return
    if _HYBRID_ALIAS in section:
        value = section.pop(_HYBRID_ALIAS)
        section.setdefault(HYBRID_PROFILE, value)
    for key in sorted(REMOVED_CONTROLLER_PROFILES.intersection(section)):
        logger.warning("Ignoring settings for removed controller profile %r.", key)
        del section[key]


def rewrite_profile_identifiers_in_payload(payload: dict[str, object]) -> None:
    """
    Migrate controller profile identifiers in a mutable config payload.

    Applies to the payload itself and to its nested ``app_config``:
      - mpc_core.controller_profile
      - mpc_profile_overrides keys
      - shared.profile_parameter_files keys
    """
    if not isinstance(payload, dict):
        return

    for root in (payload, payload.get("app_config")):
        if not isinstance(root, dict):
            continue
        mpc_core = root.get("mpc_core")
        if isinstance(mpc_core, dict) and isinstance(
            mpc_core.get("controller_profile"), str
        ):
            mpc_core["controller_profile"] = rewrite_legacy_controller_profile(
                mpc_core["controller_profile"]
            )
        migrate_profile_keys(root.get("mpc_profile_overrides"))
        shared = root.get("shared")
        if isinstance(shared, dict):
            migrate_profile_keys(shared.get("profile_parameter_files"))


def normalize_controller_profile(profile: str | None) -> str:
    """Return the canonical profile, or raise for unsupported input."""
    if profile is None:
        return HYBRID_PROFILE
    if isinstance(profile, str) and profile.strip() in ("", HYBRID_PROFILE):
        return HYBRID_PROFILE
    raise ValueError(
        f"Unsupported controller profile {profile!r}. "
        f"The only supported profile is {HYBRID_PROFILE}."
    )
