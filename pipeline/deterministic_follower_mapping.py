"""Deterministic master-to-follower joint mapping for the current MJCF.

The two simulated arm chains are geometrically identical except for a fixed
base translation and their wrist-roll joint axes.  ``Wrist_Roll_L`` was
reversed on 2026-09-08 to match the rebuilt physical master; ``Wrist_Roll_R``
retains the original axis.  Consequently equal *physical wrist states* require
opposite numeric q values at joint index 4.

This module changes targets only.  It intentionally does not edit the MJCF,
because doing so would change the action convention under existing follower
checkpoints.
"""

from __future__ import annotations

from typing import Sequence

import numpy as np


FOLLOWER_MODES = ("copy", "mirror")
ROTATION_INDEX = 0
WRIST_ROLL_INDEX = 4


def deterministic_follower_target(master: Sequence[float], mode: str) -> np.ndarray:
    """Map one current master target into the follower joint convention.

    ``copy`` reproduces the same link and wrist-camera pose at the translated
    follower base.  ``mirror`` additionally reverses base Rotation, preserving
    Gate 9's reflection behaviour.  Both are same-cycle mappings.
    """

    target = np.asarray(master, dtype=np.float64).copy()
    if target.shape != (6,) or not np.isfinite(target).all():
        raise ValueError("master pose must be six finite joint values")
    if mode not in FOLLOWER_MODES:
        raise ValueError(f"unsupported follower mode {mode!r}")
    if mode == "mirror":
        target[ROTATION_INDEX] *= -1.0
    # Wrist_Roll_L axis="0 1 0" while Wrist_Roll_R axis="0 -1 0".
    target[WRIST_ROLL_INDEX] *= -1.0
    return target


def follower_to_physical_master_frame(follower: Sequence[float]) -> np.ndarray:
    """Convert an ``*_R`` follower pose to this physical arm's ``*_L`` frame.

    The only coordinate difference is wrist-roll sign, and sign negation is its
    own inverse. Keeping this conversion explicit prevents an ``*_R`` target
    from being sent directly through the physical ``*_L`` calibration.
    """

    return deterministic_follower_target(follower, "copy")


def anchored_follower_target(
    master: Sequence[float], mode: str, anchor_master: Sequence[float]
) -> np.ndarray:
    """Map a master pose while making both arms coincide at ``anchor_master``.

    Copy is unchanged. Anchored mirror reverses Rotation motion about the live
    startup posture instead of reflecting about the MJCF's global zero. This is
    the only mirror interpretation that can satisfy the hardware requirement
    that an arbitrary current pose produces exactly zero startup displacement.
    """

    current = np.asarray(master, dtype=np.float64)
    anchor = np.asarray(anchor_master, dtype=np.float64)
    if current.shape != (6,) or anchor.shape != (6,):
        raise ValueError("master and anchor poses must contain six joint values")
    if not np.isfinite(current).all() or not np.isfinite(anchor).all():
        raise ValueError("master and anchor poses must be finite")
    if mode == "copy":
        return deterministic_follower_target(current, "copy")
    if mode != "mirror":
        raise ValueError(f"unsupported follower mode {mode!r}")

    follower = deterministic_follower_target(current, "mirror")
    at_anchor = deterministic_follower_target(anchor, "mirror")
    copy_anchor = deterministic_follower_target(anchor, "copy")
    return copy_anchor + (follower - at_anchor)


def master_from_anchored_follower(
    follower: Sequence[float], mode: str, anchor_master: Sequence[float]
) -> np.ndarray:
    """Invert :func:`anchored_follower_target` without approximation."""

    follower_q = np.asarray(follower, dtype=np.float64)
    anchor = np.asarray(anchor_master, dtype=np.float64)
    if follower_q.shape != (6,) or anchor.shape != (6,):
        raise ValueError("follower and anchor poses must contain six joint values")
    if not np.isfinite(follower_q).all() or not np.isfinite(anchor).all():
        raise ValueError("follower and anchor poses must be finite")
    if mode == "copy":
        return deterministic_follower_target(follower_q, "copy")
    if mode != "mirror":
        raise ValueError(f"unsupported follower mode {mode!r}")

    result = follower_q.copy()
    result[ROTATION_INDEX] = 2.0 * anchor[ROTATION_INDEX] - follower_q[ROTATION_INDEX]
    result[WRIST_ROLL_INDEX] *= -1.0
    return result
