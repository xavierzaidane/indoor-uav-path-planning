"""Curvature, speed profile, and kinematic feasibility checks for 3D UAV trajectories."""

from __future__ import annotations

import math
from typing import Optional, Sequence, Tuple

import numpy as np

KINEMATIC_FAILURE = "Kinematic turning radius / lateral acceleration limit exceeded"


def compute_curvature(d1: np.ndarray, d2: np.ndarray) -> np.ndarray:
    """Compute pointwise 3D curvature kappa = ||r' x r''|| / (||r'||^3 + 1e-9)."""
    if len(d1) == 0:
        return np.zeros(0, dtype=np.float64)
    cross = np.cross(d1, d2)
    num = np.linalg.norm(cross, axis=1)
    speed_norm = np.linalg.norm(d1, axis=1)
    denom = np.power(speed_norm, 3) + 1e-9
    return (num / denom).astype(np.float64)


def velocity_profile(
    points: np.ndarray,
    kappa: np.ndarray,
    v_max: float,
    a_max: float,
    *,
    stop_indices: Optional[Sequence[int]] = None,
) -> Tuple[np.ndarray, np.ndarray]:
    """Compute feasible speed profile v(s) and timestamps t(s).

    Applies lateral cornering speed limit v_turn = min(v_max, sqrt(a_max / (kappa + 1e-6))),
    zero start/end velocity (and optional stop-and-turn corners), and forward/backward
    longitudinal acceleration/deceleration passes.
    """
    n = len(points)
    if n == 0:
        return np.zeros(0, dtype=np.float64), np.zeros(0, dtype=np.float64)
    if n == 1:
        return np.zeros(1, dtype=np.float64), np.zeros(1, dtype=np.float64)

    v = np.minimum(float(v_max), np.sqrt(float(a_max) / (kappa + 1e-6))).astype(np.float64)
    v[0] = 0.0
    v[-1] = 0.0
    if stop_indices:
        for idx in stop_indices:
            if 0 <= idx < n:
                v[idx] = 0.0

    ds = np.linalg.norm(np.diff(points, axis=0), axis=1)
    two_a = 2.0 * max(float(a_max), 1e-6)

    # Forward pass (acceleration limit)
    for i in range(1, n):
        v_reach = math.sqrt(v[i - 1] * v[i - 1] + two_a * float(ds[i - 1]))
        if v_reach < v[i]:
            v[i] = v_reach

    # Backward pass (deceleration limit)
    for i in range(n - 2, -1, -1):
        v_reach = math.sqrt(v[i + 1] * v[i + 1] + two_a * float(ds[i]))
        if v_reach < v[i]:
            v[i] = v_reach

    # Timestamp integration along arc length
    t = np.zeros(n, dtype=np.float64)
    for i in range(n - 1):
        seg = float(ds[i])
        if seg <= 1e-12:
            t[i + 1] = t[i]
            continue
        v_sum = float(v[i] + v[i + 1])
        if v_sum > 1e-6:
            dt = (2.0 * seg) / v_sum
        else:
            dt = math.sqrt(2.0 * seg / max(float(a_max), 1e-6))
        t[i + 1] = t[i] + dt

    return v, t


def check_kinematics(
    kappa: np.ndarray,
    max_curvature: float,
) -> Tuple[bool, Optional[str]]:
    """Return (True, None) if max(kappa) <= max_curvature, else (False, KINEMATIC_FAILURE)."""
    if len(kappa) == 0:
        return True, None
    if float(np.max(kappa)) > float(max_curvature) + 1e-9:
        return False, KINEMATIC_FAILURE
    return True, None
