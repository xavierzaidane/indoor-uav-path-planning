"""Multi-metric trajectory evaluation for indoor UAV path planning."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


@dataclass
class TrajectoryMetrics:
    smoothed_length_m: float
    smoothness_index: float
    max_curvature: float
    max_speed_mps: float
    speed_feasible: bool
    energy_proxy_j: float


def evaluate_trajectory(
    points: np.ndarray,
    kappa: np.ndarray,
    speed: np.ndarray,
    max_speed: float,
) -> TrajectoryMetrics:
    """Evaluate length, smoothness integral, curvature/speed bounds, and energy proxy.

    - smoothnessIndex: sum(kappa^2 * ds) via trapezoidal integration
    - energyProxyJ: 1.0 * horizontal_dist + 2.5 * vertical_climb + 0.5 * total_turn_penalty
    """
    n = len(points)
    if n < 2:
        max_k = float(np.max(kappa)) if len(kappa) > 0 else 0.0
        max_v = float(np.max(speed)) if len(speed) > 0 else 0.0
        return TrajectoryMetrics(
            smoothed_length_m=0.0,
            smoothness_index=0.0,
            max_curvature=max_k,
            max_speed_mps=max_v,
            speed_feasible=max_v <= max_speed + 1e-6,
            energy_proxy_j=0.0,
        )

    diffs = np.diff(points, axis=0)
    ds = np.linalg.norm(diffs, axis=1)
    smoothed_length_m = float(np.sum(ds))

    # Integral of kappa^2 ds
    kappa_sq_avg = 0.5 * (kappa[:-1] ** 2 + kappa[1:] ** 2)
    smoothness_index = float(np.sum(kappa_sq_avg * ds))

    # Horizontal distance (XZ plane) and positive vertical climb (+Y)
    horizontal_dist = float(np.sum(np.hypot(diffs[:, 0], diffs[:, 2])))
    vertical_climb = float(np.sum(np.maximum(diffs[:, 1], 0.0)))

    # Turning-angle penalty (radians) between consecutive non-zero segments
    total_turn_penalty = 0.0
    prev_unit: np.ndarray | None = None
    for i in range(len(diffs)):
        seg_len = float(ds[i])
        if seg_len <= 1e-9:
            continue
        unit = diffs[i] / seg_len
        if prev_unit is not None:
            dot = float(np.clip(np.dot(prev_unit, unit), -1.0, 1.0))
            total_turn_penalty += math.acos(dot)
        prev_unit = unit

    energy_proxy_j = (
        1.0 * horizontal_dist + 2.5 * vertical_climb + 0.5 * total_turn_penalty
    )
    max_curvature = float(np.max(kappa)) if len(kappa) > 0 else 0.0
    max_speed_mps = float(np.max(speed)) if len(speed) > 0 else 0.0
    speed_feasible = bool(max_speed_mps <= max_speed + 1e-6)

    return TrajectoryMetrics(
        smoothed_length_m=smoothed_length_m,
        smoothness_index=smoothness_index,
        max_curvature=max_curvature,
        max_speed_mps=max_speed_mps,
        speed_feasible=speed_feasible,
        energy_proxy_j=energy_proxy_j,
    )
