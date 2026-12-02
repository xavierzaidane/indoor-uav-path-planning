"""Shared smoothing, kinematic feasibility, and multi-metric evaluation pipeline.

Used identically by both FastAPI (`POST /api/plan`) and headless benchmark scripts.
"""

from __future__ import annotations

import time
from dataclasses import dataclass
from typing import List, Literal, Optional, Tuple

import numpy as np

from .feasibility import check_kinematics, compute_curvature, velocity_profile
from .metrics import TrajectoryMetrics, evaluate_trajectory
from .occupancy_grid import OccupancyGrid3D
from .planner import RouteResult
from .smoother import SmoothingResult, smooth_bspline, smooth_corner_rounding, smooth_none

SmoothingMethod = Literal["bspline", "corner_rounding", "none"]
SmoothingStatus = Literal["ok", "corner_cutting_collision", "kinematic_limit_exceeded", "skipped"]


@dataclass
class PipelineResult:
    feasible: bool
    failure_reason: Optional[str]
    smoothing_status: SmoothingStatus
    smoothing_time_ms: float
    points: np.ndarray  # (N, 3)
    t: np.ndarray  # (N,)
    speed: np.ndarray  # (N,)
    kappa: np.ndarray  # (N,)
    point_feasible: List[bool]
    trajectory_metrics: TrajectoryMetrics
    flight_time_s: float


def evaluate_route(
    grid: OccupancyGrid3D,
    route_res: RouteResult,
    smoothing: SmoothingMethod,
    *,
    max_speed: float = 2.5,
    max_accel: float = 1.5,
    max_curvature: float = 2.857,
) -> PipelineResult:
    """Run smoothing, curvature, speed profile, kinematic check, and metrics on a planned route."""
    if not route_res.feasible or len(route_res.raw_path) < 2:
        empty_pts = np.zeros((0, 3), dtype=np.float64)
        empty_1d = np.zeros(0, dtype=np.float64)
        return PipelineResult(
            feasible=False,
            failure_reason=route_res.failure_reason,
            smoothing_status="skipped",
            smoothing_time_ms=0.0,
            points=empty_pts,
            t=empty_1d,
            speed=empty_1d,
            kappa=empty_1d,
            point_feasible=[],
            trajectory_metrics=TrajectoryMetrics(
                smoothed_length_m=0.0,
                smoothness_index=0.0,
                max_curvature=0.0,
                max_speed_mps=0.0,
                speed_feasible=False,
                energy_proxy_j=0.0,
            ),
            flight_time_s=0.0,
        )

    t0 = time.perf_counter()
    sm_res: SmoothingResult
    if smoothing == "none":
        sm_res = smooth_none(grid, route_res.raw_path)
    elif smoothing == "corner_rounding":
        sm_res = smooth_corner_rounding(grid, route_res.raw_path, route_res.anchor_indices)
    else:
        sm_res = smooth_bspline(grid, route_res.raw_path, route_res.anchor_indices)

    kappa = compute_curvature(sm_res.d1, sm_res.d2)
    speed, t_arr = velocity_profile(
        sm_res.points,
        kappa,
        max_speed,
        max_accel,
        stop_indices=sm_res.vertex_indices or None,
    )
    kin_ok, kin_reason = check_kinematics(kappa, max_curvature)
    traj_metrics = evaluate_trajectory(sm_res.points, kappa, speed, max_speed)
    smoothing_time_ms = (time.perf_counter() - t0) * 1000.0

    colliding_pts: set[int] = set()
    for seg_idx in sm_res.colliding_segments:
        colliding_pts.add(seg_idx)
        colliding_pts.add(seg_idx + 1)

    if sm_res.status == "corner_cutting_collision":
        smoothing_status: SmoothingStatus = "corner_cutting_collision"
        overall_feasible = False
        method_label = "corner-rounded" if smoothing == "corner_rounding" else "B-spline"
        failure_reason: Optional[str] = (
            f"corner_cutting_collision: smoothed {method_label} trajectory intersects "
            f"obstacle/inflated zone on {len(sm_res.colliding_segments)} segment(s)"
        )
    elif not kin_ok:
        smoothing_status = "kinematic_limit_exceeded"
        overall_feasible = False
        failure_reason = kin_reason
    else:
        smoothing_status = "ok"
        overall_feasible = True
        failure_reason = None

    point_feasible = [
        (i not in colliding_pts) and (float(kappa[i]) <= max_curvature + 1e-9)
        for i in range(len(sm_res.points))
    ]
    flight_time_s = float(t_arr[-1]) if len(t_arr) > 0 else 0.0

    return PipelineResult(
        feasible=overall_feasible,
        failure_reason=failure_reason,
        smoothing_status=smoothing_status,
        smoothing_time_ms=smoothing_time_ms,
        points=sm_res.points,
        t=t_arr,
        speed=speed,
        kappa=kappa,
        point_feasible=point_feasible,
        trajectory_metrics=traj_metrics,
        flight_time_s=flight_time_s,
    )
