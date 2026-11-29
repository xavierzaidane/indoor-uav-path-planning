"""Multi-waypoint path planning orchestrator supporting 3D A* and RRT*."""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Dict, List, Literal, Optional, Sequence, Tuple

from .astar import astar_3d
from .occupancy_grid import (
    FREE,
    INFLATED_SAFETY_ZONE,
    PHYSICAL_OBSTACLE,
    OccupancyGrid3D,
    Point3D,
    Vector3M,
    _unpack_point,
)
from .rrt_star import rrt_star

PlannerAlgorithm = Literal["astar", "rrt_star"]
WorldPoint = Tuple[float, float, float]


@dataclass
class RouteResult:
    feasible: bool
    failure_reason: Optional[str]
    raw_path: List[Vector3M]
    path_length_m: float
    planning_time_ms: float
    nodes_expanded: int
    anchor_indices: List[int]


def _waypoint_label(index: int, total: int) -> str:
    if index == 0:
        return "Start"
    if index == total - 1:
        return "Goal"
    return f"WP{index}"


def _cell_description(cell_value: int) -> str:
    if cell_value == PHYSICAL_OBSTACLE:
        return "physical obstacle"
    if cell_value == INFLATED_SAFETY_ZONE:
        return "inflated safety zone"
    if cell_value == -1:
        return "out of bounds"
    return f"state {cell_value}"


def _compress_collinear(
    points: Sequence[WorldPoint],
    protected: Optional[Sequence[int]] = None,
    eps: float = 1e-6,
) -> Tuple[List[WorldPoint], List[int]]:
    """Remove redundant collinear points while preserving protected anchor indices."""
    protected_set = set(protected) if protected is not None else set()
    if len(points) <= 2:
        pts_list = list(points)
        anchors = sorted(i for i in protected_set if 0 <= i < len(pts_list))
        return pts_list, anchors

    compressed: List[WorldPoint] = [points[0]]
    index_map: Dict[int, int] = {0: 0}

    for i in range(1, len(points) - 1):
        if i in protected_set:
            if (
                math.hypot(
                    points[i][0] - compressed[-1][0],
                    points[i][1] - compressed[-1][1],
                    points[i][2] - compressed[-1][2],
                )
                > 1e-9
            ):
                compressed.append(points[i])
            index_map[i] = len(compressed) - 1
            continue

        ax, ay, az = compressed[-1]
        bx, by, bz = points[i]
        cx, cy, cz = points[i + 1]

        v1x, v1y, v1z = bx - ax, by - ay, bz - az
        v2x, v2y, v2z = cx - bx, cy - by, cz - bz
        len1 = math.sqrt(v1x * v1x + v1y * v1y + v1z * v1z)
        len2 = math.sqrt(v2x * v2x + v2y * v2y + v2z * v2z)
        if len1 <= 1e-9 or len2 <= 1e-9:
            continue

        # Cross product magnitude / (len1 * len2) == sin(angle)
        crx = v1y * v2z - v1z * v2y
        cry = v1z * v2x - v1x * v2z
        crz = v1x * v2y - v1y * v2x
        cross_mag = math.sqrt(crx * crx + cry * cry + crz * crz)
        dot = v1x * v2x + v1y * v2y + v1z * v2z

        if cross_mag / (len1 * len2) <= eps and dot > 0.0:
            continue
        compressed.append(points[i])

    last_idx = len(points) - 1
    if (
        math.hypot(
            points[-1][0] - compressed[-1][0],
            points[-1][1] - compressed[-1][1],
            points[-1][2] - compressed[-1][2],
        )
        > 1e-9
    ):
        compressed.append(points[-1])
    index_map[last_idx] = len(compressed) - 1

    new_anchors = [index_map[idx] for idx in sorted(protected_set) if idx in index_map]
    return compressed, new_anchors


def _polyline_length(points: Sequence[WorldPoint]) -> float:
    total = 0.0
    for i in range(len(points) - 1):
        a = points[i]
        b = points[i + 1]
        total += math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2])
    return total


def plan_route(
    grid: OccupancyGrid3D,
    waypoints: Sequence[Point3D],
    algorithm: PlannerAlgorithm,
    *,
    rrt_params: Optional[Dict[str, object]] = None,
) -> RouteResult:
    """Plan a multi-waypoint 3D collision-free path using A* or RRT*."""
    t0 = time.perf_counter()

    if len(waypoints) < 2:
        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        return RouteResult(
            feasible=False,
            failure_reason="At least 2 waypoints (Start and Goal) are required",
            raw_path=[],
            path_length_m=0.0,
            planning_time_ms=elapsed_ms,
            nodes_expanded=0,
            anchor_indices=[],
        )

    pts = [_unpack_point(wp) for wp in waypoints]
    total_wps = len(pts)

    # Pre-check 1: every waypoint must be in bounds and in a FREE (0) voxel
    voxels: List[Tuple[int, int, int]] = []
    for i, (x, y, z) in enumerate(pts):
        cell = grid.get_cell(x, y, z)
        if cell != FREE:
            label = _waypoint_label(i, total_wps)
            elapsed_ms = (time.perf_counter() - t0) * 1000.0
            return RouteResult(
                feasible=False,
                failure_reason=(
                    f"{label} ({x:.2f}, {y:.2f}, {z:.2f}) is not free "
                    f"(cell={cell}: {_cell_description(cell)})"
                ),
                raw_path=[],
                path_length_m=0.0,
                planning_time_ms=elapsed_ms,
                nodes_expanded=0,
                anchor_indices=[],
            )
        vox = grid.world_to_voxel(x, y, z)
        assert vox is not None
        voxels.append(vox)

    # Pre-check 2: 26-connected free-space reachability per segment (fast fail on sealed spaces)
    comp_labels = grid.free_component_labels()
    for i in range(total_wps - 1):
        lbl_a = int(comp_labels[voxels[i]])
        lbl_b = int(comp_labels[voxels[i + 1]])
        if lbl_a == 0 or lbl_b == 0 or lbl_a != lbl_b:
            seg_a = _waypoint_label(i, total_wps)
            seg_b = _waypoint_label(i + 1, total_wps)
            elapsed_ms = (time.perf_counter() - t0) * 1000.0
            return RouteResult(
                feasible=False,
                failure_reason=(
                    f"No collision-free path found on segment {seg_a} -> {seg_b} "
                    "(disconnected free space)"
                ),
                raw_path=[],
                path_length_m=0.0,
                planning_time_ms=elapsed_ms,
                nodes_expanded=0,
                anchor_indices=[],
            )

    # Chain segments: Start -> WP1 -> ... -> Goal
    combined: List[WorldPoint] = []
    raw_anchors: List[int] = [0]
    total_nodes_expanded = 0
    rrt_kwargs = dict(rrt_params) if rrt_params else {}
    max_iter = int(rrt_kwargs.get("max_iter", 3000))

    for i in range(total_wps - 1):
        p1 = pts[i]
        p2 = pts[i + 1]
        seg_a = _waypoint_label(i, total_wps)
        seg_b = _waypoint_label(i + 1, total_wps)

        if algorithm == "astar":
            res = astar_3d(grid, p1, p2)
            seg_path = res.path
            total_nodes_expanded += res.nodes_expanded
        elif algorithm == "rrt_star":
            res = rrt_star(grid, p1, p2, **rrt_kwargs)  # type: ignore[arg-type]
            seg_path = res.path
            total_nodes_expanded += res.nodes_expanded
        else:
            elapsed_ms = (time.perf_counter() - t0) * 1000.0
            return RouteResult(
                feasible=False,
                failure_reason=f"Unsupported planner algorithm '{algorithm}'",
                raw_path=[],
                path_length_m=0.0,
                planning_time_ms=elapsed_ms,
                nodes_expanded=total_nodes_expanded,
                anchor_indices=[],
            )

        if not seg_path:
            suffix = f" (RRT* exhausted {max_iter} iterations)" if algorithm == "rrt_star" else ""
            elapsed_ms = (time.perf_counter() - t0) * 1000.0
            return RouteResult(
                feasible=False,
                failure_reason=f"No collision-free path found on segment {seg_a} -> {seg_b}{suffix}",
                raw_path=[],
                path_length_m=0.0,
                planning_time_ms=elapsed_ms,
                nodes_expanded=total_nodes_expanded,
                anchor_indices=[],
            )

        if combined:
            combined.extend(seg_path[1:])
        else:
            combined.extend(seg_path)
        raw_anchors.append(len(combined) - 1)

    compressed, anchor_indices = _compress_collinear(combined, protected=raw_anchors)
    length_m = _polyline_length(compressed)
    raw_vectors = [
        Vector3M(x=round(x, 4), y=round(y, 4), z=round(z, 4))
        for x, y, z in compressed
    ]
    elapsed_ms = (time.perf_counter() - t0) * 1000.0

    return RouteResult(
        feasible=True,
        failure_reason=None,
        raw_path=raw_vectors,
        path_length_m=length_m,
        planning_time_ms=elapsed_ms,
        nodes_expanded=total_nodes_expanded,
        anchor_indices=anchor_indices,
    )
