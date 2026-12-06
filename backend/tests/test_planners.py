"""Unit and integration tests for 3D A*, RRT*, and multi-waypoint planner."""

from __future__ import annotations

import math
from typing import Sequence, Tuple

import pytest
from fastapi.testclient import TestClient

from engine.astar import astar_3d
from engine.occupancy_grid import (
    IndoorMapConfig,
    Obstacle3D,
    OccupancyGrid3D,
    Vector3M,
)
from engine.planner import plan_route
from engine.presets import (
    build_failure_cases_preset,
    build_family_house_preset,
    build_warehouse_preset,
)
from engine.rrt_star import rrt_star
from main import app

WorldPoint = Tuple[float, float, float]


def _pt_tuple(p: Vector3M | WorldPoint) -> WorldPoint:
    if isinstance(p, Vector3M):
        return (p.x, p.y, p.z)
    return (float(p[0]), float(p[1]), float(p[2]))


def _polyline_length(path: Sequence[Vector3M | WorldPoint]) -> float:
    pts = [_pt_tuple(p) for p in path]
    return sum(
        math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1], pts[i + 1][2] - pts[i][2])
        for i in range(len(pts) - 1)
    )


def assert_path_valid(
    grid: OccupancyGrid3D,
    path: Sequence[Vector3M | WorldPoint],
    start: Vector3M | WorldPoint,
    goal: Vector3M | WorldPoint,
    tol: float = 1e-3,
) -> None:
    pts = [_pt_tuple(p) for p in path]
    s = _pt_tuple(start)
    g = _pt_tuple(goal)
    assert len(pts) >= 2
    assert math.hypot(pts[0][0] - s[0], pts[0][1] - s[1], pts[0][2] - s[2]) <= tol
    assert math.hypot(pts[-1][0] - g[0], pts[-1][1] - g[1], pts[-1][2] - g[2]) <= tol
    for i in range(len(pts) - 1):
        assert grid.is_segment_free(pts[i], pts[i + 1]), (
            f"Edge {i} ({pts[i]} -> {pts[i + 1]}) collides with obstacle/safety zone"
        )


def test_astar_family_house_through_doorway() -> None:
    preset = build_family_house_preset()
    grid = OccupancyGrid3D(preset)
    res = plan_route(grid, preset.defaultWaypoints, "astar")

    assert res.feasible is True
    assert res.failure_reason is None
    assert res.planning_time_ms > 0.0
    assert res.nodes_expanded > 0
    assert_path_valid(grid, res.raw_path, preset.defaultWaypoints[0], preset.defaultWaypoints[-1])

    # Verify every crossing of z = 0 passes through one of the 1.3m horizontal-wall doorways
    # (West: x in [-3.15, -1.85], East: x in [+1.85, +3.15]), and every crossing of x = 0 passes
    # through one of the 1.3m vertical-wall doorways (South: z in [-3.15, -1.85], North: z in [+1.85, +3.15]).
    crossed_z_doorway = False
    crossed_x_doorway = False
    for i in range(len(res.raw_path) - 1):
        a, b = res.raw_path[i], res.raw_path[i + 1]
        if (a.z <= 0.0 <= b.z) or (b.z <= 0.0 <= a.z):
            t = 0.0 if abs(b.z - a.z) < 1e-9 else (0.0 - a.z) / (b.z - a.z)
            x_at_door = a.x + (b.x - a.x) * t
            in_h_door = abs(x_at_door + 2.5) < 0.65 or abs(x_at_door - 2.5) < 0.65
            assert in_h_door, f"Crossed z=0 outside 1.3m doorway at x={x_at_door}"
            crossed_z_doorway = True
        if (a.x <= 0.0 <= b.x) or (b.x <= 0.0 <= a.x):
            t = 0.0 if abs(b.x - a.x) < 1e-9 else (0.0 - a.x) / (b.x - a.x)
            z_at_door = a.z + (b.z - a.z) * t
            in_v_door = abs(z_at_door + 2.5) < 0.65 or abs(z_at_door - 2.5) < 0.65
            assert in_v_door, f"Crossed x=0 outside 1.3m doorway at z={z_at_door}"
            crossed_x_doorway = True
    assert crossed_z_doorway is True
    assert crossed_x_doorway is True


def test_astar_warehouse_aisles() -> None:
    preset = build_warehouse_preset()
    grid = OccupancyGrid3D(preset)
    res = plan_route(grid, preset.defaultWaypoints, "astar")

    assert res.feasible is True
    assert res.failure_reason is None
    assert res.nodes_expanded > 0
    assert_path_valid(grid, res.raw_path, preset.defaultWaypoints[0], preset.defaultWaypoints[-1])


def test_astar_optimal_on_open_space() -> None:
    cfg = IndoorMapConfig(
        id="open_box",
        name="Open Box",
        widthX=6.0,
        depthZ=6.0,
        heightY=3.0,
        resolution=0.1,
        uavRadius=0.35,
        obstacles=[],
    )
    grid = OccupancyGrid3D(cfg)
    start = (-2.0, 1.0, -2.0)
    goal = (2.0, 2.0, 2.0)
    res = astar_3d(grid, start, goal)

    assert res.path is not None
    assert_path_valid(grid, res.path, start, goal)
    euclid = math.hypot(goal[0] - start[0], goal[1] - start[1], goal[2] - start[2])
    path_len = _polyline_length(res.path)
    assert path_len <= euclid * 1.08


def test_astar_returns_none_when_sealed() -> None:
    cfg = IndoorMapConfig(
        id="sealed_box",
        name="Sealed Box",
        widthX=4.0,
        depthZ=4.0,
        heightY=2.0,
        resolution=0.2,
        uavRadius=0.2,
        obstacles=[
            Obstacle3D(
                id="full-wall",
                name="Full Wall",
                kind="wall",
                position=Vector3M(x=0.0, y=0.0, z=0.0),
                size=Vector3M(x=4.0, y=2.0, z=0.4),
            )
        ],
    )
    grid = OccupancyGrid3D(cfg)
    res = astar_3d(grid, (0.0, 1.0, -1.5), (0.0, 1.0, 1.5))
    assert res.path is None


def test_rrt_star_family_house() -> None:
    preset = build_family_house_preset()
    grid = OccupancyGrid3D(preset)
    res = plan_route(
        grid,
        preset.defaultWaypoints,
        "rrt_star",
        rrt_params={"seed": 42, "max_iter": 3000},
    )

    assert res.feasible is True
    assert res.failure_reason is None
    assert res.nodes_expanded > 0
    assert_path_valid(grid, res.raw_path, preset.defaultWaypoints[0], preset.defaultWaypoints[-1])


def test_rrt_star_warehouse() -> None:
    preset = build_warehouse_preset()
    grid = OccupancyGrid3D(preset)
    res = plan_route(
        grid,
        preset.defaultWaypoints,
        "rrt_star",
        rrt_params={"seed": 7, "max_iter": 3000},
    )

    assert res.feasible is True
    assert res.failure_reason is None
    assert res.nodes_expanded > 0
    assert_path_valid(grid, res.raw_path, preset.defaultWaypoints[0], preset.defaultWaypoints[-1])


@pytest.mark.parametrize("algorithm", ["astar", "rrt_star"])
def test_planner_failure_cases_narrow_door(algorithm: str) -> None:
    """Both A* and RRT* must fail cleanly on the 0.6m doorway (vs 0.7m clearance)."""
    preset = build_failure_cases_preset()
    grid = OccupancyGrid3D(preset)
    waypoints = [
        Vector3M(x=-4.0, y=1.5, z=-3.0),
        Vector3M(x=-4.0, y=1.5, z=3.0),
    ]
    res = plan_route(
        grid,
        waypoints,
        algorithm,  # type: ignore[arg-type]
        rrt_params={"seed": 42} if algorithm == "rrt_star" else None,
    )

    assert res.feasible is False
    assert res.raw_path == []
    assert res.failure_reason is not None
    assert "No collision-free path found on segment Start -> Goal" in res.failure_reason


def test_planner_failure_cases_blocked_goal() -> None:
    preset = build_failure_cases_preset()
    grid = OccupancyGrid3D(preset)
    waypoints = [
        Vector3M(x=-4.0, y=1.5, z=-3.0),
        Vector3M(x=4.0, y=1.2, z=3.0),
    ]
    res = plan_route(grid, waypoints, "astar")

    assert res.feasible is False
    assert res.failure_reason is not None
    assert "Goal" in res.failure_reason
    assert "cell=1" in res.failure_reason


def test_planner_multi_waypoint_reports_failing_segment() -> None:
    preset = build_failure_cases_preset()
    grid = OccupancyGrid3D(preset)
    # Start -> WP1 is free on south side; WP1 -> Goal tries to cross the sealed 0.6m doorway
    waypoints = [
        Vector3M(x=-6.0, y=1.5, z=-3.0),
        Vector3M(x=-4.0, y=1.5, z=-2.5),
        Vector3M(x=-4.0, y=1.5, z=3.0),
    ]
    res = plan_route(grid, waypoints, "astar")

    assert res.feasible is False
    assert res.failure_reason is not None
    assert "WP1 -> Goal" in res.failure_reason


def test_planner_preserves_anchor_indices() -> None:
    preset = build_family_house_preset()
    grid = OccupancyGrid3D(preset)
    res = plan_route(grid, preset.defaultWaypoints, "astar")

    assert res.feasible is True
    assert len(res.anchor_indices) == len(preset.defaultWaypoints)
    for wp, idx in zip(preset.defaultWaypoints, res.anchor_indices):
        pt = res.raw_path[idx]
        assert math.hypot(pt.x - wp.x, pt.y - wp.y, pt.z - wp.z) <= 1e-3


def test_api_plan_returns_raw_paths() -> None:
    client = TestClient(app)
    preset = build_family_house_preset()
    resp = client.post(
        "/api/plan",
        json={
            "mapId": "family_house",
            "algorithms": ["astar", "rrt_star"],
            "smoothing": "bspline",
            "waypoints": [wp.model_dump() for wp in preset.defaultWaypoints],
            "rrtSeed": 1,
        },
    )
    assert resp.status_code == 200
    body = resp.json()
    assert len(body["results"]) == 2
    algos = {r["algorithm"]: r for r in body["results"]}
    assert set(algos.keys()) == {"astar", "rrt_star"}

    for algo_name, res in algos.items():
        assert res["metrics"]["feasible"] is True, f"{algo_name} failed: {res['metrics']}"
        assert res["metrics"]["failureReason"] is None
        assert res["metrics"]["planningTimeMs"] > 0.0
        assert res["metrics"]["pathLengthM"] > 0.0
        assert len(res["rawPath"]) >= 2
        assert len(res["smoothedTrajectory"]) >= 2
