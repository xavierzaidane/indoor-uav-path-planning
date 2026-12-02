"""Unit and integration tests for Cubic B-Spline smoothing, kinematic checks, and metrics."""

from __future__ import annotations

import math

import numpy as np
import pytest
from fastapi.testclient import TestClient
from scipy.interpolate import splev, splprep

from engine.feasibility import (
    KINEMATIC_FAILURE,
    check_kinematics,
    compute_curvature,
    velocity_profile,
)
from engine.metrics import evaluate_trajectory
from engine.occupancy_grid import (
    IndoorMapConfig,
    Obstacle3D,
    OccupancyGrid3D,
    Vector3M,
)
from engine.planner import plan_route
from engine.presets import build_failure_cases_preset, build_family_house_preset
from engine.smoother import smooth_bspline, smooth_corner_rounding
from main import app


def _open_grid(width: float = 10.0, depth: float = 10.0, height: float = 4.0) -> OccupancyGrid3D:
    cfg = IndoorMapConfig(
        id="open_test",
        name="Open Test",
        widthX=width,
        depthZ=depth,
        heightY=height,
        resolution=0.1,
        uavRadius=0.35,
        obstacles=[],
    )
    return OccupancyGrid3D(cfg)


def test_two_point_path_is_straight_line() -> None:
    grid = _open_grid()
    p0 = (0.0, 1.5, -2.0)
    p1 = (0.0, 1.5, 2.0)
    res = smooth_bspline(grid, [p0, p1], anchor_indices=[0, 1], sample_ds=0.1)

    assert res.status == "ok"
    assert res.colliding_segments == []
    assert np.allclose(res.points[0], p0, atol=1e-6)
    assert np.allclose(res.points[-1], p1, atol=1e-6)

    seg_lens = np.linalg.norm(np.diff(res.points, axis=0), axis=1)
    assert np.allclose(seg_lens, 0.1, atol=0.02)

    kappa = compute_curvature(res.d1, res.d2)
    assert float(np.max(kappa)) < 1e-6


def test_three_point_path_edge_case() -> None:
    grid = _open_grid()
    pts = [(-2.0, 1.5, -2.0), (0.0, 1.5, 0.0), (2.0, 1.5, -2.0)]
    res = smooth_bspline(
        grid,
        pts,
        anchor_indices=[0, 1, 2],
        sample_ds=0.1,
        attempts=((0.5, 0.0),),
    )

    assert res.status == "ok"
    assert len(res.points) > 10
    # Verify curve passes through middle anchor (within half a sample step + interpolation tol)
    mid = np.array(pts[1])
    # Point-to-segment distance across all consecutive segments
    seg_dists = []
    for a, b in zip(res.points[:-1], res.points[1:]):
        ab = b - a
        t = float(np.clip(np.dot(mid - a, ab) / max(float(np.dot(ab, ab)), 1e-12), 0.0, 1.0))
        seg_dists.append(float(np.linalg.norm(mid - (a + t * ab))))
    assert min(seg_dists) <= 0.02


def test_bspline_family_house_collision_free() -> None:
    preset = build_family_house_preset()
    grid = OccupancyGrid3D(preset)
    route = plan_route(grid, preset.defaultWaypoints, "astar")
    assert route.feasible is True

    sm = smooth_bspline(grid, route.raw_path, route.anchor_indices, sample_ds=0.1)
    assert sm.status == "ok"
    assert sm.colliding_segments == []

    seg_lens = np.linalg.norm(np.diff(sm.points, axis=0), axis=1)
    assert float(np.mean(seg_lens)) == pytest.approx(0.1, abs=0.02)

    # Every segment must be collision-free
    for i in range(len(sm.points) - 1):
        assert grid.is_segment_free(tuple(sm.points[i]), tuple(sm.points[i + 1]))

    # Middle inspection waypoint (doorway) must be visited closely
    mid_wp = np.array([preset.defaultWaypoints[1].x, preset.defaultWaypoints[1].y, preset.defaultWaypoints[1].z])
    assert float(np.min(np.linalg.norm(sm.points - mid_wp, axis=1))) <= 0.05


def test_corner_cutting_detected() -> None:
    # Synthetic L-turn around an obstacle positioned right inside the inner corner
    cfg = IndoorMapConfig(
        id="corner_cut_test",
        name="Corner Cut Test",
        widthX=10.0,
        depthZ=10.0,
        heightY=3.0,
        resolution=0.1,
        uavRadius=0.35,
        obstacles=[
            Obstacle3D(
                id="inner-block",
                name="Inner Corner Block",
                kind="pillar",
                position=Vector3M(x=0.8, y=0.0, z=-0.8),
                size=Vector3M(x=1.4, y=3.0, z=1.4),
            )
        ],
    )
    grid = OccupancyGrid3D(cfg)
    # Path hugs the outer edge of the inflated corner at (-0.5, 1.5, 0.5)
    raw = [(-0.5, 1.5, -2.5), (-0.5, 1.5, 0.5), (2.5, 1.5, 0.5)]
    assert grid.is_segment_free(raw[0], raw[1])
    assert grid.is_segment_free(raw[1], raw[2])

    # Force aggressive smoothing (sigma = 0.3m) so spline cuts across the inner corner
    sm = smooth_bspline(grid, raw, anchor_indices=[0, 2], sample_ds=0.1, attempts=((1.0, 0.3),))
    assert sm.status == "corner_cutting_collision"
    assert len(sm.colliding_segments) > 0


def test_curvature_of_circle() -> None:
    radius = 2.0
    angles = np.linspace(0.0, math.pi, 32)
    pts = np.column_stack(
        [radius * np.cos(angles), np.full_like(angles, 1.5), radius * np.sin(angles)]
    )
    tck, _ = splprep([pts[:, 0], pts[:, 1], pts[:, 2]], k=3, s=0.0)
    u = np.linspace(0.05, 0.95, 50)
    d1 = np.asarray(splev(u, tck, der=1)).T
    d2 = np.asarray(splev(u, tck, der=2)).T

    kappa = compute_curvature(d1, d2)
    expected = 1.0 / radius  # 0.5
    assert np.allclose(kappa, expected, rtol=0.05)


def test_velocity_profile_limits() -> None:
    n = 41
    x = np.linspace(0.0, 4.0, n)
    pts = np.column_stack([x, np.full(n, 1.5), np.zeros(n)])
    kappa = np.zeros(n)
    kappa[15:26] = 2.0  # tight bend in the middle

    v_max = 2.5
    a_max = 1.5
    v, t = velocity_profile(pts, kappa, v_max, a_max)

    assert v[0] == 0.0
    assert v[-1] == 0.0
    assert float(np.max(v)) <= v_max + 1e-6
    v_lat_cap = np.sqrt(a_max / (kappa + 1e-6))
    assert np.all(v <= v_lat_cap + 1e-6)
    assert np.all(np.diff(t) > 0.0)


def test_energy_proxy_formula() -> None:
    # 3m horizontal along +X, then 1m vertical climb (+Y) -> 90 degree turn (pi/2 rad)
    pts = np.array(
        [
            [0.0, 1.0, 0.0],
            [3.0, 1.0, 0.0],
            [3.0, 2.0, 0.0],
        ],
        dtype=np.float64,
    )
    kappa = np.zeros(3, dtype=np.float64)
    speed = np.array([0.0, 1.0, 0.0], dtype=np.float64)
    m = evaluate_trajectory(pts, kappa, speed, max_speed=2.5)

    expected_energy = 1.0 * 3.0 + 2.5 * 1.0 + 0.5 * (math.pi / 2.0)
    assert m.energy_proxy_j == pytest.approx(expected_energy, rel=1e-4)
    assert m.smoothed_length_m == pytest.approx(4.0, rel=1e-6)
    assert m.smoothness_index == pytest.approx(0.0, abs=1e-9)


def test_uturn_extreme_kinematic_failure() -> None:
    """Extreme U-turn hairpin in failure_cases must fail kinematic turning radius check."""
    client = TestClient(app)
    resp = client.post(
        "/api/plan",
        json={
            "mapId": "failure_cases",
            "algorithms": ["astar"],
            "smoothing": "bspline",
            "waypoints": [
                {"x": 4.5, "y": 1.5, "z": -2.3},
                {"x": 4.5, "y": 1.5, "z": -3.7},
            ],
            "constraints": {
                "maxSpeed": 2.5,
                "maxAccel": 1.5,
                "maxCurvature": 2.857,
                "uavRadius": 0.35,
            },
        },
    )
    assert resp.status_code == 200
    res = resp.json()["results"][0]
    metrics = res["metrics"]

    assert metrics["feasible"] is False
    assert metrics["smoothingStatus"] == "kinematic_limit_exceeded"
    assert metrics["failureReason"] == KINEMATIC_FAILURE
    assert metrics["maxCurvature"] > 2.857
    assert any(not pt["feasible"] for pt in res["smoothedTrajectory"])


def test_api_plan_full_metrics() -> None:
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

    for res in body["results"]:
        m = res["metrics"]
        assert m["feasible"] is True, f"{res['algorithm']} failed: {m}"
        assert m["smoothingStatus"] == "ok"
        assert m["smoothedLengthM"] > 0.0
        assert m["smoothnessIndex"] > 0.0
        assert m["energyProxyJ"] > 0.0
        assert m["maxSpeedMpS"] <= 2.5 + 1e-6
        assert m["speedFeasible"] is True
        traj = res["smoothedTrajectory"]
        assert len(traj) > 10
        assert traj[0]["speed"] == 0.0
        assert traj[-1]["speed"] == 0.0
        assert traj[-1]["t"] > 0.0


def test_corner_rounding_l_turn_arc_curvature() -> None:
    """90-degree L-turn around a distant obstacle should fillet at r=1.0 -> kappa_max ~ 1.0."""
    cfg = IndoorMapConfig(
        id="l_turn_test",
        name="L-Turn Test",
        widthX=10.0,
        depthZ=10.0,
        heightY=3.0,
        resolution=0.1,
        uavRadius=0.35,
        obstacles=[
            Obstacle3D(
                id="far-block",
                name="Far Inner Block",
                kind="pillar",
                position=Vector3M(x=-2.0, y=0.0, z=2.0),
                size=Vector3M(x=1.2, y=3.0, z=1.2),
            )
        ],
    )
    grid = OccupancyGrid3D(cfg)
    raw = [(-3.0, 1.5, 0.0), (0.0, 1.5, 0.0), (0.0, 1.5, 3.0)]
    sm = smooth_corner_rounding(grid, raw, anchor_indices=[0, 2], sample_ds=0.1)

    assert sm.status == "ok"
    assert sm.colliding_segments == []
    assert sm.attempt_used == 0
    assert np.allclose(sm.points[0], raw[0], atol=1e-6)
    assert np.allclose(sm.points[-1], raw[-1], atol=1e-6)

    kappa = compute_curvature(sm.d1, sm.d2)
    assert float(np.max(kappa)) == pytest.approx(1.0, rel=1e-3)
    for i in range(len(sm.points) - 1):
        assert grid.is_segment_free(tuple(sm.points[i]), tuple(sm.points[i + 1]))


def test_corner_rounding_radius_ladder_shrinks_near_obstacle() -> None:
    """When an obstacle sits close to the inner corner, radius ladder shrinks and stays collision-free."""
    cfg = IndoorMapConfig(
        id="cr_ladder_test",
        name="CR Ladder Test",
        widthX=10.0,
        depthZ=10.0,
        heightY=3.0,
        resolution=0.1,
        uavRadius=0.35,
        obstacles=[
            Obstacle3D(
                id="inner-block",
                name="Inner Corner Block",
                kind="pillar",
                position=Vector3M(x=0.8, y=0.0, z=-0.8),
                size=Vector3M(x=1.4, y=3.0, z=1.4),
            )
        ],
    )
    grid = OccupancyGrid3D(cfg)
    raw = [(-0.5, 1.5, -2.5), (-0.5, 1.5, 0.5), (2.5, 1.5, 0.5)]
    sm = smooth_corner_rounding(grid, raw, anchor_indices=[0, 2], sample_ds=0.1)

    assert sm.status == "ok"
    assert sm.attempt_used > 0  # largest radius r=1.0 collided, ladder shrank radius
    assert sm.colliding_segments == []
    for i in range(len(sm.points) - 1):
        assert grid.is_segment_free(tuple(sm.points[i]), tuple(sm.points[i + 1]))


def test_api_corner_rounding_differs_from_bspline() -> None:
    """API smoothing='corner_rounding' must produce distinct metrics from 'bspline'."""
    client = TestClient(app)
    preset = build_family_house_preset()
    wps = [wp.model_dump() for wp in preset.defaultWaypoints]

    res_bs = client.post(
        "/api/plan",
        json={"mapId": "family_house", "algorithms": ["astar"], "smoothing": "bspline", "waypoints": wps},
    )
    res_cr = client.post(
        "/api/plan",
        json={"mapId": "family_house", "algorithms": ["astar"], "smoothing": "corner_rounding", "waypoints": wps},
    )
    assert res_bs.status_code == 200
    assert res_cr.status_code == 200

    m_bs = res_bs.json()["results"][0]["metrics"]
    m_cr = res_cr.json()["results"][0]["metrics"]
    assert m_bs["feasible"] is True
    assert m_cr["feasible"] is True
    assert (m_bs["smoothnessIndex"] != m_cr["smoothnessIndex"]) or (
        m_bs["maxCurvature"] != m_cr["maxCurvature"]
    )
