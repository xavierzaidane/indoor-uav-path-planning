"""Unit & API integration tests for 3D Voxel OccupancyGrid, presets, and FastAPI endpoints."""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
from fastapi.testclient import TestClient

# Ensure backend/ is importable regardless of pytest working directory
BACKEND_DIR = Path(__file__).resolve().parent.parent
if str(BACKEND_DIR) not in sys.path:
    sys.path.insert(0, str(BACKEND_DIR))

from engine.occupancy_grid import (  # noqa: E402
    FREE,
    INFLATED_SAFETY_ZONE,
    PHYSICAL_OBSTACLE,
    OccupancyGrid3D,
)
from engine.presets import (  # noqa: E402
    build_failure_cases_preset,
    build_family_house_preset,
    build_warehouse_preset,
)
from main import app  # noqa: E402


def test_voxel_grid_dtype_and_encoding_values() -> None:
    preset = build_family_house_preset()
    grid = OccupancyGrid3D(preset)

    assert grid.grid.dtype == np.uint8
    assert grid.grid.shape == (140, 30, 120)  # 14m x 3m x 12m at 0.1m resolution
    assert np.any(grid.grid == FREE)
    assert np.any(grid.grid == PHYSICAL_OBSTACLE)
    assert np.any(grid.grid == INFLATED_SAFETY_ZONE)


def test_family_house_rooms_doorways_and_furniture_heights() -> None:
    """Solid center junction at (0, 0), four 1.3m doorways passable for uavRadius=0.35m."""
    preset = build_family_house_preset()
    grid = OccupancyGrid3D(preset)

    # Center wall junction (0, 1.5, 0) must be solid PHYSICAL_OBSTACLE (no central gap)
    assert grid.get_cell(0.0, 1.5, 0.0) == PHYSICAL_OBSTACLE
    assert grid.is_free(0.0, 1.5, 0.0) is False

    # Four 1.3m doorways at (-2.5, 1.5, 0), (+2.5, 1.5, 0), (0, 1.5, -2.5), (0, 1.5, +2.5)
    for door in [(-2.5, 1.5, 0.0), (2.5, 1.5, 0.0), (0.0, 1.5, -2.5), (0.0, 1.5, 2.5)]:
        assert grid.get_cell(*door) == FREE
        assert grid.is_free(*door) is True
    assert grid.is_segment_free((-2.5, 1.5, -1.5), (-2.5, 1.5, 1.5)) is True  # West doorway
    assert grid.is_segment_free((2.5, 1.5, -1.5), (2.5, 1.5, 1.5)) is True    # East doorway
    assert grid.is_segment_free((-1.5, 1.5, -2.5), (1.5, 1.5, -2.5)) is True  # South doorway
    assert grid.is_segment_free((-1.5, 1.5, 2.5), (1.5, 1.5, 2.5)) is True    # North doorway

    # Partition walls solid & block straight traversal outside doorways
    assert grid.get_cell(-5.0, 1.5, 0.0) == PHYSICAL_OBSTACLE
    assert grid.get_cell(0.0, 1.5, -4.5) == PHYSICAL_OBSTACLE
    assert grid.is_segment_free((-5.0, 1.5, -1.5), (-5.0, 1.5, 1.5)) is False
    assert grid.is_segment_free((-1.5, 1.5, -1.0), (1.5, 1.5, -1.0)) is False

    # 0.8m dining table at (3.2, 0..0.8, -2.6)
    assert grid.get_cell(3.2, 0.5, -2.6) == PHYSICAL_OBSTACLE
    assert grid.get_cell(3.2, 1.0, -2.6) == INFLATED_SAFETY_ZONE  # 0.8 + 0.35 = 1.15m
    assert grid.is_free(3.2, 1.6, -2.6) is True  # Safe to fly over table

    # Low furniture (sofa 0.75m, bed 0.6m) passable overhead at y = 1.6m
    assert grid.is_free(-5.0, 1.6, -5.2) is True
    assert grid.is_free(-4.5, 1.6, 4.4) is True

    # Tall furniture (wardrobe 2.2m, fridge 2.0m, bookshelf 2.0m) blocks mid-altitude flight
    assert grid.get_cell(-6.45, 1.6, 1.5) == PHYSICAL_OBSTACLE
    assert grid.is_free(-6.45, 1.6, 1.5) is False
    assert grid.get_cell(6.5, 1.6, -1.2) == PHYSICAL_OBSTACLE
    assert grid.is_free(6.5, 1.6, -1.2) is False
    assert grid.get_cell(6.6, 1.6, 3.5) == PHYSICAL_OBSTACLE
    assert grid.is_free(6.6, 1.6, 3.5) is False


def test_warehouse_racks_aisles_and_dead_end() -> None:
    """20x16x6m warehouse: 4 racks (4.5m), 2.0m aisles open, dead-end barrier blocks exit."""
    preset = build_warehouse_preset()
    grid = OccupancyGrid3D(preset)

    assert grid.grid.shape == (200, 60, 160)

    # Inside rack row 1 (z = -4.8, height 4.5m)
    assert grid.get_cell(0.0, 2.0, -4.8) == PHYSICAL_OBSTACLE
    # Safe above 4.5m rack (4.5 + 0.35 = 4.85m)
    assert grid.is_free(0.0, 5.3, -4.8) is True

    # 2.0m aisle between row 1 (-4.8) and row 2 (-1.6) is centered at z = -3.2
    assert grid.is_free(0.0, 2.0, -3.2) is True
    assert grid.is_segment_free((-8.0, 2.0, -3.2), (8.0, 2.0, -3.2)) is True

    # Center aisle (z = 0.0) is free inside, but blocked by dead-end barrier at x = 5.8
    assert grid.is_free(0.0, 2.0, 0.0) is True
    assert grid.get_cell(5.8, 2.0, 0.0) == PHYSICAL_OBSTACLE
    assert grid.is_segment_free((0.0, 2.0, 0.0), (8.0, 2.0, 0.0)) is False


def test_failure_cases_narrow_doorway_blocked_goal_and_uturn() -> None:
    """0.6m doorway vs 0.7m UAV clearance must be sealed by inflated safety zone (2)."""
    preset = build_failure_cases_preset()
    grid = OccupancyGrid3D(preset)

    # 1. Narrow 0.6m doorway at x = -4.0, z = 0.0 (uavRadius = 0.35m -> 0.7m clearance)
    # Physical gap is empty, so center voxel must be INFLATED_SAFETY_ZONE (2), NOT FREE (0)
    assert grid.get_cell(-4.0, 1.5, 0.0) == INFLATED_SAFETY_ZONE
    assert grid.is_free(-4.0, 1.5, 0.0) is False
    assert grid.is_segment_free((-4.0, 1.5, -2.5), (-4.0, 1.5, 2.5)) is False

    # Verify that a smaller micro-UAV (uavRadius = 0.2m -> 0.4m clearance) CAN pass the 0.6m door
    micro_grid = OccupancyGrid3D(preset, uav_radius_override=0.2)
    assert micro_grid.is_free(-4.0, 1.5, 0.0) is True
    assert micro_grid.is_segment_free((-4.0, 1.5, -2.5), (-4.0, 1.5, 2.5)) is True

    # 2. Goal placed inside physical obstacle at (4.0, 1.2, 3.0)
    assert grid.get_cell(4.0, 1.2, 3.0) == PHYSICAL_OBSTACLE
    assert grid.is_free(4.0, 1.2, 3.0) is False

    # 3. Extreme U-turn hairpin divider blocks straight-line cut-through
    assert grid.is_segment_free((2.0, 1.5, -3.7), (2.0, 1.5, -2.3)) is False


def test_fastapi_presets_and_plan_endpoints() -> None:
    client = TestClient(app)

    # GET /api/presets
    res_presets = client.get("/api/presets")
    assert res_presets.status_code == 200
    data = res_presets.json()
    preset_ids = {item["map"]["id"] for item in data}
    assert preset_ids == {"family_house", "warehouse", "failure_cases"}

    # POST /api/plan — valid straight traversal through family_house 1.3m South doorway (x=0, z=-2.5)
    res_ok = client.post(
        "/api/plan",
        json={
            "mapId": "family_house",
            "algorithms": ["astar"],
            "smoothing": "bspline",
            "waypoints": [
                {"x": -2.5, "y": 1.5, "z": -2.5},
                {"x": 0.0, "y": 1.5, "z": -2.5},
                {"x": 2.5, "y": 1.5, "z": -2.5},
            ],
        },
    )
    assert res_ok.status_code == 200
    body_ok = res_ok.json()
    assert body_ok["results"][0]["metrics"]["feasible"] is True
    assert body_ok["results"][0]["metrics"]["failureReason"] is None
    assert all(w["isFree"] for w in body_ok["waypointValidation"])
    assert all(s["isFree"] for s in body_ok["segmentValidation"])

    # POST /api/plan — failure_cases narrow 0.6m doorway collision
    res_fail_door = client.post(
        "/api/plan",
        json={
            "mapId": "failure_cases",
            "algorithms": ["astar", "rrt_star"],
            "smoothing": "bspline",
            "waypoints": [
                {"x": -4.0, "y": 1.5, "z": -3.0},
                {"x": -4.0, "y": 1.5, "z": 3.0},
            ],
        },
    )
    assert res_fail_door.status_code == 200
    body_fail = res_fail_door.json()
    assert body_fail["results"][0]["metrics"]["feasible"] is False
    assert "No collision-free path found on segment Start -> Goal" in (
        body_fail["results"][0]["metrics"]["failureReason"] or ""
    )
    assert body_fail["segmentValidation"][0]["isFree"] is False

    # POST /api/plan — failure_cases goal inside obstacle
    res_fail_goal = client.post(
        "/api/plan",
        json={
            "mapId": "failure_cases",
            "algorithms": ["astar"],
            "smoothing": "none",
            "waypoints": [
                {"x": -4.0, "y": 1.5, "z": -3.0},
                {"x": 4.0, "y": 1.2, "z": 3.0},
            ],
        },
    )
    assert res_fail_goal.status_code == 200
    body_goal = res_fail_goal.json()
    assert body_goal["results"][0]["metrics"]["feasible"] is False
    assert "Goal" in (body_goal["results"][0]["metrics"]["failureReason"] or "")
    assert "cell=1" in (body_goal["results"][0]["metrics"]["failureReason"] or "")
    assert body_goal["waypointValidation"][-1]["isFree"] is False

    # GET /api/config & GET /api/state
    res_cfg = client.get("/api/config")
    assert res_cfg.status_code == 200
    assert res_cfg.json()["drones"][0]["id"] == "uav-001"

    res_state = client.get("/api/state")
    assert res_state.status_code == 200
    assert res_state.json()[0]["droneId"] == "uav-001"

    # WS /ws
    with client.websocket_connect("/ws") as ws:
        frame = ws.receive_json()
        assert isinstance(frame, list) and len(frame) == 1
        assert frame[0]["droneId"] == "uav-001"
        assert all(k in frame[0] for k in ("x", "y", "z", "heading", "speed", "battery"))
