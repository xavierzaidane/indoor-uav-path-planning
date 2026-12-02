"""FastAPI backend for Indoor UAV Path Planning & Simulation System."""

from __future__ import annotations

import asyncio
import math
import time
from typing import Literal, Optional

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from pydantic import BaseModel, Field

from engine.occupancy_grid import (
    IndoorMapConfig,
    Obstacle3D,
    OccupancyGrid3D,
    Vector3M,
)
from engine.pipeline import SmoothingMethod, SmoothingStatus, evaluate_route
from engine.planner import plan_route
from engine.presets import get_presets

PlannerAlgorithm = Literal["astar", "rrt_star"]


class KinematicConstraints(BaseModel):
    maxSpeed: float = Field(default=2.5, gt=0)
    maxAccel: float = Field(default=1.5, gt=0)
    maxCurvature: float = Field(default=2.857, gt=0)
    uavRadius: float = Field(default=0.35, ge=0)


class PlanRequest(BaseModel):
    mapId: str
    algorithms: list[PlannerAlgorithm] = Field(default_factory=lambda: ["astar"])
    smoothing: SmoothingMethod = "bspline"
    waypoints: list[Vector3M] = Field(min_length=2)
    constraints: KinematicConstraints = Field(default_factory=KinematicConstraints)
    obstaclesOverride: Optional[list[Obstacle3D]] = None
    rrtSeed: Optional[int] = None


class TrajectoryPoint(BaseModel):
    x: float
    y: float
    z: float
    t: float
    speed: float
    curvature: float
    feasible: bool


class EvaluationMetrics(BaseModel):
    feasible: bool
    failureReason: Optional[str] = None
    smoothingStatus: SmoothingStatus = "skipped"
    pathLengthM: float
    smoothedLengthM: float
    smoothnessIndex: float
    maxCurvature: float
    maxSpeedMpS: float
    speedFeasible: bool
    energyProxyJ: float
    planningTimeMs: float
    nodesExpanded: int = 0


class WaypointValidation(BaseModel):
    index: int
    role: Literal["start", "waypoint", "goal"]
    point: Vector3M
    cellValue: int
    isFree: bool


class SegmentValidation(BaseModel):
    fromIndex: int
    toIndex: int
    isFree: bool


class AlgorithmResult(BaseModel):
    algorithm: PlannerAlgorithm
    rawPath: list[Vector3M]
    smoothedTrajectory: list[TrajectoryPoint]
    metrics: EvaluationMetrics


class PlanResponse(BaseModel):
    mapId: str
    smoothing: SmoothingMethod
    results: list[AlgorithmResult]
    waypointValidation: list[WaypointValidation]
    segmentValidation: list[SegmentValidation]


class PresetResponse(BaseModel):
    map: IndoorMapConfig
    gridStats: dict[str, object]


app = FastAPI(
    title="Indoor UAV Path Planning API",
    version="0.1.0",
    description="GPS-denied indoor UAV occupancy grid, path planning, smoothing, and evaluation service.",
)

app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)


def _distance_3d(a: Vector3M, b: Vector3M) -> float:
    return math.sqrt((b.x - a.x) ** 2 + (b.y - a.y) ** 2 + (b.z - a.z) ** 2)


@app.get("/healthz")
def healthz() -> dict[str, str]:
    return {"status": "ok"}


@app.get("/api/presets", response_model=list[PresetResponse])
@app.get("/api/maps", response_model=list[PresetResponse])
def list_presets() -> list[PresetResponse]:
    presets = get_presets()
    response: list[PresetResponse] = []
    for preset in presets.values():
        grid = OccupancyGrid3D(preset)
        response.append(PresetResponse(map=preset, gridStats=grid.stats()))
    return response


@app.post("/api/plan", response_model=PlanResponse)
def plan_path(req: PlanRequest) -> PlanResponse:
    global _ACTIVE_ROUTE, _ACTIVE_MAP_ID, _TELEMETRY_START_TIME
    presets = get_presets()
    if req.mapId not in presets:
        raise HTTPException(
            status_code=404,
            detail=f"Unknown mapId '{req.mapId}'. Available presets: {list(presets.keys())}",
        )

    preset = presets[req.mapId]
    grid = OccupancyGrid3D(
        preset,
        uav_radius_override=req.constraints.uavRadius,
        obstacles_override=req.obstaclesOverride if req.obstaclesOverride else None,
    )

    wp_validations: list[WaypointValidation] = []
    last_idx = len(req.waypoints) - 1
    for i, wp in enumerate(req.waypoints):
        role: Literal["start", "waypoint", "goal"] = (
            "start" if i == 0 else ("goal" if i == last_idx else "waypoint")
        )
        cell = grid.get_cell(wp.x, wp.y, wp.z)
        wp_validations.append(
            WaypointValidation(
                index=i,
                role=role,
                point=wp,
                cellValue=cell,
                isFree=(cell == 0),
            )
        )

    seg_validations: list[SegmentValidation] = []
    for i in range(last_idx):
        p1 = req.waypoints[i]
        p2 = req.waypoints[i + 1]
        seg_validations.append(
            SegmentValidation(
                fromIndex=i,
                toIndex=i + 1,
                isFree=grid.is_segment_free(p1, p2),
            )
        )

    results: list[AlgorithmResult] = []
    first_feasible_path: Optional[list[Vector3M]] = None

    for algo in req.algorithms:
        rrt_params = {"seed": req.rrtSeed} if (algo == "rrt_star" and req.rrtSeed is not None) else None
        route_res = plan_route(grid, req.waypoints, algo, rrt_params=rrt_params)
        pipe = evaluate_route(
            grid,
            route_res,
            req.smoothing,
            max_speed=req.constraints.maxSpeed,
            max_accel=req.constraints.maxAccel,
            max_curvature=req.constraints.maxCurvature,
        )

        smoothed_points: list[TrajectoryPoint] = [
            TrajectoryPoint(
                x=round(float(pipe.points[i][0]), 4),
                y=round(float(pipe.points[i][1]), 4),
                z=round(float(pipe.points[i][2]), 4),
                t=round(float(pipe.t[i]), 3),
                speed=round(float(pipe.speed[i]), 3),
                curvature=round(float(pipe.kappa[i]), 4),
                feasible=pipe.point_feasible[i],
            )
            for i in range(len(pipe.points))
        ]

        if pipe.feasible and first_feasible_path is None and smoothed_points:
            first_feasible_path = [
                Vector3M(x=p.x, y=p.y, z=p.z) for p in smoothed_points
            ]

        tm = pipe.trajectory_metrics
        results.append(
            AlgorithmResult(
                algorithm=algo,
                rawPath=route_res.raw_path if route_res.feasible else [],
                smoothedTrajectory=smoothed_points,
                metrics=EvaluationMetrics(
                    feasible=pipe.feasible,
                    failureReason=pipe.failure_reason,
                    smoothingStatus=pipe.smoothing_status,
                    pathLengthM=round(route_res.path_length_m, 3) if route_res.feasible else 0.0,
                    smoothedLengthM=round(tm.smoothed_length_m, 3),
                    smoothnessIndex=round(tm.smoothness_index, 4),
                    maxCurvature=round(tm.max_curvature, 4),
                    maxSpeedMpS=round(tm.max_speed_mps, 3),
                    speedFeasible=tm.speed_feasible,
                    energyProxyJ=round(tm.energy_proxy_j, 2),
                    planningTimeMs=round(route_res.planning_time_ms, 3),
                    nodesExpanded=route_res.nodes_expanded,
                ),
            )
        )

    _ACTIVE_MAP_ID = req.mapId
    _ACTIVE_ROUTE = list(first_feasible_path) if first_feasible_path else list(req.waypoints)
    _TELEMETRY_START_TIME = time.monotonic()

    return PlanResponse(
        mapId=req.mapId,
        smoothing=req.smoothing,
        results=results,
        waypointValidation=wp_validations,
        segmentValidation=seg_validations,
    )


# --- Real-time Cartesian Telemetry State & WebSocket (/api/config, /api/state, /ws) ---

_ACTIVE_ROUTE: list[Vector3M] = get_presets()["family_house"].defaultWaypoints
_ACTIVE_MAP_ID: str = "family_house"
_TELEMETRY_START_TIME: float = time.monotonic()


def _sample_drone_state(now_mono: float) -> dict[str, object]:
    route = _ACTIVE_ROUTE
    if not route:
        pos = Vector3M(x=0.0, y=1.5, z=0.0)
        heading = 0.0
    elif len(route) == 1:
        pos = route[0]
        heading = 0.0
    else:
        elapsed = now_mono - _TELEMETRY_START_TIME
        speed = 1.5
        seg_lengths = [_distance_3d(route[i], route[i + 1]) for i in range(len(route) - 1)]
        total_len = sum(seg_lengths)
        if total_len <= 1e-6:
            pos = route[0]
            heading = 0.0
        else:
            # Smooth ping-pong traversal (Start -> Goal -> Start) without teleporting
            cycle_len = total_len * 2.0
            raw_d = (elapsed * speed) % cycle_len
            going_forward = raw_d <= total_len
            d = raw_d if going_forward else (cycle_len - raw_d)
            acc = 0.0
            pos = route[-1]
            heading = 0.0
            for i, seg_len in enumerate(seg_lengths):
                if acc + seg_len >= d and seg_len > 1e-6:
                    t = (d - acc) / seg_len
                    a, b = route[i], route[i + 1]
                    pos = Vector3M(
                        x=a.x + (b.x - a.x) * t,
                        y=a.y + (b.y - a.y) * t,
                        z=a.z + (b.z - a.z) * t,
                    )
                    dx = (b.x - a.x) if going_forward else (a.x - b.x)
                    dz = (b.z - a.z) if going_forward else (a.z - b.z)
                    heading = math.degrees(math.atan2(dx, dz)) % 360.0
                    break
                acc += seg_len

    return {
        "droneId": "uav-001",
        "x": round(pos.x, 3),
        "y": round(pos.y, 3),
        "z": round(pos.z, 3),
        "heading": round(heading, 2),
        "pitch": 0.0,
        "roll": 0.0,
        "speed": 1.5,
        "battery": 96.0,
        "timestamp": int(time.time()),
        "status": "flying",
        "waypointIndex": 0,
    }


@app.get("/api/config")
def get_mission_config() -> dict[str, object]:
    presets = get_presets()
    active = presets.get(_ACTIVE_MAP_ID, presets["family_house"])
    return {
        "name": active.name,
        "mapId": active.id,
        "drones": [
            {
                "id": "uav-001",
                "name": "Indoor Inspector UAV",
                "color": "#63e6be",
                "speed": 1.5,
                "route": [wp.model_dump() for wp in _ACTIVE_ROUTE],
            }
        ],
    }


@app.get("/api/state")
def get_drone_state() -> list[dict[str, object]]:
    return [_sample_drone_state(time.monotonic())]


@app.websocket("/ws")
async def telemetry_websocket(websocket: WebSocket) -> None:
    await websocket.accept()
    try:
        while True:
            await websocket.send_json([_sample_drone_state(time.monotonic())])
            await asyncio.sleep(0.2)  # 5 Hz telemetry
    except WebSocketDisconnect:
        return
