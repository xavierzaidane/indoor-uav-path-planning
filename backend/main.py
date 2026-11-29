"""FastAPI backend for Indoor UAV Path Planning & Simulation System."""

from __future__ import annotations

import asyncio
import math
import time
from typing import Literal, Optional

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from pydantic import BaseModel, Field

from engine.feasibility import check_kinematics, compute_curvature, velocity_profile
from engine.metrics import evaluate_trajectory
from engine.occupancy_grid import (
    IndoorMapConfig,
    Obstacle3D,
    OccupancyGrid3D,
    Vector3M,
)
from engine.planner import plan_route
from engine.presets import get_presets
from engine.smoother import smooth_bspline, smooth_none

PlannerAlgorithm = Literal["astar", "rrt_star"]
SmoothingMethod = Literal["bspline", "corner_rounding", "none"]
SmoothingStatus = Literal["ok", "corner_cutting_collision", "kinematic_limit_exceeded", "skipped"]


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

        if not route_res.feasible:
            results.append(
                AlgorithmResult(
                    algorithm=algo,
                    rawPath=[],
                    smoothedTrajectory=[],
                    metrics=EvaluationMetrics(
                        feasible=False,
                        failureReason=route_res.failure_reason,
                        smoothingStatus="skipped",
                        pathLengthM=0.0,
                        smoothedLengthM=0.0,
                        smoothnessIndex=0.0,
                        maxCurvature=0.0,
                        maxSpeedMpS=0.0,
                        speedFeasible=False,
                        energyProxyJ=0.0,
                        planningTimeMs=round(route_res.planning_time_ms, 3),
                        nodesExpanded=route_res.nodes_expanded,
                    ),
                )
            )
            continue

        if req.smoothing == "none":
            sm_res = smooth_none(grid, route_res.raw_path)
        else:
            sm_res = smooth_bspline(grid, route_res.raw_path, route_res.anchor_indices)

        kappa = compute_curvature(sm_res.d1, sm_res.d2)
        speed, t_arr = velocity_profile(
            sm_res.points,
            kappa,
            req.constraints.maxSpeed,
            req.constraints.maxAccel,
            stop_indices=sm_res.vertex_indices or None,
        )
        kin_ok, kin_reason = check_kinematics(kappa, req.constraints.maxCurvature)
        traj_metrics = evaluate_trajectory(
            sm_res.points, kappa, speed, req.constraints.maxSpeed
        )

        colliding_pts: set[int] = set()
        for seg_idx in sm_res.colliding_segments:
            colliding_pts.add(seg_idx)
            colliding_pts.add(seg_idx + 1)

        if sm_res.status == "corner_cutting_collision":
            smoothing_status: SmoothingStatus = "corner_cutting_collision"
            overall_feasible = False
            failure_reason: Optional[str] = (
                "corner_cutting_collision: smoothed B-spline intersects obstacle/inflated "
                f"zone on {len(sm_res.colliding_segments)} segment(s)"
            )
        elif not kin_ok:
            smoothing_status = "kinematic_limit_exceeded"
            overall_feasible = False
            failure_reason = kin_reason
        else:
            smoothing_status = "ok"
            overall_feasible = True
            failure_reason = None

        smoothed_points: list[TrajectoryPoint] = []
        for i in range(len(sm_res.points)):
            pt = sm_res.points[i]
            k_i = float(kappa[i])
            pt_feasible = (i not in colliding_pts) and (
                k_i <= req.constraints.maxCurvature + 1e-9
            )
            smoothed_points.append(
                TrajectoryPoint(
                    x=round(float(pt[0]), 4),
                    y=round(float(pt[1]), 4),
                    z=round(float(pt[2]), 4),
                    t=round(float(t_arr[i]), 3),
                    speed=round(float(speed[i]), 3),
                    curvature=round(k_i, 4),
                    feasible=pt_feasible,
                )
            )

        if overall_feasible and first_feasible_path is None:
            first_feasible_path = [
                Vector3M(x=p.x, y=p.y, z=p.z) for p in smoothed_points
            ]

        results.append(
            AlgorithmResult(
                algorithm=algo,
                rawPath=route_res.raw_path,
                smoothedTrajectory=smoothed_points,
                metrics=EvaluationMetrics(
                    feasible=overall_feasible,
                    failureReason=failure_reason,
                    smoothingStatus=smoothing_status,
                    pathLengthM=round(route_res.path_length_m, 3),
                    smoothedLengthM=round(traj_metrics.smoothed_length_m, 3),
                    smoothnessIndex=round(traj_metrics.smoothness_index, 4),
                    maxCurvature=round(traj_metrics.max_curvature, 4),
                    maxSpeedMpS=round(traj_metrics.max_speed_mps, 3),
                    speedFeasible=traj_metrics.speed_feasible,
                    energyProxyJ=round(traj_metrics.energy_proxy_j, 2),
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
