# Indoor UAV Path Planning & Simulation System — Shared Contract (`SPEC.md`)

This document defines the shared coordinate conventions, REST/WebSocket API endpoints, and JSON schemas between the **Backend** (Go / Python path-planning & simulation service) and the **Frontend** (React + TypeScript + Three.js 3D indoor viewport).

---

## 1. Coordinate System & Units

All spatial data uses a **GPS-denied, right-handed local Cartesian coordinate system** in **meters (`m`)**, aligned directly with Three.js world space:

| Axis | Meaning | Range (Default 20×20 m Indoor Space) | Notes |
| :---: | :--- | :---: | :--- |
| **`x`** | Length (*panjang*) | `[-10.0, +10.0]` m | Floor center at `x = 0` (grid index `ix = floor((x + widthX/2) / resolution)`) |
| **`y`** | Height (*tinggi* / up) | `[0.0, +4.0]` m | `y = 0` is the indoor floor plane (`GridHelper`) |
| **`z`** | Width (*lebar*) | `[-10.0, +10.0]` m | Floor center at `z = 0` (grid index `iz = floor((z + depthZ/2) / resolution)`) |

- **Angles**: `heading` (yaw around `+Y`), `pitch`, `roll` in **degrees** (`deg`, `heading ∈ [0, 360)`).
- **Speed**: meters per second (`m/s`).
- **Acceleration**: meters per second squared (`m/s²`).
- **Curvature**: reciprocal meters (`1/m`).
- **Time**: seconds (`s`) for trajectory timestamps; Unix epoch seconds/milliseconds for live telemetry `timestamp`.
- **No GPS / WGS84 / Haversine**: Longitude, latitude, and spherical earth calculations are strictly excluded.

---

## 2. Shared Data Models (JSON Schemas)

### 2.1 `Vector3M`

```json
{
  "x": -6.5,
  "y": 1.6,
  "z": 4.0
}
```

### 2.2 `Obstacle3D`

Axis-aligned 3D bounding box (AABB) representing indoor walls, storage racks, furniture, pillars, or restricted zones. `position` is the **center** of the obstacle footprint on the floor (`y = 0` base, or vertical center `position.y` if elevated).

```json
{
  "id": "rack-a1",
  "name": "Storage Rack A1",
  "kind": "rack",
  "position": { "x": -3.5, "y": 0.0, "z": 2.0 },
  "size": { "x": 4.0, "y": 2.6, "z": 1.2 },
  "status": "normal"
}
```

- `kind`: `"wall" | "rack" | "furniture" | "pillar" | "zone"`
- `status` (optional): `"normal" | "warning"`

### 2.3 `IndoorMap`

```json
{
  "id": "warehouse-20x20",
  "name": "Indoor Warehouse (20x20m)",
  "widthX": 20.0,
  "depthZ": 20.0,
  "heightY": 4.0,
  "resolution": 0.5,
  "uavRadius": 0.35,
  "obstacles": [
    {
      "id": "rack-a1",
      "name": "Storage Rack A1",
      "kind": "rack",
      "position": { "x": -3.5, "y": 0.0, "z": 2.0 },
      "size": { "x": 4.0, "y": 2.6, "z": 1.2 },
      "status": "normal"
    }
  ]
}
```

Recommended preset `mapId` values:
- `"family-house"` — Multi-room residential layout (hallway, doorways, furniture).
- `"warehouse-20x20"` — Parallel storage racks, inspection aisles, charging bay.
- `"failure-narrow-corridor"` — Corridor narrower than `2 * uavRadius` clearance.
- `"failure-blocked-goal"` — Inspection waypoint enclosed/unreachable behind obstacles.
- `"failure-tight-turn"` — Sharp 90°/180° corner causing B-spline corner-cutting or speed-limit violation.

### 2.4 `PlanRequest` (`POST /api/plan`)

```json
{
  "mapId": "warehouse-20x20",
  "algorithms": ["astar", "rrt_star"],
  "smoothing": "bspline",
  "waypoints": [
    { "x": -8.0, "y": 1.5, "z": -8.0 },
    { "x": 0.0, "y": 1.8, "z": 0.0 },
    { "x": 7.5, "y": 1.5, "z": 7.5 }
  ],
  "constraints": {
    "maxSpeed": 2.5,
    "maxAccel": 1.5,
    "maxCurvature": 2.857,
    "uavRadius": 0.35
  },
  "obstaclesOverride": [],
  "rrtSeed": null
}
```

- `algorithms`: non-empty array of `"astar" | "rrt_star"`.
- `smoothing`: `"bspline" | "corner_rounding" | "none"`.
- `waypoints`: ordered list `[start, ...inspectionWaypoints, goal]` (minimum 2 points).
- `obstaclesOverride` (optional): if provided and non-empty, overrides the preset map obstacles.
- `rrtSeed` (optional): integer RNG seed for reproducible RRT\* runs.

### 2.5 `TrajectoryPoint` & `EvaluationMetrics`

```json
{
  "x": -7.2,
  "y": 1.5,
  "z": -7.4,
  "t": 0.4,
  "speed": 1.85,
  "curvature": 0.14,
  "feasible": true
}
```

```json
{
  "feasible": true,
  "failureReason": null,
  "smoothingStatus": "ok",
  "pathLengthM": 26.42,
  "smoothedLengthM": 25.18,
  "smoothnessIndex": 0.84,
  "maxCurvature": 0.62,
  "maxSpeedMpS": 2.35,
  "speedFeasible": true,
  "energyProxyJ": 148.6,
  "planningTimeMs": 12.4,
  "nodesExpanded": 418
}
```

- `smoothingStatus`: `"ok" | "corner_cutting_collision" | "kinematic_limit_exceeded" | "skipped"`.
- `smoothnessIndex`: integrated squared curvature `sum(kappa^2 * ds)`.
- `energyProxyJ`: `1.0 * horizontal_dist + 2.5 * vertical_climb + 0.5 * total_turn_penalty` (proxy unit).
- `failureReason`: `null` when `feasible === true`; otherwise a descriptive message (e.g. `"Kinematic turning radius / lateral acceleration limit exceeded"`, `"corner_cutting_collision: ..."`, or segment failure).

### 2.6 `PlanResponse` (`POST /api/plan` response)

```json
{
  "mapId": "warehouse-20x20",
  "smoothing": "bspline",
  "results": [
    {
      "algorithm": "astar",
      "rawPath": [
        { "x": -8.0, "y": 1.5, "z": -8.0 },
        { "x": -4.0, "y": 1.5, "z": -6.0 }
      ],
      "smoothedTrajectory": [
        { "x": -8.0, "y": 1.5, "z": -8.0, "t": 0.0, "speed": 0.0, "curvature": 0.0, "feasible": true }
      ],
      "metrics": {
        "feasible": true,
        "failureReason": null,
        "pathLengthM": 26.42,
        "smoothedLengthM": 25.18,
        "smoothnessIndex": 0.84,
        "maxCurvature": 0.62,
        "maxSpeedMpS": 2.35,
        "speedFeasible": true,
        "energyProxyJ": 148.6,
        "planningTimeMs": 12.4,
        "nodesExpanded": 418
      }
    }
  ]
}
```

### 2.7 Real-Time Telemetry (`DroneState` & `Mission`)

Used by `GET /api/state`, `WS /ws` (array of `DroneState` or single `DroneState`), and `GET /api/config`.

```json
{
  "droneId": "uav-001",
  "x": -4.25,
  "y": 1.80,
  "z": 3.10,
  "heading": 45.0,
  "pitch": -2.5,
  "roll": 1.2,
  "speed": 1.8,
  "battery": 94.5,
  "timestamp": 1764374400,
  "status": "flying",
  "waypointIndex": 2
}
```

`GET /api/config` (`Mission`):

```json
{
  "name": "Indoor Warehouse Inspection",
  "mapId": "warehouse-20x20",
  "drones": [
    {
      "id": "uav-001",
      "name": "Inspector-01",
      "color": "#55e0bd",
      "speed": 1.8,
      "route": [
        { "x": -8.0, "y": 1.5, "z": -8.0 },
        { "x": 7.5, "y": 1.5, "z": 7.5 }
      ]
    }
  ]
}
```

---

## 3. HTTP & WebSocket Endpoints Summary

| Method | Path | Description |
| :--- | :--- | :--- |
| `GET` | `/healthz` | Backend health check (`{ "status": "ok" }`) |
| `GET` | `/api/maps` | Returns available `IndoorMap[]` presets |
| `GET` | `/api/config` | Returns active `Mission` configuration in Cartesian meters |
| `POST` | `/api/plan` | Runs A\* / RRT\* path planning, smoothing, and multi-metric evaluation |
| `GET` | `/api/state` | Returns current `DroneState[]` snapshot |
| `WS` | `/ws` | Streams `DroneState[]` telemetry at 5–20 Hz for Three.js smooth playback |
