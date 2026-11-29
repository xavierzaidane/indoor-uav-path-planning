/** Local Cartesian coordinates in meters (X = length, Y = height, Z = width). */
export interface Vector3M {
  x: number
  y: number
  z: number
}

export type ObstacleKind = 'wall' | 'rack' | 'furniture' | 'pillar' | 'zone'

export interface Obstacle3D {
  id: string
  name: string
  kind: ObstacleKind
  position: Vector3M
  size: Vector3M
  status?: 'normal' | 'warning'
}

export interface IndoorMap {
  id: string
  name: string
  description?: string
  widthX: number
  depthZ: number
  heightY: number
  resolution: number
  uavRadius: number
  obstacles: Obstacle3D[]
  defaultWaypoints?: Vector3M[]
}

export interface GridStats {
  shape: [number, number, number]
  resolution: number
  uavRadius: number
  freeVoxels: number
  obstacleVoxels: number
  inflatedVoxels: number
}

export interface PresetResponse {
  map: IndoorMap
  gridStats: GridStats
}

export type PlannerAlgorithm = 'astar' | 'rrt_star'
export type SmoothingMethod = 'bspline' | 'corner_rounding' | 'none'

export type SmoothingStatus =
  | 'ok'
  | 'corner_cutting_collision'
  | 'kinematic_limit_exceeded'
  | 'skipped'

export interface KinematicConstraints {
  maxSpeed: number
  maxAccel: number
  maxCurvature: number
  uavRadius: number
}

export interface PlanRequest {
  mapId: string
  algorithms: PlannerAlgorithm[]
  smoothing: SmoothingMethod
  waypoints: Vector3M[]
  constraints: KinematicConstraints
  obstaclesOverride?: Obstacle3D[]
  rrtSeed?: number
}

export interface TrajectoryPoint {
  x: number
  y: number
  z: number
  t: number
  speed: number
  curvature: number
  feasible: boolean
}

export interface EvaluationMetrics {
  feasible: boolean
  failureReason: string | null
  smoothingStatus?: SmoothingStatus
  pathLengthM: number
  smoothedLengthM: number
  smoothnessIndex: number
  maxCurvature: number
  maxSpeedMpS: number
  speedFeasible: boolean
  energyProxyJ: number
  planningTimeMs: number
  nodesExpanded?: number
}

export interface AlgorithmResult {
  algorithm: PlannerAlgorithm
  rawPath: Vector3M[]
  smoothedTrajectory: TrajectoryPoint[]
  metrics: EvaluationMetrics
}

export interface WaypointValidation {
  index: number
  role: 'start' | 'waypoint' | 'goal'
  point: Vector3M
  cellValue: number
  isFree: boolean
}

export interface SegmentValidation {
  fromIndex: number
  toIndex: number
  isFree: boolean
}

export interface PlanResponse {
  mapId: string
  smoothing: SmoothingMethod
  results: AlgorithmResult[]
  waypointValidation?: WaypointValidation[]
  segmentValidation?: SegmentValidation[]
}

export interface DroneState {
  droneId: string
  x: number
  y: number
  z: number
  heading: number
  pitch: number
  roll: number
  speed: number
  battery: number
  timestamp: number
  status?: string
  waypointIndex?: number
}

export type DroneFleet = Record<string, DroneState>

export type Waypoint = Vector3M

export interface DroneConfig {
  id: string
  name: string
  color: string
  speed: number
  route: Waypoint[]
}

export interface Mission {
  name: string
  mapId?: string
  drones: DroneConfig[]
}
