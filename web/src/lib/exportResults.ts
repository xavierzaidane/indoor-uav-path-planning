import type {
  IndoorMap,
  KinematicConstraints,
  Obstacle3D,
  PlanResponse,
  SmoothingMethod,
  Vector3M,
} from '../types/drone'

export interface ExportContext {
  map: IndoorMap
  obstacles: Obstacle3D[]
  waypoints: Vector3M[]
  constraints: KinematicConstraints
  smoothing: SmoothingMethod
}

export interface ExportPayload {
  exportedAt: string
  map: {
    id: string
    name: string
    widthX: number
    depthZ: number
    heightY: number
    resolution: number
    uavRadius: number
    obstacles: Obstacle3D[]
  }
  waypoints: Vector3M[]
  constraints: KinematicConstraints
  smoothing: SmoothingMethod
  results: PlanResponse['results']
}

export function buildExportPayload(
  ctx: ExportContext,
  planResult: PlanResponse,
  exportedAt = new Date().toISOString(),
): ExportPayload {
  return {
    exportedAt,
    map: {
      id: ctx.map.id,
      name: ctx.map.name,
      widthX: ctx.map.widthX,
      depthZ: ctx.map.depthZ,
      heightY: ctx.map.heightY,
      resolution: ctx.map.resolution,
      uavRadius: ctx.constraints.uavRadius,
      obstacles: ctx.obstacles,
    },
    waypoints: ctx.waypoints,
    constraints: ctx.constraints,
    smoothing: planResult.smoothing ?? ctx.smoothing,
    results: planResult.results,
  }
}

export function escapeCsvCell(value: string | number | boolean | null | undefined): string {
  if (value === null || value === undefined) return ''
  const str = String(value)
  if (/[",\r\n]/.test(str)) {
    return `"${str.replace(/"/g, '""')}"`
  }
  return str
}

export const EXPORT_CSV_HEADERS = [
  'exported_at',
  'map_id',
  'map_name',
  'width_x_m',
  'depth_z_m',
  'height_y_m',
  'resolution_m',
  'uav_radius_m',
  'obstacle_count',
  'waypoints',
  'smoothing',
  'algorithm',
  'feasible',
  'smoothing_status',
  'failure_reason',
  'raw_length_m',
  'smoothed_length_m',
  'smoothness_index',
  'max_curvature',
  'min_turn_radius_m',
  'max_speed_mps',
  'speed_feasible',
  'flight_time_s',
  'energy_proxy',
  'planning_time_ms',
  'nodes_expanded',
] as const

function formatWaypointsCell(waypoints: Vector3M[]): string {
  return waypoints.map((w) => `${w.x.toFixed(2)};${w.y.toFixed(2)};${w.z.toFixed(2)}`).join('|')
}

export function toCsv(payload: ExportPayload): string {
  const lines: string[] = [EXPORT_CSV_HEADERS.join(',')]
  const wpCell = formatWaypointsCell(payload.waypoints)

  for (const res of payload.results) {
    const m = res.metrics
    const minRadius = m.maxCurvature > 1e-6 ? (1 / m.maxCurvature).toFixed(4) : ''
    const flightTime =
      res.smoothedTrajectory.length > 0
        ? res.smoothedTrajectory[res.smoothedTrajectory.length - 1].t.toFixed(3)
        : '0.000'

    const row = [
      payload.exportedAt,
      payload.map.id,
      payload.map.name,
      payload.map.widthX,
      payload.map.depthZ,
      payload.map.heightY,
      payload.map.resolution,
      payload.map.uavRadius,
      payload.map.obstacles.length,
      wpCell,
      payload.smoothing,
      res.algorithm,
      m.feasible,
      m.smoothingStatus ?? '',
      m.failureReason ?? '',
      m.pathLengthM.toFixed(3),
      m.smoothedLengthM.toFixed(3),
      m.smoothnessIndex.toFixed(4),
      m.maxCurvature.toFixed(4),
      minRadius,
      m.maxSpeedMpS.toFixed(3),
      m.speedFeasible,
      flightTime,
      m.energyProxyJ.toFixed(2),
      m.planningTimeMs.toFixed(3),
      m.nodesExpanded ?? 0,
    ]
    lines.push(row.map(escapeCsvCell).join(','))
  }

  return `${lines.join('\n')}\n`
}

export function makeExportFilename(mapId: string, ext: 'csv' | 'json', now = new Date()): string {
  const pad = (n: number) => String(n).padStart(2, '0')
  const stamp = `${now.getFullYear()}${pad(now.getMonth() + 1)}${pad(now.getDate())}-${pad(now.getHours())}${pad(now.getMinutes())}${pad(now.getSeconds())}`
  const safeMap = mapId.replace(/[^a-zA-Z0-9_-]/g, '_')
  return `uav-plan_${safeMap}_${stamp}.${ext}`
}

export function downloadFile(filename: string, content: string, mime: string): void {
  const blob = new Blob([content], { type: mime })
  const url = URL.createObjectURL(blob)
  const link = document.createElement('a')
  link.href = url
  link.download = filename
  document.body.appendChild(link)
  link.click()
  document.body.removeChild(link)
  URL.revokeObjectURL(url)
}
