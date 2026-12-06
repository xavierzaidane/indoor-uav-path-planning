import { describe, expect, it } from 'vitest'
import {
  EXPORT_CSV_HEADERS,
  buildExportPayload,
  escapeCsvCell,
  makeExportFilename,
  toCsv,
  type ExportContext,
} from './exportResults'
import type { PlanResponse } from '../types/drone'

const sampleCtx: ExportContext = {
  map: {
    id: 'family_house',
    name: 'Family House (14m x 12m x 3m)',
    widthX: 14,
    depthZ: 12,
    heightY: 3,
    resolution: 0.1,
    uavRadius: 0.35,
    obstacles: [],
    defaultWaypoints: [],
  },
  obstacles: [
    {
      id: 'wall-1',
      name: 'Wall',
      kind: 'wall',
      position: { x: 0, y: 0, z: 0 },
      size: { x: 2, y: 3, z: 0.2 },
    },
  ],
  waypoints: [
    { x: -4.5, y: 1.5, z: -3.5 },
    { x: 4.5, y: 1.5, z: 3.8 },
  ],
  constraints: {
    maxSpeed: 2.5,
    maxAccel: 1.5,
    maxCurvature: 2.857,
    uavRadius: 0.35,
  },
  smoothing: 'bspline',
}

const samplePlan: PlanResponse = {
  mapId: 'family_house',
  smoothing: 'bspline',
  results: [
    {
      algorithm: 'astar',
      rawPath: [
        { x: -4.5, y: 1.5, z: -3.5 },
        { x: 4.5, y: 1.5, z: 3.8 },
      ],
      smoothedTrajectory: [
        { x: -4.5, y: 1.5, z: -3.5, t: 0, speed: 0, curvature: 0, feasible: true },
        { x: 4.5, y: 1.5, z: 3.8, t: 6.4, speed: 0, curvature: 1.25, feasible: true },
      ],
      metrics: {
        feasible: true,
        failureReason: null,
        smoothingStatus: 'ok',
        pathLengthM: 13.06,
        smoothedLengthM: 12.33,
        smoothnessIndex: 2.97,
        maxCurvature: 2.05,
        maxSpeedMpS: 2.5,
        speedFeasible: true,
        energyProxyJ: 14.4,
        planningTimeMs: 112.5,
        nodesExpanded: 1993,
      },
    },
    {
      algorithm: 'rrt_star',
      rawPath: [],
      smoothedTrajectory: [],
      metrics: {
        feasible: false,
        failureReason: 'Failed on segment "Start -> Goal", timeout',
        smoothingStatus: 'skipped',
        pathLengthM: 0,
        smoothedLengthM: 0,
        smoothnessIndex: 0,
        maxCurvature: 0,
        maxSpeedMpS: 0,
        speedFeasible: false,
        energyProxyJ: 0,
        planningTimeMs: 950.2,
        nodesExpanded: 3000,
      },
    },
  ],
}

describe('exportResults', () => {
  it('builds export payload with map config, obstacles, waypoints, and results', () => {
    const payload = buildExportPayload(sampleCtx, samplePlan, '2026-12-01T06:00:00.000Z')
    expect(payload.exportedAt).toBe('2026-12-01T06:00:00.000Z')
    expect(payload.map.id).toBe('family_house')
    expect(payload.map.obstacles).toHaveLength(1)
    expect(payload.waypoints).toHaveLength(2)
    expect(payload.results).toHaveLength(2)
  })

  it('formats CSV with header + 1 row per algorithm and RFC-4180 escaping', () => {
    const payload = buildExportPayload(sampleCtx, samplePlan, '2026-12-01T06:00:00.000Z')
    const csv = toCsv(payload)
    const lines = csv.trim().split('\n')

    expect(lines).toHaveLength(3)
    expect(lines[0]).toBe(EXPORT_CSV_HEADERS.join(','))
    expect(lines[1]).toContain('astar')
    expect(lines[1]).toContain('-4.50;1.50;-3.50|4.50;1.50;3.80')
    expect(lines[2]).toContain('"Failed on segment ""Start -> Goal"", timeout"')
    expect(escapeCsvCell('a,b"c')).toBe('"a,b""c"')
  })

  it('generates timestamped export filename', () => {
    const name = makeExportFilename('family_house', 'csv', new Date(2026, 11, 1, 14, 30, 5))
    expect(name).toBe('uav-plan_family_house_20261201-143005.csv')
  })
})
