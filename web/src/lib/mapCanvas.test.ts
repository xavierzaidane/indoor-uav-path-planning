import { describe, expect, it } from 'vitest'
import { canvasToWorld, classifyObstacleAtAltitude, worldToCanvas } from './mapCanvas'
import type { Obstacle3D } from '../types/drone'

describe('mapCanvas coordinate mapping', () => {
  it('round-trips world (x, z) to canvas pixels and back', () => {
    const pt = worldToCanvas(-2.5, 3.0, 12, 10, 308, 236, 22)
    const back = canvasToWorld(pt.px, pt.py, 12, 10, 308, 236, 22)
    expect(back.x).toBeCloseTo(-2.5, 1)
    expect(back.z).toBeCloseTo(3.0, 1)
  })

  it('clamps out-of-bounds clicks to room boundaries', () => {
    const clamped = canvasToWorld(-100, 999, 12, 10, 308, 236, 22)
    expect(clamped.x).toBe(-6)
    expect(clamped.z).toBe(5)
  })
})

describe('classifyObstacleAtAltitude', () => {
  const table: Obstacle3D = {
    id: 'table',
    name: 'Dining Table',
    kind: 'furniture',
    position: { x: -2.5, y: 0, z: -2.5 },
    size: { x: 2.0, y: 0.8, z: 1.2 },
  }

  it('classifies physical, inflated, and clear altitudes accurately', () => {
    expect(classifyObstacleAtAltitude(table, 0.5, 0.35)).toBe('physical')
    expect(classifyObstacleAtAltitude(table, 1.0, 0.35)).toBe('inflated')
    expect(classifyObstacleAtAltitude(table, 1.5, 0.35)).toBe('clear')
  })
})
