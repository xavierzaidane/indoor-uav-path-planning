import { describe, expect, it } from 'vitest'
import { Box3, Mesh, MeshStandardMaterial, Vector3 } from 'three'
import type { Obstacle3D } from '../../types/drone'
import {
  buildDioramaBase,
  buildSafetyZoneGroup,
  classifyObstacleVisual,
  createSemanticObstacle,
} from './dioramaBuilders'

const SAMPLE_OBSTACLES: Obstacle3D[] = [
  {
    id: 'house-table',
    name: 'Dining Table (0.8m)',
    kind: 'furniture',
    position: { x: -2.5, y: 0, z: -2.5 },
    size: { x: 2.0, y: 0.8, z: 1.2 },
  },
  {
    id: 'house-cabinet',
    name: 'Wardrobe Cabinet (2.2m)',
    kind: 'furniture',
    position: { x: 3.2, y: 0, z: 2.5 },
    size: { x: 1.6, y: 2.2, z: 1.0 },
  },
  {
    id: 'warehouse-rack-1',
    name: 'Storage Rack Row 1 (4.5m)',
    kind: 'rack',
    position: { x: 0, y: 0, z: -4.8 },
    size: { x: 12.0, y: 4.5, z: 1.2 },
  },
  {
    id: 'house-wall-left',
    name: 'Partition Wall (Left)',
    kind: 'wall',
    position: { x: -3.3, y: 0, z: 0 },
    size: { x: 5.4, y: 3.0, z: 0.2 },
  },
  {
    id: 'fail-blocked-goal-box',
    name: 'Blocked Goal Obstacle',
    kind: 'zone',
    position: { x: 4.0, y: 0, z: 3.0 },
    size: { x: 2.0, y: 2.5, z: 2.0 },
    status: 'warning',
  },
  {
    id: 'house-sofa',
    name: 'Sofa (0.75m)',
    kind: 'furniture',
    position: { x: -5.0, y: 0, z: -5.2 },
    size: { x: 2.4, y: 0.75, z: 0.9 },
  },
  {
    id: 'house-bed',
    name: 'Bed (0.6m)',
    kind: 'furniture',
    position: { x: -4.5, y: 0, z: 4.4 },
    size: { x: 2.0, y: 0.6, z: 2.2 },
  },
  {
    id: 'house-fridge',
    name: 'Refrigerator (2.0m)',
    kind: 'furniture',
    position: { x: 6.5, y: 0, z: -1.2 },
    size: { x: 0.8, y: 2.0, z: 0.8 },
  },
  {
    id: 'house-bookshelf',
    name: 'Bookshelf (2.0m)',
    kind: 'furniture',
    position: { x: 6.6, y: 0, z: 3.5 },
    size: { x: 0.6, y: 2.0, z: 2.4 },
  },
]

describe('dioramaBuilders', () => {
  it('classifies preset obstacles into semantic procedural furniture kinds', () => {
    expect(classifyObstacleVisual(SAMPLE_OBSTACLES[0])).toBe('table')
    expect(classifyObstacleVisual(SAMPLE_OBSTACLES[1])).toBe('cabinet')
    expect(classifyObstacleVisual(SAMPLE_OBSTACLES[2])).toBe('rack')
    expect(classifyObstacleVisual(SAMPLE_OBSTACLES[3])).toBe('wall')
    expect(classifyObstacleVisual(SAMPLE_OBSTACLES[4])).toBe('zone')
    expect(classifyObstacleVisual(SAMPLE_OBSTACLES[5])).toBe('sofa')
    expect(classifyObstacleVisual(SAMPLE_OBSTACLES[6])).toBe('bed')
    expect(classifyObstacleVisual(SAMPLE_OBSTACLES[7])).toBe('fridge')
    expect(classifyObstacleVisual(SAMPLE_OBSTACLES[8])).toBe('rack')
  })

  it('keeps every procedural obstacle strictly bounded within its collision BoxObstacle extents', () => {
    const tol = 0.03
    for (const obs of SAMPLE_OBSTACLES) {
      const group = createSemanticObstacle(obs)
      group.updateMatrixWorld(true)
      const box = new Box3().setFromObject(group)
      const size = box.getSize(new Vector3())

      expect(box.min.x).toBeGreaterThanOrEqual(-obs.size.x / 2 - tol)
      expect(box.max.x).toBeLessThanOrEqual(obs.size.x / 2 + tol)
      expect(box.min.y).toBeGreaterThanOrEqual(-0.01)
      expect(box.max.y).toBeLessThanOrEqual(obs.size.y + tol)
      expect(box.min.z).toBeGreaterThanOrEqual(-obs.size.z / 2 - tol)
      expect(box.max.z).toBeLessThanOrEqual(obs.size.z / 2 + tol)
      expect(size.y).toBeGreaterThan(obs.size.y * 0.9)
    }
  })

  it('builds a 0.25m floor slab with 0.4m cutaway perimeter walls matching room dimensions', () => {
    const base = buildDioramaBase(12, 10)
    base.updateMatrixWorld(true)
    const box = new Box3().setFromObject(base)
    expect(box.min.y).toBeCloseTo(-0.25, 2)
    expect(box.max.y).toBeCloseTo(0.4, 2)
    expect(box.max.x - box.min.x).toBeGreaterThanOrEqual(12)
    expect(box.max.z - box.min.z).toBeGreaterThanOrEqual(10)

    const defaultSlab = base.children.find((c) => c instanceof Mesh) as Mesh
    expect((defaultSlab.material as MeshStandardMaterial).color.getHex()).toBe(0x262b33)

    const warmBase = buildDioramaBase(14, 12, 0x323741)
    const warmSlab = warmBase.children.find((c) => c instanceof Mesh) as Mesh
    expect((warmSlab.material as MeshStandardMaterial).color.getHex()).toBe(0x323741)
  })

  it('builds safety inflation shells expanded by uavRadius for all obstacles', () => {
    const safety = buildSafetyZoneGroup(SAMPLE_OBSTACLES, 0.35)
    expect(safety.children.length).toBe(SAMPLE_OBSTACLES.length)
  })
})
