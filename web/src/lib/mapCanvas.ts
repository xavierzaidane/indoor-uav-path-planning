import type { Obstacle3D } from '../types/drone'

export interface CanvasPoint {
  px: number
  py: number
}

export interface WorldXZ {
  x: number
  z: number
}

export interface CanvasViewport {
  scale: number
  offsetX: number
  offsetY: number
  drawW: number
  drawH: number
}

export function computeCanvasViewport(
  widthX: number,
  depthZ: number,
  canvasW: number,
  canvasH: number,
  padding = 24,
): CanvasViewport {
  const usableW = Math.max(1, canvasW - padding * 2)
  const usableH = Math.max(1, canvasH - padding * 2)
  const scale = Math.min(usableW / Math.max(widthX, 0.1), usableH / Math.max(depthZ, 0.1))
  const drawW = widthX * scale
  const drawH = depthZ * scale
  const offsetX = (canvasW - drawW) / 2
  const offsetY = (canvasH - drawH) / 2
  return { scale, offsetX, offsetY, drawW, drawH }
}

/** Map local Cartesian meters (X in [-widthX/2, widthX/2], Z in [-depthZ/2, depthZ/2]) to canvas pixels. */
export function worldToCanvas(
  x: number,
  z: number,
  widthX: number,
  depthZ: number,
  canvasW: number,
  canvasH: number,
  padding = 24,
): CanvasPoint {
  const vp = computeCanvasViewport(widthX, depthZ, canvasW, canvasH, padding)
  return {
    px: vp.offsetX + (x + widthX / 2) * vp.scale,
    py: vp.offsetY + (z + depthZ / 2) * vp.scale,
  }
}

/** Map canvas pixel coordinates back to local Cartesian meters (clamped to map bounds, snapped to 0.1m). */
export function canvasToWorld(
  px: number,
  py: number,
  widthX: number,
  depthZ: number,
  canvasW: number,
  canvasH: number,
  padding = 24,
): WorldXZ {
  const vp = computeCanvasViewport(widthX, depthZ, canvasW, canvasH, padding)
  const rawX = (px - vp.offsetX) / vp.scale - widthX / 2
  const rawZ = (py - vp.offsetY) / vp.scale - depthZ / 2
  const clampedX = Math.max(-widthX / 2, Math.min(widthX / 2, rawX))
  const clampedZ = Math.max(-depthZ / 2, Math.min(depthZ / 2, rawZ))
  return {
    x: Math.round(clampedX * 10) / 10,
    z: Math.round(clampedZ * 10) / 10,
  }
}

export type AltitudeSliceState = 'physical' | 'inflated' | 'clear'

/** Determine whether an obstacle intersects the active flight altitude Y (physically or via uavRadius inflation). */
export function classifyObstacleAtAltitude(
  obs: Obstacle3D,
  activeY: number,
  uavRadius: number,
): AltitudeSliceState {
  const yMin = obs.position.y
  const yMax = obs.position.y + obs.size.y
  if (activeY >= yMin && activeY <= yMax) return 'physical'
  if (activeY >= yMin - uavRadius && activeY <= yMax + uavRadius) return 'inflated'
  return 'clear'
}
