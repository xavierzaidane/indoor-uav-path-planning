import type { Vector3M } from '../../types/drone'

export type TwinAssetKind = 'building' | 'energy' | 'communication' | 'environment'
export type TwinAssetStatus = 'normal' | 'warning'

/**
 * Indoor obstacle/asset in local Cartesian meters:
 * - x: panjang (length), in [-10, 10] m
 * - z: lebar (width), in [-10, 10] m
 * - y: tinggi (height), floor at y = 0 m
 */
export interface TwinAsset {
  id: string
  name: string
  code: string
  kind: TwinAssetKind
  status: TwinAssetStatus
  x: number
  z: number
  width: number
  depth: number
  height: number
  metric: string
  metricLabel: string
  secondary: string
}

export const INDOOR_FLOOR_SIZE = 20
export const INDOOR_GRID_DIVISIONS = 20

export const TWIN_ASSETS: TwinAsset[] = [
  {
    id: 'command-center', name: 'Storage Rack A', code: 'OBS-A01', kind: 'building', status: 'normal',
    x: -5.0, z: -3.5, width: 3.6, depth: 1.6, height: 2.6,
    metric: '22.6 ℃', metricLabel: 'Zone Temp', secondary: 'Clearance 1.4 m',
  },
  {
    id: 'warehouse', name: 'Storage Rack B', code: 'OBS-B02', kind: 'building', status: 'normal',
    x: 1.5, z: -4.0, width: 4.4, depth: 1.8, height: 2.4,
    metric: '96.8%', metricLabel: 'Occupancy', secondary: 'Aisle 2.2 m',
  },
  {
    id: 'energy-center', name: 'Charging Bay', code: 'ENE-C03', kind: 'energy', status: 'warning',
    x: 6.0, z: 2.5, width: 2.8, depth: 2.4, height: 1.6,
    metric: '1.82 kW', metricLabel: 'Dock Load', secondary: 'SOC 64%',
  },
  {
    id: 'data-center', name: 'Partition Wall', code: 'OBS-D04', kind: 'building', status: 'normal',
    x: -2.0, z: 4.5, width: 4.2, depth: 0.8, height: 2.8,
    metric: '0.80 m', metricLabel: 'Wall Depth', secondary: 'Solid Barrier',
  },
  {
    id: 'communication-tower', name: 'UWB Anchor #1', code: 'UWB-E05', kind: 'communication', status: 'normal',
    x: 7.5, z: -7.5, width: 0.6, depth: 0.6, height: 3.2,
    metric: '-52 dBm', metricLabel: 'UWB Signal', secondary: 'GPS-Denied Beacon',
  },
  {
    id: 'environment-station', name: 'Inspection Sensor', code: 'ENV-F06', kind: 'environment', status: 'normal',
    x: -7.5, z: 5.5, width: 0.6, depth: 0.6, height: 1.8,
    metric: '18 μg/m³', metricLabel: 'Air Quality', secondary: 'Indoor Node',
  },
]

/** Default collision-free indoor inspection waypoints (meters: X = length, Y = height, Z = width). */
export const INSPECTION_WAYPOINTS: Vector3M[] = [
  { x: -8.0, y: 1.4, z: -7.5 },
  { x: -8.0, y: 1.6, z: -0.5 },
  { x: -1.5, y: 1.8, z: -0.5 },
  { x: 5.5, y: 1.8, z: -1.5 },
  { x: 8.0, y: 1.6, z: 5.5 },
  { x: 2.0, y: 1.5, z: 7.5 },
  { x: -5.5, y: 1.4, z: 7.5 },
  { x: -8.0, y: 1.4, z: -7.5 },
]

export const CAMERA_PRESETS = {
  overview: { position: [14.5, 13.5, 15.5] as [number, number, number], target: [0, 1.0, 0] as [number, number, number] },
  top: { position: [0, 23.0, 0.01] as [number, number, number], target: [0, 0, 0] as [number, number, number] },
  energy: { position: [11.0, 5.5, 7.5] as [number, number, number], target: [6.0, 1.0, 2.5] as [number, number, number] },
} as const

export type CameraPreset = keyof typeof CAMERA_PRESETS
