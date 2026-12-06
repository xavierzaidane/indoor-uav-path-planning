import { useEffect, useMemo, useRef, useState } from 'react'
import {
  ACESFilmicToneMapping,
  Box3,
  BoxGeometry,
  BufferGeometry,
  CatmullRomCurve3,
  Color,
  ConeGeometry,
  CylinderGeometry,
  DirectionalLight,
  Float32BufferAttribute,
  Group,
  HemisphereLight,
  Line,
  LineBasicMaterial,
  LineDashedMaterial,
  LineSegments,
  Mesh,
  MeshBasicMaterial,
  MeshStandardMaterial,
  Object3D,
  PCFSoftShadowMap,
  PerspectiveCamera,
  PointLight,
  Raycaster,
  Scene,
  SphereGeometry,
  Sprite,
  SRGBColorSpace,
  TorusGeometry,
  Vector2,
  Vector3,
  WebGLRenderer,
} from 'three'
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js'
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js'
import droneModelUrl from '../../assets/uav.gltf?url'
import { DroneInterpolator, lerpAngleRad } from '../../lib/DroneInterpolator'
import type {
  DroneFleet,
  IndoorMap,
  Mission,
  Obstacle3D,
  PlanResponse,
  Vector3M,
} from '../../types/drone'
import {
  buildDioramaBase,
  buildSafetyZoneGroup,
  createSemanticObstacle,
} from './dioramaBuilders'
import {
  CAMERA_PRESETS,
  INDOOR_FLOOR_SIZE,
  INSPECTION_WAYPOINTS,
  TWIN_ASSETS,
  type CameraPreset,
} from './twinData'

export interface TwinLayers {
  models: boolean
  devices: boolean
  routes: boolean
  labels: boolean
}

export interface ZoomCommand {
  /** Positive = zoom in, negative = zoom out */
  delta: number
  revision: number
}

interface Props {
  selectedId?: string
  layers?: TwinLayers
  running?: boolean
  cameraCommand?: { preset: CameraPreset; revision: number }
  zoomCommand?: ZoomCommand
  focusRevision?: number
  fleet?: DroneFleet
  mission?: Mission | null
  indoorMap?: IndoorMap | null
  obstacles?: Obstacle3D[]
  waypoints?: Vector3M[]
  planResult?: PlanResponse | null
  activeAltitude?: number
  showSafetyZones?: boolean
  showObstacleLabels?: boolean
  highlightedWaypointIndex?: number | null
}

interface WaypointPinMeta {
  key: string
  label: string
  role: 'start' | 'waypoint' | 'goal'
  invalid: boolean
  worldPos: Vector3
}

interface ObstaclePinMeta {
  id: string
  name: string
  worldPos: Vector3
}

interface LayerScene {
  root: Group
  models: Group
  devices: Group
  routes: Group
  safetyZones: Group
  selection: Mesh
  wpHighlight: Mesh
  drone: Group
  animated: Group[]
  smoothedPoints: Vector3[]
  cumLengths: number[]
  totalLength: number
  waypointPositions: Vector3[]
  obstaclePins: ObstaclePinMeta[]
}

const DEFAULT_LAYERS: TwinLayers = {
  models: true,
  devices: true,
  routes: true,
  labels: false,
}

function getIsometricPreset(indoorMap?: IndoorMap | null) {
  const w = indoorMap?.widthX ?? INDOOR_FLOOR_SIZE
  const d = indoorMap?.depthZ ?? INDOOR_FLOOR_SIZE
  const h = indoorMap?.heightY ?? 3.5
  const span = Math.max(w, d)
  return {
    overview: {
      position: [span * 0.88, span * 0.78, span * 0.94] as [number, number, number],
      target: [0, Math.min(0.6, h * 0.18), 0.4] as [number, number, number],
    },
    top: {
      position: [0, span * 1.45, 0.01] as [number, number, number],
      target: [0, 0, 0] as [number, number, number],
    },
    energy: CAMERA_PRESETS.energy,
  }
}

function createBeacon(height: number) {
  const group = new Group()
  const mast = new Mesh(
    new CylinderGeometry(0.08, 0.14, height, 8),
    new MeshStandardMaterial({ color: 0x93a7aa, metalness: 0.8, roughness: 0.28 }),
  )
  mast.position.y = height / 2
  mast.castShadow = true
  group.add(mast)

  const ring = new Mesh(
    new TorusGeometry(0.32, 0.035, 8, 24),
    new MeshBasicMaterial({ color: 0xd4ff33 }),
  )
  ring.rotation.x = Math.PI / 2
  ring.position.y = height * 0.78
  group.add(ring)

  const tip = new Mesh(new ConeGeometry(0.14, 0.3, 8), new MeshBasicMaterial({ color: 0xff5a5f }))
  tip.position.y = height + 0.15
  group.add(tip)
  group.userData.rotate = true
  return group
}

function createSensorNode(height: number) {
  const group = new Group()
  const stem = new Mesh(
    new CylinderGeometry(0.06, 0.1, height, 8),
    new MeshStandardMaterial({ color: 0xb1c7c9, metalness: 0.65, roughness: 0.32 }),
  )
  stem.position.y = height / 2
  stem.castShadow = true
  group.add(stem)

  const head = new Mesh(
    new CylinderGeometry(0.22, 0.22, 0.24, 12),
    new MeshBasicMaterial({ color: 0xd4ff33 }),
  )
  head.position.y = height
  group.add(head)
  group.userData.rotate = true
  return group
}

function createFallbackDrone() {
  const fallback = new Group()
  fallback.name = 'fallback-uav'
  const bodyMaterial = new MeshStandardMaterial({ color: 0xf8fafc, metalness: 0.35, roughness: 0.32 })
  const darkMaterial = new MeshStandardMaterial({ color: 0x14181d, metalness: 0.7, roughness: 0.28 })
  const body = new Mesh(new BoxGeometry(0.36, 0.1, 0.24), bodyMaterial)
  body.castShadow = true
  fallback.add(body)
  for (const rotation of [Math.PI / 4, -Math.PI / 4]) {
    const arm = new Mesh(new BoxGeometry(0.76, 0.04, 0.05), darkMaterial)
    arm.rotation.y = rotation
    arm.castShadow = true
    fallback.add(arm)
  }
  for (const [x, z] of [[-0.27, -0.27], [0.27, -0.27], [-0.27, 0.27], [0.27, 0.27]]) {
    const rotor = new Mesh(
      new TorusGeometry(0.14, 0.014, 6, 24),
      new MeshBasicMaterial({ color: 0xd4ff33, transparent: true, opacity: 0.92 }),
    )
    rotor.rotation.x = Math.PI / 2
    rotor.position.set(x, 0.06, z)
    fallback.add(rotor)
  }
  return fallback
}

function computeArcLengths(points: Vector3[]): { cumLengths: number[]; totalLength: number } {
  const cumLengths: number[] = [0]
  let total = 0
  for (let i = 1; i < points.length; i++) {
    total += points[i - 1].distanceTo(points[i])
    cumLengths.push(total)
  }
  return { cumLengths, totalLength: total }
}

function sampleAlongArc(
  points: Vector3[],
  cumLengths: number[],
  distance: number,
): { pos: Vector3; dir: Vector3 } {
  if (points.length === 0) return { pos: new Vector3(), dir: new Vector3(0, 0, 1) }
  if (points.length === 1) return { pos: points[0].clone(), dir: new Vector3(0, 0, 1) }

  const total = cumLengths[cumLengths.length - 1]
  const clamped = Math.max(0, Math.min(total, distance))

  let idx = 0
  while (idx < cumLengths.length - 2 && cumLengths[idx + 1] < clamped) {
    idx++
  }

  const segStart = cumLengths[idx]
  const segEnd = cumLengths[idx + 1]
  const segLen = Math.max(segEnd - segStart, 1e-6)
  const alpha = Math.max(0, Math.min(1, (clamped - segStart) / segLen))

  const pos = new Vector3().lerpVectors(points[idx], points[idx + 1], alpha)
  const dir = new Vector3().subVectors(points[idx + 1], points[idx])
  if (dir.lengthSq() < 1e-8) dir.set(0, 0, 1)
  else dir.normalize()

  return { pos, dir }
}

function densifyPolyline(points: Vector3[], maxStepM = 0.25): Vector3[] {
  if (points.length < 2) return points.map((p) => p.clone())
  const dense: Vector3[] = []
  for (let i = 0; i < points.length - 1; i++) {
    const segLen = points[i].distanceTo(points[i + 1])
    const steps = Math.max(1, Math.ceil(segLen / maxStepM))
    for (let s = 0; s < steps; s++) {
      dense.push(new Vector3().lerpVectors(points[i], points[i + 1], s / steps))
    }
  }
  dense.push(points[points.length - 1].clone())
  return dense
}

function buildRouteVisuals(waypoints: Vector3M[], planResult?: PlanResponse | null) {
  const group = new Group()
  if (waypoints.length < 2) {
    const pts = waypoints.map((wp) => new Vector3(wp.x, wp.y, wp.z))
    return { group, smoothedPoints: pts, ...computeArcLengths(pts) }
  }

  const rawVectors = waypoints.map((wp) => new Vector3(wp.x, wp.y, wp.z))
  const plannedResults = (planResult?.results ?? []).filter((r) => r.rawPath && r.rawPath.length >= 2)
  const primaryFeasible = plannedResults.find((r) => r.metrics.feasible) ?? plannedResults[0] ?? null

  let smoothedPoints: Vector3[]

  if (plannedResults.length > 0) {
    const redColor = new Color(0xff4d4f)

    for (const res of plannedResults) {
      const pathVecs = res.rawPath.map((p) => new Vector3(p.x, p.y, p.z))
      const rawGeo = new BufferGeometry().setFromPoints(pathVecs)
      const dashColor = res.algorithm === 'rrt_star' ? 0xc084fc : 0xa3c926
      const rawMat = new LineDashedMaterial({
        color: dashColor,
        dashSize: 0.28,
        gapSize: 0.16,
        transparent: true,
        opacity: 0.55,
      })
      const rawLine = new Line(rawGeo, rawMat)
      rawLine.computeLineDistances()
      group.add(rawLine)

      if (res.smoothedTrajectory && res.smoothedTrajectory.length >= 2) {
        const trajVecs = res.smoothedTrajectory.map((p) => new Vector3(p.x, p.y, p.z))
        const baseColor = new Color(res.algorithm === 'rrt_star' ? 0xe879f9 : 0xd4ff33)
        const colors = new Float32Array(trajVecs.length * 3)
        for (let i = 0; i < res.smoothedTrajectory.length; i++) {
          const c = res.smoothedTrajectory[i].feasible ? baseColor : redColor
          colors[i * 3] = c.r
          colors[i * 3 + 1] = c.g
          colors[i * 3 + 2] = c.b
        }
        const smoothGeo = new BufferGeometry().setFromPoints(trajVecs)
        smoothGeo.setAttribute('color', new Float32BufferAttribute(colors, 3))
        const smoothLine = new Line(
          smoothGeo,
          new LineBasicMaterial({
            vertexColors: true,
            transparent: true,
            opacity: 1.0,
          }),
        )
        group.add(smoothLine)
      }
    }

    const trajSource =
      primaryFeasible && primaryFeasible.smoothedTrajectory.length >= 2
        ? primaryFeasible.smoothedTrajectory.map((p) => new Vector3(p.x, p.y, p.z))
        : primaryFeasible
          ? primaryFeasible.rawPath.map((p) => new Vector3(p.x, p.y, p.z))
          : rawVectors
    smoothedPoints = densifyPolyline(trajSource, 0.2)
  } else {
    const segVals = planResult?.segmentValidation
    const useStraight = planResult?.smoothing === 'none' || rawVectors.length === 2

    if (useStraight) {
      smoothedPoints = densifyPolyline(rawVectors, 0.25)
    } else {
      const curve = new CatmullRomCurve3(rawVectors, false, 'centripetal', 0.5)
      smoothedPoints = curve.getPoints(160)
    }

    if (segVals && segVals.length === rawVectors.length - 1) {
      for (let i = 0; i < rawVectors.length - 1; i++) {
        const segGeo = new BufferGeometry().setFromPoints([rawVectors[i], rawVectors[i + 1]])
        const isFree = segVals[i].isFree
        const mat = isFree
          ? new LineDashedMaterial({ color: 0xd4ff33, dashSize: 0.25, gapSize: 0.15, transparent: true, opacity: 0.6 })
          : new LineDashedMaterial({ color: 0xff5a5f, dashSize: 0.3, gapSize: 0.2 })
        const line = new Line(segGeo, mat)
        line.computeLineDistances()
        group.add(line)
      }
    } else {
      const rawGeometry = new BufferGeometry().setFromPoints(rawVectors)
      const rawMaterial = new LineDashedMaterial({
        color: 0x94a3b8,
        dashSize: 0.3,
        gapSize: 0.18,
        transparent: true,
        opacity: 0.55,
      })
      const rawLine = new Line(rawGeometry, rawMaterial)
      rawLine.computeLineDistances()
      group.add(rawLine)
    }

    const isFeasible = planResult?.results?.[0]?.metrics?.feasible ?? true
    const smoothGeometry = new BufferGeometry().setFromPoints(smoothedPoints)
    const smoothLine = new Line(
      smoothGeometry,
      new LineBasicMaterial({
        color: isFeasible ? 0xd4ff33 : 0xff5a5f,
        transparent: true,
        opacity: 0.92,
      }),
    )
    group.add(smoothLine)
  }

  const wpVals = planResult?.waypointValidation
  for (let i = 0; i < rawVectors.length; i++) {
    const isStart = i === 0
    const isGoal = i === rawVectors.length - 1
    const isInvalid = wpVals?.[i] && !wpVals[i].isFree
    const color = isInvalid ? 0xff4d4f : isStart ? 0xd4ff33 : isGoal ? 0xff5a5f : 0xfde047

    const marker = new Mesh(
      new SphereGeometry(isStart || isGoal ? 0.16 : 0.12, 16, 16),
      new MeshBasicMaterial({ color }),
    )
    marker.position.copy(rawVectors[i])
    group.add(marker)

    // Crisp vertical altitude drop-line to floor (Y = 0)
    const dropGeo = new BufferGeometry().setFromPoints([
      rawVectors[i],
      new Vector3(rawVectors[i].x, 0.015, rawVectors[i].z),
    ])
    const dropLine = new Line(
      dropGeo,
      new LineBasicMaterial({ color, transparent: true, opacity: 0.32 }),
    )
    group.add(dropLine)

    // Subtle floor target ring
    const floorRing = new Mesh(
      new TorusGeometry(isStart || isGoal ? 0.24 : 0.16, 0.02, 8, 24),
      new MeshBasicMaterial({ color, transparent: true, opacity: 0.45 }),
    )
    floorRing.rotation.x = Math.PI / 2
    floorRing.position.set(rawVectors[i].x, 0.012, rawVectors[i].z)
    group.add(floorRing)
  }

  return { group, smoothedPoints, ...computeArcLengths(smoothedPoints) }
}

function buildLayerScene(
  waypoints: Vector3M[],
  indoorMap?: IndoorMap | null,
  obstacles?: Obstacle3D[],
  planResult?: PlanResponse | null,
  activeAltitude?: number,
): LayerScene {
  const root = new Group()
  const models = new Group()
  const devices = new Group()
  const routes = new Group()
  const animated: Group[] = []
  const obstaclePins: ObstaclePinMeta[] = []

  const floorW = indoorMap?.widthX ?? INDOOR_FLOOR_SIZE
  const floorD = indoorMap?.depthZ ?? INDOOR_FLOOR_SIZE
  const uavRadius = indoorMap?.uavRadius ?? 0.35

  // 1. Isometric Architectural Diorama Base (0.25m slab + 0.15 opacity tile grid + 0.4m cutaway walls)
  const floorColor = indoorMap?.id === 'family_house' ? 0x323741 : 0x262b33
  const dioramaBase = buildDioramaBase(floorW, floorD, floorColor)
  root.add(dioramaBase)

  // 2. Subtle active altitude slice hairline
  if (typeof activeAltitude === 'number' && indoorMap) {
    const hw = floorW / 2
    const hd = floorD / 2
    const sliceGeo = new BufferGeometry().setFromPoints([
      new Vector3(-hw, activeAltitude, -hd),
      new Vector3(hw, activeAltitude, -hd),
      new Vector3(hw, activeAltitude, hd),
      new Vector3(-hw, activeAltitude, hd),
      new Vector3(-hw, activeAltitude, -hd),
    ])
    const sliceOutline = new Line(
      sliceGeo,
      new LineDashedMaterial({
        color: 0xd4ff33,
        dashSize: 0.35,
        gapSize: 0.25,
        transparent: true,
        opacity: 0.22,
      }),
    )
    sliceOutline.computeLineDistances()
    routes.add(sliceOutline)
  }

  // 3. Semantic procedural furniture & walls (strictly honoring BoxObstacle collision bounds)
  if (obstacles && obstacles.length > 0) {
    for (const obs of obstacles) {
      const meshGroup = createSemanticObstacle(obs)
      meshGroup.position.set(obs.position.x, obs.position.y, obs.position.z)
      models.add(meshGroup)
      obstaclePins.push({
        id: obs.id,
        name: obs.name,
        worldPos: new Vector3(obs.position.x, obs.position.y + obs.size.y + 0.25, obs.position.z),
      })
    }
  } else {
    for (const asset of TWIN_ASSETS) {
      const assetGroup = asset.kind === 'communication'
        ? createBeacon(asset.height)
        : asset.kind === 'environment'
          ? createSensorNode(asset.height)
          : createSemanticObstacle({
              id: asset.id,
              name: asset.name,
              kind: asset.name.toLowerCase().includes('wall') ? 'wall' : 'rack',
              position: { x: asset.x, y: 0, z: asset.z },
              size: { x: asset.width, y: asset.height, z: asset.depth },
              status: asset.status,
            })

      assetGroup.position.set(asset.x, 0, asset.z)
      assetGroup.userData.assetId = asset.id
      assetGroup.userData.assetName = asset.name
      if (assetGroup.userData.rotate) animated.push(assetGroup)
      if (asset.kind === 'communication' || asset.kind === 'environment') devices.add(assetGroup)
      else models.add(assetGroup)
      obstaclePins.push({
        id: asset.id,
        name: asset.name,
        worldPos: new Vector3(asset.x, asset.height + 0.3, asset.z),
      })
    }
  }

  // 4. Translucent Minkowski Safety Inflation Zone shells (toggled from Right Toolbar)
  const safetyZones = buildSafetyZoneGroup(obstacles ?? [], uavRadius)
  safetyZones.visible = false

  // 5. Selection & Waypoint highlight rings
  const selection = new Mesh(
    new TorusGeometry(1.2, 0.06, 10, 48),
    new MeshBasicMaterial({ color: 0xd4ff33, transparent: true, opacity: 0.9, depthTest: false }),
  )
  selection.rotation.x = Math.PI / 2
  selection.position.y = 0.04
  selection.visible = false

  const wpHighlight = new Mesh(
    new TorusGeometry(0.42, 0.035, 10, 36),
    new MeshBasicMaterial({ color: 0xd4ff33, transparent: true, opacity: 0.95 }),
  )
  wpHighlight.rotation.x = Math.PI / 2
  wpHighlight.visible = false

  const { group: routeGroup, smoothedPoints, cumLengths, totalLength } = buildRouteVisuals(waypoints, planResult)
  routes.add(routeGroup)
  routes.add(wpHighlight)

  const drone = new Group()
  drone.add(createFallbackDrone())
  if (smoothedPoints.length > 0) drone.position.copy(smoothedPoints[0])
  routes.add(drone)

  root.add(models, devices, safetyZones, routes, selection)

  const waypointPositions = waypoints.map((wp) => new Vector3(wp.x, wp.y, wp.z))

  return {
    root,
    models,
    devices,
    routes,
    safetyZones,
    selection,
    wpHighlight,
    drone,
    animated,
    smoothedPoints,
    cumLengths,
    totalLength,
    waypointPositions,
    obstaclePins,
  }
}

function disposeObject(object: Object3D) {
  object.traverse((node) => {
    if (node instanceof Mesh || node instanceof Line || node instanceof LineSegments) {
      node.geometry.dispose()
      const materials = Array.isArray(node.material) ? node.material : [node.material]
      materials.forEach((material) => material.dispose())
    } else if (node instanceof Sprite) {
      node.material.map?.dispose()
      node.material.dispose()
    }
  })
}

export default function ThreeTwinLayer({
  selectedId = '',
  layers = DEFAULT_LAYERS,
  running = true,
  cameraCommand,
  zoomCommand,
  focusRevision = 0,
  fleet,
  mission,
  indoorMap,
  obstacles,
  waypoints,
  planResult,
  activeAltitude,
  showSafetyZones = false,
  showObstacleLabels = false,
  highlightedWaypointIndex = null,
}: Props) {
  const containerRef = useRef<HTMLDivElement>(null)
  const sceneState = useRef<LayerScene | null>(null)
  const cameraRef = useRef<PerspectiveCamera | null>(null)
  const controlsRef = useRef<OrbitControls | null>(null)
  const runningRef = useRef(running)
  const fleetRef = useRef<DroneFleet | undefined>(fleet)
  const selectedIdRef = useRef(selectedId)
  const showObstacleLabelsRef = useRef(showObstacleLabels)
  const hoveredObstacleIdRef = useRef<string | null>(null)
  const wpPinElsRef = useRef<Record<string, HTMLDivElement | null>>({})
  const obsPinElsRef = useRef<Record<string, HTMLDivElement | null>>({})
  const [hoveredObstacleId, setHoveredObstacleId] = useState<string | null>(null)

  runningRef.current = running
  fleetRef.current = fleet
  selectedIdRef.current = selectedId
  showObstacleLabelsRef.current = showObstacleLabels
  hoveredObstacleIdRef.current = hoveredObstacleId

  const activeWaypoints = useMemo<Vector3M[]>(() => {
    if (waypoints && waypoints.length >= 2) return waypoints
    if (mission?.drones?.[0]?.route?.length) return mission.drones[0].route
    return INSPECTION_WAYPOINTS
  }, [waypoints, mission])

  const waypointPins = useMemo<WaypointPinMeta[]>(() => {
    const wpVals = planResult?.waypointValidation
    return activeWaypoints.map((wp, idx) => {
      const isStart = idx === 0
      const isGoal = idx === activeWaypoints.length - 1
      const role = isStart ? 'start' : isGoal ? 'goal' : 'waypoint'
      const label = isStart ? 'START' : isGoal ? 'GOAL' : `WP-${idx}`
      const invalid = Boolean(wpVals?.[idx] && !wpVals[idx].isFree)
      return {
        key: `${role}-${idx}`,
        label,
        role,
        invalid,
        worldPos: new Vector3(wp.x, wp.y + 0.38, wp.z),
      }
    })
  }, [activeWaypoints, planResult])

  const obstaclePinList = useMemo<ObstaclePinMeta[]>(() => {
    if (obstacles && obstacles.length > 0) {
      return obstacles.map((obs) => ({
        id: obs.id,
        name: obs.name,
        worldPos: new Vector3(obs.position.x, obs.position.y + obs.size.y + 0.28, obs.position.z),
      }))
    }
    return []
  }, [obstacles])

  const waypointPinsRef = useRef(waypointPins)
  waypointPinsRef.current = waypointPins
  const obstaclePinListRef = useRef(obstaclePinList)
  obstaclePinListRef.current = obstaclePinList

  // Build / rebuild 3D diorama scene when map, obstacles, waypoints, or planResult change
  useEffect(() => {
    const container = containerRef.current
    if (!container) return

    const renderer = new WebGLRenderer({ alpha: false, antialias: true, powerPreference: 'high-performance' })
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2))
    renderer.outputColorSpace = SRGBColorSpace
    renderer.toneMapping = ACESFilmicToneMapping
    renderer.toneMappingExposure = 1.08
    renderer.shadowMap.enabled = true
    renderer.shadowMap.type = PCFSoftShadowMap
    renderer.setClearColor(0x0b0e11, 1)
    container.appendChild(renderer.domElement)

    const scene = new Scene()
    scene.background = new Color(0x0b0e11)

    const floorW = indoorMap?.widthX ?? INDOOR_FLOOR_SIZE
    const floorD = indoorMap?.depthZ ?? INDOOR_FLOOR_SIZE
    const floorH = indoorMap?.heightY ?? 3.5
    const maxDim = Math.max(floorW, floorD)

    const camera = new PerspectiveCamera(40, 1, 0.1, 200)
    const dynamicPresets = getIsometricPreset(indoorMap)
    camera.position.set(...dynamicPresets.overview.position)
    cameraRef.current = camera

    const controls = new OrbitControls(camera, renderer.domElement)
    controls.enableDamping = true
    controls.dampingFactor = 0.08
    controls.maxPolarAngle = Math.PI / 2 - 0.05
    controls.minDistance = 4
    controls.maxDistance = Math.max(46, maxDim * 2.8)
    controls.target.set(...dynamicPresets.overview.target)
    controls.update()
    controlsRef.current = controls

    // Atmospheric Architectural Lighting + Soft Shadows
    const hemiLight = new HemisphereLight(0xdce8f8, 0x181c22, 0.9)
    scene.add(hemiLight)

    const keyLight = new DirectionalLight(0xfff7e8, 2.25)
    keyLight.position.set(maxDim * 0.85, maxDim * 1.35, maxDim * 0.8)
    keyLight.castShadow = true
    keyLight.shadow.mapSize.set(2048, 2048)
    const shadowBound = maxDim * 0.85
    keyLight.shadow.camera.left = -shadowBound
    keyLight.shadow.camera.right = shadowBound
    keyLight.shadow.camera.top = shadowBound
    keyLight.shadow.camera.bottom = -shadowBound
    keyLight.shadow.camera.near = 1
    keyLight.shadow.camera.far = maxDim * 4
    keyLight.shadow.bias = -0.0004
    keyLight.shadow.normalBias = 0.025
    scene.add(keyLight)

    // Cool rim fill light to separate dark architectural edges from #0B0E11 backdrop
    const rimLight = new DirectionalLight(0x94a3b8, 0.55)
    rimLight.position.set(-maxDim * 0.8, maxDim * 0.6, -maxDim * 0.7)
    scene.add(rimLight)

    // 3 warm-white interior accent PointLights (#FFF3D6)
    const warmY = Math.max(2.0, floorH * 0.78)
    const warmCoords: Array<[number, number, number]> = [
      [-floorW * 0.34, warmY, -floorD * 0.32],
      [floorW * 0.34, warmY, floorD * 0.32],
      [floorW * 0.32, warmY, -floorD * 0.3],
    ]
    for (const [lx, ly, lz] of warmCoords) {
      const pt = new PointLight(0xfff3d6, 2.4, maxDim * 0.95, 1.6)
      pt.position.set(lx, ly, lz)
      scene.add(pt)
    }

    const layerScene = buildLayerScene(activeWaypoints, indoorMap, obstacles, planResult, activeAltitude)
    layerScene.safetyZones.visible = showSafetyZones
    sceneState.current = layerScene
    scene.add(layerScene.root)

    let disposed = false
    const loader = new GLTFLoader()
    loader.load(
      droneModelUrl,
      (gltf) => {
        if (disposed || !sceneState.current) {
          disposeObject(gltf.scene)
          return
        }
        const model = gltf.scene
        model.traverse((obj) => {
          if (obj instanceof Mesh) {
            obj.castShadow = true
          }
        })
        const bounds = new Box3().setFromObject(model)
        const size = bounds.getSize(new Vector3())
        const modelMax = Math.max(size.x, size.y, size.z)
        if (modelMax > 0) {
          model.scale.setScalar(0.75 / modelMax)
        }
        const centeredBounds = new Box3().setFromObject(model)
        const center = centeredBounds.getCenter(new Vector3())
        model.position.sub(center)

        const fallback = layerScene.drone.getObjectByName('fallback-uav')
        if (fallback) {
          layerScene.drone.remove(fallback)
          disposeObject(fallback)
        }
        layerScene.drone.add(model)
      },
      undefined,
      (error) => {
        console.warn('Failed to load uav.gltf; keeping fallback indoor UAV mesh:', error)
      },
    )

    // Hover raycasting for obstacle capsule labels (hidden by default)
    const raycaster = new Raycaster()
    const pointerNdc = new Vector2()
    const handlePointerMove = (evt: PointerEvent) => {
      const rect = renderer.domElement.getBoundingClientRect()
      if (rect.width <= 0 || rect.height <= 0) return
      pointerNdc.x = ((evt.clientX - rect.left) / rect.width) * 2 - 1
      pointerNdc.y = -((evt.clientY - rect.top) / rect.height) * 2 + 1
      raycaster.setFromCamera(pointerNdc, camera)
      const hits = raycaster.intersectObjects(layerScene.models.children, true)
      let hitId: string | null = null
      if (hits.length > 0) {
        let cur: Object3D | null = hits[0].object
        while (cur && cur !== layerScene.models) {
          if (typeof cur.userData?.assetId === 'string') {
            hitId = cur.userData.assetId
            break
          }
          cur = cur.parent
        }
      }
      if (hitId !== hoveredObstacleIdRef.current) {
        hoveredObstacleIdRef.current = hitId
        setHoveredObstacleId(hitId)
      }
    }
    const handlePointerLeave = () => {
      if (hoveredObstacleIdRef.current !== null) {
        hoveredObstacleIdRef.current = null
        setHoveredObstacleId(null)
      }
    }
    renderer.domElement.addEventListener('pointermove', handlePointerMove)
    renderer.domElement.addEventListener('pointerleave', handlePointerLeave)

    const resize = () => {
      const { clientWidth, clientHeight } = container
      renderer.setSize(clientWidth, clientHeight, false)
      camera.aspect = clientWidth / Math.max(clientHeight, 1)
      camera.updateProjectionMatrix()
    }
    const observer = new ResizeObserver(resize)
    observer.observe(container)
    resize()

    const interpolator = new DroneInterpolator()
    const startedAt = performance.now()
    let lastNow = startedAt
    let simElapsed = 0
    let smoothYaw = 0
    let smoothPitch = 0
    let frame = 0
    const projVec = new Vector3()

    const projectPin = (el: HTMLDivElement | null, worldPos: Vector3, visible: boolean) => {
      if (!el) return
      if (!visible) {
        el.style.opacity = '0'
        return
      }
      projVec.copy(worldPos).project(camera)
      if (projVec.z > 1) {
        el.style.opacity = '0'
        return
      }
      const w = container.clientWidth
      const h = container.clientHeight
      const sx = (projVec.x * 0.5 + 0.5) * w
      const sy = (-projVec.y * 0.5 + 0.5) * h
      el.style.transform = `translate3d(${sx.toFixed(1)}px, ${sy.toFixed(1)}px, 0) translate(-50%, -100%)`
      el.style.opacity = '1'
    }

    const render = (now: number) => {
      frame = requestAnimationFrame(render)
      const dt = Math.min(Math.max((now - lastNow) / 1000, 0), 0.05)
      lastNow = now
      controls.update()

      if (runningRef.current) {
        simElapsed += dt
        layerScene.animated.forEach((group, index) => {
          group.rotation.y = simElapsed * (index % 2 ? -0.4 : 0.4)
        })
        layerScene.selection.scale.setScalar(1 + Math.sin(simElapsed * 2.4) * 0.06)
        if (layerScene.wpHighlight.visible) {
          layerScene.wpHighlight.scale.setScalar(1 + Math.sin(simElapsed * 3.6) * 0.14)
        }

        const useTrajectoryPlayback =
          Boolean(indoorMap) || !fleetRef.current || Object.keys(fleetRef.current).length === 0

        if (!useTrajectoryPlayback && fleetRef.current) {
          const liveDrone =
            (selectedIdRef.current && fleetRef.current[selectedIdRef.current]) ||
            Object.values(fleetRef.current)[0]
          if (liveDrone) {
            interpolator.setTarget(liveDrone.droneId, liveDrone)
            interpolator.tick(dt)
            const cur = interpolator.get(liveDrone.droneId)
            if (cur) {
              layerScene.drone.position.set(cur.x, cur.y, cur.z)
              layerScene.drone.rotation.set(
                (cur.pitch * Math.PI) / 180,
                (cur.heading * Math.PI) / 180,
                (cur.roll * Math.PI) / 180,
              )
            }
          }
        } else if (layerScene.smoothedPoints.length > 1 && layerScene.totalLength > 1e-4) {
          const speedMpS = 1.8
          const cycleLen = layerScene.totalLength * 2
          const rawDist = (simElapsed * speedMpS) % cycleLen
          const goingForward = rawDist <= layerScene.totalLength
          const distAlong = goingForward ? rawDist : cycleLen - rawDist

          const { pos, dir } = sampleAlongArc(layerScene.smoothedPoints, layerScene.cumLengths, distAlong)
          const travelDir = goingForward ? dir : dir.clone().negate()

          const alpha = 1 - Math.exp(-10 * dt)
          layerScene.drone.position.lerp(pos, alpha)

          const targetYaw = Math.atan2(travelDir.x, travelDir.z)
          const horiz = Math.hypot(travelDir.x, travelDir.z)
          const targetPitch = -Math.atan2(travelDir.y, Math.max(horiz, 1e-4)) * 0.4
          smoothYaw = lerpAngleRad(smoothYaw, targetYaw, alpha)
          smoothPitch += (targetPitch - smoothPitch) * alpha
          layerScene.drone.rotation.set(smoothPitch, smoothYaw, 0)
        }
      }

      renderer.render(scene, camera)

      // Update compact capsule pin positions directly on DOM nodes (zero React re-renders)
      for (const pin of waypointPinsRef.current) {
        projectPin(wpPinElsRef.current[pin.key] ?? null, pin.worldPos, true)
      }
      const showAllObs = showObstacleLabelsRef.current
      const hoveredId = hoveredObstacleIdRef.current
      for (const obsPin of obstaclePinListRef.current) {
        const shouldShow = showAllObs || hoveredId === obsPin.id
        projectPin(obsPinElsRef.current[obsPin.id] ?? null, obsPin.worldPos, shouldShow)
      }
    }
    frame = requestAnimationFrame(render)

    return () => {
      disposed = true
      cancelAnimationFrame(frame)
      observer.disconnect()
      renderer.domElement.removeEventListener('pointermove', handlePointerMove)
      renderer.domElement.removeEventListener('pointerleave', handlePointerLeave)
      controls.dispose()
      disposeObject(scene)
      renderer.dispose()
      renderer.domElement.remove()
      sceneState.current = null
      cameraRef.current = null
      controlsRef.current = null
    }
  }, [mission, indoorMap, obstacles, activeWaypoints, planResult, activeAltitude])

  // Imperative layer visibility & safety inflation zone toggles (preserves camera angle)
  useEffect(() => {
    const current = sceneState.current
    if (!current) return
    current.models.visible = layers.models
    current.devices.visible = layers.devices
    current.routes.visible = layers.routes
    current.safetyZones.visible = showSafetyZones

    const asset = TWIN_ASSETS.find((item) => item.id === selectedId)
    current.selection.visible = Boolean(asset)
    if (asset) current.selection.position.set(asset.x, 0.04, asset.z)
  }, [layers, selectedId, showSafetyZones])

  // Highlight active waypoint card in 3D scene
  useEffect(() => {
    const current = sceneState.current
    if (!current) return
    if (
      typeof highlightedWaypointIndex === 'number' &&
      highlightedWaypointIndex >= 0 &&
      highlightedWaypointIndex < current.waypointPositions.length
    ) {
      const wp = current.waypointPositions[highlightedWaypointIndex]
      current.wpHighlight.position.set(wp.x, wp.y, wp.z)
      current.wpHighlight.visible = true
    } else {
      current.wpHighlight.visible = false
    }
  }, [highlightedWaypointIndex, activeWaypoints])

  // Camera preset commands (Reset Isometric / Top-Down)
  useEffect(() => {
    if (!cameraCommand || !cameraRef.current || !controlsRef.current) return
    const presets = getIsometricPreset(indoorMap)
    const preset = presets[cameraCommand.preset]
    cameraRef.current.position.set(...preset.position)
    controlsRef.current.target.set(...preset.target)
    controlsRef.current.update()
  }, [cameraCommand, indoorMap])

  // Zoom In (+) / Zoom Out (-) commands from Right Toolbar
  useEffect(() => {
    if (!zoomCommand || zoomCommand.revision <= 0 || !cameraRef.current || !controlsRef.current) return
    const cam = cameraRef.current
    const ctrls = controlsRef.current
    const offset = new Vector3().subVectors(cam.position, ctrls.target)
    const factor = zoomCommand.delta > 0 ? 0.8 : 1.25
    const nextLen = Math.max(ctrls.minDistance, Math.min(ctrls.maxDistance, offset.length() * factor))
    offset.setLength(nextLen)
    cam.position.copy(ctrls.target).add(offset)
    ctrls.update()
  }, [zoomCommand])

  useEffect(() => {
    if (focusRevision <= 0 || !cameraRef.current || !controlsRef.current) return
    const asset = TWIN_ASSETS.find((item) => item.id === selectedId)
    if (!asset) return
    cameraRef.current.position.set(asset.x + 5.5, asset.height + 4.0, asset.z + 5.5)
    controlsRef.current.target.set(asset.x, asset.height * 0.5, asset.z)
    controlsRef.current.update()
  }, [focusRevision, selectedId])

  return (
    <div ref={containerRef} className="three-twin-layer" data-testid="three-twin-layer">
      {/* Projected Compact Floating Capsule Pins Overlay */}
      <div className="pointer-events-none absolute inset-0 z-10 overflow-hidden">
        {waypointPins.map((pin, idx) => {
          const isHighlighted = highlightedWaypointIndex === idx
          const pillClass = pin.invalid
            ? 'bg-[#FF5A5F] text-white border-[#FF8589]'
            : pin.role === 'start'
              ? 'bg-[#D4FF33] text-[#0B0E11] border-[#D4FF33]'
              : pin.role === 'goal'
                ? 'bg-[#FF5A5F] text-white border-[#FF8589]'
                : 'bg-[#14181D]/90 text-[#FDE047] border-white/15'
          return (
            <div
              key={pin.key}
              ref={(el) => {
                wpPinElsRef.current[pin.key] = el
              }}
              data-testid={`pin-${pin.key}`}
              style={{ opacity: 0, willChange: 'transform, opacity' }}
              className={`absolute left-0 top-0 inline-flex items-center gap-1 rounded-full border px-2 py-0.5 text-[10px] font-semibold tracking-wide shadow-lg backdrop-blur-md transition-shadow ${pillClass} ${
                isHighlighted ? 'ring-2 ring-[#D4FF33]/70' : ''
              }`}
            >
              <span
                className={`h-1.5 w-1.5 rounded-full ${
                  pin.role === 'start'
                    ? 'bg-[#0B0E11]'
                    : pin.role === 'goal' || pin.invalid
                      ? 'bg-white'
                      : 'bg-[#FDE047]'
                }`}
              />
              <span>{pin.label}</span>
            </div>
          )
        })}

        {obstaclePinList.map((obs) => (
          <div
            key={obs.id}
            ref={(el) => {
              obsPinElsRef.current[obs.id] = el
            }}
            style={{ opacity: 0, willChange: 'transform, opacity' }}
            className="absolute left-0 top-0 inline-flex items-center gap-1 rounded-full border border-white/15 bg-[#14181D]/90 px-2 py-0.5 text-[10px] font-medium text-slate-200 shadow-lg backdrop-blur-md"
          >
            <span className="h-1.5 w-1.5 rounded-full bg-slate-400" />
            <span>{obs.name}</span>
          </div>
        ))}
      </div>
    </div>
  )
}
