import { useEffect, useRef } from 'react'
import {
  AmbientLight,
  AxesHelper,
  Box3,
  BoxGeometry,
  BufferGeometry,
  CanvasTexture,
  CatmullRomCurve3,
  Color,
  ConeGeometry,
  CylinderGeometry,
  DirectionalLight,
  DoubleSide,
  Float32BufferAttribute,
  GridHelper,
  Group,
  Line,
  LineBasicMaterial,
  LineDashedMaterial,
  Mesh,
  MeshBasicMaterial,
  MeshStandardMaterial,
  Object3D,
  PerspectiveCamera,
  PlaneGeometry,
  Scene,
  SphereGeometry,
  Sprite,
  SpriteMaterial,
  SRGBColorSpace,
  TorusGeometry,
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
  CAMERA_PRESETS,
  INDOOR_FLOOR_SIZE,
  INDOOR_GRID_DIVISIONS,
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

interface Props {
  selectedId?: string
  layers?: TwinLayers
  running?: boolean
  cameraCommand?: { preset: CameraPreset; revision: number }
  focusRevision?: number
  fleet?: DroneFleet
  mission?: Mission | null
  indoorMap?: IndoorMap | null
  obstacles?: Obstacle3D[]
  waypoints?: Vector3M[]
  planResult?: PlanResponse | null
  activeAltitude?: number
}

interface LayerScene {
  root: Group
  models: Group
  devices: Group
  routes: Group
  labels: Group
  selection: Mesh
  drone: Group
  animated: Group[]
  smoothedPoints: Vector3[]
  cumLengths: number[]
  totalLength: number
}

const DEFAULT_LAYERS: TwinLayers = {
  models: true,
  devices: true,
  routes: true,
  labels: true,
}

function createTextSprite(text: string) {
  const canvas = document.createElement('canvas')
  canvas.width = 320
  canvas.height = 72
  const context = canvas.getContext('2d')!
  context.fillStyle = 'rgba(7, 17, 22, 0.86)'
  context.fillRect(0, 0, canvas.width, canvas.height)
  context.strokeStyle = '#63e6be'
  context.lineWidth = 2
  context.strokeRect(1, 1, canvas.width - 2, canvas.height - 2)
  context.fillStyle = '#e7f8f2'
  context.font = '500 22px "Segoe UI", "Microsoft YaHei", sans-serif'
  context.textAlign = 'center'
  context.textBaseline = 'middle'
  context.fillText(text, canvas.width / 2, canvas.height / 2)
  const texture = new CanvasTexture(canvas)
  texture.colorSpace = SRGBColorSpace
  const sprite = new Sprite(new SpriteMaterial({ map: texture, transparent: true, depthTest: false }))
  sprite.scale.set(2.6, 0.58, 1)
  return sprite
}

function createBoxObstacle(width: number, height: number, depth: number, isWarning: boolean) {
  const group = new Group()
  const body = new Mesh(
    new BoxGeometry(width, height, depth),
    new MeshStandardMaterial({
      color: isWarning ? 0x5c4b28 : 0x273d42,
      roughness: 0.72,
      metalness: 0.18,
      emissive: new Color(isWarning ? 0x241700 : 0x051415),
    }),
  )
  body.position.y = height / 2
  group.add(body)

  const cap = new Mesh(
    new BoxGeometry(width + 0.06, 0.08, depth + 0.06),
    new MeshStandardMaterial({
      color: isWarning ? 0xf6b94a : 0x69d4bd,
      metalness: 0.3,
      roughness: 0.45,
    }),
  )
  cap.position.y = height + 0.04
  group.add(cap)
  return group
}

function createBeacon(height: number) {
  const group = new Group()
  const mast = new Mesh(
    new CylinderGeometry(0.08, 0.14, height, 8),
    new MeshStandardMaterial({ color: 0x93a7aa, metalness: 0.8, roughness: 0.28 }),
  )
  mast.position.y = height / 2
  group.add(mast)

  const ring = new Mesh(
    new TorusGeometry(0.32, 0.035, 8, 24),
    new MeshBasicMaterial({ color: 0x5ee8c6 }),
  )
  ring.rotation.x = Math.PI / 2
  ring.position.y = height * 0.78
  group.add(ring)

  const tip = new Mesh(new ConeGeometry(0.14, 0.3, 8), new MeshBasicMaterial({ color: 0xff5d5d }))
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
  group.add(stem)

  const head = new Mesh(
    new CylinderGeometry(0.22, 0.22, 0.24, 12),
    new MeshBasicMaterial({ color: 0x59e1bd }),
  )
  head.position.y = height
  group.add(head)
  group.userData.rotate = true
  return group
}

function createFallbackDrone() {
  const fallback = new Group()
  fallback.name = 'fallback-uav'
  const bodyMaterial = new MeshStandardMaterial({ color: 0xf2f8f5, metalness: 0.42, roughness: 0.36 })
  const darkMaterial = new MeshStandardMaterial({ color: 0x172426, metalness: 0.7, roughness: 0.28 })
  const body = new Mesh(new BoxGeometry(0.36, 0.1, 0.24), bodyMaterial)
  fallback.add(body)
  for (const rotation of [Math.PI / 4, -Math.PI / 4]) {
    const arm = new Mesh(new BoxGeometry(0.76, 0.04, 0.05), darkMaterial)
    arm.rotation.y = rotation
    fallback.add(arm)
  }
  for (const [x, z] of [[-0.27, -0.27], [0.27, -0.27], [-0.27, 0.27], [0.27, 0.27]]) {
    const rotor = new Mesh(
      new TorusGeometry(0.14, 0.014, 6, 24),
      new MeshBasicMaterial({ color: 0x72f1d0, transparent: true, opacity: 0.9 }),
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
    const redColor = new Color(0xff3b3b)

    // Render each algorithm's rawPath (dashed) and smoothedTrajectory (bright solid w/ vertexColors)
    for (const res of plannedResults) {
      const pathVecs = res.rawPath.map((p) => new Vector3(p.x, p.y, p.z))
      const rawGeo = new BufferGeometry().setFromPoints(pathVecs)
      const dashColor = res.algorithm === 'rrt_star' ? 0xc084fc : 0xffbe55
      const rawMat = new LineDashedMaterial({
        color: dashColor,
        dashSize: 0.32,
        gapSize: 0.18,
        transparent: true,
        opacity: 0.6,
      })
      const rawLine = new Line(rawGeo, rawMat)
      rawLine.computeLineDistances()
      group.add(rawLine)

      if (res.smoothedTrajectory && res.smoothedTrajectory.length >= 2) {
        const trajVecs = res.smoothedTrajectory.map((p) => new Vector3(p.x, p.y, p.z))
        const baseColor = new Color(res.algorithm === 'rrt_star' ? 0xf0abfc : 0xfde047)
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

    // Drive UAV along the primary feasible planned trajectory (fallback to first planned result)
    const trajSource =
      primaryFeasible && primaryFeasible.smoothedTrajectory.length >= 2
        ? primaryFeasible.smoothedTrajectory.map((p) => new Vector3(p.x, p.y, p.z))
        : primaryFeasible
          ? primaryFeasible.rawPath.map((p) => new Vector3(p.x, p.y, p.z))
          : rawVectors
    smoothedPoints = densifyPolyline(trajSource, 0.2)
  } else {
    // Preview / failed-plan fallback: waypoint validation segments + preview curve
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
          ? new LineDashedMaterial({ color: 0x5eead4, dashSize: 0.25, gapSize: 0.15, transparent: true, opacity: 0.65 })
          : new LineDashedMaterial({ color: 0xff5d5d, dashSize: 0.3, gapSize: 0.2 })
        const line = new Line(segGeo, mat)
        line.computeLineDistances()
        group.add(line)
      }
    } else {
      const rawGeometry = new BufferGeometry().setFromPoints(rawVectors)
      const rawMaterial = new LineDashedMaterial({
        color: 0xffbe55,
        dashSize: 0.35,
        gapSize: 0.2,
        transparent: true,
        opacity: 0.65,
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
        color: isFeasible ? 0x63e6be : 0xff7b7b,
        transparent: true,
        opacity: 0.95,
      }),
    )
    group.add(smoothLine)
  }

  const wpVals = planResult?.waypointValidation
  for (let i = 0; i < rawVectors.length; i++) {
    const isStart = i === 0
    const isGoal = i === rawVectors.length - 1
    const isInvalid = wpVals?.[i] && !wpVals[i].isFree
    const color = isInvalid ? 0xff4d4f : isStart ? 0x22c55e : isGoal ? 0xf43f5e : 0xffd166
    const marker = new Mesh(
      new SphereGeometry(isStart || isGoal ? 0.18 : 0.14, 14, 14),
      new MeshBasicMaterial({ color }),
    )
    marker.position.copy(rawVectors[i])
    group.add(marker)

    // Vertical drop-line to floor (Y = 0) so altitude is clearly readable in 3D
    const dropGeo = new BufferGeometry().setFromPoints([
      rawVectors[i],
      new Vector3(rawVectors[i].x, 0.02, rawVectors[i].z),
    ])
    const dropLine = new Line(
      dropGeo,
      new LineBasicMaterial({ color, transparent: true, opacity: 0.35 }),
    )
    group.add(dropLine)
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
  const labels = new Group()
  const animated: Group[] = []
  root.add(models, devices, routes, labels)

  const floorW = indoorMap?.widthX ?? INDOOR_FLOOR_SIZE
  const floorD = indoorMap?.depthZ ?? INDOOR_FLOOR_SIZE
  const gridSize = Math.max(INDOOR_FLOOR_SIZE, Math.ceil(Math.max(floorW, floorD)))

  // Indoor Cartesian floor (Y = 0)
  const floorPlane = new Mesh(
    new PlaneGeometry(floorW, floorD),
    new MeshStandardMaterial({
      color: 0x0b1a1d,
      roughness: 0.92,
      metalness: 0.08,
      side: DoubleSide,
    }),
  )
  floorPlane.rotation.x = -Math.PI / 2
  floorPlane.position.y = -0.005
  root.add(floorPlane)

  const gridHelper = new GridHelper(gridSize, Math.max(INDOOR_GRID_DIVISIONS, gridSize), 0x63e6be, 0x1e383b)
  gridHelper.position.y = 0
  root.add(gridHelper)

  // Active altitude slice indicator outline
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
      new LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.45 }),
    )
    routes.add(sliceOutline)
  }

  const axesHelper = new AxesHelper(2.2)
  axesHelper.position.set(-floorW / 2, 0.02, -floorD / 2)
  root.add(axesHelper)

  if (obstacles && obstacles.length > 0) {
    for (const obs of obstacles) {
      const meshGroup = createBoxObstacle(
        obs.size.x,
        obs.size.y,
        obs.size.z,
        obs.status === 'warning',
      )
      meshGroup.position.set(obs.position.x, obs.position.y, obs.position.z)
      meshGroup.userData.assetId = obs.id
      models.add(meshGroup)

      const label = createTextSprite(obs.name)
      label.position.set(obs.position.x, obs.position.y + obs.size.y + 0.55, obs.position.z)
      labels.add(label)
    }
  } else {
    for (const asset of TWIN_ASSETS) {
      const assetGroup = asset.kind === 'communication'
        ? createBeacon(asset.height)
        : asset.kind === 'environment'
          ? createSensorNode(asset.height)
          : createBoxObstacle(asset.width, asset.height, asset.depth, asset.status === 'warning')

      assetGroup.position.set(asset.x, 0, asset.z)
      assetGroup.userData.assetId = asset.id
      if (assetGroup.userData.rotate) animated.push(assetGroup)
      if (asset.kind === 'communication' || asset.kind === 'environment') devices.add(assetGroup)
      else models.add(assetGroup)

      const label = createTextSprite(asset.name)
      label.position.set(asset.x, asset.height + 0.65, asset.z)
      labels.add(label)
    }
  }

  const selection = new Mesh(
    new TorusGeometry(1.4, 0.07, 10, 48),
    new MeshBasicMaterial({ color: 0xffd166, transparent: true, opacity: 0.95, depthTest: false }),
  )
  selection.rotation.x = Math.PI / 2
  selection.position.y = 0.06
  selection.visible = false
  root.add(selection)

  const { group: routeGroup, smoothedPoints, cumLengths, totalLength } = buildRouteVisuals(waypoints, planResult)
  routes.add(routeGroup)

  const drone = new Group()
  drone.add(createFallbackDrone())
  if (smoothedPoints.length > 0) drone.position.copy(smoothedPoints[0])
  routes.add(drone)

  return { root, models, devices, routes, labels, selection, drone, animated, smoothedPoints, cumLengths, totalLength }
}

function disposeObject(object: Object3D) {
  object.traverse((node) => {
    if (node instanceof Mesh || node instanceof Line) {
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
  focusRevision = 0,
  fleet,
  mission,
  indoorMap,
  obstacles,
  waypoints,
  planResult,
  activeAltitude,
}: Props) {
  const containerRef = useRef<HTMLDivElement>(null)
  const sceneState = useRef<LayerScene | null>(null)
  const cameraRef = useRef<PerspectiveCamera | null>(null)
  const controlsRef = useRef<OrbitControls | null>(null)
  const runningRef = useRef(running)
  const fleetRef = useRef<DroneFleet | undefined>(fleet)
  const selectedIdRef = useRef(selectedId)

  runningRef.current = running
  fleetRef.current = fleet
  selectedIdRef.current = selectedId

  useEffect(() => {
    const container = containerRef.current
    if (!container) return

    const renderer = new WebGLRenderer({ alpha: true, antialias: true, powerPreference: 'high-performance' })
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2))
    renderer.outputColorSpace = SRGBColorSpace
    renderer.setClearColor(0x071214, 1)
    container.appendChild(renderer.domElement)

    const scene = new Scene()
    const camera = new PerspectiveCamera(48, 1, 0.1, 200)
    const initialPreset = CAMERA_PRESETS.overview
    camera.position.set(...initialPreset.position)
    cameraRef.current = camera

    const controls = new OrbitControls(camera, renderer.domElement)
    controls.enableDamping = true
    controls.dampingFactor = 0.08
    controls.maxPolarAngle = Math.PI / 2 - 0.03
    controls.minDistance = 3
    controls.maxDistance = 42
    controls.target.set(...initialPreset.target)
    controls.update()
    controlsRef.current = controls

    scene.add(new AmbientLight(0xc8fff1, 1.5))
    const keyLight = new DirectionalLight(0xfff3d5, 2.6)
    keyLight.position.set(10, 18, 12)
    scene.add(keyLight)
    const fillLight = new DirectionalLight(0x63e6be, 0.9)
    fillLight.position.set(-12, 8, -10)
    scene.add(fillLight)

    const activeWaypoints = waypoints && waypoints.length >= 2
      ? waypoints
      : mission?.drones?.[0]?.route?.length
        ? mission.drones[0].route
        : INSPECTION_WAYPOINTS

    const layerScene = buildLayerScene(activeWaypoints, indoorMap, obstacles, planResult, activeAltitude)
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
        const bounds = new Box3().setFromObject(model)
        const size = bounds.getSize(new Vector3())
        const maxDim = Math.max(size.x, size.y, size.z)
        if (maxDim > 0) {
          model.scale.setScalar(0.75 / maxDim)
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
    let smoothYaw = 0
    let smoothPitch = 0
    let frame = 0
    const render = (now: number) => {
      frame = requestAnimationFrame(render)
      const dt = Math.min(Math.max((now - lastNow) / 1000, 0), 0.05)
      lastNow = now
      controls.update()

      if (runningRef.current) {
        const time = Math.max(0, (now - startedAt) / 1000)
        layerScene.animated.forEach((group, index) => {
          group.rotation.y = time * (index % 2 ? -0.4 : 0.4)
        })
        layerScene.selection.scale.setScalar(1 + Math.sin(time * 2.4) * 0.06)

        const useTrajectoryPlayback = Boolean(indoorMap) || !fleetRef.current || Object.keys(fleetRef.current).length === 0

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
          // Smooth constant-speed ping-pong traversal along the exact rendered trajectory curve
          const speedMpS = 1.8
          const cycleLen = layerScene.totalLength * 2
          const rawDist = (time * speedMpS) % cycleLen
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
    }
    frame = requestAnimationFrame(render)

    return () => {
      disposed = true
      cancelAnimationFrame(frame)
      observer.disconnect()
      controls.dispose()
      disposeObject(scene)
      renderer.dispose()
      renderer.domElement.remove()
      sceneState.current = null
      cameraRef.current = null
      controlsRef.current = null
    }
  }, [mission, indoorMap, obstacles, waypoints, planResult, activeAltitude])

  useEffect(() => {
    const current = sceneState.current
    if (!current) return
    current.models.visible = layers.models
    current.devices.visible = layers.devices
    current.routes.visible = layers.routes
    current.labels.visible = layers.labels

    const asset = TWIN_ASSETS.find((item) => item.id === selectedId)
    current.selection.visible = Boolean(asset)
    if (asset) current.selection.position.set(asset.x, 0.06, asset.z)
  }, [layers, selectedId])

  useEffect(() => {
    if (!cameraCommand || !cameraRef.current || !controlsRef.current) return
    const preset = CAMERA_PRESETS[cameraCommand.preset]
    cameraRef.current.position.set(...preset.position)
    controlsRef.current.target.set(...preset.target)
    controlsRef.current.update()
  }, [cameraCommand])

  useEffect(() => {
    if (focusRevision <= 0 || !cameraRef.current || !controlsRef.current) return
    const asset = TWIN_ASSETS.find((item) => item.id === selectedId)
    if (!asset) return
    cameraRef.current.position.set(asset.x + 5.5, asset.height + 4.0, asset.z + 5.5)
    controlsRef.current.target.set(asset.x, asset.height * 0.5, asset.z)
    controlsRef.current.update()
  }, [focusRevision, selectedId])

  return <div ref={containerRef} className="three-twin-layer" data-testid="three-twin-layer" />
}
