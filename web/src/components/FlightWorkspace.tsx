import { useCallback, useEffect, useMemo, useState } from 'react'
import HUD, { type AlgorithmMode } from './HUD'
import ThreeTwinLayer, { type ZoomCommand } from './twin/ThreeTwinLayer'
import type { CameraPreset } from './twin/twinData'
import { useDroneWS } from '../hooks/useDroneWS'
import { useMission } from '../hooks/useMission'
import { fetchPresets, requestPlan } from '../lib/plannerApi'
import type {
  IndoorMap,
  Obstacle3D,
  PlannerAlgorithm,
  PlanResponse,
  PresetResponse,
  SmoothingMethod,
  Vector3M,
} from '../types/drone'

const FALLBACK_MAP: IndoorMap = {
  id: 'family_house',
  name: 'Family House (14m x 12m x 3m)',
  widthX: 14,
  depthZ: 12,
  heightY: 3,
  resolution: 0.1,
  uavRadius: 0.35,
  obstacles: [],
  defaultWaypoints: [
    { x: -4.0, y: 1.4, z: -3.2 },
    { x: 2.5, y: 1.6, z: -2.5 },
    { x: 2.5, y: 1.5, z: 1.8 },
    { x: 4.5, y: 1.4, z: 4.2 },
  ],
}

export default function FlightWorkspace() {
  const { fleet, droneIds } = useDroneWS()
  const { mission } = useMission()
  const [selectedId, setSelectedId] = useState<string>('')

  // Backend presets & map editor state
  const [presets, setPresets] = useState<PresetResponse[]>([])
  const [presetsLoading, setPresetsLoading] = useState<boolean>(true)
  const [presetsError, setPresetsError] = useState<string | null>(null)
  const [activeMapId, setActiveMapId] = useState<string>('family_house')
  const [customObstacles, setCustomObstacles] = useState<Obstacle3D[]>([])
  const [activeY, setActiveY] = useState<number>(1.5)

  const [startPoint, setStartPoint] = useState<Vector3M>({ x: -4.0, y: 1.4, z: -3.2 })
  const [inspectionWaypoints, setInspectionWaypoints] = useState<Vector3M[]>([
    { x: 2.5, y: 1.6, z: -2.5 },
    { x: 2.5, y: 1.5, z: 1.8 },
  ])
  const [goalPoint, setGoalPoint] = useState<Vector3M>({ x: 4.5, y: 1.4, z: 4.2 })

  const [algorithmMode, setAlgorithmMode] = useState<AlgorithmMode>('astar')
  const [smoothing, setSmoothing] = useState<SmoothingMethod>('bspline')
  const [planning, setPlanning] = useState<boolean>(false)
  const [planResult, setPlanResult] = useState<PlanResponse | null>(null)
  const [planError, setPlanError] = useState<string | null>(null)

  // Floating HUD & 3D Diorama interactive states
  const [activeWaypointIdx, setActiveWaypointIdx] = useState<number>(0)
  const [uavPlaying, setUavPlaying] = useState<boolean>(true)
  const [showSafetyZones, setShowSafetyZones] = useState<boolean>(false)
  const [showObstacleLabels, setShowObstacleLabels] = useState<boolean>(false)
  const [isTopDown, setIsTopDown] = useState<boolean>(false)
  const [cameraCommand, setCameraCommand] = useState<{ preset: CameraPreset; revision: number }>({
    preset: 'overview',
    revision: 0,
  })
  const [zoomCommand, setZoomCommand] = useState<ZoomCommand>({ delta: 0, revision: 0 })

  const algorithms = useMemo<PlannerAlgorithm[]>(() => {
    if (algorithmMode === 'both') return ['astar', 'rrt_star']
    return [algorithmMode]
  }, [algorithmMode])

  const applyPresetDefaults = useCallback((map: IndoorMap) => {
    setActiveMapId(map.id)
    setCustomObstacles([])
    setPlanResult(null)
    setPlanError(null)
    setActiveWaypointIdx(0)
    setIsTopDown(false)
    const defaultY = map.defaultWaypoints?.[0]?.y ?? Math.min(1.5, Number((map.heightY / 2).toFixed(1)))
    setActiveY(defaultY)

    const wps = map.defaultWaypoints ?? []
    if (wps.length >= 2) {
      setStartPoint(wps[0])
      setInspectionWaypoints(wps.slice(1, -1))
      setGoalPoint(wps[wps.length - 1])
    } else {
      setStartPoint({ x: -map.widthX / 3, y: defaultY, z: -map.depthZ / 3 })
      setInspectionWaypoints([])
      setGoalPoint({ x: map.widthX / 3, y: defaultY, z: map.depthZ / 3 })
    }
  }, [])

  useEffect(() => {
    const controller = new AbortController()
    setPresetsLoading(true)
    fetchPresets(controller.signal)
      .then((data) => {
        setPresets(data)
        setPresetsError(null)
        if (data.length > 0) {
          applyPresetDefaults(data[0].map)
        }
      })
      .catch((err) => {
        if (err instanceof DOMException && err.name === 'AbortError') return
        setPresetsError(err instanceof Error ? err.message : 'Failed to load presets')
      })
      .finally(() => setPresetsLoading(false))

    return () => controller.abort()
  }, [applyPresetDefaults])

  useEffect(() => {
    if (!selectedId && droneIds.length > 0) setSelectedId(droneIds[0])
  }, [droneIds, selectedId])

  const activeMap = useMemo<IndoorMap>(() => {
    return presets.find((p) => p.map.id === activeMapId)?.map ?? FALLBACK_MAP
  }, [presets, activeMapId])

  const allObstacles = useMemo<Obstacle3D[]>(() => {
    return [...activeMap.obstacles, ...customObstacles]
  }, [activeMap.obstacles, customObstacles])

  const allWaypoints = useMemo<Vector3M[]>(() => {
    return [startPoint, ...inspectionWaypoints, goalPoint]
  }, [startPoint, inspectionWaypoints, goalPoint])

  const handleSelectPreset = (mapId: string) => {
    const found = presets.find((p) => p.map.id === mapId)
    if (found) applyPresetDefaults(found.map)
  }

  const planConstraints = useMemo(
    () => ({
      maxSpeed: 2.5,
      maxAccel: 1.5,
      maxCurvature: 2.857,
      uavRadius: activeMap.uavRadius,
    }),
    [activeMap.uavRadius],
  )

  const handleRunPlanner = async () => {
    setPlanning(true)
    setPlanError(null)
    try {
      const response = await requestPlan({
        mapId: activeMap.id,
        algorithms,
        smoothing,
        waypoints: allWaypoints,
        constraints: planConstraints,
        obstaclesOverride: customObstacles.length > 0 ? allObstacles : undefined,
      })
      setPlanResult(response)
    } catch (err) {
      setPlanResult(null)
      setPlanError(err instanceof Error ? err.message : 'Planner request failed')
    } finally {
      setPlanning(false)
    }
  }

  const exportContext = useMemo(
    () => ({
      map: activeMap,
      obstacles: allObstacles,
      waypoints: allWaypoints,
      constraints: planConstraints,
      smoothing,
    }),
    [activeMap, allObstacles, allWaypoints, planConstraints, smoothing],
  )

  const handleToggleTopDown = (topDown: boolean) => {
    setIsTopDown(topDown)
    setCameraCommand((prev) => ({
      preset: topDown ? 'top' : 'overview',
      revision: prev.revision + 1,
    }))
  }

  const handleResetCamera = () => {
    setIsTopDown(false)
    setCameraCommand((prev) => ({
      preset: 'overview',
      revision: prev.revision + 1,
    }))
  }

  const handleZoom = (delta: number) => {
    setZoomCommand((prev) => ({ delta, revision: prev.revision + 1 }))
  }

  return (
    <section
      className="relative h-full w-full overflow-hidden bg-[#0B0E11]"
      aria-label="Indoor UAV 3D Path Planner"
    >
      <ThreeTwinLayer
        selectedId={selectedId}
        fleet={fleet}
        mission={mission}
        indoorMap={activeMap}
        obstacles={allObstacles}
        waypoints={allWaypoints}
        planResult={planResult}
        activeAltitude={activeY}
        running={uavPlaying}
        cameraCommand={cameraCommand}
        zoomCommand={zoomCommand}
        showSafetyZones={showSafetyZones}
        showObstacleLabels={showObstacleLabels}
        highlightedWaypointIndex={activeWaypointIdx}
      />

      <HUD
        presets={presets}
        presetsLoading={presetsLoading}
        presetsError={presetsError}
        activeMap={activeMap}
        obstacles={allObstacles}
        activeY={activeY}
        onChangeActiveY={setActiveY}
        onSelectPreset={handleSelectPreset}
        algorithmMode={algorithmMode}
        onChangeAlgorithmMode={setAlgorithmMode}
        smoothing={smoothing}
        onChangeSmoothing={setSmoothing}
        startPoint={startPoint}
        inspectionWaypoints={inspectionWaypoints}
        goalPoint={goalPoint}
        onSetStart={(p) => {
          setStartPoint(p)
          setPlanResult(null)
        }}
        onAddWaypoint={(p) => {
          setInspectionWaypoints((prev) => [...prev, p])
          setPlanResult(null)
        }}
        onRemoveWaypoint={(idx) => {
          setInspectionWaypoints((prev) => prev.filter((_, i) => i !== idx))
          setActiveWaypointIdx(0)
          setPlanResult(null)
        }}
        onSetGoal={(p) => {
          setGoalPoint(p)
          setPlanResult(null)
        }}
        onAddObstacle={(obs) => {
          setCustomObstacles((prev) => [...prev, obs])
          setPlanResult(null)
        }}
        onClearWaypoints={() => {
          setInspectionWaypoints([])
          setActiveWaypointIdx(0)
          setPlanResult(null)
        }}
        onResetMap={() => applyPresetDefaults(activeMap)}
        backendOnline={presets.length > 0 && !presetsError}
        planning={planning}
        planResult={planResult}
        planError={planError}
        onRunPlanner={() => void handleRunPlanner()}
        exportContext={exportContext}
        activeWaypointIdx={activeWaypointIdx}
        onSelectWaypoint={setActiveWaypointIdx}
        uavPlaying={uavPlaying}
        onToggleUavPlaying={setUavPlaying}
        showSafetyZones={showSafetyZones}
        onToggleSafetyZones={setShowSafetyZones}
        showObstacleLabels={showObstacleLabels}
        onToggleObstacleLabels={setShowObstacleLabels}
        isTopDown={isTopDown}
        onToggleTopDown={handleToggleTopDown}
        onResetCamera={handleResetCamera}
        onZoomIn={() => handleZoom(1)}
        onZoomOut={() => handleZoom(-1)}
      />
    </section>
  )
}
