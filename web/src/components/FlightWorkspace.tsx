import { useCallback, useEffect, useMemo, useState } from 'react'
import HUD from './HUD'
import IndoorMapEditor from './IndoorMapEditor'
import ThreeTwinLayer from './twin/ThreeTwinLayer'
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
  name: 'Family House (12m x 10m x 3m)',
  widthX: 12,
  depthZ: 10,
  heightY: 3,
  resolution: 0.1,
  uavRadius: 0.35,
  obstacles: [],
  defaultWaypoints: [
    { x: 0, y: 1.5, z: -3.0 },
    { x: 0, y: 1.5, z: 0.0 },
    { x: 0, y: 1.5, z: 3.0 },
  ],
}

export default function FlightWorkspace() {
  const { fleet, droneIds, connected } = useDroneWS()
  const { mission, error: missionError } = useMission()
  const [selectedId, setSelectedId] = useState<string>('')

  // Backend presets & map editor state
  const [presets, setPresets] = useState<PresetResponse[]>([])
  const [presetsLoading, setPresetsLoading] = useState<boolean>(true)
  const [presetsError, setPresetsError] = useState<string | null>(null)
  const [activeMapId, setActiveMapId] = useState<string>('family_house')
  const [customObstacles, setCustomObstacles] = useState<Obstacle3D[]>([])
  const [activeY, setActiveY] = useState<number>(1.5)

  const [startPoint, setStartPoint] = useState<Vector3M>({ x: 0, y: 1.5, z: -3.0 })
  const [inspectionWaypoints, setInspectionWaypoints] = useState<Vector3M[]>([{ x: 0, y: 1.5, z: 0.0 }])
  const [goalPoint, setGoalPoint] = useState<Vector3M>({ x: 0, y: 1.5, z: 3.0 })

  const [algorithms, setAlgorithms] = useState<PlannerAlgorithm[]>(['astar'])
  const [smoothing, setSmoothing] = useState<SmoothingMethod>('bspline')
  const [planning, setPlanning] = useState<boolean>(false)
  const [planResult, setPlanResult] = useState<PlanResponse | null>(null)
  const [planError, setPlanError] = useState<string | null>(null)

  const applyPresetDefaults = useCallback((map: IndoorMap) => {
    setActiveMapId(map.id)
    setCustomObstacles([])
    setPlanResult(null)
    setPlanError(null)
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

  const handleToggleAlgorithm = (algo: PlannerAlgorithm) => {
    setAlgorithms((prev) => {
      if (prev.includes(algo)) {
        return prev.length > 1 ? prev.filter((item) => item !== algo) : prev
      }
      return [...prev, algo]
    })
  }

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

  const planConstraints = useMemo(
    () => ({
      maxSpeed: 2.5,
      maxAccel: 1.5,
      maxCurvature: 2.857,
      uavRadius: activeMap.uavRadius,
    }),
    [activeMap.uavRadius],
  )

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

  const selectedDrone = selectedId ? fleet[selectedId] ?? null : null

  return (
    <section className="project-workspace flight-workspace" aria-label="室内无人机路径规划与仿真">
      <ThreeTwinLayer
        selectedId={selectedId}
        fleet={fleet}
        mission={mission}
        indoorMap={activeMap}
        obstacles={allObstacles}
        waypoints={allWaypoints}
        planResult={planResult}
        activeAltitude={activeY}
        running
      />

      <HUD
        droneState={selectedDrone}
        connected={connected}
        droneIds={droneIds}
        selectedId={selectedId}
        onSelectDrone={setSelectedId}
        missionName={activeMap.name}
        missionError={missionError}
        backendOnline={presets.length > 0 && !presetsError}
        planning={planning}
        planResult={planResult}
        planError={planError}
        exportContext={exportContext}
      />

      <IndoorMapEditor
        presets={presets}
        presetsLoading={presetsLoading}
        presetsError={presetsError}
        activeMap={activeMap}
        obstacles={allObstacles}
        activeY={activeY}
        onChangeActiveY={setActiveY}
        onSelectPreset={handleSelectPreset}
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
          setPlanResult(null)
        }}
        onResetMap={() => applyPresetDefaults(activeMap)}
        algorithms={algorithms}
        onToggleAlgorithm={handleToggleAlgorithm}
        smoothing={smoothing}
        onChangeSmoothing={setSmoothing}
        planResult={planResult}
        planning={planning}
        onRunPlanner={() => void handleRunPlanner()}
      />
    </section>
  )
}
