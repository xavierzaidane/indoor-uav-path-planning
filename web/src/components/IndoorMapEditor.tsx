import { useEffect, useRef, useState } from 'react'
import {
  Box,
  Flag,
  Layers,
  MapPin,
  Play,
  RotateCcw,
  Target,
  Trash2,
} from 'lucide-react'
import {
  canvasToWorld,
  classifyObstacleAtAltitude,
  computeCanvasViewport,
  worldToCanvas,
} from '../lib/mapCanvas'
import type {
  IndoorMap,
  Obstacle3D,
  PlannerAlgorithm,
  PlanResponse,
  PresetResponse,
  SmoothingMethod,
  Vector3M,
} from '../types/drone'

export type MapEditorTool = 'start' | 'waypoint' | 'goal' | 'obstacle'

interface Props {
  presets: PresetResponse[]
  presetsLoading: boolean
  presetsError: string | null
  activeMap: IndoorMap
  obstacles: Obstacle3D[]
  activeY: number
  onChangeActiveY: (y: number) => void
  onSelectPreset: (mapId: string) => void
  startPoint: Vector3M
  inspectionWaypoints: Vector3M[]
  goalPoint: Vector3M
  onSetStart: (p: Vector3M) => void
  onAddWaypoint: (p: Vector3M) => void
  onSetGoal: (p: Vector3M) => void
  onAddObstacle: (obs: Obstacle3D) => void
  onClearWaypoints: () => void
  onResetMap: () => void
  algorithms: PlannerAlgorithm[]
  onToggleAlgorithm: (algo: PlannerAlgorithm) => void
  smoothing: SmoothingMethod
  onChangeSmoothing: (method: SmoothingMethod) => void
  planResult: PlanResponse | null
  planning: boolean
  onRunPlanner: () => void
}

const CANVAS_W = 308
const CANVAS_H = 236
const CANVAS_PAD = 22

export default function IndoorMapEditor({
  presets,
  presetsLoading,
  presetsError,
  activeMap,
  obstacles,
  activeY,
  onChangeActiveY,
  onSelectPreset,
  startPoint,
  inspectionWaypoints,
  goalPoint,
  onSetStart,
  onAddWaypoint,
  onSetGoal,
  onAddObstacle,
  onClearWaypoints,
  onResetMap,
  algorithms,
  onToggleAlgorithm,
  smoothing,
  onChangeSmoothing,
  planResult,
  planning,
  onRunPlanner,
}: Props) {
  const canvasRef = useRef<HTMLCanvasElement>(null)
  const [tool, setTool] = useState<MapEditorTool>('waypoint')
  const [hoverXZ, setHoverXZ] = useState<{ x: number; z: number } | null>(null)
  const [obsSize, setObsSize] = useState({ x: 1.2, y: 2.0, z: 1.2 })
  const customObsCounter = useRef(1)

  // Draw 2D top-down slice on HTML5 Canvas
  useEffect(() => {
    const canvas = canvasRef.current
    if (!canvas) return
    const ctx = canvas.getContext('2d')
    if (!ctx) return

    const dpr = Math.min(window.devicePixelRatio || 1, 2)
    if (canvas.width !== CANVAS_W * dpr || canvas.height !== CANVAS_H * dpr) {
      canvas.width = CANVAS_W * dpr
      canvas.height = CANVAS_H * dpr
    }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0)

    // Background
    ctx.fillStyle = '#071316'
    ctx.fillRect(0, 0, CANVAS_W, CANVAS_H)

    const { widthX, depthZ, uavRadius } = activeMap
    const vp = computeCanvasViewport(widthX, depthZ, CANVAS_W, CANVAS_H, CANVAS_PAD)

    // Floor area
    ctx.fillStyle = '#0b1d21'
    ctx.fillRect(vp.offsetX, vp.offsetY, vp.drawW, vp.drawH)

    // 1-meter grid lines
    ctx.strokeStyle = 'rgba(99, 230, 190, 0.12)'
    ctx.lineWidth = 1
    ctx.beginPath()
    for (let x = Math.ceil(-widthX / 2); x <= Math.floor(widthX / 2); x += 1) {
      const { px } = worldToCanvas(x, 0, widthX, depthZ, CANVAS_W, CANVAS_H, CANVAS_PAD)
      ctx.moveTo(px, vp.offsetY)
      ctx.lineTo(px, vp.offsetY + vp.drawH)
    }
    for (let z = Math.ceil(-depthZ / 2); z <= Math.floor(depthZ / 2); z += 1) {
      const { py } = worldToCanvas(0, z, widthX, depthZ, CANVAS_W, CANVAS_H, CANVAS_PAD)
      ctx.moveTo(vp.offsetX, py)
      ctx.lineTo(vp.offsetX + vp.drawW, py)
    }
    ctx.stroke()

    // Origin axes crosshair
    const origin = worldToCanvas(0, 0, widthX, depthZ, CANVAS_W, CANVAS_H, CANVAS_PAD)
    ctx.strokeStyle = 'rgba(99, 230, 190, 0.3)'
    ctx.beginPath()
    ctx.moveTo(origin.px - 6, origin.py)
    ctx.lineTo(origin.px + 6, origin.py)
    ctx.moveTo(origin.px, origin.py - 6)
    ctx.lineTo(origin.px, origin.py + 6)
    ctx.stroke()

    // Room boundary
    ctx.strokeStyle = '#4dd8b5'
    ctx.lineWidth = 1.5
    ctx.strokeRect(vp.offsetX, vp.offsetY, vp.drawW, vp.drawH)

    // Pass 1: Inflated safety zones for obstacles intersecting activeY
    for (const obs of obstacles) {
      const state = classifyObstacleAtAltitude(obs, activeY, uavRadius)
      if (state === 'clear') continue

      const topLeft = worldToCanvas(
        obs.position.x - obs.size.x / 2 - uavRadius,
        obs.position.z - obs.size.z / 2 - uavRadius,
        widthX,
        depthZ,
        CANVAS_W,
        CANVAS_H,
        CANVAS_PAD,
      )
      const wPx = (obs.size.x + 2 * uavRadius) * vp.scale
      const hPx = (obs.size.z + 2 * uavRadius) * vp.scale

      ctx.fillStyle =
        state === 'inflated'
          ? 'rgba(246, 185, 74, 0.24)'
          : 'rgba(255, 107, 107, 0.16)'
      ctx.fillRect(topLeft.px, topLeft.py, wPx, hPx)
      ctx.strokeStyle = 'rgba(255, 190, 85, 0.45)'
      ctx.setLineDash([3, 3])
      ctx.lineWidth = 1
      ctx.strokeRect(topLeft.px, topLeft.py, wPx, hPx)
      ctx.setLineDash([])
    }

    // Pass 2: Physical obstacle footprints
    for (const obs of obstacles) {
      const state = classifyObstacleAtAltitude(obs, activeY, uavRadius)
      const topLeft = worldToCanvas(
        obs.position.x - obs.size.x / 2,
        obs.position.z - obs.size.z / 2,
        widthX,
        depthZ,
        CANVAS_W,
        CANVAS_H,
        CANVAS_PAD,
      )
      const wPx = obs.size.x * vp.scale
      const hPx = obs.size.z * vp.scale

      if (state === 'physical') {
        ctx.fillStyle = obs.status === 'warning' ? 'rgba(245, 158, 11, 0.62)' : 'rgba(42, 82, 88, 0.85)'
        ctx.fillRect(topLeft.px, topLeft.py, wPx, hPx)
        ctx.strokeStyle = obs.status === 'warning' ? '#fbbf24' : '#69d4bd'
        ctx.lineWidth = 1.2
        ctx.strokeRect(topLeft.px, topLeft.py, wPx, hPx)
      } else {
        // Below or above current flight altitude — show ghost outline
        ctx.strokeStyle = 'rgba(148, 179, 173, 0.35)'
        ctx.setLineDash([4, 3])
        ctx.lineWidth = 1
        ctx.strokeRect(topLeft.px, topLeft.py, wPx, hPx)
        ctx.setLineDash([])
      }
    }

    // Path segments
    const allWaypoints = [startPoint, ...inspectionWaypoints, goalPoint]
    const segVals = planResult?.segmentValidation
    for (let i = 0; i < allWaypoints.length - 1; i++) {
      const a = worldToCanvas(allWaypoints[i].x, allWaypoints[i].z, widthX, depthZ, CANVAS_W, CANVAS_H, CANVAS_PAD)
      const b = worldToCanvas(allWaypoints[i + 1].x, allWaypoints[i + 1].z, widthX, depthZ, CANVAS_W, CANVAS_H, CANVAS_PAD)
      const segVal = segVals?.[i]
      ctx.beginPath()
      ctx.moveTo(a.px, a.py)
      ctx.lineTo(b.px, b.py)
      if (segVal) {
        ctx.strokeStyle = segVal.isFree ? '#5eead4' : '#ff5d5d'
        ctx.setLineDash(segVal.isFree ? [] : [5, 4])
      } else {
        ctx.strokeStyle = 'rgba(94, 234, 212, 0.65)'
        ctx.setLineDash([4, 3])
      }
      ctx.lineWidth = 2
      ctx.stroke()
      ctx.setLineDash([])
    }

    // Waypoint nodes (Start, Inspection Waypoints, Goal)
    const wpVals = planResult?.waypointValidation
    allWaypoints.forEach((wp, idx) => {
      const pos = worldToCanvas(wp.x, wp.z, widthX, depthZ, CANVAS_W, CANVAS_H, CANVAS_PAD)
      const isStart = idx === 0
      const isGoal = idx === allWaypoints.length - 1
      const label = isStart ? 'S' : isGoal ? 'G' : `W${idx}`
      const fill = isStart ? '#22c55e' : isGoal ? '#f43f5e' : '#facc15'
      const invalid = wpVals?.[idx] && !wpVals[idx].isFree

      if (invalid) {
        ctx.beginPath()
        ctx.arc(pos.px, pos.py, 10, 0, Math.PI * 2)
        ctx.strokeStyle = '#ff4d4f'
        ctx.lineWidth = 2
        ctx.stroke()
      }

      ctx.beginPath()
      ctx.arc(pos.px, pos.py, 6, 0, Math.PI * 2)
      ctx.fillStyle = fill
      ctx.fill()
      ctx.strokeStyle = '#071316'
      ctx.lineWidth = 1.5
      ctx.stroke()

      ctx.fillStyle = '#e7f8f2'
      ctx.font = 'bold 10px Consolas, monospace'
      ctx.textAlign = 'left'
      ctx.textBaseline = 'bottom'
      ctx.fillText(label, pos.px + 7, pos.py - 3)
    })

    // Axis labels
    ctx.fillStyle = '#7fa39c'
    ctx.font = '10px Consolas, monospace'
    ctx.textAlign = 'center'
    ctx.textBaseline = 'top'
    ctx.fillText(`X (${widthX}m)`, CANVAS_W / 2, vp.offsetY + vp.drawH + 5)

    ctx.save()
    ctx.translate(10, CANVAS_H / 2)
    ctx.rotate(-Math.PI / 2)
    ctx.textAlign = 'center'
    ctx.textBaseline = 'top'
    ctx.fillText(`Z (${depthZ}m)`, 0, 0)
    ctx.restore()
  }, [activeMap, obstacles, activeY, startPoint, inspectionWaypoints, goalPoint, planResult])

  const getPointerWorldXZ = (evt: React.MouseEvent<HTMLCanvasElement>) => {
    const canvas = canvasRef.current
    if (!canvas) return null
    const rect = canvas.getBoundingClientRect()
    const px = ((evt.clientX - rect.left) / Math.max(rect.width, 1)) * CANVAS_W
    const py = ((evt.clientY - rect.top) / Math.max(rect.height, 1)) * CANVAS_H
    return canvasToWorld(px, py, activeMap.widthX, activeMap.depthZ, CANVAS_W, CANVAS_H, CANVAS_PAD)
  }

  const handleCanvasClick = (evt: React.MouseEvent<HTMLCanvasElement>) => {
    const xz = getPointerWorldXZ(evt)
    if (!xz) return
    const point: Vector3M = { x: xz.x, y: activeY, z: xz.z }

    if (tool === 'start') {
      onSetStart(point)
    } else if (tool === 'waypoint') {
      onAddWaypoint(point)
    } else if (tool === 'goal') {
      onSetGoal(point)
    } else if (tool === 'obstacle') {
      const idNum = customObsCounter.current++
      onAddObstacle({
        id: `custom-obs-${Date.now()}-${idNum}`,
        name: `Custom Obstacle #${idNum}`,
        kind: 'rack',
        position: { x: xz.x, y: 0, z: xz.z },
        size: { x: obsSize.x, y: obsSize.y, z: obsSize.z },
        status: 'warning',
      })
    }
  }

  const handleCanvasMove = (evt: React.MouseEvent<HTMLCanvasElement>) => {
    setHoverXZ(getPointerWorldXZ(evt))
  }

  const maxSliderY = Math.max(0.5, Number((activeMap.heightY - 0.2).toFixed(1)))

  return (
    <aside className="planner-panel" aria-label="2D Top-Down Map Editor" data-testid="indoor-map-editor">
      <header className="planner-panel__header">
        <div>
          <span className="planner-panel__eyebrow">INDOOR 2D SLICE EDITOR</span>
          <h2>Top-Down Map &amp; Planner</h2>
        </div>
        <span className="planner-panel__badge">
          {activeMap.widthX}×{activeMap.depthZ}×{activeMap.heightY}m
        </span>
      </header>

      <div className="planner-panel__body">
        {/* Preset Selector */}
        <div className="planner-section">
          <label className="planner-label" htmlFor="preset-select">
            <Layers size={13} /> Indoor Map Preset
          </label>
          <select
            id="preset-select"
            data-testid="preset-select"
            className="planner-select"
            value={activeMap.id}
            disabled={presetsLoading || presets.length === 0}
            onChange={(e) => onSelectPreset(e.target.value)}
          >
            {presets.length > 0 ? (
              presets.map(({ map }) => (
                <option key={map.id} value={map.id}>
                  {map.name}
                </option>
              ))
            ) : (
              <option value={activeMap.id}>{activeMap.name} (Offline Fallback)</option>
            )}
          </select>
          {presetsError && (
            <div className="planner-error" role="alert">
              API Presets Error: {presetsError}
            </div>
          )}
        </div>

        {/* Active Altitude Slider */}
        <div className="planner-section">
          <div className="planner-row">
            <label className="planner-label" htmlFor="altitude-slider">
              Active Altitude (Y)
            </label>
            <strong className="planner-mono" data-testid="active-altitude-value">
              {activeY.toFixed(1)} m
            </strong>
          </div>
          <input
            id="altitude-slider"
            data-testid="altitude-slider"
            type="range"
            min={0.2}
            max={maxSliderY}
            step={0.1}
            value={Math.min(activeY, maxSliderY)}
            onChange={(e) => onChangeActiveY(Number(e.target.value))}
            className="planner-range"
          />
        </div>

        {/* Tool Mode Selector */}
        <div className="planner-section">
          <span className="planner-label">Click Mode on 2D Map</span>
          <div className="planner-tools">
            {(
              [
                ['start', 'Start', Flag],
                ['waypoint', 'Waypoint', MapPin],
                ['goal', 'Goal', Target],
                ['obstacle', 'Obstacle', Box],
              ] as [MapEditorTool, string, typeof Flag][]
            ).map(([id, label, Icon]) => (
              <button
                key={id}
                type="button"
                data-testid={`tool-${id}`}
                data-active={tool === id}
                className="planner-tool-btn"
                onClick={() => setTool(id)}
              >
                <Icon size={13} />
                <span>{label}</span>
              </button>
            ))}
          </div>

          {tool === 'obstacle' && (
            <div className="planner-obs-dims">
              <label>
                W(X)
                <input
                  type="number"
                  min={0.2}
                  max={6}
                  step={0.2}
                  value={obsSize.x}
                  onChange={(e) => setObsSize((s) => ({ ...s, x: Math.max(0.2, Number(e.target.value) || 0.2) }))}
                />
              </label>
              <label>
                D(Z)
                <input
                  type="number"
                  min={0.2}
                  max={6}
                  step={0.2}
                  value={obsSize.z}
                  onChange={(e) => setObsSize((s) => ({ ...s, z: Math.max(0.2, Number(e.target.value) || 0.2) }))}
                />
              </label>
              <label>
                H(Y)
                <input
                  type="number"
                  min={0.3}
                  max={activeMap.heightY}
                  step={0.2}
                  value={obsSize.y}
                  onChange={(e) => setObsSize((s) => ({ ...s, y: Math.max(0.3, Number(e.target.value) || 0.3) }))}
                />
              </label>
            </div>
          )}
        </div>

        {/* Interactive 2D Top-Down HTML5 Canvas */}
        <div className="planner-canvas-wrap">
          <canvas
            ref={canvasRef}
            data-testid="map-editor-canvas"
            className="planner-canvas"
            style={{ width: CANVAS_W, height: CANVAS_H }}
            onClick={handleCanvasClick}
            onMouseMove={handleCanvasMove}
            onMouseLeave={() => setHoverXZ(null)}
          />
          <div className="planner-canvas-footer">
            <span>
              {hoverXZ
                ? `X:${hoverXZ.x.toFixed(1)}m  Y:${activeY.toFixed(1)}m  Z:${hoverXZ.z.toFixed(1)}m`
                : `r=${activeMap.uavRadius.toFixed(2)}m • ${obstacles.length} obstacles`}
            </span>
            <span>WPs: {inspectionWaypoints.length}</span>
          </div>
        </div>

        {/* Algorithms & Smoothing */}
        <div className="planner-section planner-row">
          <div className="planner-algo-group">
            {(['astar', 'rrt_star'] as PlannerAlgorithm[]).map((algo) => (
              <button
                key={algo}
                type="button"
                className="planner-chip"
                data-active={algorithms.includes(algo)}
                onClick={() => onToggleAlgorithm(algo)}
              >
                {algo === 'astar' ? 'A*' : 'RRT*'}
              </button>
            ))}
          </div>
          <select
            aria-label="Smoothing Method"
            className="planner-select planner-select--compact"
            value={smoothing}
            onChange={(e) => onChangeSmoothing(e.target.value as SmoothingMethod)}
          >
            <option value="bspline">B-Spline</option>
            <option value="corner_rounding">Corner Round</option>
            <option value="none">None</option>
          </select>
        </div>

        {/* Run Planner & Utility Actions */}
        <div className="planner-actions">
          <button
            type="button"
            data-testid="run-planner-btn"
            className="planner-run-btn"
            disabled={planning}
            onClick={onRunPlanner}
          >
            <Play size={15} />
            <span>{planning ? 'Planning...' : 'Run Planner'}</span>
          </button>
          <button
            type="button"
            className="planner-icon-btn"
            title="Clear Inspection Waypoints"
            onClick={onClearWaypoints}
          >
            <Trash2 size={14} />
          </button>
          <button
            type="button"
            className="planner-icon-btn"
            title="Reset Map & Obstacles"
            onClick={onResetMap}
          >
            <RotateCcw size={14} />
          </button>
        </div>
      </div>
    </aside>
  )
}
