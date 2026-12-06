import { useEffect, useRef, useState } from 'react'
import { NumberField } from '@base-ui/react/number-field'
import { Toggle } from '@base-ui/react/toggle'
import {
  Box,
  Flag,
  MapPin,
  Minus,
  Play,
  Plus,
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
  PlanResponse,
  Vector3M,
} from '../types/drone'

export type MapEditorTool = 'start' | 'waypoint' | 'goal' | 'obstacle'

interface Props {
  activeMap: IndoorMap
  obstacles: Obstacle3D[]
  activeY: number
  onChangeActiveY: (y: number) => void
  startPoint: Vector3M
  inspectionWaypoints: Vector3M[]
  goalPoint: Vector3M
  onSetStart: (p: Vector3M) => void
  onAddWaypoint: (p: Vector3M) => void
  onSetGoal: (p: Vector3M) => void
  onAddObstacle: (obs: Obstacle3D) => void
  onClearWaypoints: () => void
  onResetMap: () => void
  planResult: PlanResponse | null
  planning: boolean
  onRunPlanner: () => void
}

const CANVAS_W = 500
const CANVAS_H = 340
const CANVAS_PAD = 26

function DimStepper({
  label,
  value,
  min,
  max,
  step = 0.2,
  onChange,
}: {
  label: string
  value: number
  min: number
  max: number
  step?: number
  onChange: (next: number) => void
}) {
  return (
    <div className="flex flex-col gap-1">
      <span className="text-[10px] font-medium uppercase tracking-wider text-slate-400">{label}</span>
      <NumberField.Root
        value={value}
        min={min}
        max={max}
        step={step}
        onValueChange={(val) => {
          if (val !== null && Number.isFinite(val)) {
            onChange(Number(Math.max(min, Math.min(max, val)).toFixed(2)))
          }
        }}
      >
        <NumberField.Group className="flex h-8 items-center overflow-hidden rounded-lg border border-white/10 bg-[#0B0E11]/80">
          <NumberField.Decrement className="flex h-full w-7 items-center justify-center text-slate-400 transition hover:bg-white/5 hover:text-white">
            <Minus size={12} />
          </NumberField.Decrement>
          <NumberField.Input className="w-full min-w-0 bg-transparent text-center font-mono text-xs text-slate-100 outline-none" />
          <NumberField.Increment className="flex h-full w-7 items-center justify-center text-slate-400 transition hover:bg-white/5 hover:text-white">
            <Plus size={12} />
          </NumberField.Increment>
        </NumberField.Group>
      </NumberField.Root>
    </div>
  )
}

export default function IndoorMapEditor({
  activeMap,
  obstacles,
  activeY,
  onChangeActiveY,
  startPoint,
  inspectionWaypoints,
  goalPoint,
  onSetStart,
  onAddWaypoint,
  onSetGoal,
  onAddObstacle,
  onClearWaypoints,
  onResetMap,
  planResult,
  planning,
  onRunPlanner,
}: Props) {
  const canvasRef = useRef<HTMLCanvasElement>(null)
  const [tool, setTool] = useState<MapEditorTool>('waypoint')
  const [hoverXZ, setHoverXZ] = useState<{ x: number; z: number } | null>(null)
  const [obsSize, setObsSize] = useState({ x: 1.2, y: 2.0, z: 1.2 })
  const customObsCounter = useRef(1)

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

    // Backdrop
    ctx.fillStyle = '#0B0E11'
    ctx.fillRect(0, 0, CANVAS_W, CANVAS_H)

    const { widthX, depthZ, uavRadius } = activeMap
    const vp = computeCanvasViewport(widthX, depthZ, CANVAS_W, CANVAS_H, CANVAS_PAD)

    // Floor slab area
    ctx.fillStyle = '#1B2028'
    ctx.fillRect(vp.offsetX, vp.offsetY, vp.drawW, vp.drawH)

    // 1m subtle grid
    ctx.strokeStyle = 'rgba(255, 255, 255, 0.08)'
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

    // Origin crosshair
    const origin = worldToCanvas(0, 0, widthX, depthZ, CANVAS_W, CANVAS_H, CANVAS_PAD)
    ctx.strokeStyle = 'rgba(212, 255, 51, 0.35)'
    ctx.beginPath()
    ctx.moveTo(origin.px - 6, origin.py)
    ctx.lineTo(origin.px + 6, origin.py)
    ctx.moveTo(origin.px, origin.py - 6)
    ctx.lineTo(origin.px, origin.py + 6)
    ctx.stroke()

    // Room boundary
    ctx.strokeStyle = 'rgba(255, 255, 255, 0.28)'
    ctx.lineWidth = 1.5
    ctx.strokeRect(vp.offsetX, vp.offsetY, vp.drawW, vp.drawH)

    // Pass 1: Inflated safety zones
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
          ? 'rgba(212, 255, 51, 0.14)'
          : 'rgba(255, 90, 95, 0.14)'
      ctx.fillRect(topLeft.px, topLeft.py, wPx, hPx)
      ctx.strokeStyle = 'rgba(212, 255, 51, 0.35)'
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
        ctx.fillStyle = obs.status === 'warning' ? 'rgba(255, 90, 95, 0.45)' : 'rgba(51, 59, 70, 0.95)'
        ctx.fillRect(topLeft.px, topLeft.py, wPx, hPx)
        ctx.strokeStyle = obs.status === 'warning' ? '#FF5A5F' : '#7A8799'
        ctx.lineWidth = 1.2
        ctx.strokeRect(topLeft.px, topLeft.py, wPx, hPx)
      } else {
        ctx.strokeStyle = 'rgba(148, 163, 184, 0.35)'
        ctx.setLineDash([4, 3])
        ctx.lineWidth = 1
        ctx.strokeRect(topLeft.px, topLeft.py, wPx, hPx)
        ctx.setLineDash([])
      }
    }

    // Planned / waypoint segments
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
        ctx.strokeStyle = segVal.isFree ? '#D4FF33' : '#FF5A5F'
        ctx.setLineDash(segVal.isFree ? [] : [5, 4])
      } else {
        ctx.strokeStyle = 'rgba(212, 255, 51, 0.6)'
        ctx.setLineDash([4, 3])
      }
      ctx.lineWidth = 2
      ctx.stroke()
      ctx.setLineDash([])
    }

    // Waypoint nodes
    const wpVals = planResult?.waypointValidation
    allWaypoints.forEach((wp, idx) => {
      const pos = worldToCanvas(wp.x, wp.z, widthX, depthZ, CANVAS_W, CANVAS_H, CANVAS_PAD)
      const isStart = idx === 0
      const isGoal = idx === allWaypoints.length - 1
      const label = isStart ? 'START' : isGoal ? 'GOAL' : `WP-${idx}`
      const fill = isStart ? '#D4FF33' : isGoal ? '#FF5A5F' : '#FDE047'
      const invalid = wpVals?.[idx] && !wpVals[idx].isFree

      if (invalid) {
        ctx.beginPath()
        ctx.arc(pos.px, pos.py, 11, 0, Math.PI * 2)
        ctx.strokeStyle = '#FF5A5F'
        ctx.lineWidth = 2
        ctx.stroke()
      }

      ctx.beginPath()
      ctx.arc(pos.px, pos.py, 6, 0, Math.PI * 2)
      ctx.fillStyle = fill
      ctx.fill()
      ctx.strokeStyle = '#0B0E11'
      ctx.lineWidth = 1.5
      ctx.stroke()

      ctx.fillStyle = '#F8FAFC'
      ctx.font = 'bold 10px Inter, Consolas, monospace'
      ctx.textAlign = 'left'
      ctx.textBaseline = 'bottom'
      ctx.fillText(label, pos.px + 8, pos.py - 3)
    })

    // Axis labels
    ctx.fillStyle = '#94A3B8'
    ctx.font = '10px Consolas, monospace'
    ctx.textAlign = 'center'
    ctx.textBaseline = 'top'
    ctx.fillText(`X (${widthX}m)`, CANVAS_W / 2, vp.offsetY + vp.drawH + 6)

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
        name: `Custom Rack #${idNum}`,
        kind: 'rack',
        position: { x: xz.x, y: 0, z: xz.z },
        size: { x: obsSize.x, y: obsSize.y, z: obsSize.z },
        status: 'warning',
      })
    }
  }

  const maxSliderY = Math.max(0.5, Number((activeMap.heightY - 0.2).toFixed(1)))

  return (
    <div className="flex flex-col gap-4" data-testid="indoor-map-editor">
      {/* Tool Selector + Slice Altitude */}
      <div className="flex flex-wrap items-center justify-between gap-3">
        <div className="flex items-center gap-1.5 rounded-xl border border-white/10 bg-[#0B0E11]/80 p-1">
          {(
            [
              ['start', 'Start', Flag],
              ['waypoint', 'Waypoint', MapPin],
              ['goal', 'Goal', Target],
              ['obstacle', 'Obstacle', Box],
            ] as [MapEditorTool, string, typeof Flag][]
          ).map(([id, label, Icon]) => (
            <Toggle
              key={id}
              pressed={tool === id}
              onPressedChange={(pressed) => {
                if (pressed) setTool(id)
              }}
              data-testid={`tool-${id}`}
              className="inline-flex h-8 cursor-pointer items-center gap-1.5 rounded-lg px-2.5 text-xs font-medium text-slate-400 transition hover:text-white data-[pressed]:bg-[#D4FF33] data-[pressed]:text-[#0B0E11] data-[pressed]:font-semibold"
            >
              <Icon size={13} />
              <span>{label}</span>
            </Toggle>
          ))}
        </div>

        <div className="flex items-center gap-2 rounded-xl border border-white/10 bg-[#0B0E11]/80 px-2.5 py-1">
          <span className="text-[11px] font-medium text-slate-400">Slice Y</span>
          <input
            type="range"
            data-testid="altitude-slider"
            min={0.2}
            max={maxSliderY}
            step={0.1}
            value={Math.min(activeY, maxSliderY)}
            onChange={(e) => onChangeActiveY(Number(e.target.value))}
            className="w-24 accent-[#D4FF33]"
          />
          <span className="w-11 text-right font-mono text-xs font-semibold text-[#D4FF33]" data-testid="active-altitude-value">
            {activeY.toFixed(1)}m
          </span>
        </div>
      </div>

      {/* Obstacle Dimensions when Obstacle Tool is active */}
      {tool === 'obstacle' && (
        <div className="grid grid-cols-3 gap-2.5 rounded-xl border border-white/10 bg-[#0B0E11]/60 p-2.5">
          <DimStepper
            label="Width X (m)"
            value={obsSize.x}
            min={0.2}
            max={6}
            onChange={(x) => setObsSize((s) => ({ ...s, x }))}
          />
          <DimStepper
            label="Depth Z (m)"
            value={obsSize.z}
            min={0.2}
            max={6}
            onChange={(z) => setObsSize((s) => ({ ...s, z }))}
          />
          <DimStepper
            label="Height Y (m)"
            value={obsSize.y}
            min={0.3}
            max={activeMap.heightY}
            onChange={(y) => setObsSize((s) => ({ ...s, y }))}
          />
        </div>
      )}

      {/* Interactive 2D Canvas */}
      <div className="flex flex-col gap-1.5">
        <canvas
          ref={canvasRef}
          data-testid="map-editor-canvas"
          style={{ width: '100%', maxWidth: CANVAS_W, height: 'auto', aspectRatio: `${CANVAS_W} / ${CANVAS_H}` }}
          className="mx-auto block cursor-crosshair rounded-xl border border-white/10 bg-[#0B0E11]"
          onClick={handleCanvasClick}
          onMouseMove={(e) => setHoverXZ(getPointerWorldXZ(e))}
          onMouseLeave={() => setHoverXZ(null)}
        />
        <div className="flex items-center justify-between px-1 font-mono text-[11px] text-slate-400">
          <span>
            {hoverXZ
              ? `X: ${hoverXZ.x.toFixed(1)}m · Y: ${activeY.toFixed(1)}m · Z: ${hoverXZ.z.toFixed(1)}m`
              : `Click canvas to place ${tool.toUpperCase()} • r=${activeMap.uavRadius.toFixed(2)}m • ${obstacles.length} obstacles`}
          </span>
          <span className="text-slate-300">WPs: {inspectionWaypoints.length}</span>
        </div>
      </div>

      {/* Action Footer */}
      <div className="flex items-center justify-between gap-2 border-t border-white/10 pt-3">
        <div className="flex items-center gap-2">
          <button
            type="button"
            onClick={onClearWaypoints}
            className="inline-flex h-9 cursor-pointer items-center gap-1.5 rounded-xl border border-white/10 bg-white/5 px-3 text-xs font-medium text-slate-300 transition hover:border-white/20 hover:bg-white/10 hover:text-white"
          >
            <Trash2 size={13} />
            <span>Clear WPs</span>
          </button>
          <button
            type="button"
            onClick={onResetMap}
            className="inline-flex h-9 cursor-pointer items-center gap-1.5 rounded-xl border border-white/10 bg-white/5 px-3 text-xs font-medium text-slate-300 transition hover:border-white/20 hover:bg-white/10 hover:text-white"
          >
            <RotateCcw size={13} />
            <span>Reset Map</span>
          </button>
        </div>

        <button
          type="button"
          disabled={planning}
          onClick={onRunPlanner}
          className="inline-flex h-9 cursor-pointer items-center gap-1.5 rounded-xl bg-[#D4FF33] px-4 text-xs font-semibold text-[#0B0E11] transition hover:bg-[#e1ff66] disabled:cursor-wait disabled:opacity-60"
        >
          <Play size={13} fill="currentColor" />
          <span>{planning ? 'Planning...' : 'Run Planner'}</span>
        </button>
      </div>
    </div>
  )
}
