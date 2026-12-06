import { useMemo, useState } from 'react'
import { Dialog } from '@base-ui/react/dialog'
import { NumberField } from '@base-ui/react/number-field'
import { Select } from '@base-ui/react/select'
import { Toggle } from '@base-ui/react/toggle'
import { Tooltip } from '@base-ui/react/tooltip'
import {
  Check,
  ChevronDown,
  Compass,
  Download,
  FileJson,
  FileSpreadsheet,
  Layers,
  Map as MapIcon,
  Minus,
  Pause,
  Play,
  Plus,
  RotateCcw,
  Shield,
  Tag,
  X,
  ZoomIn,
  ZoomOut,
} from 'lucide-react'
import {
  buildExportPayload,
  downloadFile,
  makeExportFilename,
  toCsv,
  type ExportContext,
} from '../lib/exportResults'
import type {
  IndoorMap,
  Obstacle3D,
  PlannerAlgorithm,
  PlanResponse,
  PresetResponse,
  SmoothingMethod,
  Vector3M,
} from '../types/drone'
import IndoorMapEditor from './IndoorMapEditor'

export type AlgorithmMode = 'astar' | 'rrt_star' | 'both'

interface Props {
  presets: PresetResponse[]
  presetsLoading: boolean
  presetsError: string | null
  activeMap: IndoorMap
  obstacles: Obstacle3D[]
  activeY: number
  onChangeActiveY: (y: number) => void
  onSelectPreset: (mapId: string) => void
  algorithmMode: AlgorithmMode
  onChangeAlgorithmMode: (mode: AlgorithmMode) => void
  smoothing: SmoothingMethod
  onChangeSmoothing: (method: SmoothingMethod) => void
  startPoint: Vector3M
  inspectionWaypoints: Vector3M[]
  goalPoint: Vector3M
  onSetStart: (p: Vector3M) => void
  onAddWaypoint: (p: Vector3M) => void
  onRemoveWaypoint: (index: number) => void
  onSetGoal: (p: Vector3M) => void
  onAddObstacle: (obs: Obstacle3D) => void
  onClearWaypoints: () => void
  onResetMap: () => void
  backendOnline: boolean
  planning: boolean
  planResult: PlanResponse | null
  planError: string | null
  onRunPlanner: () => void
  exportContext: ExportContext | null
  activeWaypointIdx: number
  onSelectWaypoint: (idx: number) => void
  uavPlaying: boolean
  onToggleUavPlaying: (playing: boolean) => void
  showSafetyZones: boolean
  onToggleSafetyZones: (show: boolean) => void
  showObstacleLabels: boolean
  onToggleObstacleLabels: (show: boolean) => void
  isTopDown: boolean
  onToggleTopDown: (topDown: boolean) => void
  onResetCamera: () => void
  onZoomIn: () => void
  onZoomOut: () => void
}

const ALGO_OPTIONS: Array<{ value: AlgorithmMode; label: string }> = [
  { value: 'astar', label: 'A*' },
  { value: 'rrt_star', label: 'RRT*' },
  { value: 'both', label: 'Compare Both' },
]

const SMOOTHER_OPTIONS: Array<{ value: SmoothingMethod; label: string }> = [
  { value: 'bspline', label: 'B-Spline' },
  { value: 'corner_rounding', label: 'Corner-Round' },
  { value: 'none', label: 'None (Raw)' },
]

function ToolbarTooltip({
  label,
  children,
}: {
  label: string
  children: React.ReactElement
}) {
  return (
    <Tooltip.Root>
      <Tooltip.Trigger render={children} />
      <Tooltip.Portal>
        <Tooltip.Positioner side="left" sideOffset={10} className="z-50">
          <Tooltip.Popup className="rounded-lg border border-white/10 bg-[#14181D]/95 px-2.5 py-1 text-[11px] font-medium text-slate-100 shadow-xl backdrop-blur-md">
            {label}
          </Tooltip.Popup>
        </Tooltip.Positioner>
      </Tooltip.Portal>
    </Tooltip.Root>
  )
}

function GlassSelect<T extends string>({
  label,
  value,
  options,
  onChange,
  disabled,
  testId,
  minWidth = 'min-w-[128px]',
}: {
  label: string
  value: T
  options: Array<{ value: T; label: string }>
  onChange: (next: T) => void
  disabled?: boolean
  testId?: string
  minWidth?: string
}) {
  const activeLabel = options.find((o) => o.value === value)?.label ?? value

  return (
    <Select.Root
      value={value}
      disabled={disabled}
      onValueChange={(next) => {
        if (next !== null) onChange(next as T)
      }}
    >
      <Select.Trigger
        data-testid={testId}
        className={`group flex h-10 cursor-pointer items-center justify-between gap-2 rounded-lg px-3 text-left transition hover:bg-white/5 focus-visible:outline-none focus-visible:ring-1 focus-visible:ring-[#D4FF33]/70 disabled:cursor-not-allowed disabled:opacity-50 ${minWidth}`}
      >
        <div className="flex min-w-0 flex-col">
          <span className="text-[9px] font-medium uppercase tracking-wider text-slate-400">
            {label}
          </span>
          <span className="truncate text-xs font-medium text-slate-100">
            {activeLabel}
          </span>
        </div>
        <Select.Icon className="shrink-0 text-slate-400 transition group-hover:text-slate-200">
          <ChevronDown size={14} />
        </Select.Icon>
      </Select.Trigger>
      <Select.Portal>
        <Select.Positioner sideOffset={10} align="start" className="z-50">
          <Select.Popup className="min-w-[180px] rounded-lg border border-white/10 bg-[#14181D]/95 p-1.5 shadow-lg backdrop-blur-xl">
            <Select.List className="flex flex-col gap-0.5">
              {options.map((opt) => (
                <Select.Item
                  key={opt.value}
                  value={opt.value}
                  className="flex cursor-pointer items-center justify-between gap-2 rounded-lg px-2.5 py-2 text-xs text-slate-200 outline-none transition data-[highlighted]:bg-white/10 data-[selected]:bg-[#D4FF33]/12 data-[selected]:font-semibold data-[selected]:text-[#D4FF33]"
                >
                  <Select.ItemText>{opt.label}</Select.ItemText>
                  <Select.ItemIndicator>
                    <Check size={13} className="text-[#D4FF33]" />
                  </Select.ItemIndicator>
                </Select.Item>
              ))}
            </Select.List>
          </Select.Popup>
        </Select.Positioner>
      </Select.Portal>
    </Select.Root>
  )
}

export default function HUD({
  presets,
  presetsLoading,
  presetsError,
  activeMap,
  obstacles,
  activeY,
  onChangeActiveY,
  onSelectPreset,
  algorithmMode,
  onChangeAlgorithmMode,
  smoothing,
  onChangeSmoothing,
  startPoint,
  inspectionWaypoints,
  goalPoint,
  onSetStart,
  onAddWaypoint,
  onRemoveWaypoint,
  onSetGoal,
  onAddObstacle,
  onClearWaypoints,
  onResetMap,
  backendOnline,
  planning,
  planResult,
  planError,
  onRunPlanner,
  exportContext,
  activeWaypointIdx,
  onSelectWaypoint,
  uavPlaying,
  onToggleUavPlaying,
  showSafetyZones,
  onToggleSafetyZones,
  showObstacleLabels,
  onToggleObstacleLabels,
  isTopDown,
  onToggleTopDown,
  onResetCamera,
  onZoomIn,
  onZoomOut,
}: Props) {
  const [editorOpen, setEditorOpen] = useState(false)
  const [focusedAlgo, setFocusedAlgo] = useState<PlannerAlgorithm | 'all'>('all')

  const allWaypoints = useMemo(
    () => [startPoint, ...inspectionWaypoints, goalPoint],
    [startPoint, inspectionWaypoints, goalPoint],
  )

  const presetOptions = useMemo(() => {
    if (presets.length > 0) {
      return presets.map(({ map }) => ({
        value: map.id,
        label: map.name.replace(/\s*\([^)]*\)\s*$/, ''),
      }))
    }
    return [{ value: activeMap.id, label: activeMap.name.replace(/\s*\([^)]*\)\s*$/, '') }]
  }, [presets, activeMap])

  const results = planResult?.results ?? []
  const wpVals = planResult?.waypointValidation ?? []
  const canExport = Boolean(planResult && exportContext && results.length > 0)

  const handleExportCsv = () => {
    if (!planResult || !exportContext) return
    const payload = buildExportPayload(exportContext, planResult)
    downloadFile(makeExportFilename(exportContext.map.id, 'csv'), toCsv(payload), 'text/csv;charset=utf-8')
  }

  const handleExportJson = () => {
    if (!planResult || !exportContext) return
    const payload = buildExportPayload(exportContext, planResult)
    downloadFile(
      makeExportFilename(exportContext.map.id, 'json'),
      JSON.stringify(payload, null, 2),
      'application/json;charset=utf-8',
    )
  }

  let statusBadge: { label: string; className: string } = {
    label: 'READY',
    className: 'border-white/15 bg-white/5 text-slate-300',
  }
  if (planning) {
    statusBadge = {
      label: 'PLANNING...',
      className: 'border-sky-400/40 bg-sky-400/15 text-sky-300',
    }
  } else if (planError) {
    statusBadge = {
      label: 'API ERROR',
      className: 'border-[#FF5A5F]/50 bg-[#FF5A5F]/15 text-[#FF8589]',
    }
  } else if (results.length > 0) {
    const feasibleCount = results.filter((r) => r.metrics.feasible).length
    if (feasibleCount === results.length) {
      statusBadge = {
        label: 'FEASIBLE',
        className: 'border-[#D4FF33]/50 bg-[#D4FF33]/15 text-[#D4FF33]',
      }
    } else if (feasibleCount > 0) {
      statusBadge = {
        label: 'PARTIAL',
        className: 'border-amber-400/50 bg-amber-400/15 text-amber-300',
      }
    } else {
      statusBadge = {
        label: 'FAILED',
        className: 'border-[#FF5A5F]/50 bg-[#FF5A5F]/15 text-[#FF8589]',
      }
    }
  }

  const displayedResults =
    results.length > 1 && focusedAlgo !== 'all'
      ? results.filter((r) => r.algorithm === focusedAlgo)
      : results

  const maxY = Math.max(0.5, Number((activeMap.heightY - 0.2).toFixed(1)))
  const cleanTitle = activeMap.name.replace(/\s*\([^)]*\)\s*$/, '')

  return (
    <Tooltip.Provider delay={160}>
      <div className="pointer-events-none fixed inset-0 z-20 flex flex-col justify-between p-4 sm:p-5" data-testid="hud-panel">
        {/* TOP ROW: Brand Badge (left), Floating Control Pill (center), API Status (right) */}
        <div className="relative flex items-start justify-between gap-3">
          {/* Minimal Brand Mark */}
          <div className="pointer-events-auto hidden items-center gap-2.5 px-3 py-2 md:flex">
            <span className="flex h-7 w-7 items-center justify-center rounded-lg bg-[#D4FF33] text-[#0B0E11] shadow-sm">
              <Compass size={16} strokeWidth={2.4} />
            </span>
            <div className="leading-tight">
              <div className="text-xs font-bold tracking-wider text-white">AEROPLAN</div>
              <div className="text-[10px] text-slate-400">Indoor UAV 3D</div>
            </div>
          </div>

          {/* TOP CENTER FLOATING CONTROL PILL */}
          <div
            data-testid="top-control-pill"
            className="pointer-events-auto mx-auto flex flex-wrap items-center gap-1 rounded-lg border border-white/10 bg-[#14181D]/90 p-1.5 shadow-[0_18px_50px_rgba(0,0,0,0.55)] backdrop-blur-xl"
          >
            <GlassSelect
              label="Preset Map"
              value={activeMap.id}
              options={presetOptions}
              onChange={onSelectPreset}
              disabled={presetsLoading || presets.length === 0}
              testId="preset-select"
              minWidth="min-w-[148px]"
            />

            <div className="hidden h-7 w-px bg-white/10 sm:block" />

            <GlassSelect
              label="Algorithm"
              value={algorithmMode}
              options={ALGO_OPTIONS}
              onChange={onChangeAlgorithmMode}
              testId="algorithm-select"
              minWidth="min-w-[126px]"
            />

            <div className="hidden h-7 w-px bg-white/10 sm:block" />

            <GlassSelect
              label="Smoother"
              value={smoothing}
              options={SMOOTHER_OPTIONS}
              onChange={onChangeSmoothing}
              testId="smoother-select"
              minWidth="min-w-[120px]"
            />

            <div className="hidden h-7 w-px bg-white/10 sm:block" />

            {/* Altitude Y (m) via @base-ui/react/number-field */}
            <div className="flex h-10 items-center gap-2 rounded-lg px-2.5">
              <span className="text-[9px] font-medium uppercase tracking-wider text-slate-400">
                Alt Y (m)
              </span>
              <NumberField.Root
                value={activeY}
                min={0.2}
                max={maxY}
                step={0.1}
                onValueChange={(val) => {
                  if (val !== null && Number.isFinite(val)) {
                    onChangeActiveY(Number(Math.max(0.2, Math.min(maxY, val)).toFixed(1)))
                  }
                }}
              >
                <NumberField.Group className="flex h-7 items-center overflow-hidden rounded-lg border border-white/10 bg-[#0B0E11]/85">
                  <NumberField.Decrement
                    aria-label="Decrease altitude"
                    className="flex h-full w-6 cursor-pointer items-center justify-center text-slate-400 transition hover:bg-white/10 hover:text-white"
                  >
                    <Minus size={11} />
                  </NumberField.Decrement>
                  <NumberField.Input
                    data-testid="altitude-input"
                    aria-label="Altitude Y in meters"
                    className="w-11 bg-transparent text-center font-mono text-xs font-semibold text-[#D4FF33] outline-none"
                  />
                  <NumberField.Increment
                    aria-label="Increase altitude"
                    className="flex h-full w-6 cursor-pointer items-center justify-center text-slate-400 transition hover:bg-white/10 hover:text-white"
                  >
                    <Plus size={11} />
                  </NumberField.Increment>
                </NumberField.Group>
              </NumberField.Root>
            </div>

            {/* Primary Action Button: Lime Green #D4FF33 */}
            <button
              type="button"
              data-testid="run-planner-btn"
              disabled={planning}
              onClick={onRunPlanner}
              className="ml-1 inline-flex h-10 cursor-pointer items-center gap-1.5 rounded-lg bg-[#D4FF33] px-4 text-xs font-bold tracking-wide text-[#0B0E11] shadow-[0_0_24px_rgba(212,255,51,0.28)] transition hover:bg-[#e2ff66] active:scale-[0.98] disabled:cursor-wait disabled:opacity-60"
            >
              <span>{planning ? 'Planning...' : 'Run Planner ▶'}</span>
            </button>
          </div>

          {/* Top-Right Compact API Connection Indicator */}
          <div className="pointer-events-auto hidden items-center gap-2 rounded-lg border border-white/10 bg-[#14181D]/85 px-3 py-2 text-[11px] font-medium text-slate-300 shadow-xl backdrop-blur-xl lg:flex">
            <span
              className={`h-2 w-2 rounded-lg ${
                backendOnline
                  ? 'bg-[#D4FF33] shadow-[0_0_8px_#D4FF33]'
                  : 'bg-amber-400 shadow-[0_0_8px_#fbbf24]'
              }`}
            />
            <span>{backendOnline ? 'Online' : 'Offline'}</span>
          </div>
        </div>

        {/* RIGHT FLOATING VERTICAL TOOLBAR */}
        <aside
          aria-label="Scene and Export Toolbar"
          data-testid="right-toolbar"
          className="pointer-events-auto fixed right-5 top-1/2 z-30 flex -translate-y-1/2 flex-col items-center gap-1 rounded-lg border border-white/10 bg-[#14181D]/90 p-1.5 shadow-lg backdrop-blur-xl"
        >
          <ToolbarTooltip label="Zoom In (+)">
            <button
              type="button"
              aria-label="Zoom In"
              onClick={onZoomIn}
              className="flex h-9 w-9 cursor-pointer items-center justify-center rounded-lg text-slate-300 transition hover:bg-white/10 hover:text-white"
            >
              <ZoomIn size={16} />
            </button>
          </ToolbarTooltip>

          <ToolbarTooltip label="Zoom Out (-)">
            <button
              type="button"
              aria-label="Zoom Out"
              onClick={onZoomOut}
              className="flex h-9 w-9 cursor-pointer items-center justify-center rounded-lg text-slate-300 transition hover:bg-white/10 hover:text-white"
            >
              <ZoomOut size={16} />
            </button>
          </ToolbarTooltip>

          <ToolbarTooltip label="Reset Isometric Camera">
            <button
              type="button"
              aria-label="Reset Isometric Camera"
              onClick={onResetCamera}
              className="flex h-9 w-9 cursor-pointer items-center justify-center rounded-lg text-slate-300 transition hover:bg-white/10 hover:text-white"
            >
              <RotateCcw size={15} />
            </button>
          </ToolbarTooltip>

          <ToolbarTooltip label="Top-Down View">
            <Toggle
              pressed={isTopDown}
              onPressedChange={onToggleTopDown}
              aria-label="Top-Down View"
              data-testid="toggle-topdown-btn"
              className="flex h-9 w-9 cursor-pointer items-center justify-center rounded-lg text-slate-300 transition hover:bg-white/10 hover:text-white data-[pressed]:bg-[#D4FF33] data-[pressed]:text-[#0B0E11]"
            >
              <Layers size={16} />
            </Toggle>
          </ToolbarTooltip>

          <div className="my-0.5 h-px w-5 bg-white/10" />

          <ToolbarTooltip label="Toggle Safety Inflation Zone">
            <Toggle
              pressed={showSafetyZones}
              onPressedChange={onToggleSafetyZones}
              aria-label="Toggle Safety Inflation Zone"
              data-testid="toggle-safety-btn"
              className="flex h-9 w-9 cursor-pointer items-center justify-center rounded-lg text-slate-300 transition hover:bg-white/10 hover:text-white data-[pressed]:bg-[#D4FF33] data-[pressed]:text-[#0B0E11]"
            >
              <Shield size={16} />
            </Toggle>
          </ToolbarTooltip>

          <ToolbarTooltip label="Toggle Obstacle Labels">
            <Toggle
              pressed={showObstacleLabels}
              onPressedChange={onToggleObstacleLabels}
              aria-label="Toggle Obstacle Labels"
              data-testid="toggle-labels-btn"
              className="flex h-9 w-9 cursor-pointer items-center justify-center rounded-lg text-slate-300 transition hover:bg-white/10 hover:text-white data-[pressed]:bg-[#D4FF33] data-[pressed]:text-[#0B0E11]"
            >
              <Tag size={15} />
            </Toggle>
          </ToolbarTooltip>

          <ToolbarTooltip label={uavPlaying ? 'Pause UAV Playback' : 'Play UAV Playback'}>
            <Toggle
              pressed={uavPlaying}
              onPressedChange={onToggleUavPlaying}
              aria-label="Play or Pause UAV"
              data-testid="toggle-play-btn"
              className="flex h-9 w-9 cursor-pointer items-center justify-center rounded-lg text-slate-300 transition hover:bg-white/10 hover:text-white data-[pressed]:bg-[#D4FF33]/15 data-[pressed]:text-[#D4FF33]"
            >
              {uavPlaying ? <Pause size={15} /> : <Play size={15} />}
            </Toggle>
          </ToolbarTooltip>

          <div className="my-0.5 h-px w-5 bg-white/10" />

          <ToolbarTooltip label={canExport ? 'Export CSV' : 'Run planner first to export CSV'}>
            <button
              type="button"
              data-testid="export-csv-btn"
              aria-label="Export CSV"
              disabled={!canExport}
              onClick={handleExportCsv}
              className="flex h-9 w-9 cursor-pointer items-center justify-center rounded-lg text-slate-300 transition hover:bg-white/10 hover:text-[#D4FF33] disabled:cursor-not-allowed disabled:opacity-35"
            >
              <FileSpreadsheet size={16} />
            </button>
          </ToolbarTooltip>

          <ToolbarTooltip label={canExport ? 'Export JSON' : 'Run planner first to export JSON'}>
            <button
              type="button"
              data-testid="export-json-btn"
              aria-label="Export JSON"
              disabled={!canExport}
              onClick={handleExportJson}
              className="flex h-9 w-9 cursor-pointer items-center justify-center rounded-lg text-slate-300 transition hover:bg-white/10 hover:text-[#D4FF33] disabled:cursor-not-allowed disabled:opacity-35"
            >
              <FileJson size={16} />
            </button>
          </ToolbarTooltip>
        </aside>

        {/* BOTTOM AREA: Frameless Scenario & Metrics Overlay + Bottom Horizontal Waypoint Dock */}
        <div className="flex flex-col gap-4 pr-14">
          {/* BOTTOM-LEFT SCENARIO & METRICS OVERLAY (Frameless editorial typography) */}
          <div className="max-w-xl space-y-2.5" data-testid="hud-planner-status">
            <div className="flex flex-wrap items-center gap-2 text-[10px] font-semibold uppercase tracking-[0.14em] text-slate-400">
              <span>THE ARENA</span>
              <span className="text-slate-600">•</span>
              <span>
                {activeMap.widthX}×{activeMap.depthZ}×{activeMap.heightY}m
              </span>
              <span className="text-slate-600">•</span>
              <span>r = {activeMap.uavRadius.toFixed(2)}m</span>
            </div>

            <div className="flex flex-wrap items-center gap-3">
              <h1 className="text-lg font-semibold tracking-tight text-white drop-shadow-[0_2px_14px_rgba(0,0,0,0.85)] sm:text-3xl">
                {cleanTitle}
              </h1>
              <span
                data-testid="planner-status-badge"
                className={`inline-flex items-center rounded-lg border px-2.5 py-0.5 text-[10px] font-bold tracking-wider backdrop-blur-md ${statusBadge.className}`}
              >
                {statusBadge.label}
              </span>
            </div>

            {(planError || presetsError) && (
              <p className="text-xs font-medium text-[#FF8589]" data-testid="planner-error-msg">
                {planError ?? presetsError}
              </p>
            )}

            {results.some((r) => r.metrics.failureReason) && (
              <div className="space-y-0.5 text-xs font-medium text-[#FF8589]" data-testid="planner-failure-reason">
                {results.map((r) =>
                  r.metrics.failureReason ? (
                    <div key={r.algorithm}>
                      {r.algorithm === 'rrt_star' ? 'RRT*' : 'A*'}: {r.metrics.failureReason}
                    </div>
                  ) : null,
                )}
              </div>
            )}

            {/* Frameless Compact Metrics Grid */}
            {results.length > 0 && (
              <div className="space-y-2 pt-0.5" data-testid="planner-metrics-table">
                {results.length > 1 && (
                  <div className="pointer-events-auto flex items-center gap-1.5">
                    {(['all', 'astar', 'rrt_star'] as const).map((tab) => (
                      <button
                        key={tab}
                        type="button"
                        onClick={() => setFocusedAlgo(tab)}
                        className={`cursor-pointer rounded-lg border px-2.5 py-0.5 text-[10px] font-semibold transition ${
                          focusedAlgo === tab
                            ? 'border-[#D4FF33] bg-[#D4FF33] text-[#0B0E11]'
                            : 'border-white/15 bg-[#14181D]/80 text-slate-300 hover:border-white/30'
                        }`}
                      >
                        {tab === 'all' ? 'A* vs RRT*' : tab === 'astar' ? 'A*' : 'RRT*'}
                      </button>
                    ))}
                  </div>
                )}

                <div className="flex flex-wrap items-baseline gap-x-6 gap-y-2 drop-shadow-[0_2px_10px_rgba(0,0,0,0.9)]">
                  <div>
                    <div className="text-[10px] uppercase tracking-wider text-slate-400">Path Length</div>
                    <div className="flex items-baseline gap-2 font-mono text-sm font-semibold text-white">
                      {displayedResults.map((r) => (
                        <span
                          key={r.algorithm}
                          className={r.algorithm === 'rrt_star' ? 'text-fuchsia-300' : 'text-[#D4FF33]'}
                        >
                          {displayedResults.length > 1 ? `${r.algorithm === 'rrt_star' ? 'RRT*' : 'A*'} ` : ''}
                          {r.metrics.smoothedLengthM.toFixed(2)}m
                        </span>
                      ))}
                    </div>
                  </div>

                  <div>
                    <div className="text-[10px] uppercase tracking-wider text-slate-400">Smoothness</div>
                    <div className="flex items-baseline gap-2 font-mono text-sm font-semibold text-slate-100">
                      {displayedResults.map((r) => (
                        <span key={r.algorithm}>{r.metrics.smoothnessIndex.toFixed(2)}</span>
                      ))}
                    </div>
                  </div>

                  <div>
                    <div className="text-[10px] uppercase tracking-wider text-slate-400">Max Speed</div>
                    <div className="flex items-baseline gap-2 font-mono text-sm font-semibold text-slate-100">
                      {displayedResults.map((r) => (
                        <span key={r.algorithm}>{r.metrics.maxSpeedMpS.toFixed(1)} m/s</span>
                      ))}
                    </div>
                  </div>

                  <div>
                    <div className="text-[10px] uppercase tracking-wider text-slate-400">Energy</div>
                    <div className="flex items-baseline gap-2 font-mono text-sm font-semibold text-amber-300">
                      {displayedResults.map((r) => (
                        <span key={r.algorithm}>{r.metrics.energyProxyJ.toFixed(1)} J</span>
                      ))}
                    </div>
                  </div>

                  <div>
                    <div className="text-[10px] uppercase tracking-wider text-slate-400">Time</div>
                    <div className="flex items-baseline gap-2 font-mono text-sm font-semibold text-sky-300">
                      {displayedResults.map((r) => (
                        <span key={r.algorithm}>{r.metrics.planningTimeMs.toFixed(0)} ms</span>
                      ))}
                    </div>
                  </div>
                </div>
              </div>
            )}
          </div>

          {/* BOTTOM HORIZONTAL DOCK: Waypoint Cards + 2D Map Editor Dialog */}
          <div className="flex flex-col gap-2">
            <div className="flex items-center justify-between gap-2">
              <div className="flex items-center gap-2 text-[10px] font-semibold uppercase tracking-[0.14em] text-slate-400">
                <span>FLIGHT ROUTE</span>
                <span className="text-slate-600">•</span>
                <span className="text-slate-300">{allWaypoints.length} waypoints</span>
              </div>

              <div className="pointer-events-auto flex items-center gap-2">
                {canExport && (
                  <button
                    type="button"
                    onClick={handleExportCsv}
                    className="hidden h-8 cursor-pointer items-center gap-1.5 rounded-lg border border-white/10 bg-[#14181D]/90 px-3 text-[11px] font-medium text-slate-200 backdrop-blur-xl transition hover:border-[#D4FF33]/50 hover:text-[#D4FF33] sm:inline-flex"
                  >
                    <Download size={12} />
                    <span>Export CSV</span>
                  </button>
                )}

                {/* @base-ui/react/dialog for 2D Map Editor */}
                <Dialog.Root open={editorOpen} onOpenChange={setEditorOpen}>
                  <Dialog.Trigger
                    data-testid="open-2d-editor-btn"
                    className="inline-flex h-8 cursor-pointer items-center gap-1.5 rounded-lg border border-white/15 bg-[#14181D]/90 px-3.5 text-xs font-semibold text-white shadow-lg backdrop-blur-xl transition hover:border-[#D4FF33]/70 hover:text-[#D4FF33]"
                  >
                    <MapIcon size={13} className="text-[#D4FF33]" />
                    <span>2D Map Editor</span>
                  </Dialog.Trigger>

                  <Dialog.Portal>
                    <Dialog.Backdrop className="fixed inset-0 z-40 bg-black/65 backdrop-blur-sm transition-opacity" />
                    <Dialog.Popup
                      data-testid="map-editor-dialog"
                      className="fixed left-1/2 top-1/2 z-50 w-[min(94vw,580px)] -translate-x-1/2 -translate-y-1/2 rounded-lg border border-white/10 bg-[#14181D]/95 p-5 shadow-[0_24px_80px_rgba(0,0,0,0.75)] backdrop-blur-xl outline-none"
                    >
                      <div className="mb-4 flex items-center justify-between gap-3">
                        <div>
                          <div className="text-[10px] font-semibold uppercase tracking-[0.14em] text-[#D4FF33]">
                            2D TOP-DOWN SLICE EDITOR
                          </div>
                          <Dialog.Title className="text-base font-semibold text-white">
                            {cleanTitle} ({activeMap.widthX}×{activeMap.depthZ}×{activeMap.heightY}m)
                          </Dialog.Title>
                        </div>
                        <Dialog.Close
                          aria-label="Close 2D Map Editor"
                          className="flex h-8 w-8 cursor-pointer items-center justify-center rounded-lg border border-white/10 bg-white/5 text-slate-300 transition hover:bg-white/10 hover:text-white"
                        >
                          <X size={15} />
                        </Dialog.Close>
                      </div>

                      <IndoorMapEditor
                        activeMap={activeMap}
                        obstacles={obstacles}
                        activeY={activeY}
                        onChangeActiveY={onChangeActiveY}
                        startPoint={startPoint}
                        inspectionWaypoints={inspectionWaypoints}
                        goalPoint={goalPoint}
                        onSetStart={onSetStart}
                        onAddWaypoint={onAddWaypoint}
                        onSetGoal={onSetGoal}
                        onAddObstacle={onAddObstacle}
                        onClearWaypoints={onClearWaypoints}
                        onResetMap={onResetMap}
                        planResult={planResult}
                        planning={planning}
                        onRunPlanner={() => {
                          onRunPlanner()
                          setEditorOpen(false)
                        }}
                      />
                    </Dialog.Popup>
                  </Dialog.Portal>
                </Dialog.Root>
              </div>
            </div>

            {/* Horizontal Waypoint Cards */}
            <div className="hud-scroll pointer-events-auto flex items-stretch gap-2.5 overflow-x-auto pb-1">
              {allWaypoints.map((wp, idx) => {
                const isStart = idx === 0
                const isGoal = idx === allWaypoints.length - 1
                const isActive = activeWaypointIdx === idx
                const label = isStart ? 'START' : isGoal ? 'GOAL' : `WP-${idx}`
                const subtitle = isStart ? 'Takeoff Origin' : isGoal ? 'Target Landing' : `Inspection #${idx}`
                const val = wpVals[idx]
                const isBlocked = val ? !val.isFree : false

                return (
                  <div
                    key={`${label}-${idx}`}
                    role="button"
                    tabIndex={0}
                    data-testid={`waypoint-card-${idx}`}
                    onClick={() => onSelectWaypoint(idx)}
                    onKeyDown={(e) => {
                      if (e.key === 'Enter' || e.key === ' ') {
                        e.preventDefault()
                        onSelectWaypoint(idx)
                      }
                    }}
                    className={`group relative flex min-w-[186px] shrink-0 cursor-pointer flex-col justify-between rounded-lg border bg-[#14181D]/90 px-3.5 py-2.5 backdrop-blur-xl transition ${
                      isActive
                        ? 'border-[#D4FF33] shadow-[0_0_24px_rgba(212,255,51,0.14)]'
                        : 'border-white/10 hover:border-white/25'
                    }`}
                  >
                    <div className="flex items-center justify-between gap-2">
                      <div className="flex items-center gap-1.5">
                        <span
                          className={`h-2 w-2 rounded-lg ${
                            isBlocked
                              ? 'bg-[#FF5A5F]'
                              : isStart
                                ? 'bg-[#D4FF33]'
                                : isGoal
                                  ? 'bg-[#FF5A5F]'
                                  : 'bg-[#FDE047]'
                          }`}
                        />
                        <span className="text-[11px] font-bold tracking-wider text-white">
                          {label}
                        </span>
                      </div>

                      <div className="flex items-center gap-1">
                        {val && (
                          <span
                            className={`text-[10px] font-medium ${
                              val.isFree ? 'text-[#D4FF33]' : 'text-[#FF8589]'
                            }`}
                          >
                            {val.isFree ? 'Free' : 'Blocked'}
                          </span>
                        )}
                        {!isStart && !isGoal && (
                          <button
                            type="button"
                            aria-label={`Remove ${label}`}
                            onClick={(e) => {
                              e.stopPropagation()
                              onRemoveWaypoint(idx - 1)
                            }}
                            className="ml-1 hidden h-4 w-4 cursor-pointer items-center justify-center rounded-lg bg-white/10 text-slate-300 hover:bg-[#FF5A5F] hover:text-white group-hover:flex"
                          >
                            <X size={10} />
                          </button>
                        )}
                      </div>
                    </div>

                    <div className="mt-1 text-[11px] text-slate-400">{subtitle}</div>

                    <div className="mt-1.5 font-mono text-[11px] font-medium text-slate-200">
                      X:{wp.x.toFixed(1)} · Y:{wp.y.toFixed(1)} · Z:{wp.z.toFixed(1)}
                    </div>
                  </div>
                )
              })}
            </div>
          </div>
        </div>
      </div>
    </Tooltip.Provider>
  )
}
