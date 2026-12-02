import {
  buildExportPayload,
  downloadFile,
  makeExportFilename,
  toCsv,
  type ExportContext,
} from '../lib/exportResults'
import type { DroneState, PlanResponse } from '../types/drone'

interface Props {
  droneState: DroneState | null
  connected: boolean
  droneIds: string[]
  selectedId: string
  onSelectDrone: (id: string) => void
  missionName?: string
  missionError?: string | null
  backendOnline?: boolean
  planning?: boolean
  planResult?: PlanResponse | null
  planError?: string | null
  exportContext?: ExportContext | null
}

export default function HUD({
  droneState,
  connected,
  droneIds,
  selectedId,
  onSelectDrone,
  missionName,
  missionError,
  backendOnline,
  planning = false,
  planResult = null,
  planError = null,
  exportContext = null,
}: Props) {
  const results = planResult?.results ?? []
  const wpVals = planResult?.waypointValidation ?? []
  const segVals = planResult?.segmentValidation ?? []
  const freeWps = wpVals.filter((w) => w.isFree).length
  const freeSegs = segVals.filter((s) => s.isFree).length

  let plannerStatusLabel = 'IDLE'
  let plannerStatusColor = '#94a3b8'
  if (planning) {
    plannerStatusLabel = 'PLANNING...'
    plannerStatusColor = '#38bdf8'
  } else if (planError) {
    plannerStatusLabel = 'API ERROR'
    plannerStatusColor = '#ff6b6b'
  } else if (results.length > 0) {
    const feasibleCount = results.filter((r) => r.metrics.feasible).length
    if (feasibleCount === results.length) {
      plannerStatusLabel = 'FEASIBLE (PASS)'
      plannerStatusColor = '#4ade80'
    } else if (feasibleCount > 0) {
      plannerStatusLabel = 'PARTIAL'
      plannerStatusColor = '#fbbf24'
    } else {
      plannerStatusLabel = 'INFEASIBLE (FAIL)'
      plannerStatusColor = '#ff6b6b'
    }
  }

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

  return (
    <div
      className="hud-panel"
      data-testid="hud-panel"
      style={{
        background: 'rgba(6, 16, 19, 0.88)',
        color: '#d8f3ec',
        padding: '14px 16px',
        borderRadius: 8,
        fontFamily: '"Consolas", "Courier New", monospace',
        fontSize: 12,
        backdropFilter: 'blur(10px)',
        border: '1px solid rgba(99, 230, 190, 0.35)',
        boxShadow: '0 8px 28px rgba(0, 0, 0, 0.45)',
      }}
    >
      <div
        style={{
          fontSize: 14,
          fontWeight: 'bold',
          marginBottom: 10,
          borderBottom: '1px solid rgba(99, 230, 190, 0.2)',
          paddingBottom: 7,
          color: '#63e6be',
        }}
      >
        {missionName ?? 'Indoor UAV Path Planner'}
      </div>

      {/* Planner API Response Status */}
      <div
        data-testid="hud-planner-status"
        style={{
          marginBottom: 10,
          padding: '8px 10px',
          borderRadius: 6,
          background: 'rgba(12, 28, 32, 0.9)',
          border: `1px solid ${plannerStatusColor}55`,
        }}
      >
        <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', marginBottom: 4 }}>
          <span style={{ color: '#8ba8a2', fontSize: 11 }}>PLANNER API</span>
          <strong style={{ color: plannerStatusColor, fontSize: 11 }} data-testid="planner-status-badge">
            {plannerStatusLabel}
          </strong>
        </div>

        <div style={{ fontSize: 11, color: '#9ab4ae', marginBottom: 4 }}>
          Backend: {backendOnline ? '🟢 Connected (/api)' : '🟡 Offline'}
        </div>

        {planError && (
          <div style={{ color: '#ff6b6b', fontSize: 11, marginTop: 4 }} data-testid="planner-error-msg">
            {planError}
          </div>
        )}

        {results.length > 0 && (
          <div style={{ lineHeight: 1.5, fontSize: 10.5, marginTop: 4 }}>
            <div style={{ marginBottom: 4 }}>
              Map: <span style={{ color: '#e7f8f2' }}>{planResult?.mapId}</span>
              {' • '}
              Smooth: <span style={{ color: '#93c5fd' }}>{planResult?.smoothing}</span>
            </div>

            <table
              data-testid="planner-metrics-table"
              style={{
                width: '100%',
                borderCollapse: 'collapse',
                fontSize: 10.5,
                marginBottom: 4,
              }}
            >
              <thead>
                <tr style={{ borderBottom: '1px solid rgba(99,230,190,0.2)', color: '#8ba8a2' }}>
                  <th style={{ textAlign: 'left', padding: '2px 6px 2px 0' }}>Metric</th>
                  {results.map((r) => (
                    <th
                      key={r.algorithm}
                      style={{
                        textAlign: 'right',
                        padding: '2px 0 2px 10px',
                        color: r.algorithm === 'rrt_star' ? '#f0abfc' : '#fde047',
                      }}
                    >
                      {r.algorithm === 'rrt_star' ? 'RRT*' : 'A*'}
                    </th>
                  ))}
                </tr>
              </thead>
              <tbody>
                <tr>
                  <td style={{ color: '#9ab4ae', padding: '1px 6px 1px 0' }}>Status</td>
                  {results.map((r) => (
                    <td
                      key={r.algorithm}
                      style={{
                        textAlign: 'right',
                        padding: '1px 0 1px 10px',
                        fontWeight: 'bold',
                        color: r.metrics.feasible ? '#4ade80' : '#ff6b6b',
                      }}
                    >
                      {r.metrics.feasible ? 'PASS' : 'FAIL'}
                    </td>
                  ))}
                </tr>
                <tr>
                  <td style={{ color: '#9ab4ae', padding: '1px 6px 1px 0' }}>Raw / Smooth</td>
                  {results.map((r) => (
                    <td key={r.algorithm} style={{ textAlign: 'right', padding: '1px 0 1px 10px', color: '#63e6be', whiteSpace: 'nowrap' }}>
                      {r.metrics.pathLengthM.toFixed(1)}/{r.metrics.smoothedLengthM.toFixed(1)}m
                    </td>
                  ))}
                </tr>
                <tr>
                  <td style={{ color: '#9ab4ae', padding: '1px 6px 1px 0' }}>Σκ²ds</td>
                  {results.map((r) => (
                    <td key={r.algorithm} style={{ textAlign: 'right', padding: '1px 0 1px 10px', color: '#e7f8f2' }}>
                      {r.metrics.smoothnessIndex.toFixed(2)}
                    </td>
                  ))}
                </tr>
                <tr>
                  <td style={{ color: '#9ab4ae', padding: '1px 6px 1px 0' }}>κ_max / R_min</td>
                  {results.map((r) => {
                    const k = r.metrics.maxCurvature
                    const rMin = k > 1e-4 ? `${(1 / k).toFixed(2)}m` : '∞'
                    return (
                      <td key={r.algorithm} style={{ textAlign: 'right', padding: '1px 0 1px 10px', color: '#e7f8f2', whiteSpace: 'nowrap' }}>
                        {k.toFixed(2)} / {rMin}
                      </td>
                    )
                  })}
                </tr>
                <tr>
                  <td style={{ color: '#9ab4ae', padding: '1px 6px 1px 0' }}>V_max / T</td>
                  {results.map((r) => {
                    const lastT =
                      r.smoothedTrajectory.length > 0
                        ? r.smoothedTrajectory[r.smoothedTrajectory.length - 1].t
                        : 0
                    return (
                      <td key={r.algorithm} style={{ textAlign: 'right', padding: '1px 0 1px 10px', color: '#63e6be', whiteSpace: 'nowrap' }}>
                        {r.metrics.maxSpeedMpS.toFixed(1)}m/s · {lastT.toFixed(1)}s
                      </td>
                    )
                  })}
                </tr>
                <tr>
                  <td style={{ color: '#9ab4ae', padding: '1px 6px 1px 0' }}>Energy</td>
                  {results.map((r) => (
                    <td key={r.algorithm} style={{ textAlign: 'right', padding: '1px 0 1px 10px', color: '#facc15' }}>
                      {r.metrics.energyProxyJ.toFixed(1)}
                    </td>
                  ))}
                </tr>
                <tr>
                  <td style={{ color: '#9ab4ae', padding: '1px 6px 1px 0' }}>Plan / Nodes</td>
                  {results.map((r) => (
                    <td key={r.algorithm} style={{ textAlign: 'right', padding: '1px 0 1px 10px', color: '#93c5fd', whiteSpace: 'nowrap' }}>
                      {r.metrics.planningTimeMs.toFixed(0)}ms · {r.metrics.nodesExpanded ?? 0}
                    </td>
                  ))}
                </tr>
              </tbody>
            </table>

            {results.some((r) => r.metrics.failureReason) && (
              <div style={{ marginTop: 3 }} data-testid="planner-failure-reason">
                {results.map((r) =>
                  r.metrics.failureReason ? (
                    <div key={r.algorithm} style={{ color: '#ff6b6b', fontWeight: 'bold' }}>
                      {r.algorithm === 'rrt_star' ? 'RRT*' : 'A*'}: {r.metrics.failureReason}
                    </div>
                  ) : null,
                )}
              </div>
            )}

            {wpVals.length > 0 && (
              <div data-testid="planner-validation-summary" style={{ marginTop: 2 }}>
                WPs: <span style={{ color: freeWps === wpVals.length ? '#4ade80' : '#ff6b6b' }}>{freeWps}/{wpVals.length} free</span>
                {' • '}
                Segs: <span style={{ color: freeSegs === segVals.length ? '#4ade80' : '#ff6b6b' }}>{freeSegs}/{segVals.length} free</span>
              </div>
            )}
          </div>
        )}

        <div style={{ display: 'flex', gap: 6, marginTop: 6 }}>
          <button
            type="button"
            data-testid="export-csv-btn"
            disabled={!canExport}
            onClick={handleExportCsv}
            style={{
              flex: 1,
              padding: '4px 8px',
              fontSize: 10.5,
              fontFamily: 'inherit',
              borderRadius: 4,
              border: '1px solid rgba(99,230,190,0.4)',
              background: canExport ? 'rgba(99,230,190,0.14)' : 'rgba(255,255,255,0.04)',
              color: canExport ? '#63e6be' : '#5b7270',
              cursor: canExport ? 'pointer' : 'not-allowed',
            }}
          >
            Export CSV
          </button>
          <button
            type="button"
            data-testid="export-json-btn"
            disabled={!canExport}
            onClick={handleExportJson}
            style={{
              flex: 1,
              padding: '4px 8px',
              fontSize: 10.5,
              fontFamily: 'inherit',
              borderRadius: 4,
              border: '1px solid rgba(147,197,253,0.4)',
              background: canExport ? 'rgba(147,197,253,0.14)' : 'rgba(255,255,255,0.04)',
              color: canExport ? '#93c5fd' : '#5b7270',
              cursor: canExport ? 'pointer' : 'not-allowed',
            }}
          >
            Export JSON
          </button>
        </div>
      </div>

      {missionError && !backendOnline && (
        <div style={{ color: '#fbbf24', marginBottom: 6, fontSize: 11 }}>
          Telemetry WS/Config: {missionError}
        </div>
      )}

      <div style={{ marginBottom: 6, fontSize: 11, color: '#9ab4ae' }}>
        WS Telemetry: {connected ? '🟢 Live' : '⚪ Standby'}
        <span style={{ marginLeft: 10 }}>UAVs: {droneIds.length}</span>
      </div>

      {droneIds.length > 1 && (
        <div style={{ marginBottom: 8, display: 'flex', gap: 6, flexWrap: 'wrap' }}>
          {droneIds.map((id) => (
            <button
              key={id}
              onClick={() => onSelectDrone(id)}
              style={{
                padding: '2px 8px',
                fontSize: 11,
                fontFamily: 'monospace',
                background: id === selectedId ? 'rgba(99,230,190,0.22)' : 'rgba(255,255,255,0.06)',
                color: id === selectedId ? '#63e6be' : '#888',
                border: id === selectedId ? '1px solid #63e6be' : '1px solid #355',
                borderRadius: 4,
                cursor: 'pointer',
              }}
            >
              {id.toUpperCase()}
            </button>
          ))}
        </div>
      )}

      {droneState ? (
        <div style={{ lineHeight: '1.65', fontSize: 11 }}>
          <div>📌 ID : {droneState.droneId}</div>
          <div>📍 X (Panjang): {droneState.x.toFixed(2)} m</div>
          <div>📍 Z (Lebar)  : {droneState.z.toFixed(2)} m</div>
          <div>📏 Y (Tinggi) : {droneState.y.toFixed(2)} m</div>
          <div>🧭 Yaw: {droneState.heading.toFixed(1)}° | 💨 {droneState.speed} m/s</div>
          <div style={{ display: 'flex', alignItems: 'center', gap: 8 }}>
            🔋 {droneState.battery}%
            <span
              style={{
                display: 'inline-block',
                width: 64,
                height: 10,
                background: '#1e2f33',
                borderRadius: 4,
                overflow: 'hidden',
                border: '1px solid #3c575c',
              }}
            >
              <span
                style={{
                  display: 'block',
                  width: `${droneState.battery}%`,
                  height: '100%',
                  background:
                    droneState.battery > 50
                      ? '#4ade80'
                      : droneState.battery > 20
                      ? '#facc15'
                      : '#f87171',
                  transition: 'width 0.3s',
                }}
              />
            </span>
          </div>
        </div>
      ) : (
        <div style={{ color: '#6f8a85', fontSize: 11 }}>
          Click 2D Map to set Start / Waypoints / Goal, then press Run Planner.
        </div>
      )}
    </div>
  )
}
