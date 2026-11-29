import { apiUrl } from '../config/runtime'
import type { PlanRequest, PlanResponse, PresetResponse } from '../types/drone'

export async function fetchPresets(signal?: AbortSignal): Promise<PresetResponse[]> {
  const response = await fetch(apiUrl('/api/presets'), { signal })
  if (!response.ok) {
    const detail = await response.text().catch(() => '')
    throw new Error(`GET /api/presets failed (${response.status})${detail ? `: ${detail}` : ''}`)
  }
  return (await response.json()) as PresetResponse[]
}

export async function requestPlan(
  payload: PlanRequest,
  signal?: AbortSignal,
): Promise<PlanResponse> {
  const response = await fetch(apiUrl('/api/plan'), {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(payload),
    signal,
  })
  if (!response.ok) {
    const detail = await response.text().catch(() => '')
    throw new Error(`POST /api/plan failed (${response.status})${detail ? `: ${detail}` : ''}`)
  }
  return (await response.json()) as PlanResponse
}
