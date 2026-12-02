"""Cubic B-Spline trajectory smoothing and post-smoothing collision checking."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Literal, Optional, Sequence, Tuple

import numpy as np
from scipy.interpolate import splev, splprep

from .occupancy_grid import OccupancyGrid3D, Point3D, _unpack_point

SmoothingStatus = Literal["ok", "corner_cutting_collision"]

# Retry ladder for B-spline: (densify_step_m, smoothing_sigma_m) from smoothest to tightest
DEFAULT_ATTEMPTS: Tuple[Tuple[float, float], ...] = (
    (1.0, 0.10),
    (1.0, 0.03),
    (1.0, 0.0),
    (0.5, 0.0),
    (0.25, 0.0),
)

# Retry ladder for Corner-Rounding: fillet radius (m) from widest/smoothest to tightest
DEFAULT_FILLET_RADII: Tuple[float, ...] = (1.0, 0.6, 0.35, 0.2)


@dataclass
class SmoothingResult:
    status: SmoothingStatus
    points: np.ndarray  # (N, 3) float64, arc-length sampled ~sample_ds
    d1: np.ndarray  # (N, 3) float64, first derivative r'(u)
    d2: np.ndarray  # (N, 3) float64, second derivative r''(u)
    colliding_segments: List[int]
    attempt_used: int
    vertex_indices: List[int]  # non-empty only for smoothing="none" (stop-and-turn corners)


def _to_array(raw_path: Sequence[Point3D]) -> np.ndarray:
    return np.array([_unpack_point(p) for p in raw_path], dtype=np.float64)


def _deduplicate(pts: np.ndarray, anchor_set: set[int], eps: float = 1e-6) -> Tuple[np.ndarray, List[int]]:
    if len(pts) == 0:
        return pts, []
    kept = [pts[0]]
    anchors: List[int] = [0] if 0 in anchor_set else []
    for i in range(1, len(pts)):
        if float(np.linalg.norm(pts[i] - kept[-1])) > eps:
            kept.append(pts[i])
            if i in anchor_set:
                anchors.append(len(kept) - 1)
        elif i in anchor_set and (not anchors or anchors[-1] != len(kept) - 1):
            anchors.append(len(kept) - 1)
    return np.asarray(kept, dtype=np.float64), anchors


def _los_prune_with_anchors(
    grid: OccupancyGrid3D,
    pts: np.ndarray,
    anchor_indices: Sequence[int],
) -> Tuple[np.ndarray, List[int]]:
    """Greedy line-of-sight shortcutting per span between consecutive anchors."""
    n = len(pts)
    if n <= 2:
        return pts.copy(), [0, n - 1] if n == 2 else [0]

    anchors = sorted({0, n - 1, *(idx for idx in anchor_indices if 0 <= idx < n)})
    pruned: List[np.ndarray] = [pts[0]]
    new_anchors: List[int] = [0]

    for span_idx in range(len(anchors) - 1):
        start_i = anchors[span_idx]
        end_i = anchors[span_idx + 1]
        cur = start_i
        while cur < end_i:
            nxt = end_i
            while nxt > cur + 1 and not grid.is_segment_free(
                (float(pts[cur][0]), float(pts[cur][1]), float(pts[cur][2])),
                (float(pts[nxt][0]), float(pts[nxt][1]), float(pts[nxt][2])),
            ):
                nxt -= 1
            pruned.append(pts[nxt])
            cur = nxt
        new_anchors.append(len(pruned) - 1)

    return np.asarray(pruned, dtype=np.float64), new_anchors


def _densify_with_weights(
    pts: np.ndarray,
    anchor_indices: Sequence[int],
    max_step: float,
    anchor_weight: float = 10.0,
) -> Tuple[np.ndarray, np.ndarray]:
    """Subdivide each segment to <= max_step and assign higher weights to anchors."""
    anchor_set = set(anchor_indices)
    out_pts: List[np.ndarray] = []
    out_weights: List[float] = []

    for i in range(len(pts) - 1):
        a = pts[i]
        b = pts[i + 1]
        dist = float(np.linalg.norm(b - a))
        steps = max(1, int(math.ceil(dist / max(max_step, 1e-3))))
        for s in range(steps):
            t = s / steps
            out_pts.append(a + (b - a) * t)
            out_weights.append(anchor_weight if (s == 0 and i in anchor_set) else 1.0)

    out_pts.append(pts[-1].copy())
    out_weights.append(anchor_weight if (len(pts) - 1) in anchor_set else 1.0)
    return np.asarray(out_pts, dtype=np.float64), np.asarray(out_weights, dtype=np.float64)


def _check_segments(grid: OccupancyGrid3D, pts: np.ndarray) -> List[int]:
    colliding: List[int] = []
    for i in range(len(pts) - 1):
        p1 = (float(pts[i][0]), float(pts[i][1]), float(pts[i][2]))
        p2 = (float(pts[i + 1][0]), float(pts[i + 1][1]), float(pts[i + 1][2]))
        if not grid.is_segment_free(p1, p2):
            colliding.append(i)
    return colliding


def _straight_line_result(
    grid: OccupancyGrid3D,
    p_start: np.ndarray,
    p_end: np.ndarray,
    sample_ds: float,
) -> SmoothingResult:
    vec = p_end - p_start
    dist = float(np.linalg.norm(vec))
    if dist <= 1e-6:
        pts = np.vstack([p_start, p_end])
        d1 = np.zeros_like(pts)
        d2 = np.zeros_like(pts)
        coll = _check_segments(grid, pts)
        return SmoothingResult(
            status="corner_cutting_collision" if coll else "ok",
            points=pts,
            d1=d1,
            d2=d2,
            colliding_segments=coll,
            attempt_used=0,
            vertex_indices=[],
        )

    n_samples = max(2, int(math.ceil(dist / max(sample_ds, 1e-3))) + 1)
    t = np.linspace(0.0, 1.0, n_samples, dtype=np.float64)
    pts = p_start + np.outer(t, vec)
    d1 = np.tile(vec, (n_samples, 1))
    d2 = np.zeros_like(pts)
    coll = _check_segments(grid, pts)
    return SmoothingResult(
        status="corner_cutting_collision" if coll else "ok",
        points=pts,
        d1=d1,
        d2=d2,
        colliding_segments=coll,
        attempt_used=0,
        vertex_indices=[],
    )


def _fit_and_sample_bspline(
    ctrl_pts: np.ndarray,
    weights: np.ndarray,
    sigma: float,
    sample_ds: float,
    exact_start: np.ndarray,
    exact_end: np.ndarray,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Fit parametric B-spline (k<=3) and resample uniformly by arc length (~sample_ds)."""
    m = len(ctrl_pts)
    diffs = np.diff(ctrl_pts, axis=0)
    seg_lens = np.linalg.norm(diffs, axis=1)
    chord = np.concatenate(([0.0], np.cumsum(seg_lens)))
    total_chord = float(chord[-1])
    u_param = chord / max(total_chord, 1e-9)

    k = min(3, m - 1)
    s_val = float(m * (sigma ** 2)) if sigma > 0.0 else 0.0
    tck, _ = splprep(
        [ctrl_pts[:, 0], ctrl_pts[:, 1], ctrl_pts[:, 2]],
        w=weights,
        u=u_param,
        k=k,
        s=s_val,
    )

    # Dense evaluation for accurate arc-length reparameterization
    n_dense = max(200, int(math.ceil(total_chord / max(sample_ds * 0.1, 1e-3))) + 1)
    u_dense = np.linspace(0.0, 1.0, n_dense, dtype=np.float64)
    pts_dense = np.asarray(splev(u_dense, tck), dtype=np.float64).T
    s_dense = np.concatenate(([0.0], np.cumsum(np.linalg.norm(np.diff(pts_dense, axis=0), axis=1))))
    total_arc = float(s_dense[-1])

    if total_arc <= 1e-6:
        pts = np.vstack([exact_start, exact_end])
        return pts, np.zeros_like(pts), np.zeros_like(pts)

    n_samples = max(2, int(math.ceil(total_arc / max(sample_ds, 1e-3))) + 1)
    s_target = np.linspace(0.0, total_arc, n_samples, dtype=np.float64)
    u_target = np.interp(s_target, s_dense, u_dense)

    pts = np.asarray(splev(u_target, tck), dtype=np.float64).T
    d1 = np.asarray(splev(u_target, tck, der=1), dtype=np.float64).T
    d2 = np.asarray(splev(u_target, tck, der=2), dtype=np.float64).T

    # Preserve exact Start and Goal endpoints
    pts[0] = exact_start
    pts[-1] = exact_end
    return pts, d1, d2


def smooth_bspline(
    grid: OccupancyGrid3D,
    raw_path: Sequence[Point3D],
    anchor_indices: Optional[Sequence[int]] = None,
    *,
    sample_ds: float = 0.1,
    attempts: Sequence[Tuple[float, float]] = DEFAULT_ATTEMPTS,
) -> SmoothingResult:
    """Smooth a raw polyline using cubic B-spline with post-smoothing collision check.

    Tries progressively tighter (densify_step, sigma) settings from `attempts` until
    all segments pass `grid.is_segment_free()`. If every attempt collides, returns
    `status="corner_cutting_collision"` along with colliding segment indices.
    """
    pts_raw = _to_array(raw_path)
    if len(pts_raw) < 2:
        pts = pts_raw.copy()
        return SmoothingResult(
            status="ok",
            points=pts,
            d1=np.zeros_like(pts),
            d2=np.zeros_like(pts),
            colliding_segments=[],
            attempt_used=0,
            vertex_indices=[],
        )

    raw_anchors = set(anchor_indices) if anchor_indices is not None else {0, len(pts_raw) - 1}
    raw_anchors.add(0)
    raw_anchors.add(len(pts_raw) - 1)
    pts_clean, clean_anchors = _deduplicate(pts_raw, raw_anchors)

    if len(pts_clean) < 2:
        return _straight_line_result(grid, pts_raw[0], pts_raw[-1], sample_ds)
    if len(pts_clean) == 2:
        return _straight_line_result(grid, pts_clean[0], pts_clean[1], sample_ds)

    pruned, pruned_anchors = _los_prune_with_anchors(grid, pts_clean, clean_anchors)
    if len(pruned) == 2:
        return _straight_line_result(grid, pruned[0], pruned[1], sample_ds)

    exact_start = pruned[0].copy()
    exact_end = pruned[-1].copy()

    last_result: Optional[SmoothingResult] = None
    for idx, (densify_d, sigma) in enumerate(attempts):
        ctrl_pts, weights = _densify_with_weights(pruned, pruned_anchors, densify_d)
        # Ensure at least 4 points for cubic spline k=3 when polyline has >= 3 vertices
        if len(ctrl_pts) < 4:
            sub_d = max(float(np.linalg.norm(pruned[-1] - pruned[0])) / 6.0, 0.05)
            ctrl_pts, weights = _densify_with_weights(pruned, pruned_anchors, sub_d)

        pts_s, d1, d2 = _fit_and_sample_bspline(
            ctrl_pts, weights, sigma, sample_ds, exact_start, exact_end
        )
        colliding = _check_segments(grid, pts_s)
        res = SmoothingResult(
            status="corner_cutting_collision" if colliding else "ok",
            points=pts_s,
            d1=d1,
            d2=d2,
            colliding_segments=colliding,
            attempt_used=idx,
            vertex_indices=[],
        )
        if not colliding:
            return res
        last_result = res

    assert last_result is not None
    return last_result


def _build_corner_rounded_curve(
    pts: np.ndarray,
    anchor_set: set[int],
    radius: float,
    sample_ds: float,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, List[int]]:
    """Build a G1 circular-arc corner-rounded 3D polyline with analytic d1/d2."""
    n = len(pts)
    # Precompute fillet geometry for each interior vertex
    # entry[i] = None (no fillet) or (T_in, T_out, C, r_eff, theta, e1, e2)
    fillets: List[
        Optional[Tuple[np.ndarray, np.ndarray, np.ndarray, float, float, np.ndarray, np.ndarray]]
    ] = [None] * n

    for i in range(1, n - 1):
        if i in anchor_set:
            continue
        v_in = pts[i] - pts[i - 1]
        v_out = pts[i + 1] - pts[i]
        l_in = float(np.linalg.norm(v_in))
        l_out = float(np.linalg.norm(v_out))
        if l_in <= 1e-6 or l_out <= 1e-6:
            continue
        u_in = v_in / l_in
        u_out = v_out / l_out
        cos_theta = float(np.clip(np.dot(u_in, u_out), -1.0, 1.0))
        theta = math.acos(cos_theta)
        if theta <= 1e-4 or theta >= math.pi - 1e-4:
            continue

        tan_half = math.tan(theta * 0.5)
        cos_half = math.cos(theta * 0.5)
        # Clamp trim distance to <= 49% of each adjacent segment so adjacent fillets never overlap
        d_max = 0.49 * min(l_in, l_out)
        d = min(radius * tan_half, d_max)
        if d <= 1e-4:
            continue

        r_eff = d / tan_half
        t_in = pts[i] - d * u_in
        t_out = pts[i] + d * u_out

        bisector = u_out - u_in
        b_norm = float(np.linalg.norm(bisector))
        if b_norm <= 1e-9:
            continue
        b_hat = bisector / b_norm
        center = pts[i] + (r_eff / cos_half) * b_hat
        e1 = (t_in - center) / r_eff
        e2 = u_in
        fillets[i] = (t_in, t_out, center, r_eff, theta, e1, e2)

    out_pts: List[np.ndarray] = []
    out_d1: List[np.ndarray] = []
    out_d2: List[np.ndarray] = []
    vertex_indices: List[int] = []

    def _append_sample(p: np.ndarray, d1_v: np.ndarray, d2_v: np.ndarray) -> None:
        if out_pts and float(np.linalg.norm(p - out_pts[-1])) <= 1e-6:
            return
        out_pts.append(p)
        out_d1.append(d1_v)
        out_d2.append(d2_v)

    def _append_straight(a: np.ndarray, b: np.ndarray) -> None:
        vec = b - a
        dist = float(np.linalg.norm(vec))
        if dist <= 1e-6:
            return
        tangent = vec / dist
        zero = np.zeros(3, dtype=np.float64)
        steps = max(1, int(math.ceil(dist / max(sample_ds, 1e-3))))
        for s in range(steps + 1):
            _append_sample(a + vec * (s / steps), tangent, zero)

    cur_start = pts[0]
    for i in range(1, n):
        f = fillets[i] if i < n - 1 else None
        if f is None:
            _append_straight(cur_start, pts[i])
            if 0 < i < n - 1:
                vertex_indices.append(max(0, len(out_pts) - 1))
            cur_start = pts[i]
        else:
            t_in, t_out, center, r_eff, theta, e1, e2 = f
            _append_straight(cur_start, t_in)

            arc_len = r_eff * theta
            arc_steps = max(2, int(math.ceil(arc_len / max(sample_ds, 1e-3))))
            for s in range(arc_steps + 1):
                phi = theta * (s / arc_steps)
                c_p = math.cos(phi)
                s_p = math.sin(phi)
                p = center + r_eff * (c_p * e1 + s_p * e2)
                d1_v = -s_p * e1 + c_p * e2
                d2_v = -(c_p * e1 + s_p * e2) / r_eff
                _append_sample(p, d1_v, d2_v)
            cur_start = t_out

    if not out_pts:
        return pts.copy(), np.zeros_like(pts), np.zeros_like(pts), []

    arr_pts = np.asarray(out_pts, dtype=np.float64)
    arr_d1 = np.asarray(out_d1, dtype=np.float64)
    arr_d2 = np.asarray(out_d2, dtype=np.float64)
    arr_pts[0] = pts[0]
    arr_pts[-1] = pts[-1]
    return arr_pts, arr_d1, arr_d2, vertex_indices


def _shift_corners_outward(
    pts: np.ndarray,
    anchor_set: set[int],
    radius: float,
) -> np.ndarray:
    """Shift non-anchor corners outward along -bisector so circular fillet apex clears the corner."""
    shifted = pts.copy()
    n = len(pts)
    for i in range(1, n - 1):
        if i in anchor_set:
            continue
        v_in = pts[i] - pts[i - 1]
        v_out = pts[i + 1] - pts[i]
        l_in = float(np.linalg.norm(v_in))
        l_out = float(np.linalg.norm(v_out))
        if l_in <= 1e-6 or l_out <= 1e-6:
            continue
        u_in = v_in / l_in
        u_out = v_out / l_out
        cos_theta = float(np.clip(np.dot(u_in, u_out), -1.0, 1.0))
        theta = math.acos(cos_theta)
        if theta <= 1e-4 or theta >= math.pi - 1e-4:
            continue
        tan_half = math.tan(theta * 0.5)
        cos_half = math.cos(theta * 0.5)
        d = min(radius * tan_half, 0.49 * min(l_in, l_out))
        r_eff = d / tan_half
        # Distance from corner vertex to circular arc midpoint is r_eff * (1/cos(theta/2) - 1)
        apex_offset = r_eff * (1.0 / cos_half - 1.0) + 0.02
        bisector = u_out - u_in
        b_norm = float(np.linalg.norm(bisector))
        if b_norm > 1e-9:
            shifted[i] = pts[i] - apex_offset * (bisector / b_norm)
    return shifted


def smooth_corner_rounding(
    grid: OccupancyGrid3D,
    raw_path: Sequence[Point3D],
    anchor_indices: Optional[Sequence[int]] = None,
    *,
    sample_ds: float = 0.1,
    radii: Sequence[float] = DEFAULT_FILLET_RADII,
) -> SmoothingResult:
    """Smooth a raw polyline using circular-arc corner rounding with radius retry ladder.

    User inspection waypoints (anchors) are preserved exactly as stop-and-turn vertices,
    while interior geometric turns are filleted with circular arcs of radius `r` and
    checked for post-smoothing collision via `grid.is_segment_free()`. If inward fillets
    clip an obstacle-hugging corner, retries apex-shifted (outward-clearance) fillets.
    """
    pts_raw = _to_array(raw_path)
    if len(pts_raw) < 2:
        pts = pts_raw.copy()
        return SmoothingResult(
            status="ok",
            points=pts,
            d1=np.zeros_like(pts),
            d2=np.zeros_like(pts),
            colliding_segments=[],
            attempt_used=0,
            vertex_indices=[],
        )

    raw_anchors = set(anchor_indices) if anchor_indices is not None else {0, len(pts_raw) - 1}
    raw_anchors.add(0)
    raw_anchors.add(len(pts_raw) - 1)
    pts_clean, clean_anchors = _deduplicate(pts_raw, raw_anchors)

    if len(pts_clean) < 2:
        return _straight_line_result(grid, pts_raw[0], pts_raw[-1], sample_ds)
    if len(pts_clean) == 2:
        return _straight_line_result(grid, pts_clean[0], pts_clean[1], sample_ds)

    pruned, pruned_anchors = _los_prune_with_anchors(grid, pts_clean, clean_anchors)
    if len(pruned) == 2:
        return _straight_line_result(grid, pruned[0], pruned[1], sample_ds)

    anchor_set = set(pruned_anchors)
    # Build candidate schedule: inward fillets first (widest -> tightest), then apex-shifted
    schedule: List[Tuple[float, bool]] = [(float(r), False) for r in radii]
    schedule.extend((float(r), True) for r in radii)

    last_result: Optional[SmoothingResult] = None
    for idx, (radius, shift_outward) in enumerate(schedule):
        ctrl = _shift_corners_outward(pruned, anchor_set, radius) if shift_outward else pruned
        pts_s, d1, d2, v_indices = _build_corner_rounded_curve(
            ctrl, anchor_set, radius, sample_ds
        )
        colliding = _check_segments(grid, pts_s)
        res = SmoothingResult(
            status="corner_cutting_collision" if colliding else "ok",
            points=pts_s,
            d1=d1,
            d2=d2,
            colliding_segments=colliding,
            attempt_used=idx,
            vertex_indices=v_indices,
        )
        if not colliding:
            return res
        last_result = res

    assert last_result is not None
    return last_result


def smooth_none(
    grid: OccupancyGrid3D,
    raw_path: Sequence[Point3D],
    *,
    sample_ds: float = 0.1,
) -> SmoothingResult:
    """Return a densified straight-segment polyline (stop-and-turn at corners)."""
    pts_raw = _to_array(raw_path)
    if len(pts_raw) < 2:
        return SmoothingResult(
            status="ok",
            points=pts_raw.copy(),
            d1=np.zeros_like(pts_raw),
            d2=np.zeros_like(pts_raw),
            colliding_segments=[],
            attempt_used=0,
            vertex_indices=[],
        )

    out_pts: List[np.ndarray] = []
    out_d1: List[np.ndarray] = []
    vertex_indices: List[int] = [0]

    for i in range(len(pts_raw) - 1):
        a = pts_raw[i]
        b = pts_raw[i + 1]
        vec = b - a
        dist = float(np.linalg.norm(vec))
        steps = max(1, int(math.ceil(dist / max(sample_ds, 1e-3))))
        tangent = vec / max(dist, 1e-9)
        for s in range(steps):
            out_pts.append(a + vec * (s / steps))
            out_d1.append(tangent)
        vertex_indices.append(len(out_pts))

    out_pts.append(pts_raw[-1].copy())
    out_d1.append(out_d1[-1].copy() if out_d1 else np.zeros(3, dtype=np.float64))

    pts = np.asarray(out_pts, dtype=np.float64)
    d1 = np.asarray(out_d1, dtype=np.float64)
    d2 = np.zeros_like(pts)
    coll = _check_segments(grid, pts)
    return SmoothingResult(
        status="corner_cutting_collision" if coll else "ok",
        points=pts,
        d1=d1,
        d2=d2,
        colliding_segments=coll,
        attempt_used=0,
        vertex_indices=vertex_indices,
    )
