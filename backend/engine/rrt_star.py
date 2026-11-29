"""3D RRT* sampling-based path planner on OccupancyGrid3D using scipy.spatial.cKDTree."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Tuple

import numpy as np
from scipy.spatial import cKDTree

from .occupancy_grid import OccupancyGrid3D, Point3D, _unpack_point

WorldPoint = Tuple[float, float, float]

_TREE_REBUILD_INTERVAL = 64


@dataclass
class RRTStarResult:
    path: Optional[List[WorldPoint]]
    nodes_expanded: int


def rrt_star(
    grid: OccupancyGrid3D,
    start: Point3D,
    goal: Point3D,
    *,
    max_iter: int = 3000,
    step_size: float = 0.5,
    search_radius: float = 1.2,
    goal_sample_rate: float = 0.1,
    seed: Optional[int] = None,
) -> RRTStarResult:
    """Find a collision-free 3D path from start to goal using RRT*.

    Uses scipy.spatial.cKDTree (rebuilt periodically with exact tail scan) for
    nearest/near-neighbor queries and grid.is_segment_free() for edge validation
    and rewiring.
    """
    sx, sy, sz = _unpack_point(start)
    gx, gy, gz = _unpack_point(goal)

    if not grid.is_free(sx, sy, sz) or not grid.is_free(gx, gy, gz):
        return RRTStarResult(path=None, nodes_expanded=0)

    start_arr = np.array([sx, sy, sz], dtype=np.float64)
    goal_arr = np.array([gx, gy, gz], dtype=np.float64)

    if float(np.linalg.norm(goal_arr - start_arr)) <= 1e-9:
        return RRTStarResult(path=[(sx, sy, sz)], nodes_expanded=1)

    rng = np.random.default_rng(seed)

    # Preallocate node coordinate buffer (start + up to max_iter nodes)
    capacity = max_iter + 2
    coords = np.empty((capacity, 3), dtype=np.float64)
    coords[0] = start_arr
    n_nodes = 1

    parents: List[int] = [-1]
    costs: List[float] = [0.0]
    children: List[List[int]] = [[]]
    goal_candidates: List[int] = []

    # Check if start is already within step_size of goal
    direct_dist = float(np.linalg.norm(goal_arr - start_arr))
    if direct_dist <= step_size and grid.is_segment_free((sx, sy, sz), (gx, gy, gz)):
        goal_candidates.append(0)

    kd_tree: Optional[cKDTree] = None
    tree_size = 0

    min_bounds = np.array([grid.min_x, grid.min_y, grid.min_z], dtype=np.float64)
    max_bounds = np.array([grid.max_x, grid.max_y, grid.max_z], dtype=np.float64)
    search_radius_sq = search_radius * search_radius

    def _find_nearest(pt: np.ndarray) -> Tuple[int, float]:
        best_idx = -1
        best_dist = math.inf
        if kd_tree is not None and tree_size > 0:
            d, i = kd_tree.query(pt)
            best_idx = int(i)
            best_dist = float(d)
        if tree_size < n_nodes:
            tail = coords[tree_size:n_nodes]
            diffs = tail - pt
            dists_sq = np.einsum("ij,ij->i", diffs, diffs)
            local_min = int(np.argmin(dists_sq))
            tail_dist = math.sqrt(float(dists_sq[local_min]))
            if tail_dist < best_dist:
                best_dist = tail_dist
                best_idx = tree_size + local_min
        return best_idx, best_dist

    def _find_near(pt: np.ndarray) -> List[int]:
        near: List[int] = []
        if kd_tree is not None and tree_size > 0:
            near.extend(kd_tree.query_ball_point(pt, search_radius))
        if tree_size < n_nodes:
            tail = coords[tree_size:n_nodes]
            diffs = tail - pt
            dists_sq = np.einsum("ij,ij->i", diffs, diffs)
            matches = np.nonzero(dists_sq <= search_radius_sq)[0]
            for m in matches:
                near.append(tree_size + int(m))
        return near

    def _propagate_cost(root_idx: int, delta: float) -> None:
        stack = list(children[root_idx])
        while stack:
            node = stack.pop()
            costs[node] += delta
            if children[node]:
                stack.extend(children[node])

    for _ in range(max_iter):
        if n_nodes - tree_size >= _TREE_REBUILD_INTERVAL:
            kd_tree = cKDTree(coords[:n_nodes])
            tree_size = n_nodes

        if rng.random() < goal_sample_rate:
            sample = goal_arr
        else:
            sample = rng.uniform(min_bounds, max_bounds)

        nearest_idx, nearest_dist = _find_nearest(sample)
        if nearest_dist <= 1e-9:
            continue

        nearest_pt = coords[nearest_idx]
        if nearest_dist <= step_size:
            new_pt = sample
            step_dist = nearest_dist
        else:
            direction = (sample - nearest_pt) / nearest_dist
            new_pt = nearest_pt + direction * step_size
            step_dist = step_size

        nx_f, ny_f, nz_f = float(new_pt[0]), float(new_pt[1]), float(new_pt[2])
        if not grid.is_free(nx_f, ny_f, nz_f):
            continue

        nearest_tuple = (float(nearest_pt[0]), float(nearest_pt[1]), float(nearest_pt[2]))
        new_tuple = (nx_f, ny_f, nz_f)
        if not grid.is_segment_free(nearest_tuple, new_tuple):
            continue

        # Choose lowest-cost collision-free parent within search_radius (lazy collision check)
        near_indices = _find_near(new_pt)
        best_parent = nearest_idx
        best_cost = costs[nearest_idx] + step_dist

        if near_indices:
            candidates: List[Tuple[float, int]] = []
            for idx in near_indices:
                if idx == nearest_idx:
                    continue
                d = float(np.linalg.norm(new_pt - coords[idx]))
                cand_cost = costs[idx] + d
                if cand_cost < best_cost:
                    candidates.append((cand_cost, idx))
            candidates.sort(key=lambda item: item[0])
            for cand_cost, idx in candidates:
                c_pt = coords[idx]
                if grid.is_segment_free(
                    (float(c_pt[0]), float(c_pt[1]), float(c_pt[2])), new_tuple
                ):
                    best_parent = idx
                    best_cost = cand_cost
                    break

        new_idx = n_nodes
        coords[new_idx] = new_pt
        n_nodes += 1
        parents.append(best_parent)
        costs.append(best_cost)
        children.append([])
        children[best_parent].append(new_idx)

        # Rewire nearby nodes if routing through new_idx improves their cost
        for idx in near_indices:
            if idx == best_parent or idx == 0:
                continue
            d = float(np.linalg.norm(coords[idx] - new_pt))
            new_neighbor_cost = best_cost + d
            if new_neighbor_cost + 1e-9 < costs[idx]:
                n_pt = coords[idx]
                if grid.is_segment_free(
                    new_tuple, (float(n_pt[0]), float(n_pt[1]), float(n_pt[2]))
                ):
                    old_parent = parents[idx]
                    if old_parent != -1:
                        children[old_parent].remove(idx)
                    parents[idx] = new_idx
                    children[new_idx].append(idx)
                    delta = new_neighbor_cost - costs[idx]
                    costs[idx] = new_neighbor_cost
                    _propagate_cost(idx, delta)

        # Check goal connection
        dist_to_goal = float(np.linalg.norm(goal_arr - new_pt))
        if dist_to_goal <= step_size and grid.is_segment_free(new_tuple, (gx, gy, gz)):
            goal_candidates.append(new_idx)

    # Final fallback: check any node within search_radius of goal if no step_size connection
    if not goal_candidates:
        kd_tree = cKDTree(coords[:n_nodes])
        tree_size = n_nodes
        near_goal = kd_tree.query_ball_point(goal_arr, search_radius)
        for idx in near_goal:
            p = coords[idx]
            if grid.is_segment_free(
                (float(p[0]), float(p[1]), float(p[2])), (gx, gy, gz)
            ):
                goal_candidates.append(int(idx))

    if not goal_candidates:
        return RRTStarResult(path=None, nodes_expanded=n_nodes)

    best_goal_parent = min(
        goal_candidates,
        key=lambda idx: costs[idx] + float(np.linalg.norm(goal_arr - coords[idx])),
    )

    path: List[WorldPoint] = [(gx, gy, gz)]
    cur = best_goal_parent
    while cur != -1:
        p = coords[cur]
        pt = (float(p[0]), float(p[1]), float(p[2]))
        if math.hypot(pt[0] - path[-1][0], pt[1] - path[-1][1], pt[2] - path[-1][2]) > 1e-9:
            path.append(pt)
        cur = parents[cur]
    path.reverse()

    return RRTStarResult(path=path, nodes_expanded=n_nodes)
