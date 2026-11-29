"""3D 26-connected A* path planner on OccupancyGrid3D."""

from __future__ import annotations

import heapq
import math
from array import array
from dataclasses import dataclass
from typing import List, Optional, Tuple

import numpy as np

from .occupancy_grid import FREE, OccupancyGrid3D, Point3D, _unpack_point

WorldPoint = Tuple[float, float, float]


@dataclass
class AStarResult:
    path: Optional[List[WorldPoint]]
    nodes_expanded: int


def astar_3d(
    grid: OccupancyGrid3D,
    start: Point3D,
    goal: Point3D,
) -> AStarResult:
    """Find a collision-free 3D path from start to goal using 26-connected A*.

    Only expands voxels with value 0 (FREE) and uses Euclidean distance as an
    admissible and consistent heuristic.
    """
    sx, sy, sz = _unpack_point(start)
    gx, gy, gz = _unpack_point(goal)

    start_vox = grid.world_to_voxel(sx, sy, sz)
    goal_vox = grid.world_to_voxel(gx, gy, gz)
    if start_vox is None or goal_vox is None:
        return AStarResult(path=None, nodes_expanded=0)

    if int(grid.grid[start_vox]) != FREE or int(grid.grid[goal_vox]) != FREE:
        return AStarResult(path=None, nodes_expanded=0)

    if start_vox == goal_vox:
        if math.hypot(gx - sx, gy - sy, gz - sz) <= 1e-9:
            return AStarResult(path=[(sx, sy, sz)], nodes_expanded=1)
        return AStarResult(path=[(sx, sy, sz), (gx, gy, gz)], nodes_expanded=1)

    nx, ny, nz = grid.nx, grid.ny, grid.nz
    px_len = nx + 2
    py_len = ny + 2
    pz_len = nz + 2
    stride_x = py_len * pz_len
    stride_y = pz_len
    total = px_len * stride_x

    # Pad grid by 1 occupied voxel on all faces to eliminate bounds checks in inner loop
    padded = np.ones((px_len, py_len, pz_len), dtype=np.uint8)
    padded[1 : nx + 1, 1 : ny + 1, 1 : nz + 1] = grid.grid
    flat_grid = padded.tobytes()

    res = grid.resolution
    start_x, start_y, start_z = start_vox[0] + 1, start_vox[1] + 1, start_vox[2] + 1
    goal_x, goal_y, goal_z = goal_vox[0] + 1, goal_vox[1] + 1, goal_vox[2] + 1

    start_idx = start_x * stride_x + start_y * stride_y + start_z
    goal_idx = goal_x * stride_x + goal_y * stride_y + goal_z

    # Precompute 26-connected neighbor offsets and step costs
    neighbors: List[Tuple[int, float, int, int, int]] = []
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            for dz in (-1, 0, 1):
                if dx == 0 and dy == 0 and dz == 0:
                    continue
                offset = dx * stride_x + dy * stride_y + dz
                cost = res * math.sqrt(dx * dx + dy * dy + dz * dz)
                neighbors.append((offset, cost, dx, dy, dz))

    inf = math.inf
    g_score = array("d", [inf]) * total
    parent = array("i", [-1]) * total
    closed = bytearray(total)

    g_score[start_idx] = 0.0
    h0 = res * math.sqrt(
        (goal_x - start_x) ** 2 + (goal_y - start_y) ** 2 + (goal_z - start_z) ** 2
    )

    # Heap items: (f_score, g_score, flat_idx, x, y, z)
    open_heap: List[Tuple[float, float, int, int, int, int]] = [
        (h0, 0.0, start_idx, start_x, start_y, start_z)
    ]
    heappush = heapq.heappush
    heappop = heapq.heappop
    sqrt = math.sqrt
    nodes_expanded = 0
    found = False

    while open_heap:
        _, cur_g, cur_idx, cx, cy, cz = heappop(open_heap)
        if closed[cur_idx]:
            continue
        closed[cur_idx] = 1
        nodes_expanded += 1

        if cur_idx == goal_idx:
            found = True
            break

        for offset, step_cost, dx, dy, dz in neighbors:
            n_idx = cur_idx + offset
            if closed[n_idx] or flat_grid[n_idx] != 0:
                continue
            tentative_g = cur_g + step_cost
            if tentative_g < g_score[n_idx]:
                g_score[n_idx] = tentative_g
                parent[n_idx] = cur_idx
                nx_i = cx + dx
                ny_i = cy + dy
                nz_i = cz + dz
                h = res * sqrt(
                    (goal_x - nx_i) ** 2
                    + (goal_y - ny_i) ** 2
                    + (goal_z - nz_i) ** 2
                )
                heappush(open_heap, (tentative_g + h, tentative_g, n_idx, nx_i, ny_i, nz_i))

    if not found:
        return AStarResult(path=None, nodes_expanded=nodes_expanded)

    # Reconstruct voxel path from goal back to start
    voxel_path: List[Tuple[int, int, int]] = []
    cur = goal_idx
    while cur != -1:
        ix = cur // stride_x - 1
        rem = cur % stride_x
        iy = rem // stride_y - 1
        iz = rem % stride_y - 1
        voxel_path.append((ix, iy, iz))
        cur = parent[cur]
    voxel_path.reverse()

    world_path: List[WorldPoint] = [
        grid.voxel_to_world(ix, iy, iz) for ix, iy, iz in voxel_path
    ]

    # Snap endpoints to exact start/goal coordinates while preserving segment clearance
    exact_start = (sx, sy, sz)
    exact_goal = (gx, gy, gz)
    if len(world_path) >= 2:
        if grid.is_segment_free(exact_start, world_path[1]):
            world_path[0] = exact_start
        else:
            world_path.insert(0, exact_start)

        if grid.is_segment_free(world_path[-2], exact_goal):
            world_path[-1] = exact_goal
        else:
            world_path.append(exact_goal)
    else:
        world_path = [exact_start, exact_goal]

    return AStarResult(path=world_path, nodes_expanded=nodes_expanded)
