"""3D Voxel Occupancy Grid engine for GPS-denied indoor UAV path planning.

Coordinate convention (matching SPEC.md and Three.js):
- X: length (panjang), in [-widthX / 2, +widthX / 2] meters
- Y: height (tinggi / up), in [0.0, heightY] meters (Y = 0 is floor)
- Z: width (lebar), in [-depthZ / 2, +depthZ / 2] meters

Voxel encoding (uint8):
- 0 (FREE): navigable free space
- 1 (PHYSICAL_OBSTACLE): solid physical obstacle interior
- 2 (INFLATED_SAFETY_ZONE): obstacle AABB expanded by uavRadius
"""

from __future__ import annotations

import math
from typing import Literal, Optional, Sequence, Tuple, Union

import numpy as np
from pydantic import BaseModel, Field
from scipy.ndimage import label as ndimage_label

FREE: int = 0
PHYSICAL_OBSTACLE: int = 1
INFLATED_SAFETY_ZONE: int = 2

ObstacleKind = Literal["wall", "rack", "furniture", "pillar", "zone"]
ObstacleStatus = Literal["normal", "warning"]


class Vector3M(BaseModel):
    x: float
    y: float
    z: float

    def as_tuple(self) -> Tuple[float, float, float]:
        return (self.x, self.y, self.z)


class Obstacle3D(BaseModel):
    id: str
    name: str
    kind: ObstacleKind = "wall"
    position: Vector3M = Field(
        description="Center (x, z) on the floor and base elevation y (m)."
    )
    size: Vector3M = Field(
        description="Full dimensions (x = length, y = height, z = width) in meters."
    )
    status: ObstacleStatus = "normal"


class IndoorMapConfig(BaseModel):
    id: str
    name: str
    description: str = ""
    widthX: float = Field(gt=0, description="Room length along X (meters)")
    depthZ: float = Field(gt=0, description="Room width along Z (meters)")
    heightY: float = Field(gt=0, description="Room height along Y (meters)")
    resolution: float = Field(default=0.1, gt=0, description="Voxel size (meters)")
    uavRadius: float = Field(
        default=0.35, ge=0, description="UAV safety inflation radius (meters)"
    )
    obstacles: list[Obstacle3D] = Field(default_factory=list)
    defaultWaypoints: list[Vector3M] = Field(default_factory=list)


Point3D = Union[Vector3M, Sequence[float]]


def _unpack_point(p: Point3D) -> Tuple[float, float, float]:
    if isinstance(p, Vector3M):
        return (float(p.x), float(p.y), float(p.z))
    if len(p) != 3:
        raise ValueError(f"Expected 3D point (x, y, z), got length {len(p)}")
    return (float(p[0]), float(p[1]), float(p[2]))


class OccupancyGrid3D:
    """3D uint8 voxel grid with physical obstacles (1) and inflated safety zones (2)."""

    def __init__(
        self,
        config: IndoorMapConfig,
        uav_radius_override: Optional[float] = None,
        obstacles_override: Optional[list[Obstacle3D]] = None,
    ) -> None:
        self.config = config
        self.resolution = float(config.resolution)
        self.uav_radius = (
            float(uav_radius_override)
            if uav_radius_override is not None
            else float(config.uavRadius)
        )
        self.obstacles = (
            obstacles_override if obstacles_override is not None else config.obstacles
        )

        self.min_x = -config.widthX / 2.0
        self.max_x = config.widthX / 2.0
        self.min_y = 0.0
        self.max_y = config.heightY
        self.min_z = -config.depthZ / 2.0
        self.max_z = config.depthZ / 2.0

        self.nx = max(1, int(round(config.widthX / self.resolution)))
        self.ny = max(1, int(round(config.heightY / self.resolution)))
        self.nz = max(1, int(round(config.depthZ / self.resolution)))

        self.grid: np.ndarray = np.zeros((self.nx, self.ny, self.nz), dtype=np.uint8)
        self._component_labels: Optional[np.ndarray] = None
        self._build_grid()

    def _axis_slice(
        self,
        lo: float,
        hi: float,
        origin: float,
        count: int,
    ) -> Optional[slice]:
        """Return voxel index slice whose centers fall inside [lo, hi]."""
        eps = 1e-9
        # Voxel center c(i) = origin + (i + 0.5) * res
        # lo - eps <= origin + (i + 0.5) * res <= hi + eps
        start = math.ceil(((lo - eps) - origin) / self.resolution - 0.5)
        end = math.floor(((hi + eps) - origin) / self.resolution - 0.5) + 1
        start = max(0, start)
        end = min(count, end)
        if start >= end:
            return None
        return slice(start, end)

    def _fill_box(
        self,
        x_lo: float,
        x_hi: float,
        y_lo: float,
        y_hi: float,
        z_lo: float,
        z_hi: float,
        value: int,
    ) -> None:
        sx = self._axis_slice(x_lo, x_hi, self.min_x, self.nx)
        sy = self._axis_slice(y_lo, y_hi, self.min_y, self.ny)
        sz = self._axis_slice(z_lo, z_hi, self.min_z, self.nz)
        if sx is None or sy is None or sz is None:
            return
        self.grid[sx, sy, sz] = np.uint8(value)

    def _build_grid(self) -> None:
        r = self.uav_radius

        # Pass 1: Inflated Safety Zone (2)
        if r > 0.0:
            for obs in self.obstacles:
                hx = obs.size.x / 2.0
                hz = obs.size.z / 2.0
                self._fill_box(
                    obs.position.x - hx - r,
                    obs.position.x + hx + r,
                    obs.position.y - r,
                    obs.position.y + obs.size.y + r,
                    obs.position.z - hz - r,
                    obs.position.z + hz + r,
                    INFLATED_SAFETY_ZONE,
                )

        # Pass 2: Physical Obstacle (1) takes precedence over safety zone (2)
        for obs in self.obstacles:
            hx = obs.size.x / 2.0
            hz = obs.size.z / 2.0
            self._fill_box(
                obs.position.x - hx,
                obs.position.x + hx,
                obs.position.y,
                obs.position.y + obs.size.y,
                obs.position.z - hz,
                obs.position.z + hz,
                PHYSICAL_OBSTACLE,
            )

    def world_to_voxel(
        self, x: float, y: float, z: float
    ) -> Optional[Tuple[int, int, int]]:
        """Convert continuous world coordinates (m) to (ix, iy, iz) or None if out of bounds."""
        if (
            x < self.min_x
            or x > self.max_x
            or y < self.min_y
            or y > self.max_y
            or z < self.min_z
            or z > self.max_z
        ):
            return None
        ix = min(self.nx - 1, max(0, int(math.floor((x - self.min_x) / self.resolution))))
        iy = min(self.ny - 1, max(0, int(math.floor((y - self.min_y) / self.resolution))))
        iz = min(self.nz - 1, max(0, int(math.floor((z - self.min_z) / self.resolution))))
        return (ix, iy, iz)

    def voxel_to_world(self, ix: int, iy: int, iz: int) -> Tuple[float, float, float]:
        """Convert voxel indices (ix, iy, iz) to continuous world center coordinates (m)."""
        return (
            self.min_x + (ix + 0.5) * self.resolution,
            self.min_y + (iy + 0.5) * self.resolution,
            self.min_z + (iz + 0.5) * self.resolution,
        )

    def free_component_labels(self) -> np.ndarray:
        """Return cached 26-connected component labels for FREE (0) voxels (0 = occupied)."""
        if self._component_labels is None:
            structure = np.ones((3, 3, 3), dtype=np.uint8)
            labels, _ = ndimage_label(self.grid == FREE, structure=structure)
            self._component_labels = labels
        return self._component_labels

    def get_cell(self, x: float, y: float, z: float) -> int:
        """Return voxel state (0=Free, 1=Obstacle, 2=Inflated), or -1 if out of bounds."""
        idx = self.world_to_voxel(x, y, z)
        if idx is None:
            return -1
        return int(self.grid[idx])

    def is_free(self, x: float, y: float, z: float) -> bool:
        """Return True iff (x, y, z) is within bounds and in a Free (0) voxel."""
        return self.get_cell(x, y, z) == FREE

    def is_segment_free(self, p1: Point3D, p2: Point3D) -> bool:
        """Check whether the straight 3D line segment from p1 to p2 is completely free."""
        x1, y1, z1 = _unpack_point(p1)
        x2, y2, z2 = _unpack_point(p2)

        dx = x2 - x1
        dy = y2 - y1
        dz = z2 - z1
        dist = math.sqrt(dx * dx + dy * dy + dz * dz)

        if dist <= 1e-9:
            return self.is_free(x1, y1, z1)

        if (
            x1 < self.min_x
            or x1 > self.max_x
            or y1 < self.min_y
            or y1 > self.max_y
            or z1 < self.min_z
            or z1 > self.max_z
            or x2 < self.min_x
            or x2 > self.max_x
            or y2 < self.min_y
            or y2 > self.max_y
            or z2 < self.min_z
            or z2 > self.max_z
        ):
            return False

        step = self.resolution * 0.5
        steps = max(1, int(math.ceil(dist / step)))
        t = np.linspace(0.0, 1.0, steps + 1, dtype=np.float64)
        xs = x1 + dx * t
        ys = y1 + dy * t
        zs = z1 + dz * t

        inv_res = 1.0 / self.resolution
        ix = np.clip(np.floor((xs - self.min_x) * inv_res).astype(np.intp), 0, self.nx - 1)
        iy = np.clip(np.floor((ys - self.min_y) * inv_res).astype(np.intp), 0, self.ny - 1)
        iz = np.clip(np.floor((zs - self.min_z) * inv_res).astype(np.intp), 0, self.nz - 1)
        return bool(np.all(self.grid[ix, iy, iz] == FREE))

    def stats(self) -> dict[str, object]:
        """Return compact summary statistics for API inspection."""
        total = int(self.grid.size)
        obstacle_voxels = int(np.count_nonzero(self.grid == PHYSICAL_OBSTACLE))
        inflated_voxels = int(np.count_nonzero(self.grid == INFLATED_SAFETY_ZONE))
        free_voxels = total - obstacle_voxels - inflated_voxels
        return {
            "shape": [self.nx, self.ny, self.nz],
            "resolution": self.resolution,
            "uavRadius": self.uav_radius,
            "freeVoxels": free_voxels,
            "obstacleVoxels": obstacle_voxels,
            "inflatedVoxels": inflated_voxels,
        }
