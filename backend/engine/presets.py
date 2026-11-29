"""Standard indoor map presets for UAV path-planning benchmarks & failure-case analysis.

All dimensions and coordinates follow SPEC.md:
- X: length (panjang), centered in [-widthX/2, +widthX/2]
- Y: height (tinggi), floor at y = 0 up to heightY
- Z: width (lebar), centered in [-depthZ/2, +depthZ/2]
"""

from __future__ import annotations

from typing import Dict, List

from .occupancy_grid import IndoorMapConfig, Obstacle3D, Vector3M


def build_family_house_preset() -> IndoorMapConfig:
    """Family House: 12m x 10m x 3m.

    Features:
    - Interior partition wall at z = 0 with a 1.2m wide doorway centered at x = 0
      (x in [-0.6, +0.6]). With uavRadius = 0.35m (0.7m diameter), a 0.5m free
      corridor remains open.
    - Dining table of height 0.8m (passable overhead at y = 1.6m).
    - Tall wardrobe/cabinet of height 2.2m (blocks mid-altitude flight at y = 1.6m).
    """
    return IndoorMapConfig(
        id="family_house",
        name="Family House (12m x 10m x 3m)",
        description=(
            "Residential indoor layout with a 1.2m doorway, 0.8m dining table, "
            "and 2.2m wardrobe for 3D obstacle clearance evaluation."
        ),
        widthX=12.0,
        depthZ=10.0,
        heightY=3.0,
        resolution=0.1,
        uavRadius=0.35,
        obstacles=[
            # Left partition wall: x in [-6.0, -0.6] -> width 5.4m, center -3.3m
            Obstacle3D(
                id="house-wall-left",
                name="Partition Wall (Left)",
                kind="wall",
                position=Vector3M(x=-3.3, y=0.0, z=0.0),
                size=Vector3M(x=5.4, y=3.0, z=0.2),
            ),
            # Right partition wall: x in [+0.6, +6.0] -> width 5.4m, center +3.3m
            # Leaves a 1.2m doorway gap at x in [-0.6, +0.6]
            Obstacle3D(
                id="house-wall-right",
                name="Partition Wall (Right)",
                kind="wall",
                position=Vector3M(x=3.3, y=0.0, z=0.0),
                size=Vector3M(x=5.4, y=3.0, z=0.2),
            ),
            # Dining table: height 0.8m
            Obstacle3D(
                id="house-table",
                name="Dining Table (0.8m)",
                kind="furniture",
                position=Vector3M(x=-2.5, y=0.0, z=-2.5),
                size=Vector3M(x=2.0, y=0.8, z=1.2),
            ),
            # Tall cabinet / wardrobe: height 2.2m
            Obstacle3D(
                id="house-cabinet",
                name="Wardrobe Cabinet (2.2m)",
                kind="furniture",
                position=Vector3M(x=3.2, y=0.0, z=2.5),
                size=Vector3M(x=1.6, y=2.2, z=1.0),
            ),
        ],
        defaultWaypoints=[
            Vector3M(x=-4.5, y=1.5, z=-3.5),
            Vector3M(x=0.0, y=1.5, z=0.0),
            Vector3M(x=4.5, y=1.5, z=3.8),
        ],
    )


def build_warehouse_preset() -> IndoorMapConfig:
    """Warehouse: 20m x 16m x 6m.

    Features:
    - 4 parallel rows of high storage racks (height 4.5m, depth 1.2m, length 12.0m).
    - 2.0m wide inspection aisles between adjacent rack rows:
      Row centers along Z: -4.8, -1.6, +1.6, +4.8 (gap between edges = 3.2 - 1.2 = 2.0m).
    - 1 dead-end barrier closing the +X end of the middle aisle (z in [-1.0, +1.0]).
    """
    rack_z_positions = [-4.8, -1.6, 1.6, 4.8]
    obstacles: List[Obstacle3D] = []
    for idx, z_pos in enumerate(rack_z_positions, start=1):
        obstacles.append(
            Obstacle3D(
                id=f"warehouse-rack-{idx}",
                name=f"Storage Rack Row {idx} (4.5m)",
                kind="rack",
                position=Vector3M(x=0.0, y=0.0, z=z_pos),
                size=Vector3M(x=12.0, y=4.5, z=1.2),
            )
        )

    # Dead-end barrier blocking the +X exit of the center aisle (z in [-1.0, +1.0])
    obstacles.append(
        Obstacle3D(
            id="warehouse-dead-end",
            name="Aisle 2 Dead-End Barrier",
            kind="wall",
            position=Vector3M(x=5.8, y=0.0, z=0.0),
            size=Vector3M(x=0.4, y=4.5, z=2.2),
            status="warning",
        )
    )

    return IndoorMapConfig(
        id="warehouse",
        name="Indoor Warehouse (20m x 16m x 6m)",
        description=(
            "High-bay warehouse with 4 rows of 4.5m storage racks, 2.0m inspection "
            "aisles, and 1 dead-end aisle barrier."
        ),
        widthX=20.0,
        depthZ=16.0,
        heightY=6.0,
        resolution=0.1,
        uavRadius=0.35,
        obstacles=obstacles,
        defaultWaypoints=[
            Vector3M(x=-8.5, y=2.0, z=-3.2),
            Vector3M(x=0.0, y=2.0, z=-3.2),
            Vector3M(x=8.5, y=2.0, z=3.2),
        ],
    )


def build_failure_cases_preset() -> IndoorMapConfig:
    """Failure-Case Arena: 16m x 12m x 3m (uavRadius = 0.35m -> 0.70m clearance).

    Features:
    1. Narrow doorway: 0.6m wide gap at x = -4.0, z = 0.0 (x in [-4.3, -3.7]).
       Since UAV clearance diameter is 0.70m (> 0.60m), inflated zones overlap
       and seal the doorway with voxel value 2.
    2. Blocked goal obstacle: solid 2.0m x 2.5m x 2.0m block centered at (4.0, 0.0, 3.0),
       so a goal at (4.0, 1.2, 3.0) lies directly inside physical obstacle (value 1).
    3. Extreme U-turn hairpin: tightly spaced baffles at x in [1.0, 6.0], z in [-5.0, -1.0]
       creating a severe 180-degree cornering stress test.
    """
    return IndoorMapConfig(
        id="failure_cases",
        name="Failure-Case Benchmark (16m x 12m x 3m)",
        description=(
            "Stress-test arena containing a 0.6m narrow doorway (vs 0.7m UAV clearance), "
            "a blocked goal obstacle, and an extreme U-turn hairpin corridor."
        ),
        widthX=16.0,
        depthZ=12.0,
        heightY=3.0,
        resolution=0.1,
        uavRadius=0.35,
        obstacles=[
            # Narrow doorway (0.6m gap: x in [-4.3, -3.7]) along z = 0.0
            # Left wall: x in [-8.0, -4.3] -> width 3.7m, center -6.15m
            Obstacle3D(
                id="fail-narrow-door-left",
                name="Narrow Doorway Wall (Left)",
                kind="wall",
                position=Vector3M(x=-6.15, y=0.0, z=0.0),
                size=Vector3M(x=3.7, y=3.0, z=0.2),
                status="warning",
            ),
            # Right wall: x in [-3.7, +8.0] -> width 11.7m, center +2.15m
            # Seals the full room width along z = 0 so the 0.6m doorway is the sole passage
            Obstacle3D(
                id="fail-narrow-door-right",
                name="Narrow Doorway Wall (Right)",
                kind="wall",
                position=Vector3M(x=2.15, y=0.0, z=0.0),
                size=Vector3M(x=11.7, y=3.0, z=0.2),
                status="warning",
            ),
            # Solid block containing an unreachable/blocked goal at (4.0, 1.2, 3.0)
            Obstacle3D(
                id="fail-blocked-goal-box",
                name="Blocked Goal Obstacle",
                kind="zone",
                position=Vector3M(x=4.0, y=0.0, z=3.0),
                size=Vector3M(x=2.0, y=2.5, z=2.0),
                status="warning",
            ),
            # Extreme U-turn hairpin corridor: central divider + side walls
            Obstacle3D(
                id="fail-uturn-divider",
                name="Extreme U-Turn Hairpin Divider",
                kind="wall",
                position=Vector3M(x=3.0, y=0.0, z=-3.0),
                size=Vector3M(x=4.0, y=3.0, z=0.2),
                status="warning",
            ),
            Obstacle3D(
                id="fail-uturn-outer-north",
                name="U-Turn Outer Wall (North)",
                kind="wall",
                position=Vector3M(x=3.5, y=0.0, z=-4.4),
                size=Vector3M(x=5.0, y=3.0, z=0.2),
            ),
            Obstacle3D(
                id="fail-uturn-outer-south",
                name="U-Turn Outer Wall (South)",
                kind="wall",
                position=Vector3M(x=3.5, y=0.0, z=-1.6),
                size=Vector3M(x=5.0, y=3.0, z=0.2),
            ),
            Obstacle3D(
                id="fail-uturn-endcap",
                name="U-Turn End Wall",
                kind="wall",
                position=Vector3M(x=6.0, y=0.0, z=-3.0),
                size=Vector3M(x=0.2, y=3.0, z=3.0),
            ),
        ],
        defaultWaypoints=[
            Vector3M(x=-4.0, y=1.5, z=-3.0),
            Vector3M(x=-4.0, y=1.5, z=3.0),
            Vector3M(x=4.0, y=1.2, z=3.0),
        ],
    )


def get_presets() -> Dict[str, IndoorMapConfig]:
    presets = [
        build_family_house_preset(),
        build_warehouse_preset(),
        build_failure_cases_preset(),
    ]
    return {preset.id: preset for preset in presets}
