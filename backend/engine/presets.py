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
    """Family House: 14m x 12m x 3m, 4 functional rooms.

    Partitions: horizontal wall at z = 0 and vertical wall at x = 0 (0.2m thick, 3.0m tall)
    meeting solidly at the room center (0.0, 0.0) [equivalent to (7.0, 6.0) in 0..14 x 0..12],
    with four 1.3m doorways connecting adjacent rooms (safe for uavRadius=0.35m + smoothing):
      - West doorway  (z = 0, x in [-3.15, -1.85], center -2.5): Living <-> Bedroom
      - North doorway (x = 0, z in [+1.85, +3.15], center +2.5): Bedroom <-> Study
      - South doorway (x = 0, z in [-3.15, -1.85], center -2.5): Living <-> Kitchen & Dining
      - East doorway  (z = 0, x in [+1.85, +3.15], center +2.5): Kitchen & Dining <-> Study
    """

    def obs(
        oid: str,
        name: str,
        x: float,
        z: float,
        sx: float,
        sy: float,
        sz: float,
        kind: str = "furniture",
    ) -> Obstacle3D:
        return Obstacle3D(
            id=oid,
            name=name,
            kind=kind,  # type: ignore[arg-type]
            position=Vector3M(x=x, y=0.0, z=z),
            size=Vector3M(x=sx, y=sy, z=sz),
        )

    return IndoorMapConfig(
        id="family_house",
        name="Family House (14m x 12m x 3m)",
        description=(
            "4-room residential layout (Living, Kitchen & Dining, Bedroom, Study) "
            "with solid center wall junction, four 1.3m doorways, and low/tall furniture."
        ),
        widthX=14.0,
        depthZ=12.0,
        heightY=3.0,
        resolution=0.1,
        uavRadius=0.35,
        obstacles=[
            # Partition walls meeting tightly at room center (0.0, 0.0) with 1.3m doorways
            # Horizontal wall along z = 0 (doors at x in [-3.15, -1.85] and [+1.85, +3.15])
            obs("house-wall-h-west", "Partition Wall H (West)", -5.075, 0.0, 3.85, 3.0, 0.2, "wall"),
            obs("house-wall-h-center", "Partition Wall H (Center)", 0.0, 0.0, 3.7, 3.0, 0.2, "wall"),
            obs("house-wall-h-east", "Partition Wall H (East)", 5.075, 0.0, 3.85, 3.0, 0.2, "wall"),
            # Vertical wall along x = 0 (doors at z in [-3.15, -1.85] and [+1.85, +3.15])
            obs("house-wall-v-south", "Partition Wall V (South)", 0.0, -4.575, 0.2, 3.0, 2.85, "wall"),
            obs("house-wall-v-center", "Partition Wall V (Center)", 0.0, 0.0, 0.2, 3.0, 3.7, "wall"),
            obs("house-wall-v-north", "Partition Wall V (North)", 0.0, 4.575, 0.2, 3.0, 2.85, "wall"),
            # a. Living Room (x < 0, z < 0)
            obs("house-sofa", "Sofa (0.75m)", -5.0, -5.2, 2.4, 0.75, 0.9),
            obs("house-coffee-table", "Coffee Table (0.45m)", -5.0, -3.8, 1.2, 0.45, 0.6),
            obs("house-tv-console", "TV Console (0.6m)", -5.0, -0.8, 1.8, 0.6, 0.45),
            # b. Kitchen & Dining (x > 0, z < 0) — clear of South (x=0, z=-2.5) and East (x=2.5, z=0) doors
            obs("house-dining-table", "Dining Table (0.8m)", 3.2, -2.6, 2.0, 0.8, 1.2),
            obs("house-kitchen-counter", "Kitchen Counter (0.9m)", 4.5, -5.6, 3.0, 0.9, 0.7),
            obs("house-fridge", "Refrigerator (2.0m)", 6.5, -1.2, 0.8, 2.0, 0.8),
            # c. Bedroom (x < 0, z > 0)
            obs("house-bed", "Bed (0.6m)", -4.5, 4.4, 2.0, 0.6, 2.2),
            obs("house-wardrobe", "Wardrobe Cabinet (2.2m)", -6.45, 1.5, 1.0, 2.2, 1.6),
            obs("house-study-desk", "Study Desk (0.75m)", -1.2, 5.4, 1.4, 0.75, 0.7),
            # d. Study / Utility Room (x > 0, z > 0)
            obs("house-bookshelf", "Bookshelf (2.0m)", 6.6, 3.5, 0.6, 2.0, 2.4),
        ],
        defaultWaypoints=[
            Vector3M(x=-4.0, y=1.4, z=-3.2),  # Start - Living Room (near Coffee Table)
            Vector3M(x=2.5, y=1.6, z=-2.5),   # WP1 - Kitchen & Dining (through South door, over Dining Table)
            Vector3M(x=2.5, y=1.5, z=1.8),    # WP2 - Study entry (through East door)
            Vector3M(x=4.5, y=1.4, z=4.2),    # Goal - Study Room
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
