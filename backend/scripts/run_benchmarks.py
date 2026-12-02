"""Headless batch benchmark runner for Indoor UAV Path Planning thesis evaluation.

Runs deterministic A* (1 run) and stochastic RRT* (N seeds, default 20) across all
indoor map scenarios (`family_house`, `warehouse`, and the 3 `failure_cases` sub-scenarios),
evaluating each planned path with both `bspline` and `corner_rounding` smoothers
(paired design). Outputs `benchmark_runs.csv` and `benchmark_summary.csv`.
"""

from __future__ import annotations

import argparse
import csv
import math
import statistics
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

# Ensure backend/ is importable whether invoked from repo root or backend/
_SCRIPT_DIR = Path(__file__).resolve().parent
_BACKEND_DIR = _SCRIPT_DIR.parent
if str(_BACKEND_DIR) not in sys.path:
    sys.path.insert(0, str(_BACKEND_DIR))

from engine.occupancy_grid import OccupancyGrid3D, Vector3M  # noqa: E402
from engine.pipeline import SmoothingMethod, evaluate_route  # noqa: E402
from engine.planner import PlannerAlgorithm, plan_route  # noqa: E402
from engine.presets import get_presets  # noqa: E402

DEFAULT_MAX_SPEED = 2.5
DEFAULT_MAX_ACCEL = 1.5
DEFAULT_MAX_CURVATURE = 2.857  # R_min = 0.35 m

SMOOTHERS: Tuple[SmoothingMethod, ...] = ("bspline", "corner_rounding")
ALGORITHMS: Tuple[PlannerAlgorithm, ...] = ("astar", "rrt_star")

RUN_FIELDS: Tuple[str, ...] = (
    "scenario",
    "map_id",
    "algorithm",
    "seed",
    "smoother",
    "feasible",
    "planner_ok",
    "smoothing_status",
    "failure_reason",
    "raw_length_m",
    "smoothed_length_m",
    "smoothness_index",
    "max_curvature",
    "min_turn_radius_m",
    "max_speed_mps",
    "flight_time_s",
    "energy_proxy",
    "planning_time_ms",
    "smoothing_time_ms",
    "nodes_expanded",
)

SUMMARY_METRICS: Tuple[str, ...] = (
    "raw_length_m",
    "smoothed_length_m",
    "smoothness_index",
    "max_curvature",
    "flight_time_s",
    "energy_proxy",
    "planning_time_ms",
    "smoothing_time_ms",
    "nodes_expanded",
)


@dataclass(frozen=True)
class BenchmarkScenario:
    scenario_id: str
    map_id: str
    waypoints: Tuple[Vector3M, ...]


def build_scenarios() -> Dict[str, BenchmarkScenario]:
    presets = get_presets()
    return {
        "family_house": BenchmarkScenario(
            scenario_id="family_house",
            map_id="family_house",
            waypoints=tuple(presets["family_house"].defaultWaypoints),
        ),
        "warehouse": BenchmarkScenario(
            scenario_id="warehouse",
            map_id="warehouse",
            waypoints=tuple(presets["warehouse"].defaultWaypoints),
        ),
        "fc_narrow_door": BenchmarkScenario(
            scenario_id="fc_narrow_door",
            map_id="failure_cases",
            waypoints=(
                Vector3M(x=-4.0, y=1.5, z=-3.0),
                Vector3M(x=-4.0, y=1.5, z=3.0),
            ),
        ),
        "fc_blocked_goal": BenchmarkScenario(
            scenario_id="fc_blocked_goal",
            map_id="failure_cases",
            waypoints=(
                Vector3M(x=-4.0, y=1.5, z=-3.0),
                Vector3M(x=4.0, y=1.2, z=3.0),
            ),
        ),
        "fc_uturn": BenchmarkScenario(
            scenario_id="fc_uturn",
            map_id="failure_cases",
            waypoints=(
                Vector3M(x=4.5, y=1.5, z=-2.3),
                Vector3M(x=4.5, y=1.5, z=-3.7),
            ),
        ),
    }


def _fmt_float(val: float, digits: int = 4) -> str:
    if math.isnan(val) or math.isinf(val):
        return ""
    return f"{val:.{digits}f}"


def _summary_fields() -> List[str]:
    fields = [
        "scenario",
        "algorithm",
        "smoother",
        "n_runs",
        "success_rate",
        "planner_success_rate",
        "n_valid",
    ]
    for metric in SUMMARY_METRICS:
        fields.append(f"{metric}_mean")
        fields.append(f"{metric}_std")
    return fields


def run_benchmarks(
    scenario_ids: Sequence[str],
    *,
    rrt_runs: int = 20,
    out_dir: Path,
    verbose: bool = True,
) -> Tuple[Path, Path]:
    presets = get_presets()
    all_scenarios = build_scenarios()

    selected: List[BenchmarkScenario] = []
    for sid in scenario_ids:
        if sid not in all_scenarios:
            raise ValueError(
                f"Unknown scenario '{sid}'. Available: {list(all_scenarios.keys())}"
            )
        selected.append(all_scenarios[sid])

    # Build OccupancyGrid3D once per distinct map_id
    grids: Dict[str, OccupancyGrid3D] = {}
    for sc in selected:
        if sc.map_id not in grids:
            grids[sc.map_id] = OccupancyGrid3D(presets[sc.map_id])

    run_rows: List[Dict[str, object]] = []
    t_start = time.perf_counter()

    for sc in selected:
        grid = grids[sc.map_id]
        for algo in ALGORITHMS:
            seeds: List[Optional[int]] = [None] if algo == "astar" else list(range(rrt_runs))
            for seed in seeds:
                rrt_params = {"seed": seed} if (algo == "rrt_star" and seed is not None) else None
                route_res = plan_route(grid, sc.waypoints, algo, rrt_params=rrt_params)

                statuses_log: List[str] = []
                for smoother in SMOOTHERS:
                    pipe = evaluate_route(
                        grid,
                        route_res,
                        smoother,
                        max_speed=DEFAULT_MAX_SPEED,
                        max_accel=DEFAULT_MAX_ACCEL,
                        max_curvature=DEFAULT_MAX_CURVATURE,
                    )
                    tm = pipe.trajectory_metrics
                    min_r = (
                        (1.0 / tm.max_curvature)
                        if (route_res.feasible and tm.max_curvature > 1e-6)
                        else math.inf
                    )

                    run_rows.append(
                        {
                            "scenario": sc.scenario_id,
                            "map_id": sc.map_id,
                            "algorithm": algo,
                            "seed": "" if seed is None else seed,
                            "smoother": smoother,
                            "feasible": pipe.feasible,
                            "planner_ok": route_res.feasible,
                            "smoothing_status": pipe.smoothing_status,
                            "failure_reason": pipe.failure_reason or "",
                            "raw_length_m": route_res.path_length_m if route_res.feasible else math.nan,
                            "smoothed_length_m": tm.smoothed_length_m if route_res.feasible else math.nan,
                            "smoothness_index": tm.smoothness_index if route_res.feasible else math.nan,
                            "max_curvature": tm.max_curvature if route_res.feasible else math.nan,
                            "min_turn_radius_m": min_r if route_res.feasible else math.nan,
                            "max_speed_mps": tm.max_speed_mps if route_res.feasible else math.nan,
                            "flight_time_s": pipe.flight_time_s if route_res.feasible else math.nan,
                            "energy_proxy": tm.energy_proxy_j if route_res.feasible else math.nan,
                            "planning_time_ms": route_res.planning_time_ms,
                            "smoothing_time_ms": pipe.smoothing_time_ms,
                            "nodes_expanded": route_res.nodes_expanded,
                        }
                    )
                    statuses_log.append(f"{smoother}={'PASS' if pipe.feasible else 'FAIL'}")

                if verbose:
                    seed_lbl = "det" if seed is None else str(seed)
                    print(f"[{sc.scenario_id}] {algo} seed={seed_lbl} {' '.join(statuses_log)}")

    out_dir.mkdir(parents=True, exist_ok=True)
    runs_path = out_dir / "benchmark_runs.csv"
    summary_path = out_dir / "benchmark_summary.csv"

    with runs_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(RUN_FIELDS))
        writer.writeheader()
        for row in run_rows:
            formatted = dict(row)
            for k in (
                "raw_length_m",
                "smoothed_length_m",
                "smoothness_index",
                "max_curvature",
                "min_turn_radius_m",
                "max_speed_mps",
                "flight_time_s",
                "energy_proxy",
                "planning_time_ms",
                "smoothing_time_ms",
            ):
                formatted[k] = _fmt_float(float(row[k]), 4)
            writer.writerow(formatted)

    # Aggregate summary rows
    summary_rows: List[Dict[str, object]] = []
    for sc in selected:
        for algo in ALGORITHMS:
            for smoother in SMOOTHERS:
                group = [
                    r
                    for r in run_rows
                    if r["scenario"] == sc.scenario_id
                    and r["algorithm"] == algo
                    and r["smoother"] == smoother
                ]
                n_runs = len(group)
                n_feasible = sum(1 for r in group if bool(r["feasible"]))
                valid = [r for r in group if bool(r["planner_ok"])]
                n_valid = len(valid)

                s_row: Dict[str, object] = {
                    "scenario": sc.scenario_id,
                    "algorithm": algo,
                    "smoother": smoother,
                    "n_runs": n_runs,
                    "success_rate": _fmt_float(n_feasible / n_runs if n_runs else 0.0, 4),
                    "planner_success_rate": _fmt_float(n_valid / n_runs if n_runs else 0.0, 4),
                    "n_valid": n_valid,
                }
                for metric in SUMMARY_METRICS:
                    if n_valid == 0:
                        s_row[f"{metric}_mean"] = ""
                        s_row[f"{metric}_std"] = ""
                    else:
                        vals = [float(r[metric]) for r in valid]
                        mean_v = statistics.mean(vals)
                        std_v = statistics.stdev(vals) if len(vals) >= 2 else 0.0
                        s_row[f"{metric}_mean"] = _fmt_float(mean_v, 4)
                        s_row[f"{metric}_std"] = _fmt_float(std_v, 4)
                summary_rows.append(s_row)

    with summary_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=_summary_fields())
        writer.writeheader()
        writer.writerows(summary_rows)

    if verbose:
        elapsed = time.perf_counter() - t_start
        print(
            f"Done in {elapsed:.2f}s -> {runs_path} ({len(run_rows)} rows), "
            f"{summary_path} ({len(summary_rows)} rows)"
        )

    return runs_path, summary_path


def main(argv: Optional[Sequence[str]] = None) -> int:
    all_names = list(build_scenarios().keys())
    parser = argparse.ArgumentParser(
        description="Run headless A* vs RRT* indoor UAV path-planning benchmarks."
    )
    parser.add_argument(
        "--rrt-runs",
        type=int,
        default=20,
        help="Number of stochastic RRT* runs (seeds 0..N-1) per scenario (default: 20).",
    )
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=_BACKEND_DIR / "results",
        help="Output directory for benchmark_runs.csv and benchmark_summary.csv.",
    )
    parser.add_argument(
        "--scenarios",
        type=str,
        default=",".join(all_names),
        help=f"Comma-separated scenario IDs (default: {','.join(all_names)}).",
    )
    parser.add_argument(
        "--quiet",
        action="store_true",
        help="Suppress per-run progress output.",
    )
    args = parser.parse_args(argv)
    scenario_ids = [s.strip() for s in args.scenarios.split(",") if s.strip()]
    run_benchmarks(
        scenario_ids,
        rrt_runs=args.rrt_runs,
        out_dir=args.out_dir,
        verbose=not args.quiet,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
