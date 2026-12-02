"""Unit tests for headless batch benchmark runner (backend/scripts/run_benchmarks.py)."""

from __future__ import annotations

import csv
import sys
from pathlib import Path

_BACKEND_DIR = Path(__file__).resolve().parent.parent
if str(_BACKEND_DIR) not in sys.path:
    sys.path.insert(0, str(_BACKEND_DIR))

from scripts.run_benchmarks import RUN_FIELDS, main as run_benchmarks_main  # noqa: E402


def test_run_benchmarks_cli_generates_valid_csvs(tmp_path: Path) -> None:
    rc = run_benchmarks_main(
        [
            "--rrt-runs",
            "2",
            "--scenarios",
            "family_house,fc_narrow_door",
            "--out-dir",
            str(tmp_path),
            "--quiet",
        ]
    )
    assert rc == 0

    runs_csv = tmp_path / "benchmark_runs.csv"
    summary_csv = tmp_path / "benchmark_summary.csv"
    assert runs_csv.exists()
    assert summary_csv.exists()

    with runs_csv.open(encoding="utf-8") as f:
        reader = csv.DictReader(f)
        assert tuple(reader.fieldnames or []) == RUN_FIELDS
        run_rows = list(reader)

    # 2 scenarios x (1 astar + 2 rrt_star) x 2 smoothers = 12 rows
    assert len(run_rows) == 12

    with summary_csv.open(encoding="utf-8") as f:
        summary_rows = list(csv.DictReader(f))

    # 2 scenarios x 2 algorithms x 2 smoothers = 8 rows
    assert len(summary_rows) == 8

    by_key = {(r["scenario"], r["algorithm"], r["smoother"]): r for r in summary_rows}
    assert float(by_key[("family_house", "astar", "bspline")]["success_rate"]) == 1.0
    assert float(by_key[("family_house", "astar", "corner_rounding")]["success_rate"]) == 1.0
    assert float(by_key[("fc_narrow_door", "astar", "bspline")]["success_rate"]) == 0.0
    assert float(by_key[("fc_narrow_door", "rrt_star", "bspline")]["success_rate"]) == 0.0
    assert by_key[("fc_narrow_door", "astar", "bspline")]["smoothed_length_m_mean"] == ""
