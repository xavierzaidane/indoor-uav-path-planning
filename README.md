# Indoor UAV 3D Path Planning System

A lightweight 3D simulation framework and interactive web visualizer for indoor Unmanned Aerial Vehicle (UAV) path planning, trajectory smoothing, kinematic feasibility verification, and algorithm benchmarking (**A\*** vs **RRT\***).

> **Scope & Limitations:** This system is a lightweight geometric and kinematic simulation framework (3D voxel collision detection, Minkowski safety inflation, curvature/speed/energy metrics) designed for research, algorithm evaluation, and visualization. It does not simulate full aerodynamic physics, rotor dynamics, or real-world flight-controller hardware.

## Key Features

- **3D Voxel Occupancy Grid & Safety Inflation:** Converts indoor rooms and `BoxObstacle` furniture into a 3D NumPy voxel grid (`0` free, `1` physical obstacle, `2` Minkowski-inflated safety zone by `uavRadius`).
- **Path Planning Algorithms:**
  - **3D A\*** (deterministic, 26-neighbor grid search)
  - **3D RRT\*** (stochastic, asymptotically optimal sampling-based planner with configurable seed)
  - **Side-by-Side Comparison (`Compare Both`)** for direct A\* vs RRT\* visual and metric evaluation
- **Trajectory Smoothing:** **B-Spline** and **Corner-Rounding** smoothers with collision-aware post-smoothing verification.
- **Kinematic Feasibility & Metrics:** Evaluates path length, smoothness, max speed, estimated energy, planning time (`ms`), and explicit failure diagnostics (`FEASIBLE`, `PARTIAL`, `FAILED`).
- **Indoor Presets & Custom 2D Map Editor:**
  - `family_house` (12m × 10m × 3m)
  - `warehouse` (20m × 16m × 6m)
  - `failure_cases` (16m × 12m × 3m — narrow gap, blocked room, dead-end scenarios)
  - Interactive 2D modal editor to add/edit obstacles and waypoints (`START`, `WP-1..N`, `GOAL`)
- **Isometric 3D Diorama & Floating Dark-Glass HUD:** Full-bleed Three.js scene with procedural indoor furniture, soft shadows, toggleable Minkowski safety zones, UAV playback, and one-click **Export CSV / JSON**.
- **Headless Batch Benchmark Runner:** Automated experiment script (`backend/scripts/run_benchmarks.py`) generating per-run and statistical summary CSVs (`mean`, `std`, `success_rate`).

## Tech Stack

| Layer | Technologies |
| --- | --- |
| **Frontend (`web/`)** | React 18, TypeScript 5.6, Vite 6, Three.js, Tailwind CSS v4, `@base-ui/react`, Lucide React, pnpm |
| **Backend (`backend/`)** | Python 3, FastAPI, Uvicorn, Pydantic, NumPy, SciPy |
| **Testing** | Pytest + HTTPX (backend), Vitest (frontend unit), Playwright (E2E) |

## Project Structure

```text
.
├── backend/
│   ├── engine/               # Occupancy grid, A*, RRT*, smoothers, feasibility, metrics, presets
│   ├── scripts/              # Headless batch benchmark runner (run_benchmarks.py)
│   ├── results/              # Generated benchmark_runs.csv & benchmark_summary.csv
│   ├── tests/                # Pytest suite
│   ├── main.py               # FastAPI entrypoint
│   └── requirements.txt
├── web/
│   ├── src/
│   │   ├── components/       # PlatformShell, FlightWorkspace, HUD, IndoorMapEditor
│   │   └── components/twin/  # ThreeTwinLayer & semantic 3D diorama builders
│   └── package.json
├── SPEC.md                   # Shared coordinate system & API contract
└── README.md
```

## Quick Start

### 1. Start Backend (FastAPI)

```bash
cd backend
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
.venv/bin/uvicorn main:app --host 127.0.0.1 --port 8080
```

### 2. Start Frontend (Vite)

```bash
cd web
pnpm install
pnpm run dev
```

Open `http://localhost:5173/` in your browser.

## Running Benchmarks & Tests

- **Headless Batch Benchmarks:**
  ```bash
  cd backend
  .venv/bin/python scripts/run_benchmarks.py
  ```
  Outputs `backend/results/benchmark_runs.csv` and `backend/results/benchmark_summary.csv`.

- **Backend Tests:**
  ```bash
  cd backend
  .venv/bin/pytest tests/ -v
  ```

- **Frontend Unit Tests & Production Build:**
  ```bash
  cd web
  pnpm test
  pnpm run build
  ```
