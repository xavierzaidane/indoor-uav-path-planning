---
marp: true
theme: uncover
class: invert
paginate: true
header: 'TwinSpace • 3D Geospatial & Digital Twin Platform'
footer: '© 2026 TwinSpace Project'
style: |
  section {
    background-color: #0b1118;
    color: #e2e8f0;
    font-family: 'Inter', system-ui, -apple-system, sans-serif;
    text-align: left;
    padding: 40px 60px;
  }
  h1 {
    color: #38bdf8;
    font-size: 2.2rem;
    margin-bottom: 0.4rem;
  }
  h2 {
    color: #38bdf8;
    font-size: 1.8rem;
    margin-bottom: 0.6rem;
  }
  h3 {
    color: #a5f3fc;
    font-size: 1.2rem;
  }
  p, li {
    font-size: 1.05rem;
    line-height: 1.5;
  }
  strong {
    color: #34d399;
  }
  .highlight {
    color: #fbbf24;
  }
  .grid-2 {
    display: grid;
    grid-template-columns: 1.1fr 0.9fr;
    gap: 30px;
    align-items: center;
  }
  .grid-2-equal {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 24px;
  }
  .grid-4 {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 16px;
  }
  .card {
    background: rgba(30, 41, 59, 0.7);
    border: 1px solid rgba(56, 189, 248, 0.3);
    border-radius: 12px;
    padding: 16px 20px;
  }
  .card h3 {
    margin-top: 0;
    margin-bottom: 6px;
  }
  img {
    border-radius: 10px;
    box-shadow: 0 10px 25px rgba(0,0,0,0.5);
    border: 1px solid rgba(56, 189, 248, 0.4);
    max-width: 100%;
    object-fit: cover;
  }
  table {
    font-size: 0.95rem;
    border-collapse: collapse;
    width: 100%;
  }
  th, td {
    border: 1px solid rgba(148, 163, 184, 0.2);
    padding: 8px 12px;
  }
  th {
    background: rgba(14, 165, 233, 0.2);
    color: #38bdf8;
  }
---

<!-- _class: invert lead -->
<!-- _paginate: false -->
<!-- _header: '' -->

# **TwinSpace**
### Next-Gen 3D Geospatial & Digital Twin Platform
*Bridging Planetary GIS with Millimeter-Accurate Micro 3D Asset Twins*

<div class="grid-2">
<div>

- **Core Engines:** CesiumJS + Three.js Dual-Engine
- **Real-Time Stream:** Go WebSocket Backend (5 Hz)
- **Frontend Stack:** React 18 • TypeScript • Vite
- **Use Cases:** Low-Altitude Economy, UAV Tracking & Campus Twins

</div>
<div>

![TwinSpace Live Hero](docs/images/pitch-flight-hero.png)

</div>
</div>

<!--
Presenter Notes:
Welcome everyone. Today I am introducing TwinSpace — a high-performance 3D geospatial visualization and digital twin platform. It unites planetary-scale GIS terrain with micro-scale 3D asset modeling in real time.
-->

---

## 02. The Problem
### The Geospatial & Real-Time Visualization Dilemma

<div class="grid-2-equal">
<div class="card">

### 1. Macro vs. Micro Mismatch
- **GIS Engines (Cesium)** excel at global WGS84 coordinates & terrain, but lack micro-scale 3D rendering & custom shader pipelines.
- **3D Engines (Three.js)** provide detailed local models, but fail at global terrain projection and earth curvature.

</div>
<div class="card">

### 2. Network Jitter & Stutter
- Real-world drone telemetry broadcasts at low rates (**5 Hz / 200 ms**).
- Without client interpolation, models jump and jitter at 5 FPS instead of rendering at a smooth 60 FPS.

</div>
</div>

<div class="card" style="margin-top: 16px;">

### 3. Siloed & Heavyweight Software
Legacy digital twin systems are often locked in desktop binaries or proprietary plugins, making web collaboration difficult.

</div>

<!--
Presenter Notes:
Engineers in smart cities and UAV flight management face a common bottleneck: GIS platforms are great for whole regions but lack fine 3D detail; standard 3D web engines can't handle geospatial coordinates; and low-rate telemetry makes drones stutter across the screen.
-->

---

## 03. The Solution
### TwinSpace: Unified Dual-Engine 3D Architecture

<div class="grid-2">
<div>

- **Seamless Dual-Engine Fusion:**
  CesiumJS delivers the global WGS84 base; Three.js overlays local 3D assets on a synchronized canvas.
- **High-Throughput Streaming:**
  Go simulator streams 5 Hz telemetry converted into **60–120 FPS fluid motion**.
- **Unified Multi-Project Platform:**
  Single application hosting Flight Trajectory and Smart Campus Twin with instant URL routing (`?project=digital-twin`).

</div>
<div>

![Digital Twin Overview](docs/images/pitch-digital-twin.png)

</div>
</div>

<!--
Presenter Notes:
TwinSpace directly solves these challenges. It seamlessly layers Three.js on top of CesiumJS with zero coordinate drift, driven by a concurrent Go WebSocket service for real-time situational awareness.
-->

---

## 04. Core Technology
### Zero-Drift WGS84 to Local ENU Synchronization

<div class="grid-2">
<div>

- **Camera Lockstep Synchronization:**
  Cesium handles user navigation. Every frame, camera position, FOV, and aspect ratio mirror to Three.js.
- **Mathematical Coordinate Bridge:**
  Anchored at exact lat/lng/alt origin point (`TWIN_ORIGIN`):
  $$\text{Cesium ENU} \longrightarrow \text{Three.js } (x=\text{East}, y=\text{Up}, z=-\text{North})$$
- **Zero-Drift Overlay:**
  Three.js sits transparently with `pointer-events: none` over Cesium.

</div>
<div class="card">

```text
[ Global Geospatial Layer ]
  └─ CesiumJS (WGS84 Ellipsoid / Satellite)
        ▲
        │ EastNorthUp Transform Matrix
        ▼
[ Local 3D Digital Twin Layer ]
  └─ Three.js (x:East, y:Up, z:-North)
        │
        └─ Buildings, Towers, IoT Sensors
```

</div>
</div>

<!--
Presenter Notes:
Our engineering breakthrough is the mathematical coordinate bridge. By establishing an East-North-Up tangent plane anchored to WGS84 coordinates, Cesium's camera matrix continuously synchronizes Three.js every animation frame.
-->

---

## 05. Trajectory Smoothing
### Frame-Rate Independent Exponential Smoothing

<div class="grid-2">
<div>

- **Exponential Smoothing Formula:**
  $$\alpha = 1 - e^{-k \cdot \Delta t}, \quad P_t = P_t + (P_{\text{target}} - P_t) \cdot \alpha$$
  Response factor **$k = 8$** absorbs **>90%** of movement delta in under 300 ms across 30, 60, or 144 Hz displays.
- **Shortest-Path Angle Normalization:**
  Normalized heading arc ($[-180^\circ, +180^\circ]$) prevents 340° reverse-spin glitches when crossing true North ($350^\circ \to 10^\circ$).
- **Adaptive Follow Damping ($k = 5$):**
  Softer camera smoothing prevents viewer motion sickness.

</div>
<div>

| Time After Target Change | Motion Completed | Residual Error |
| :--- | :---: | :---: |
| **50 ms** | 33.0% | 67.0% |
| **100 ms** | 55.1% | 44.9% |
| **200 ms** | 79.8% | 20.2% |
| **300 ms** | **90.9%** | **9.1%** |
| **500 ms** | **98.2%** | **1.8%** |

</div>
</div>

<!--
Presenter Notes:
Rather than stuttering with raw 5 Hz telemetry packets, our custom exponential smoothing algorithm runs inside requestAnimationFrame. In under 300 ms, over 90% of movement error is smoothly eliminated.
-->

---

## 06. Product Showcase
### Low-Altitude Smart Campus Digital Twin

<div class="grid-2">
<div>

- **Interactive 3D Asset Hierarchy:**
  Real-time inspection for Headquarters, 5G Towers, Substation, and Weather Sensors.
- **Dynamic Inspection Patrols:**
  Simulated UAV autonomous inspection corridor with interactive timeline (Play/Pause/Seek).
- **Layer & Weather Atmosphere:**
  Toggle boundaries, labels, and switch environments between **Sunny**, **Fog**, and **Overcast**.

</div>
<div>

![Asset Detail View](docs/images/pitch-asset-detail.png)

</div>
</div>

<!--
Presenter Notes:
Here is our Smart Park Digital Twin. Operators can click any facility — such as this 5G low-altitude telecom tower — to immediately drill down into live signal metrics, energy draw, and simulated drone patrol corridors.
-->

---

## 07. System Architecture
### Clean, Decoupled Full-Stack Architecture

<div class="grid-2">
<div class="card">

### Real-Time Backend (Go)
- Gorilla WebSocket concurrent Hub
- Real-time 5 Hz flight simulation engine
- Dynamic JSON mission file loading
- `/healthz` & `/api/state` REST endpoints

</div>
<div class="card">

### Modern Frontend (React + Vite)
- TypeScript strict typing & validation
- Modular `PlatformShell` and workspace routes
- Dual-engine canvas synchronization
- Desktop & mobile responsive UI

</div>
</div>

<div class="card" style="margin-top: 16px;">

### Cloud-Native Deployment
Multi-stage Docker builds yielding an ultralight container footprint (<50 MB) runnable with `docker compose up --build`.

</div>

<!--
Presenter Notes:
TwinSpace enforces strict separation of concerns: high-throughput Go backend for concurrent telemetry broadcasting, and a modular React 18 TypeScript frontend that loads in seconds and runs anywhere.
-->

---

## 08. Live Cockpit Experience
### Tactical Operations & Dynamic Mission Ingestion

<div class="grid-2">
<div>

- **3 Dynamic Camera Perspectives:**
  - **Tail Chase View:** Immersive first-person follow cam.
  - **Top-Down Ortho View:** Tactical 2D/3D situational map.
  - **Free Orbit View:** 360° unconstrained asset inspection.
- **Real-Time Telemetry HUD:**
  - Ground Speed (m/s), Altitude (m), Heading, Roll & Pitch angles.
- **Configurable JSON Missions:**
  - Ingest custom fleet numbers, route waypoints, speeds, and colors via JSON.

</div>
<div>

![Tactical Top-Down View](docs/images/pitch-flight-topdown.png)

</div>
</div>

<!--
Presenter Notes:
Operators have access to a full cockpit interface with instant camera switching between tail-chase view, top-down tactical map, and free orbit mode, with real-time HUD telemetry streamed continuously.
-->

---

## 09. Market Applications
### High-Growth Commercial Use Cases

<div class="grid-4">
<div class="card">

### 1. Low-Altitude Air Traffic (UAM)
Airspace corridor design, fleet separation monitoring, and collision avoidance simulation.

</div>
<div class="card">

### 2. Smart Campus & Parks
Automated drone security patrols, facility defect scanning, and asset digital twins.

</div>
<div class="card">

### 3. Energy Infrastructure
High-voltage transmission line, solar field, and wind turbine inspection workflows.

</div>
<div class="card">

### 4. Emergency & Disaster Relief
Search-and-rescue UAV path coordination and real-time hazard mapping.

</div>
</div>

<!--
Presenter Notes:
TwinSpace targets multi-billion dollar markets across low-altitude air mobility, industrial park automation, energy utility monitoring, and emergency search-and-rescue.
-->

---

## 10. Engineering Excellence
### Production-Grade Reliability & Quality Standards

<div class="grid-2-equal">
<div class="card">

### Comprehensive Automated CI
- **Go Backend:** Unit tests & race condition detection (`go test -race`).
- **Frontend Math:** Vitest unit tests for coordinate transforms & angle math.
- **E2E Visual Tests:** Automated Playwright regression testing across desktop & mobile.

</div>
<div class="card">

### Enterprise Security
- Strict Origin whitelist validation
- Configurable CORS policies
- Runtime payload schema verification
- Zero unsafe `eval` or memory leaks

</div>
</div>

<div class="card" style="margin-top: 16px;">

**Tech Stack:** Go 1.22+ • React 18 • TypeScript 5 • CesiumJS 1.124 • Three.js r185 • Vite 6 • Playwright

</div>

<!--
Presenter Notes:
TwinSpace is built with engineering rigor. Every release passes automated Go race condition tests, Vitest mathematical validation, and Playwright end-to-end visual tests.
-->

---

## 11. Roadmap & Vision
### The Future of Autonomous Geospatial Intelligence

<div class="grid-2-equal">
<div class="card">

### Phase 1: Foundation (Completed)
- Dual-engine Cesium + Three.js synchronization
- 5 Hz Go telemetry & exponential smoothing
- Flight trajectory & smart park workspaces

### Phase 2: Protocols & Data (Next 6 Mo)
- **3D Gaussian Splatting & Photorealistic 3D Tiles**
- Direct **MAVLink, MQTT, and ROS 2** hardware ingestion

</div>
<div class="card">

### Phase 3: AI Autonomy (Long-Term)
- Multi-agent AI autonomous route planning
- Dynamic obstacle avoidance simulation
- Cloud-native multi-tenant fleet orchestration

</div>
</div>

<!--
Presenter Notes:
Looking ahead, our roadmap incorporates 3D Gaussian Splatting for photorealistic campus meshes, native hardware drone protocols like MAVLink and ROS2, and AI-driven autonomous path planning.
-->

---

<!-- _class: invert lead -->
<!-- _header: '' -->

## Experience TwinSpace Today

### **Get in Touch & Live Demonstration**

<div class="grid-2">
<div>

- **Try Local Platform:** `http://127.0.0.1:5173`
- **Digital Twin Direct:** `http://127.0.0.1:5173/?project=digital-twin`
- **GitHub Repository:** `github.com/lien0219/3D-Scene-Flight-Trajectory-of-UAV`
- **Contact:** `contact@twinspace.dev`

<br>

### *Thank you! Questions & Live Demo*

</div>
<div>

![Live Platform](docs/images/pitch-digital-twin.png)

</div>
</div>

<!--
Presenter Notes:
Thank you for your time. TwinSpace is ready to run and test right now. I'd love to take your questions and jump into a live interactive demo.
-->

