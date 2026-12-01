# Agentic AI Disaster Assessment & Emergency Response Prototype
**PromptWars × TechSpark | Aligned with ISRO Disaster Management Support Programme (DMSP)**

## 1. Quick Start (Zero-Install Working Prototype)
Open [index.html](index.html) directly in Microsoft Edge or Google Chrome (no Node, Python, or external internet required).

### Interactive Capabilities Included
1. **Multimodal Satellite & UAV Visualization**:
   - Switch satellite layers: `Pre-Disaster Optical (Cartosat-3)`, `Post-Disaster Optical`, `EOS-04 SAR (Flood & Coherence)`, `HySIS Hyperspectral (MNDWI)`, and `Multi-Temporal Fusion`.
   - Switch UAV sensor streams: `RGB + LWIR Thermal Fusion`, `RGB Optical Only`, and `Thermal LWIR Only`, plus toggle `Smoke/Cloud` obscuration to verify thermal/SAR resilience.
   - Upload any custom aerial/disaster image via **Upload UAV Img** to run live detection + ray-DEM georeferencing.
2. **Exact 3D Georeferencing & $\le 10\text{ m}$ MPE Verification**:
   - `js/georef.js` and `python/georeferencing.py` implement Brown-Conrady lens undistortion, ZYX aerospace body/gimbal rotation matrices, EGM2008 geoid correction, and 12-step ray-DEM bisection with Jacobian CE95 propagation.
   - Toggle **Georef: Mitigated ($\le 10\text{ m}$)** vs **Uncalibrated (Raw)** to compare live Mean Positional Error against Ground Control targets.
3. **Geospatial Accessibility & Bottleneck Routing**:
   - `js/routing.js` runs dynamic Dijkstra shortest paths across `Standard Ambulance`, `4x4 High-Clearance`, `Rescue Boat`, `Foot SAR`, and `Helicopter`, reporting isolated population and bridge articulation bottlenecks.
4. **6-Agent Decision Support + Supervisor Critic**:
   - Click **Inject Fault (Critic Test)** to simulate an unsafe ambulance route across a collapsed bridge + low-confidence claim and watch Agent 6 (Supervisor/Critic) intercept and auto-remediate to a safe rescue boat route.
5. **Edge GPU Profiler (Jetson Orin NX)**:
   - Test `FP16` vs. `FP16+INT8` mixed precision, keyframe skipping (`N=1..12`), and SoC thermal throttling (`55°C–88°C`).
6. **Contract Exports**:
   - Export live **GeoJSON** (`detections.geojson`), **CSV** (`detections.csv`), or **Annotated Video (WebM)** directly from the dashboard.

## 2. Python Reference & Edge Pipeline (`python/`)
For Jetson / Python 3.10+ environments:
```bash
pip install -r python/requirements.txt
python python/run_pipeline.py
```
