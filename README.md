# Traffic Light Negotiation & Perception-Based Detection

Closed-loop **MATLAB®**, **Simulink®**, **Stateflow®**, and **Unreal Engine® (Sim3D)** autonomous intersection negotiation and traffic light perception pipeline in the **US City Block** environment.

---

## System Architecture

```mermaid
flowchart LR
    S["US City Block Scene and 11 Presets"] --> M["Multi-Sensor Suite (Pinhole Camera, Fisheye Camera, LiDAR, Radar)"]
    M --> P["Perception and Sensor Fusion (detectTrafficLightState + fuseIntersectionPerception)"]
    P --> SF["Stateflow Decision Logic (TrafficLightController & EgoNegotiationPlanner)"]
    SF --> C["MPC + Stanley Controller and Vehicle Plant"]
    C -->|"Ego Pose Feedback"| S
    C --> E["Closed-Loop Evaluation and 3D Demo"]
```

---

## Stateflow Decision Logic

Both `models/tln_closed_loop_sf.slx` (`buildTLNModels.m`) and `stepTLNStateflow.m` synchronize a 3-phase signal controller with a 5-state ego intersection negotiation planner:

```mermaid
stateDiagram-v2
    state TrafficLightController {
        [*] --> Green
        Green --> Yellow : greenDur elapsed
        Yellow --> Red : yellowDur elapsed
        Red --> Green : redDur elapsed
    }

    state EgoNegotiationPlanner {
        [*] --> Cruise
        Cruise --> FollowLead : Lead detected within 45 m
        Cruise --> ApproachStop : Red or non-clearing Yellow within 55 m
        FollowLead --> Cruise : No blocking lead within 50 m
        FollowLead --> ApproachStop : Red or Yellow closer than lead
        ApproachStop --> StoppedAtLight : Speed at most 0.35 m/s near stop line
        ApproachStop --> ProceedGreen : Green light or past stop line
        ApproachStop --> FollowLead : Lead closer than stop line
        StoppedAtLight --> ProceedGreen : Green light
        StoppedAtLight --> FollowLead : Green with close lead
        ProceedGreen --> Cruise : Cleared intersection past stop line
        ProceedGreen --> ApproachStop : Red or non-clearing Yellow ahead
        ProceedGreen --> FollowLead : Lead detected within 45 m
    }
```

---

## Visual Overview

### US City Block Trajectories & Stateflow Behavior
![US City Block Trajectories](results/fig1_uscity_trajectories.png)

### Multi-Scenario Camera Perception (Occlusions, Light Orientations & Weather)
![Perception Montage](results/fig2_perception_montage.png)

### Quantitative Evaluation Across All 11 Scenarios
![Quantitative Analysis](results/fig3_quantitative_analysis.png)

---

## Quick Start

### 1. Interactive 3D Demo Dashboard (`runDemo.m`)
Works in **MATLAB Desktop** and **MATLAB Browser** without requiring a GPU or Unreal Engine runtime. Runs closed-loop perception, sensor fusion, and Stateflow control, then plays a 16:9 (`1440x810`) synchronized 4-panel dashboard:

1. **3D US City Block Chase World:** Aerial street texture (`sim3d_USCityBlock.jpg`), 3D buildings, roadside `TreeOccluder` trunks & multi-lobe canopies, `TrafficLightRig` poles/gantries with glowing R/Y/G bulbs, sculpted Ego & Lead cars with brake lights, **3D LiDAR visualization** (`12 m` and `24 m` ego-centered scan rings, rotating sweep ray, and range/height-colored `scatter3` returns from buildings, curbs, trees, lights, and lead vehicle), and **3D weather visuals** (animated rain streaks for `weather_rain`, translucent haze curtains + LiDAR range attenuation for `weather_fog`, low-angle sun halo/glare fan for `weather_glare`, and active weather HUD tags).
2. **Ego Dashcam Perception:** `480x640` synthetic pinhole view with predicted bounding box, state/confidence badge, and fused range HUD.
3. **2D US City Block Top-Down Map:** Geo-referenced map with reference path, stop line, ego trajectory trail, lead marker, and signal state.
4. **Live Telemetry:** Dual-axis plot of actual vs. Stateflow target speed, fused light distance, stop-line gap, and lead-vehicle gap.

```matlab
cd('/MATLAB Drive/tln_project');
runDemo                              % Default: 'lead_vehicle_red'
runDemo('weather_rain')              % 3D rain streaks & wet-scene perception
runDemo('weather_fog')               % Atmospheric fog curtains & LiDAR range attenuation
runDemo('weather_glare')             % Sun glare halo & contrast normalization
runDemo('tree_occlusion_heavy')      % Heavy canopy occlusion & hysteresis persistence
runDemo('multi_orientation')         % Hanging horizontal/vertical + pole-mounted rigs
runDemo('lead_vehicle_red', struct('saveVideo', true)) % Exports results/demo_lead_vehicle_red.avi
```

| `runDemo` Option | Default | Description |
| :--- | :--- | :--- |
| `presetName` | `'lead_vehicle_red'` | Any of the 11 scenario presets (`baseline`, `lead_vehicle_red`, `tree_occlusion_partial`, `tree_occlusion_heavy`, `hanging_horizontal`, `hanging_vertical`, `pole_mounted`, `multi_orientation`, `weather_rain`, `weather_fog`, `weather_glare`) |
| `frameStride` | `3` | Render every Nth `0.05 s` simulation step (`3` = `0.15 s`/frame) |
| `pauseSec` | `0.02` | Pause delay between rendered animation frames (seconds) |
| `maxDuration` | `16.0` | Simulation duration in seconds |
| `saveVideo` | `false` | Export Motion JPEG AVI to `results/demo_<preset>.avi` |
| `openSimulink` | `false` | Also open `models/tln_closed_loop_sf.slx` |

### 2. Full Pipeline (Build Models + 11-Scenario Benchmark + Plots)
```matlab
cd('/MATLAB Drive/tln_project');
out = runProject();
```

### 3. Simulink & Stateflow Models
```matlab
cd('/MATLAB Drive/tln_project');
addpath(genpath('src'), 'models');

open_system('tln_closed_loop_sf');   % Closed-loop Stateflow + Longitudinal Controller Stanley
open_system('tln_unreal_sim3d');     % Unreal Engine Sim3D US City Block diagram
```

### 4. Standalone Unreal Engine Sim3D Runner (`runUnrealScene3D.m`)
Runs a live `sim3d.World` `USCityBlock` closed-loop scene with `sim3d.auto.PassengerVehicle`, multi-orientation `TrafficLightRig` poles/arms/housings/bulbs, `TreeOccluder` trunks & canopies, `WeatherConfiguration`, and `sim3d.sensors.Camera` / `FisheyeCamera` / `Lidar`:

```matlab
cd('/MATLAB Drive/tln_project');
addpath(genpath('src'), 'models');

% Run by scenario preset, or override lightMode / treeLevel / weather / hasLeadVehicle
status = runUnrealScene3D(struct('preset', 'multi_orientation'));
status = runUnrealScene3D(struct('lightMode', 'pole_mounted', 'treeLevel', 'partial', 'weather', 'rain', 'hasLeadVehicle', true));
```

| `runUnrealScene3D` Option | Default | Description |
| :--- | :--- | :--- |
| `preset` | `''` | Optional preset name (any of the 11 presets) configuring `lightMode`, `treeLevel`, `weather`, and `hasLeadVehicle` |
| `lightMode` | `'hanging_vertical'` | `TrafficLightRig.buildIntersection` mode override (`'hanging_vertical'`, `'hanging_horizontal'`, `'pole_mounted'`, `'multi_orientation'`) |
| `treeLevel` | `'baseline'` | `TreeOccluder.createPreset` density override (`'none'`, `'baseline'`, `'partial'`, `'heavy'`) |
| `weather` | `'clear'` | Weather configuration (`'clear'`, `'rain'`, `'fog'`, `'glare'`, or `'weather_*'`) |
| `hasLeadVehicle` | `false` | Spawn a `Sedan` lead vehicle ahead of Ego |
| `simDuration` | `15.0` | Simulation duration in seconds |
| `dt` | `0.05` | Fixed-step sample time in seconds |
| `forceLaunch` | `false` | Bypass the GPU/Vulkan preflight guard |

> **Vulkan SM5 / GPU Preflight Behavior:** Before calling `sim3d.World`, `runUnrealScene3D` inspects hardware GPU availability (`/dev/dri`, `libcuda.so`, or `nvidia-smi -L`) and non-software Vulkan ICD manifests in `/etc/vulkan/icd.d` and `/usr/share/vulkan/icd.d` (excluding `swiftshader` and `lvp`). On headless or CPU/browser MATLAB hosts without a hardware Vulkan SM5 GPU, it exits cleanly with diagnostics in `status.reason` (plus resolved `preset`, `lightMode`, `treeLevel`, `weather`, `numTrafficLights`, and `numTrees`) instead of crashing UE5.4 `AutoVrtlEnv` with `SIGSEGV`.

### 5. Verification Test Suite (19 `matlab.unittest` Cases)
```matlab
cd('/MATLAB Drive/tln_project/tests');
results = runAllTests();
```

---

## Verified Benchmark Results (All 11 Scenarios)

Evaluated across **11 scenarios** and **`2,840` forward-approach frames** (see [`results/benchmark_summary.json`](results/benchmark_summary.json) and [`results/benchmark_metrics.csv`](results/benchmark_metrics.csv)):

- **Overall Classification Accuracy:** `96.27%` (`98.91%` known-only; `95.93%` mean scenario accuracy)
- **Safety Record:** `0` false greens on Red (`2` total false greens on Yellow/non-Red), `0` collisions, `0` red-light violations
- **3D Localization Accuracy:** `0.214 m` traffic light distance RMSE | `0.113 m` lead vehicle distance RMSE
- **Stopping & Car-Following:** `0.971 m` mean stop-line error | `4.75 m` minimum lead bumper gap
- **Simulink & Unreal Verification:** `tln_closed_loop_sf.slx` `sim()` passed (`16 s`, `5` light transitions, all `5` behavior states observed, `2.94 m` min red stop-line gap); `tln_unreal_sim3d.slx` `SimulationCommand = 'update'` passed.

| Scenario Preset | Category | Eval Frames | Overall Acc | Known-Only Acc | Det Rate | False Green / On Red | Light RMSE (m) | Lead RMSE (m) | Stop Margin (m) | Collisions / Red Viol |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `baseline` | Baseline | 245 | 99.59% | 99.59% | 100.0% | 0 / 0 | 0.170 | — | 3.27 | 0 / 0 |
| `lead_vehicle_red` | Baseline | 304 | 99.67% | 99.67% | 100.0% | 0 / 0 | 0.170 | 0.113 | 8.58 | 0 / 0 |
| `tree_occlusion_partial` | Tree Occlusion | 245 | 99.59% | 99.59% | 100.0% | 0 / 0 | 0.170 | — | 3.27 | 0 / 0 |
| `tree_occlusion_heavy` | Tree Occlusion | 230 | 66.52% | 99.35% | 67.0% | 0 / 0 | 0.170 | — | 0.58 | 0 / 0 |
| `hanging_horizontal` | Light Orientation | 295 | 98.98% | 98.98% | 100.0% | 1 / 0 | 0.178 | — | 3.26 | 0 / 0 |
| `hanging_vertical` | Light Orientation | 245 | 99.59% | 99.59% | 100.0% | 0 / 0 | 0.170 | — | 3.27 | 0 / 0 |
| `pole_mounted` | Light Orientation | 296 | 98.99% | 98.99% | 100.0% | 1 / 0 | 0.169 | — | 3.55 | 0 / 0 |
| `multi_orientation` | Light Orientation | 245 | 99.59% | 99.59% | 100.0% | 0 / 0 | 0.179 | — | 3.28 | 0 / 0 |
| `weather_rain` | Weather | 245 | 99.59% | 99.59% | 100.0% | 0 / 0 | 0.149 | — | 3.25 | 0 / 0 |
| `weather_fog` | Weather | 245 | 99.59% | 99.59% | 100.0% | 0 / 0 | 0.471 | — | 3.25 | 0 / 0 |
| `weather_glare` | Weather | 245 | 93.47% | 93.47% | 100.0% | 0 / 0 | 0.166 | — | 3.27 | 0 / 0 |

> **Occlusion note:** `tree_occlusion_partial` reaches `9.3%` mean / `51.1%` max occlusion; `tree_occlusion_heavy` reaches `32.6%` mean / `100.0%` max occlusion, where temporal persistence bridges full-canopy dropouts (`0` collisions, `0` red-light violations).

---

## Project Structure

- [`runDemo.m`](runDemo.m) — Interactive 16:9 3D City (with LiDAR rings/point cloud & weather visuals) + Dashcam + 2D Map + Telemetry live simulation & AVI exporter.
- [`runProject.m`](runProject.m) — Top-level pipeline: builds `.slx` models, runs all 11 benchmark presets, and generates `results/` metrics and PNG figures.
- **Scene & Environment (`src/scene/`)**
  - [`createUSCityIntersectionScenario.m`](src/scene/createUSCityIntersectionScenario.m) — Builds `drivingScenario` + `sim3d_USCityBlock.jpg` map/spatial-reference configurations for all 11 presets.
  - [`TrafficLightRig.m`](src/scene/TrafficLightRig.m) — 3D traffic light geometries (`hanging_vertical`, `hanging_horizontal`, `pole_vertical`, `multi_orientation`) and signal phase helpers.
  - [`TreeOccluder.m`](src/scene/TreeOccluder.m) — Roadside trunks and multi-lobe foliage canopies (`none`, `baseline`, `partial`, `heavy`).
  - [`WeatherModel.m`](src/scene/WeatherModel.m) — Atmospheric presets (`clear`, `rain`, `fog`, `glare`).
- **Sensors (`src/sensors/`)**
  - [`SyntheticCameraRenderer.m`](src/sensors/SyntheticCameraRenderer.m) & [`renderCameraFrame.m`](src/sensors/renderCameraFrame.m) — 3D-to-2D projective pinhole (`480x640`) and fisheye camera renderer with US City Block ground texture, buildings, vehicles, lights, tree occlusion, fog, rain streaks, and sun glare.
  - [`MultiSensorSuite.m`](src/sensors/MultiSensorSuite.m) — Wraps `visionDetectionGenerator`, `drivingRadarDataGenerator`, and `lidarPointCloudGenerator` augmented with 3D traffic light and tree point clouds.
- **Perception & Fusion (`src/perception/`)**
  - [`detectTrafficLightState.m`](src/perception/detectTrafficLightState.m) — Pixel-only traffic light state (`0=Unknown, 1=Green, 2=Yellow, 3=Red`) and bounding-box detector with adaptive haze/glare normalization, CLAHE, HSV/LAB/opponent segmentation, dark-housing verification, fisheye fallback, and temporal hysteresis.
  - [`fuseIntersectionPerception.m`](src/perception/fuseIntersectionPerception.m) — Fuses vision + radar detections via `multiObjectTracker` (`initcvkf`/`initcvekf`) for lead-vehicle tracking, and projects camera rays into `pcsegdist`-clustered LiDAR point clouds for 3D traffic light and stop-line distance estimation.
- **Stateflow & Control (`src/stateflow/`, `src/control/`)**
  - [`buildTLNModels.m`](src/stateflow/buildTLNModels.m) — Programmatically builds `models/tln_closed_loop_sf.slx` with `TrafficLightController`, `EgoNegotiationPlanner`, and `Longitudinal Controller Stanley`.
  - [`stepTLNStateflow.m`](src/stateflow/stepTLNStateflow.m) — Discrete Stateflow-synchronized traffic light & ego negotiation step function.
  - [`LongitudinalNegotiationController.m`](src/control/LongitudinalNegotiationController.m) & [`stepLongitudinalController.m`](src/control/stepLongitudinalController.m) — MPC (`mpcmove`) + kinematic safety shield + Stanley lateral path tracker.
  - [`EgoVehiclePlant.m`](src/control/EgoVehiclePlant.m) & [`stepEgoVehiclePlant.m`](src/control/stepEgoVehiclePlant.m) — Kinematic bicycle vehicle plant.
- **Unreal Engine Sim3D (`src/unreal/`)**
  - [`buildUnrealSim3DModel.m`](src/unreal/buildUnrealSim3DModel.m) — Builds `models/tln_unreal_sim3d.slx` targeting `US City Block` with weather configuration, `EgoVehicle3D`, `LeadVehicle3D`, `PinholeCamera3D`, `FisheyeCamera3D`, `Lidar3D`, dynamic traffic light actors, and Stateflow control.
  - [`runUnrealScene3D.m`](src/unreal/runUnrealScene3D.m) — Standalone `sim3d.World` runner with preset/`lightMode`/`treeLevel` rig & tree spawning and hardware Vulkan SM5 / GPU preflight check.
- **Evaluation & Tests (`src/eval/`, `tests/`)**
  - [`runClosedLoopScenario.m`](src/eval/runClosedLoopScenario.m), [`runBenchmarkSuite.m`](src/eval/runBenchmarkSuite.m), [`plotBenchmarkResults.m`](src/eval/plotBenchmarkResults.m)
  - [`runAllTests.m`](tests/runAllTests.m) — Executes all 19 `matlab.unittest` tests across `testSceneSensors`, `testPerceptionFusion`, `testStateflowControl`, and `testClosedLoopIntegration`.

---

## Requirements

- MATLAB® (R2024a+ recommended; verified on R2026b)
- Simulink® & Stateflow®
- Automated Driving Toolbox™
- Computer Vision Toolbox™
- Lidar Toolbox™
- Sensor Fusion and Tracking Toolbox™
- Image Processing Toolbox™ & Model Predictive Control Toolbox™
- *(Optional for live Unreal 3D viewport)* Hardware Vulkan SM5 GPU
