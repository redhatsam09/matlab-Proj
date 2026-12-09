# Traffic Light Negotiation & Perception-Based Detection

Closed-loop **MATLAB®**, **Simulink®**, **Stateflow®**, and **Unreal Engine® (Sim3D)** autonomous intersection negotiation and traffic light perception pipeline in the **US City Block** environment.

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

### 1. Interactive 3D Demo Dashboard (Works in MATLAB Desktop & MATLAB Browser)
Runs closed-loop perception + sensor fusion + Stateflow control and launches a 16:9 synchronized live simulation (3D US City Block chase world with buildings, overhanging trees, glowing R/Y/G traffic lights, sculpted Ego & Lead cars with brake lights and 3D sensor rays, plus live dashcam detection, 2D map, and telemetry):

```matlab
cd('/MATLAB Drive/tln_project');
runDemo
```

Try additional scenarios or export a video directly:
```matlab
runDemo('weather_rain')           % Rain streaks & wet-road perception
runDemo('weather_fog')            % Heavy fog dehazing + LiDAR distance fusion
runDemo('weather_glare')          % Sun glare normalization
runDemo('tree_occlusion_heavy')   % Tree-occluded traffic light
runDemo('multi_orientation')      % Hanging horizontal/vertical + pole-mounted lights
runDemo('lead_vehicle_red', struct('saveVideo', true)) % Saves results/demo_lead_vehicle_red.avi
```

### 2. Full Pipeline (Build Models + 11-Scenario Benchmark + Plots)
```matlab
cd('/MATLAB Drive/tln_project');
out = runProject();
```

### 3. Simulink & Stateflow Models
```matlab
cd('/MATLAB Drive/tln_project');
addpath(genpath('src'), 'models');

% Closed-loop Stateflow + Stanley longitudinal controller
open_system('tln_closed_loop_sf');

% Unreal Engine Sim3D US City Block diagram (Update Diagram verified)
open_system('tln_unreal_sim3d');
```

### 4. Live Unreal Engine Sim3D Runner *(Requires Hardware Vulkan SM5 GPU)*
```matlab
cd('/MATLAB Drive/tln_project');
addpath(genpath('src'), 'models');
status = runUnrealScene3D(struct('weather', 'clear', 'hasLeadVehicle', true));
```
> **Note:** On headless or browser/CPU-only MATLAB environments without a hardware Vulkan SM5 GPU, `runUnrealScene3D` performs a preflight check and exits safely instead of crashing UE5.4. Use `runDemo` and `runClosedLoopScenario` on CPU/browser hosts.

### 5. Verification Test Suite (19 `matlab.unittest` Cases)
```matlab
cd('/MATLAB Drive/tln_project/tests');
results = runAllTests();
```

---

## Project Structure

- [`runDemo.m`](runDemo.m) — Interactive 16:9 3D City + Dashcam + 2D Map + Telemetry live simulation & AVI exporter.
- [`runProject.m`](runProject.m) — Top-level pipeline: builds `.slx` models, runs all 11 benchmark presets, and generates `results/` metrics and PNG figures.
- **Scene & Environment (`src/scene/`)**
  - [`createUSCityIntersectionScenario.m`](src/scene/createUSCityIntersectionScenario.m) — Builds `drivingScenario` + `sim3d_USCityBlock.jpg` map/spatial-reference configurations for all 11 presets.
  - [`TrafficLightRig.m`](src/scene/TrafficLightRig.m) — 3D traffic light geometries (`hanging_vertical`, `hanging_horizontal`, `pole_vertical`, `multi_orientation`) and deterministic signal phase scheduling.
  - [`TreeOccluder.m`](src/scene/TreeOccluder.m) — Roadside trunks and multi-lobe foliage canopies (`none`, `baseline`, `partial`, `heavy`).
  - [`WeatherModel.m`](src/scene/WeatherModel.m) — Atmospheric presets (`clear`, `rain`, `fog`, `glare`).
- **Sensors (`src/sensors/`)**
  - [`SyntheticCameraRenderer.m`](src/sensors/SyntheticCameraRenderer.m) & [`renderCameraFrame.m`](src/sensors/renderCameraFrame.m) — 3D-to-2D projective pinhole (`480x640`) and fisheye camera renderer with US City Block ground texture, buildings, vehicles, lights, tree occlusion, fog, rain streaks, and sun glare.
  - [`MultiSensorSuite.m`](src/sensors/MultiSensorSuite.m) — Wraps `visionDetectionGenerator`, `drivingRadarDataGenerator`, and `lidarPointCloudGenerator` augmented with 3D traffic light and tree point clouds.
- **Perception & Fusion (`src/perception/`)**
  - [`detectTrafficLightState.m`](src/perception/detectTrafficLightState.m) — Pixel-only traffic light state (`0=Unknown, 1=Green, 2=Yellow, 3=Red`) and bounding-box detector with adaptive dehazing/glare normalization, CLAHE, HSV/LAB/opponent segmentation, dark-housing verification, fisheye fallback, and temporal hysteresis.
  - [`fuseIntersectionPerception.m`](src/perception/fuseIntersectionPerception.m) — Fuses vision + radar detections via `multiObjectTracker` (`initcvkf`/`initcvekf`) for lead-vehicle tracking, and projects camera rays into `pcsegdist`-clustered LiDAR point clouds for 3D traffic light and stop-line distance estimation.
- **Stateflow & Control (`src/stateflow/`, `src/control/`)**
  - [`buildTLNModels.m`](src/stateflow/buildTLNModels.m) — Programmatically builds `models/tln_closed_loop_sf.slx` with `TrafficLightController` (`Green -> Yellow -> Red`) and `EgoNegotiationPlanner` (`Cruise`, `FollowLead`, `ApproachStop`, `StoppedAtLight`, `ProceedGreen`) plus `Longitudinal Controller Stanley`.
  - [`stepTLNStateflow.m`](src/stateflow/stepTLNStateflow.m) — Discrete Stateflow-synchronized traffic light & ego negotiation step function.
  - [`LongitudinalNegotiationController.m`](src/control/LongitudinalNegotiationController.m) & [`stepLongitudinalController.m`](src/control/stepLongitudinalController.m) — MPC (`mpcmove`) + kinematic safety shield + Stanley lateral path tracker.
  - [`EgoVehiclePlant.m`](src/control/EgoVehiclePlant.m) & [`stepEgoVehiclePlant.m`](src/control/stepEgoVehiclePlant.m) — Kinematic bicycle vehicle plant.
- **Unreal Engine Sim3D (`src/unreal/`)**
  - [`buildUnrealSim3DModel.m`](src/unreal/buildUnrealSim3DModel.m) — Builds `models/tln_unreal_sim3d.slx` targeting `US City Block` with weather configuration, `EgoVehicle3D`, `LeadVehicle3D`, `PinholeCamera3D`, `FisheyeCamera3D`, `Lidar3D`, dynamic `TrafficLight_Primary` / `TrafficLight_Cross` actors, and Stateflow control.
  - [`runUnrealScene3D.m`](src/unreal/runUnrealScene3D.m) — Standalone `sim3d.World` runner with hardware Vulkan SM5 / GPU preflight check.
- **Evaluation & Tests (`src/eval/`, `tests/`)**
  - [`runClosedLoopScenario.m`](src/eval/runClosedLoopScenario.m), [`runBenchmarkSuite.m`](src/eval/runBenchmarkSuite.m), [`plotBenchmarkResults.m`](src/eval/plotBenchmarkResults.m)
  - [`runAllTests.m`](tests/runAllTests.m) — Executes all 19 `matlab.unittest` tests across `testSceneSensors`, `testPerceptionFusion`, `testStateflowControl`, and `testClosedLoopIntegration`.

---

## Verified Benchmark Results

Across all 11 scenarios (`2,840` evaluated forward-approach frames; see [`results/benchmark_summary.json`](results/benchmark_summary.json) and [`results/benchmark_metrics.csv`](results/benchmark_metrics.csv)):

- **Overall Classification Accuracy:** `96.27%` (`98.91%` known-only)
- **False Greens on Red:** `0` (`0` collisions, `0` red-light violations across all 11 scenarios)
- **Traffic Light Distance RMSE:** `0.214 m` | **Lead Vehicle Distance RMSE:** `0.113 m`
- **Minimum Lead Bumper Gap:** `4.75 m`
- **Simulink / Unreal Verification:** `tln_closed_loop_sf.slx` `sim()` passed; `tln_unreal_sim3d.slx` `SimulationCommand = 'update'` passed.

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
