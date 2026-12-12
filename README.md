# Traffic Light Negotiation & Perception-Based Detection

Closed-loop **MATLAB®**, **Simulink®**, **Stateflow®**, and **Unreal Engine® (Sim3D)** autonomous intersection negotiation and traffic light perception pipeline in the **US City Block** environment.

---
# Youtube

[![Watch the demo](https://img.youtube.com/vi/TMl-DX6LVxI/0.jpg)](https://www.youtube.com/watch?v=TMl-DX6LVxI)

https://www.youtube.com/watch?v=TMl-DX6LVxI
---
## Execution Backends: MATLAB Synthetic vs. Unreal Engine (Sim3D)

This repository provides **two distinct closed-loop execution backends** sharing the same perception, sensor fusion, Stateflow decision logic, and vehicle control algorithms:

1. **MATLAB `SyntheticCameraRenderer` + `drivingScenario` Pipeline (CPU / Headless / Desktop):**
   - Used by `runDemo.m`, `runVideoShowcase.m`, `runClosedLoopScenario.m`, `runBenchmarkSuite.m` (11-preset evaluation), and `runAdvancedComparison.m`.
   - Renders `480x640` pinhole and fisheye dashcam frames (`SyntheticCameraRenderer.m`), steps `drivingScenario` + `MultiSensorSuite` (`visionDetectionGenerator`, `drivingRadarDataGenerator`, `lidarPointCloudGenerator`), and executes `detectTrafficLightState`, `fuseIntersectionPerception`, `stepTLNStateflow`, `LongitudinalNegotiationController` (`lateralControllerStanley` + `mpcmove`), and `EgoVehiclePlant` without requiring a GPU or Unreal Engine runtime.
   - All quantitative metrics in `results/benchmark_metrics.csv`, `results/benchmark_summary.json`, and `results/fig1`..`fig3` come from this deterministic MATLAB pipeline.
2. **Unreal Engine® (Sim3D) Pipeline (Hardware Vulkan SM5 GPU Required):**
   - Implemented in `models/tln_unreal_sim3d.slx` (`src/unreal/buildUnrealSim3DModel.m`), `src/unreal/runUnrealScene3D.m`, and `src/unreal/runUnrealBenchmark.m`.
   - Uses `USCityBlock` with `CoordinateSystem = 'ISO8855'` rooftop sensors (`PinholeCamera3D` `480x640`, `FisheyeCamera3D` `1500x2000`, `Lidar3D`) wired directly into `UnrealPerceptionFusion` (`detectTrafficLightState` + `fuseIntersectionPerception` using the `'sim3d_unreal'` camera profile: `Height = 1.79 m`, `Pitch = -2.5°` upward) -> `EgoNegotiationPlanner` -> `Longitudinal Controller Stanley`, with multi-part `TrafficLight_Primary` / `TrafficLight_Cross` actors (dark housings, poles/arms, and 3 lit/dim Red/Yellow/Green bulbs).
   - Live UE5.4 `AutoVrtlEnv` execution requires a host with a hardware Vulkan SM5 GPU; on headless/CPU hosts, `tln_unreal_sim3d.slx` passes Simulink `Update Diagram` (`SimulationCommand = 'update'`), while `runUnrealScene3D` and `runUnrealBenchmark` perform cross-platform GPU/Vulkan preflight and exit cleanly with diagnostic fields (`ranUnreal = false` / `executed = false`, `reason`). No live Unreal screenshots or Unreal benchmark metrics were generated in this headless container.

## System Architecture

```mermaid
flowchart LR
    S["US City Block Scene (drivingScenario / Unreal Sim3D)"] --> CAM["Camera Profile / Sim3D Sensors (Pinhole, Fisheye, LiDAR, Radar)"]
    CAM --> P["Perception & Sensor Fusion (detectTrafficLightState + fuseIntersectionPerception)"]
    P --> SF["Stateflow Decision Logic (TrafficLightController & EgoNegotiationPlanner)"]
    SF --> C["MPC (mpcmove) + Stanley Controller (lateralControllerStanley)"]
    C --> PL["Multi-Fidelity EgoVehiclePlant (kinematic, lagged_aero, dynamic_bicycle)"]
    PL -->|"Ego Pose Feedback"| S
    PL --> E["Closed-Loop Evaluation, runAdvancedComparison, & 3D Demo"]
```

---

## Stateflow Decision Logic & Closed-Loop Integration

Both `models/tln_closed_loop_sf.slx` (`buildTLNModels.m`) and `stepTLNStateflow.m` synchronize a 3-phase signal controller with a 5-state ego intersection negotiation planner:

- **Simulink/Stateflow Model (`models/tln_closed_loop_sf.slx`):** `IntersectionEnv` models US City Block eastbound geometry (`stopLineX = -31.2`, ego start `-91.2`, `11.5 m/s` initial speed, `10/3/10 s` signal timing starting on `Red`, lead start `-62.0` stopping at `-34.0`) and feeds `PerceptionFusion` (a `coder.extrinsic` wrapper invoking `renderCameraFrame`, `MultiSensorSuite`, `detectTrafficLightState`, and `fuseIntersectionPerception`), which drives `EgoNegotiationPlanner` -> `drivingvehiclecontroller/Longitudinal Controller Stanley` -> discrete ego plant.
- **Fast MATLAB Copy (`stepTLNStateflow.m`) & Simulink Invocation:** `stepTLNStateflow.m` is a discrete MATLAB copy of the Stateflow transition logic at `dt = 0.05 s`, used for fast closed-loop execution in `runClosedLoopScenario.m` (`UseStateflowModel = false` default), `runDemo.m`, `runBenchmarkSuite.m`'s scenario loop, and `runUnrealScene3D.m`. Actual Simulink/Stateflow `tln_closed_loop_sf.slx` `sim()` execution runs when `UseStateflowModel = true` is passed to `runClosedLoopScenario` (recording parity metrics in `res.stateflowModelParity`), during `runBenchmarkSuite` (`summary.simulinkRun`), and in `tests/testStateflowControl.m`.

```mermaid
stateDiagram-v2
    state TrafficLightController {
        [*] --> Red
        Red --> Green : redDur elapsed
        Green --> Yellow : greenDur elapsed
        Yellow --> Red : yellowDur elapsed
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

Run all commands below from the **repository root** (e.g., `cd('<repo-root>')` after cloning):

### 1. Interactive 3D Demo Dashboard (`runDemo.m`)
Works in **MATLAB Desktop** and **MATLAB Browser** without requiring a GPU or Unreal Engine runtime (uses `SyntheticCameraRenderer` + `drivingScenario`). Runs closed-loop perception, sensor fusion, and Stateflow control, then plays a 16:9 (`1440x810`) synchronized 4-panel dashboard:

1. **3D US City Block Chase World:** Aerial street texture (`sim3d_USCityBlock.jpg`), 3D buildings, roadside `TreeOccluder` trunks & multi-lobe canopies, `TrafficLightRig` poles/gantries with glowing R/Y/G bulbs, sculpted Ego & Lead cars with brake lights, **3D LiDAR visualization** (`12 m` and `24 m` ego-centered scan rings, rotating sweep ray, and range/height-colored `scatter3` returns from buildings, curbs, trees, lights, and lead vehicle), **3D weather visuals** (animated rain streaks for `weather_rain`, translucent haze curtains + LiDAR range attenuation for `weather_fog`, low-angle sun halo/glare fan for `weather_glare`), and an active HUD/banner displaying the Camera Profile, Vehicle Fidelity, and tire-road friction `mu`.
2. **Ego Dashcam Perception:** `480x640` synthetic pinhole view (with active profile intrinsics, vignetting, and sensor readout noise) plus predicted bounding box, state/confidence badge, and fused range HUD.
3. **2D US City Block Top-Down Map:** Geo-referenced map with reference path, stop line, ego trajectory trail, lead marker, and signal state.
4. **Live Telemetry:** Dual-axis plot of actual vs. Stateflow target speed, fused light distance, stop-line gap, and lead-vehicle gap.

```matlab
% From the repository root:
runDemo                              % Default: 'lead_vehicle_red'
runDemo('weather_rain')              % 3D rain streaks & wet-scene perception
runDemo('weather_fog')               % Atmospheric fog curtains & LiDAR range attenuation
runDemo('weather_glare')             % Sun glare halo & contrast normalization
runDemo('tree_occlusion_heavy')      % Heavy canopy occlusion & hysteresis persistence
runDemo('multi_orientation')         % Hanging horizontal/vertical + pole-mounted rigs
runDemo('weather_rain', struct('cameraProfile', 'ar0233_automotive', 'vehicleFidelity', 'dynamic_bicycle'))
runDemo('lead_vehicle_red', struct('saveVideo', true)) % Exports results/demo_lead_vehicle_red.avi
runDemo('lead_vehicle_red', struct('viewMode', '3d', 'saveVideo', true, 'exportMp4', true, 'frameStride', 1))
runDemo('lead_vehicle_red', struct('viewMode', '2d', 'saveVideo', true, 'exportMp4', true, 'frameStride', 1))
```

| `runDemo` Option | Default | Description |
| :--- | :--- | :--- |
| `presetName` | `'lead_vehicle_red'` | Any of the 11 scenario presets (`baseline`, `lead_vehicle_red`, `tree_occlusion_partial`, `tree_occlusion_heavy`, `hanging_horizontal`, `hanging_vertical`, `pole_mounted`, `multi_orientation`, `weather_rain`, `weather_fog`, `weather_glare`) |
| `viewMode` | `'dashboard'` | `'dashboard'` (3D + Dashcam + 2D Map + Telemetry), `'3d'` (full-frame 3D City Chase + HUD), or `'2d'` (full-frame Dashcam + 2D Map + Telemetry + Stateflow diagram) |
| `frameStride` | `3` | Render every Nth `0.05 s` simulation step (`3` = `0.15 s`/frame; `1` = `20 fps`) |
| `pauseSec` | `0.02` | Pause delay between rendered animation frames (seconds) |
| `maxDuration` | `16.0` | Simulation duration in seconds |
| `saveVideo` | `false` | Export Motion JPEG AVI to `results/demo_<preset>.avi` (or `demo_<preset>_<viewMode>.avi` for `'2d'`/`'3d'`) |
| `videoPath` | `''` *(auto)* | Optional custom `.avi` output path |
| `exportMp4` | `false` | When `true` and `saveVideo` is `true`, transcode AVI to H.264 `.mp4` via `ffmpeg` (`res.mp4Path`) |
| `visible` | `'on'` | Figure visibility (`'on'` or `'off'`) |
| `closeOnFinish` | `false` | Close the demo figure automatically when finished |
| `useCache` | `true` | Replay precomputed `results/benchmark_results.mat` instantaneously for `'default_fcw'` + `'kinematic'` (`false` runs live closed-loop with splash progress bar) |
| `openSimulink` | `false` | Also open `models/tln_closed_loop_sf.slx` |
| `cameraProfile` | `'default_fcw'` | Camera profile (`'default_fcw'`, `'ar0233_automotive'`, `'wide_fov_urban'`, `'long_range_tele'`) |
| `vehicleFidelity` | `'kinematic'` | Vehicle dynamics model (`'kinematic'`, `'lagged_aero'`, `'dynamic_bicycle'`) |
| `roadFriction` | `[]` *(auto)* | Tire-road friction `mu` override (`0.62` auto in `weather_rain` for non-kinematic models, else `0.90`) |

### 1b. Complete Video & Figure Showcase (`runVideoShowcase.m`)
Exports smooth `20 fps` (`frameStride = 1`) AVI + H.264 MP4 animations across `{'2d', '3d', 'dashboard'}` and generates `fig1`..`fig4` PNGs under `results/`:

```matlab
% From the repository root:
out = runVideoShowcase();
out = runVideoShowcase(struct('presetName', 'weather_rain', 'visible', 'off'));
```

> **CLI `-batch` Licensing Note:** On MATLAB Online / CLI Linux hosts, pass `-licmode onlinelicensing` when invoking `matlab -batch` (with `DISPLAY=:1` for `getframe` video capture), e.g.:
> `DISPLAY=:1 matlab -licmode onlinelicensing -batch "out = runVideoShowcase(struct('visible','off'));"`

### 2. Full Pipeline (Build Models + 11-Scenario Benchmark + Plots)
```matlab
% From the repository root:
out = runProject();
```

> **Benchmark Runtime & Sharded Execution:** Running the full `SyntheticCameraRenderer` + `MultiSensorSuite` closed-loop benchmark takes **~4 minutes per scenario sequentially** (~44 minutes single-process across all 11 presets). By default, `runBenchmarkSuite.m` enables `useParallelShards = true` (`numShards = 4`) on Unix hosts to launch 4 parallel `matlab -batch` shards (pass `struct('useParallelShards', false)` to run sequentially). `runBenchmarkSuite` also calls `runUnrealBenchmark` to record `summary.unrealBenchmark` (generating `results/fig_unreal_comparison.png` via `plotBenchmarkResults` when Unreal executes on a GPU host, or logging `results.reason` on headless/non-GPU hosts).

### 3. Advanced Camera & Dynamics Comparison (`runAdvancedComparison.m`)
Compares the **4 synthetic evaluation camera profiles** (`default_fcw`, `ar0233_automotive`, `wide_fov_urban`, `long_range_tele`: optical geometry + synthetic perception probe, plus closed-loop on `cameraPreset` when `Automated_Driving_Toolbox` is licensed) and all **4 vehicle dynamics configurations** (`kinematic`, `lagged_aero`, `dynamic_bicycle` dry `mu=0.90`, `dynamic_bicycle` wet `mu=0.62` via pure-plant braking/cornering/coast-down benchmarks, plus closed-loop on `dynamicsPreset` when licensed):

```matlab
% From the repository root:
addpath(genpath('src'), 'models');

comp = runAdvancedComparison();
comp = runAdvancedComparison(struct('cameraPreset', 'baseline', 'dynamicsPreset', 'lead_vehicle_red', 'maxDuration', 14.0));
```

- Writes `results/advanced_comparison.json` and `results/fig4_advanced_comparison.png` in **both** headless `-batch` mode and MATLAB Desktop/Browser (`savePlot` defaults to `saveArtifacts = true`, with no interactive desktop check).
- Runs in `full_closed_loop` mode whenever `Automated_Driving_Toolbox` is licensed (`-licmode onlinelicensing` in `-batch` on MATLAB Online), or `headless_plant_and_optics` mode otherwise.

### 4. Simulink & Stateflow Models
```matlab
% From the repository root:
addpath(genpath('src'), 'models');

open_system('tln_closed_loop_sf');   % Closed-loop PerceptionFusion + Stateflow + Longitudinal Controller Stanley
open_system('tln_unreal_sim3d');     % Unreal Engine Sim3D US City Block + ISO8855 sensor perception closed loop
```

### 5. Standalone Unreal Engine Sim3D Runner & Benchmark (`runUnrealScene3D.m`, `runUnrealBenchmark.m`)
`runUnrealScene3D` runs a live `sim3d.World('Scene', 'USCityBlock', ..., 'Setup', @setupWorldFcn, 'Output', @outputWorldFcn, 'Update', @updateWorldFcn, 'Release', @releaseWorldFcn)` + `run(world)` closed-loop simulation with `sim3d.auto.PassengerVehicle` (`CoordinateSystem = 'ISO8855'`), multi-orientation `TrafficLightRig` poles/arms/housings/bulbs, `TreeOccluder` trunks & canopies, `sim3d.environment.WeatherConfiguration`, and Name=Value `sim3d.sensors.Camera` / `FisheyeCamera` (`Rotation = deg2rad([0, -2.5, 0])`) / `Lidar` wired to `detectTrafficLightState` and `fuseIntersectionPerception` (using `'sim3d_unreal'`), `stepTLNStateflow`, `stepLongitudinalController`, and `stepEgoVehiclePlant`:

```matlab
% From the repository root:
addpath(genpath('src'), 'models');

% Run a single Unreal scene by preset, or override lightMode / treeLevel / weather / hasLeadVehicle
status = runUnrealScene3D(struct('preset', 'multi_orientation'));
status = runUnrealScene3D(struct('lightMode', 'pole_mounted', 'treeLevel', 'partial', 'weather', 'rain', 'hasLeadVehicle', true));

% Run quantitative Unreal benchmark across presets or the 4-scene 'subset' (supports DryRun=true)
uBench = runUnrealBenchmark('Presets', 'subset', 'SaveDir', 'results');
```

| `runUnrealScene3D` Option | Default | Description |
| :--- | :--- | :--- |
| `preset` | `'baseline'` | Preset name (any of the 11 presets) configuring `lightMode`, `treeLevel`, `weather`, and `hasLeadVehicle` |
| `lightMode` | `'hanging_vertical'` | `TrafficLightRig.buildIntersection` mode override (`'hanging_vertical'`, `'hanging_horizontal'`, `'pole_mounted'`, `'multi_orientation'`) |
| `treeLevel` | `'baseline'` | `TreeOccluder.createPreset` density override (`'none'`, `'baseline'`, `'partial'`, `'heavy'`) |
| `weather` | `'clear'` | Weather configuration (`'clear'`, `'rain'`, `'fog'`, `'glare'`, or `'weather_*'`) |
| `hasLeadVehicle` | `false` | Spawn a `Sedan` lead vehicle ahead of Ego |
| `simDuration` | `15.0` | Simulation duration in seconds |
| `dt` | `0.05` | Fixed-step sample time in seconds |
| `renderOffScreen` | `false` | Run Unreal Engine `sim3d.World` offscreen |
| `forceLaunch` | `false` | Bypass the GPU/Vulkan preflight guard |
| `screenshotDir` | `''` | Optional directory to save annotated Unreal camera frames |

> **Cross-Platform Vulkan SM5 / GPU Preflight Behavior:** Before calling `sim3d.World`, `runUnrealScene3D` runs `checkVulkanGPUPreflight()`: on **Windows** (`ispc`) it checks WMI/CIM GPU display adapters (filtering out Microsoft Basic/virtual drivers) plus `vulkan-1.dll`, `HKLM\SOFTWARE\Khronos\Vulkan\Drivers`, and `vulkaninfo`; on **Linux** (`isunix`) it checks `/dev/dri`, `libcuda.so`, `nvidia-smi -L`, and non-software Vulkan ICD JSONs (excluding `swiftshader`/`lvp`); on **macOS** (`ismac`) it returns `false` cleanly because Unreal Engine `AutoVrtlEnv` Sim3D requires Windows or Linux with a hardware Vulkan SM5 GPU. On hosts without hardware Vulkan SM5 acceleration, `runUnrealScene3D` and `runUnrealBenchmark` return cleanly (`ranUnreal = false` / `executed = false`) with diagnostics in `status.reason` / `results.reason`, and wrap `sim3d.World` execution in `try/catch` to avoid UE5.4 `AutoVrtlEnv` crashes.

### 6. Verification Test Suite (`matlab.unittest` across 5 Suites)
```matlab
% From the repository root:
addpath('tests');
results = runAllTests();                        % Full suite across all 5 test files
advResults = runtests('tests/testAdvancedModels.m');  % Headless-safe camera, plant & comparison tests
```

---

## Verified Benchmark Results (All 11 Scenarios — Synthetic Pipeline)

Evaluated across **11 scenarios** and **`2,840` forward-approach frames** using the deterministic `SyntheticCameraRenderer` + `drivingScenario` + `MultiSensorSuite` pipeline (see [`results/benchmark_summary.json`](results/benchmark_summary.json) and [`results/benchmark_metrics.csv`](results/benchmark_metrics.csv)):

- **Overall Classification Accuracy:** `96.27%` (`98.91%` known-only; `95.93%` mean scenario accuracy)
- **Safety Record:** `0` false greens on Red (`2` total false greens on Yellow/non-Red), `0` collisions, `0` red-light violations
- **3D Localization Accuracy:** `0.214 m` traffic light distance RMSE | `0.113 m` lead vehicle distance RMSE
- **Stopping & Car-Following:** `0.971 m` mean stop-line error | `4.75 m` minimum lead bumper gap
- **Simulink & Unreal Verification:** `tln_closed_loop_sf.slx` (`PerceptionFusion` -> `EgoNegotiationPlanner` -> `Longitudinal Controller Stanley`) `sim()` passed cleanly; `tln_unreal_sim3d.slx` (`ISO8855` rooftop sensors -> `UnrealPerceptionFusion` -> `EgoNegotiationPlanner`) `SimulationCommand = 'update'` passed cleanly; live UE5.4 `AutoVrtlEnv` execution via `runUnrealScene3D` / `runUnrealBenchmark` requires a Vulkan SM5 GPU host (verified preflight + graceful fallback on CPU/headless Linux).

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

## Custom Camera Sensor Profiles & Multi-Fidelity Vehicle Dynamics

### Custom Automotive Camera Sensor Profiles (`createCustomCameraSensor.m`)
`createCustomCameraSensor(profileName, options)` builds calibrated front-facing camera sensors (`monoCamera` when Automated Driving Toolbox and Computer Vision Toolbox are licensed, or a field-compatible struct in headless mode) across **5 profiles** (`4` synthetic evaluation profiles + `'sim3d_unreal'` for Unreal rooftop sensors), supporting optional `imageSize` scaling, extrinsic overrides (`height`, `pitch`, `yaw`, `roll`, `sensorLocation`), `radialDistortion`, `sensorNoiseStd`, and `vignetteStrength`:

| Camera Profile | Focal Length (px) | Optical Center (px) | HFOV / VFOV | Radial Distortion `[k1, k2]` | Readout Noise Std | Vignette Strength | 40 m TL Height |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `default_fcw` | `[1260, 1100]` | `[360, 245]` | `28.50° / 24.62°` | `[0.00, 0.00]` | `0.000` | `0.00` | `28.88 px` |
| `sim3d_unreal` *(Unreal rooftop, `H=1.79m`, `Pitch=-2.5°`)* | `[1260, 1100]` | `[360, 245]` | `28.50° / 24.62°` | `[0.00, 0.00]` | `0.000` | `0.00` | `28.88 px` |
| `ar0233_automotive` | `[1420, 1420]` | `[320, 240]` | `25.40° / 19.19°` | `[-0.12, 0.03]` | `0.008` | `0.15` | `37.28 px` |
| `wide_fov_urban` | `[340, 340]` | `[320, 240]` | `86.53° / 70.44°` | `[-0.18, 0.05]` | `0.006` | `0.25` | `8.93 px` |
| `long_range_tele` | `[1850, 1850]` | `[320, 240]` | `19.63° / 14.78°` | `[-0.04, 0.01]` | `0.004` | `0.08` | `48.56 px` |

- **Optical Distortion & Noise Modeling:** `createCustomCameraSensor` parameterizes `RadialDistortion` (`[k1, k2]`) on `cameraIntrinsics` / `.Intrinsics` alongside `sensorNoiseStd` and `vignetteStrength`. `SyntheticCameraRenderer.m` reads `cameraProfileMeta` from `cameraCfg` and applies radial optical vignetting around the principal point (`1 - min(0.85, vignetteStrength) * rNorm^2`, floored at `0.35`) plus deterministic Gaussian readout noise (`sigmaDN = 255 * sensorNoiseStd`, seeded per frame via `RandStream('mt19937ar', ...)`), while keeping `default_fcw` bit-for-bit identical to the `FCWDemoMonoCameraSensor.mat` baseline.

### Multi-Fidelity Vehicle Dynamics (`EgoVehiclePlant.m`)
`EgoVehiclePlant` and `stepEgoVehiclePlant(egoPose, accelCmd, steerCmd, dt, cfg)` support 3 selectable fidelity levels via `cfg.fidelity` (or `options.vehicleFidelity` in `runClosedLoopScenario` / `runDemo`), preserving `[x, y, z, yawDeg, speed, accel]` and outputting `[fidelity, vy, yawRateRad, slipAngleDeg, frontLoadN, rearLoadN]`:

1. **`kinematic`** *(default)*: Exact kinematic bicycle model (`wheelbase = 2.8 m`) with instantaneous actuator response and zero aero/rolling drag.
2. **`lagged_aero`**: Adds first-order powertrain/brake actuator lag (`tauAccel = 0.22 s`, `tauBrake = 0.14 s`), aerodynamic drag (`rho = 1.225 kg/m³`, `Cd = 0.30`, `frontalArea = 2.25 m²`, `mass = 1650 kg`), rolling resistance (`Crr = 0.012`), and optional `gradeDeg`.
3. **`dynamic_bicycle`**: RK4 sub-stepped (`dtSub <= 0.002 s`) 3-DOF planar dynamic bicycle (`mass = 1650 kg`, `Iz = 2850 kg·m²`, `lf = 1.32 m`, `lr = 1.48 m`, `cgHeight = 0.54 m`, `Cf = 75000 N/rad`, `Cr = 82000 N/rad`) with longitudinal weight transfer under acceleration/braking, Pacejka-like `tanh` lateral tire saturation, combined friction-circle longitudinal/lateral grip cap scaled by `roadFriction` (`mu`, default `0.90` dry or `0.62` wet on `weather_rain`), actuator lag, aero/rolling drag, and smooth low-speed blend (`v <= 0.5 m/s`).
   - **Vehicle Dynamics Blockset (`vehdynlibeom`) Alignment:** `dynamic_bicycle` matches the ISO 8855 parameterization of `vehdynlibeom/Vehicle Body 3DOF Single Track` (and `vehdynlibeom/Bicycle Model - Velocity Input` for kinematic). `EgoVehiclePlant.toVehicleDynamicsBlocksetParams(...)` and `EgoVehiclePlant.applyToVehicleBody3DOFBlock(...)` map plant parameters directly to VDBS Simulink blocks while retaining fast step-by-step MATLAB integration for `runClosedLoopScenario`.

Headless pure-plant verification metrics from [`results/advanced_comparison.json`](results/advanced_comparison.json):

| Dynamics Case | Road Friction (`mu`) | `22 m/s` Braking Dist (`-6.0 m/s²`) | `25 m/s` `5 s` Coast Speed Drop | `18 m/s` `3.5°` Corner Peak `\|slip\|` | Max Front / Min Rear Load (`N`) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| `kinematic` | `0.90` | `40.34 m` | `0.00 m/s` | `0.00°` | `10,465.0 / 5,721.5` |
| `lagged_aero` | `0.90` | `41.64 m` | `1.28 m/s` | `0.00°` | `10,525.7 / 5,660.8` |
| `dynamic_bicycle` (Dry) | `0.90` | `41.66 m` | `1.33 m/s` | `1.94°` | `10,523.9 / 5,662.6` |
| `dynamic_bicycle` (Wet) | `0.62` | `44.74 m` | `1.33 m/s` | `2.84°` | `10,365.5 / 5,821.0` |

> **Headless `-batch` vs. Desktop Execution:** `runAdvancedComparison` writes both `results/advanced_comparison.json` and `results/fig4_advanced_comparison.png` in headless `matlab -batch` mode as well as MATLAB Desktop/Browser (`savePlot` defaults to `saveArtifacts = true`). When `Automated_Driving_Toolbox` is licensed (pass `-licmode onlinelicensing` in `-batch` on MATLAB Online), it runs in `full_closed_loop` mode; otherwise it runs in `headless_plant_and_optics` mode.

---

## Project Structure

- [`runDemo.m`](runDemo.m) — Interactive/headless 16:9 `'dashboard'`, `'3d'`, and `'2d'` simulation & AVI/MP4 exporter supporting `cameraProfile`, `vehicleFidelity`, and `roadFriction`.
- [`runVideoShowcase.m`](runVideoShowcase.m) — Showcase runner exporting 20 fps `'2d'`, `'3d'`, and `'dashboard'` AVI+MP4 videos and `fig1`..`fig4` PNGs.
- [`runProject.m`](runProject.m) — Top-level pipeline: builds `.slx` models, runs all 11 benchmark presets, and generates `results/` metrics and PNG figures.
- **Scene & Environment (`src/scene/`)**
  - [`createUSCityIntersectionScenario.m`](src/scene/createUSCityIntersectionScenario.m) — Builds `drivingScenario` + `sim3d_USCityBlock.jpg` map/spatial-reference configurations for all 11 presets using portable `fullfile(matlabroot, ...)` asset lookup, with `options.cameraProfile` support.
  - [`TrafficLightRig.m`](src/scene/TrafficLightRig.m) — 3D traffic light geometries (`hanging_vertical`, `hanging_horizontal`, `pole_mounted` / `pole_vertical`, `multi_orientation`) and signal phase helpers.
  - [`TreeOccluder.m`](src/scene/TreeOccluder.m) — Roadside trunks and multi-lobe foliage canopies (`none`, `baseline`, `partial`, `heavy`).
  - [`WeatherModel.m`](src/scene/WeatherModel.m) — Atmospheric presets (`clear`, `rain`, `fog`, `glare`).
- **Sensors (`src/sensors/`)**
  - [`createCustomCameraSensor.m`](src/sensors/createCustomCameraSensor.m) — Calibrated camera profile factory (`default_fcw`, `sim3d_unreal`, `ar0233_automotive`, `wide_fov_urban`, `long_range_tele`) with `monoCamera` or headless struct fallback.
  - [`SyntheticCameraRenderer.m`](src/sensors/SyntheticCameraRenderer.m) & [`renderCameraFrame.m`](src/sensors/renderCameraFrame.m) — 3D-to-2D projective pinhole (`480x640`) and fisheye camera renderer with US City Block ground texture, buildings, vehicles, lights, tree occlusion, weather effects, radial optical vignetting, and deterministic Gaussian readout noise.
  - [`MultiSensorSuite.m`](src/sensors/MultiSensorSuite.m) — Wraps `visionDetectionGenerator`, `drivingRadarDataGenerator`, and `lidarPointCloudGenerator` augmented with 3D traffic light and tree point clouds.
- **Perception & Fusion (`src/perception/`)**
  - [`detectTrafficLightState.m`](src/perception/detectTrafficLightState.m) — Pixel-only traffic light state (`0=Unknown, 1=Green, 2=Yellow, 3=Red`) and bounding-box detector with adaptive haze/glare normalization, CLAHE, HSV/LAB/opponent segmentation, dark-housing verification, `resolveHorizonParams` for `'sim3d_unreal'` upward pitch, `1500x2000` fisheye fallback, and temporal hysteresis (retained over COCO `yolov4ObjectDetector` for R/Y/G classification accuracy on primitive `sim3d.Actor` rigs and 20 Hz real-time speed).
  - [`fuseIntersectionPerception.m`](src/perception/fuseIntersectionPerception.m) — Fuses vision + radar detections via `multiObjectTracker` (`initcvkf`/`initcvekf`) for lead-vehicle tracking, accepts `'sim3d_unreal'` profile or `monoCamera`/struct sensors (with `projectEgoPointsToImage` fallback), and projects camera rays into `pcsegdist`-clustered LiDAR point clouds for 3D traffic light and stop-line distance estimation.
- **Stateflow & Control (`src/stateflow/`, `src/control/`)**
  - [`buildTLNModels.m`](src/stateflow/buildTLNModels.m) — Programmatically builds `models/tln_closed_loop_sf.slx` aligned to US City Block (`stopLineX = -31.2`, ego start `-91.2`, `10/3/10 s` starting `Red`, lead start `-62.0` stopping at `-34.0`) with `TrafficLightController`, closed-loop `PerceptionFusion`, `EgoNegotiationPlanner`, and `drivingvehiclecontroller/Longitudinal Controller Stanley`.
  - [`stepTLNStateflow.m`](src/stateflow/stepTLNStateflow.m) — Discrete MATLAB copy of the Stateflow traffic light & ego negotiation logic used for fast closed-loop benchmarking (`runClosedLoopScenario` default), `runDemo`, and `runUnrealScene3D`.
  - [`LongitudinalNegotiationController.m`](src/control/LongitudinalNegotiationController.m) & [`stepLongitudinalController.m`](src/control/stepLongitudinalController.m) — MPC (`mpcmove`) + kinematic safety shield + lateral path tracker delegating to Automated Driving Toolbox `lateralControllerStanley` (with analytical fallback when unlicensed).
  - [`EgoVehiclePlant.m`](src/control/EgoVehiclePlant.m) & [`stepEgoVehiclePlant.m`](src/control/stepEgoVehiclePlant.m) — Multi-fidelity vehicle plant (`kinematic`, `lagged_aero`, and 3-DOF `dynamic_bicycle` with load transfer, wet/dry grip, and `vehdynlibeom/Vehicle Body 3DOF Single Track` parameter mapping via `toVehicleDynamicsBlocksetParams`).
- **Unreal Engine Sim3D (`src/unreal/`)**
  - [`buildUnrealSim3DModel.m`](src/unreal/buildUnrealSim3DModel.m) — Builds `models/tln_unreal_sim3d.slx` (`ProjectFormat = 'Default Scenes'`, `US City Block`) with `EgoVehicle3D` (`ActorTag = 'EgoVehicle'`, `ISO8855`), `LeadVehicle3D`, `ISO8855` rooftop `PinholeCamera3D`, `FisheyeCamera3D`, and `Lidar3D` wired directly into `UnrealPerceptionFusion` (`detectTrafficLightState` + `fuseIntersectionPerception` with `'sim3d_unreal'` and dynamic LiDAR resizing) -> `EgoNegotiationPlanner` -> `Longitudinal Controller Stanley`, plus multi-part `TrafficLight_Primary`/`TrafficLight_Cross` actors (dark housings, poles/arms, and 3 lit/dim bulbs).
  - [`runUnrealScene3D.m`](src/unreal/runUnrealScene3D.m) — Standalone `sim3d.World` + `run(world)` closed-loop runner with `WeatherConfiguration`, `TrafficLightRig`, `TreeOccluder`, `deg2rad([0, -2.5, 0])` sensor rotation, `'sim3d_unreal'` perception wiring, optional `screenshotDir`, and cross-platform Windows/Linux/macOS GPU & Vulkan SM5 preflight check.
  - [`runUnrealBenchmark.m`](src/unreal/runUnrealBenchmark.m) — Quantitative Unreal `USCityBlock` benchmark runner across all 11 presets or the 4-scene `'subset'` (`DryRun`, `ScreenshotDir`, and graceful headless fallback returning `executed = false` and diagnostic `reason`).
- **Evaluation & Tests (`src/eval/`, `tests/`)**
  - [`runClosedLoopScenario.m`](src/eval/runClosedLoopScenario.m), [`runBenchmarkSuite.m`](src/eval/runBenchmarkSuite.m), [`plotBenchmarkResults.m`](src/eval/plotBenchmarkResults.m), [`runAdvancedComparison.m`](src/eval/runAdvancedComparison.m)
  - [`runAllTests.m`](tests/runAllTests.m) — Executes all `matlab.unittest` verification suites across `testSceneSensors`, `testPerceptionFusion`, `testStateflowControl`, `testClosedLoopIntegration`, and [`testAdvancedModels.m`](tests/testAdvancedModels.m).

---

## Requirements

- MATLAB® (R2024a+ recommended; verified on R2026b)
- Simulink® & Stateflow®
- Automated Driving Toolbox™ (`drivingScenario`, `lateralControllerStanley`, `drivingvehiclecontroller`, `drivingsim3d`)
- Computer Vision Toolbox™
- Lidar Toolbox™
- Sensor Fusion and Tracking Toolbox™
- Image Processing Toolbox™ & Model Predictive Control Toolbox™
- Vehicle Dynamics Blockset™ *(optional: `vehdynlibeom` parameter alignment in `EgoVehiclePlant`)*
- Simulink 3D Animation™ *(optional: `sim3d.World` / Unreal Engine Sim3D integration)*
- *(Optional for live Unreal 3D viewport)* Hardware Vulkan SM5 GPU
