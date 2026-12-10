# Traffic Light Negotiation & Perception-Based Detection

Closed-loop **MATLAB®**, **Simulink®**, **Stateflow®**, and **Unreal Engine® (Sim3D)** autonomous intersection negotiation and traffic light perception pipeline in the **US City Block** environment.

---
# Youtube

[![Watch the demo](https://img.youtube.com/vi/TMl-DX6LVxI/0.jpg)](https://www.youtube.com/watch?v=TMl-DX6LVxI)

https://www.youtube.com/watch?v=TMl-DX6LVxI
---
## System Architecture

```mermaid
flowchart LR
    S["US City Block Scene and 11 Presets"] --> CAM["Custom Camera Profile (default_fcw, ar0233_automotive, wide_fov_urban, long_range_tele)"]
    CAM --> M["Multi-Sensor Suite (Pinhole, Fisheye, LiDAR, Radar)"]
    M --> P["Perception and Sensor Fusion (detectTrafficLightState + fuseIntersectionPerception)"]
    P --> SF["Stateflow Decision Logic (TrafficLightController & EgoNegotiationPlanner)"]
    SF --> C["MPC + Stanley Controller"]
    C --> PL["Multi-Fidelity EgoVehiclePlant (kinematic, lagged_aero, dynamic_bicycle)"]
    PL -->|"Ego Pose Feedback"| S
    PL --> E["Closed-Loop Evaluation, runAdvancedComparison, and 3D Demo"]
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

1. **3D US City Block Chase World:** Aerial street texture (`sim3d_USCityBlock.jpg`), 3D buildings, roadside `TreeOccluder` trunks & multi-lobe canopies, `TrafficLightRig` poles/gantries with glowing R/Y/G bulbs, sculpted Ego & Lead cars with brake lights, **3D LiDAR visualization** (`12 m` and `24 m` ego-centered scan rings, rotating sweep ray, and range/height-colored `scatter3` returns from buildings, curbs, trees, lights, and lead vehicle), **3D weather visuals** (animated rain streaks for `weather_rain`, translucent haze curtains + LiDAR range attenuation for `weather_fog`, low-angle sun halo/glare fan for `weather_glare`), and an active HUD/banner displaying the Camera Profile, Vehicle Fidelity, and tire-road friction `mu`.
2. **Ego Dashcam Perception:** `480x640` synthetic pinhole view (with active profile intrinsics, vignetting, and sensor readout noise) plus predicted bounding box, state/confidence badge, and fused range HUD.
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
cd('/MATLAB Drive/tln_project');
out = runVideoShowcase();
out = runVideoShowcase(struct('presetName', 'weather_rain', 'visible', 'off'));
```

> **CLI `-batch` Licensing Note:** On MATLAB Online / CLI Linux hosts, pass `-licmode onlinelicensing` when invoking `/MATLAB/bin/matlab -batch` (with `DISPLAY=:1` for `getframe` video capture), e.g.:
> `DISPLAY=:1 /MATLAB/bin/matlab -licmode onlinelicensing -batch "out = runVideoShowcase(struct('visible','off'));"`

### 2. Full Pipeline (Build Models + 11-Scenario Benchmark + Plots)
```matlab
cd('/MATLAB Drive/tln_project');
out = runProject();
```

### 3. Advanced Camera & Dynamics Comparison (`runAdvancedComparison.m`)
Compares all **4 camera profiles** (optical geometry + synthetic perception probe, plus closed-loop when `Automated_Driving_Toolbox` is licensed) and all **4 vehicle dynamics configurations** (`kinematic`, `lagged_aero`, `dynamic_bicycle` dry `mu=0.90`, `dynamic_bicycle` wet `mu=0.62` via pure-plant braking/cornering/coast-down benchmarks, plus closed-loop when licensed):

```matlab
cd('/MATLAB Drive/tln_project');
addpath(genpath('src'), 'models');

comp = runAdvancedComparison();
comp = runAdvancedComparison(struct('cameraPreset', 'baseline', 'dynamicsPreset', 'lead_vehicle_red', 'maxDuration', 14.0));
```

- Writes `results/advanced_comparison.json` in all environments (`headless_plant_and_optics` mode when running headless `-batch`, `full_closed_loop` when `Automated_Driving_Toolbox` is available).
- Exports `results/fig4_advanced_comparison.png` when running with MATLAB Desktop/Browser UI (`desktop('-inuse') == true`).

### 4. Simulink & Stateflow Models
```matlab
cd('/MATLAB Drive/tln_project');
addpath(genpath('src'), 'models');

open_system('tln_closed_loop_sf');   % Closed-loop Stateflow + Longitudinal Controller Stanley
open_system('tln_unreal_sim3d');     % Unreal Engine Sim3D US City Block diagram
```

### 5. Standalone Unreal Engine Sim3D Runner (`runUnrealScene3D.m`)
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

### 6. Verification Test Suite (26 `matlab.unittest` Cases across 5 Suites)
```matlab
cd('/MATLAB Drive/tln_project/tests');
results = runAllTests();                        % Full 26-test suite (requires licensed toolboxes for suites 1-4)
advResults = runtests('testAdvancedModels.m');  % 7 headless-safe camera & multi-fidelity plant tests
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

## Custom Camera Sensor Profiles & Multi-Fidelity Vehicle Dynamics

### Custom Automotive Camera Sensor Profiles (`createCustomCameraSensor.m`)
`createCustomCameraSensor(profileName, options)` builds calibrated front-facing camera sensors (`monoCamera` when Automated Driving Toolbox and Computer Vision Toolbox are licensed, or a field-compatible struct in headless mode), supporting optional `imageSize` scaling, extrinsic overrides (`height`, `pitch`, `yaw`, `roll`, `sensorLocation`), `radialDistortion`, `sensorNoiseStd`, and `vignetteStrength`:

| Camera Profile | Focal Length (px) | Optical Center (px) | HFOV / VFOV | Radial Distortion `[k1, k2]` | Readout Noise Std | Vignette Strength | 40 m TL Height |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `default_fcw` | `[1260, 1100]` | `[360, 245]` | `28.50° / 24.62°` | `[0.00, 0.00]` | `0.000` | `0.00` | `28.88 px` |
| `ar0233_automotive` | `[1420, 1420]` | `[320, 240]` | `25.40° / 19.19°` | `[-0.12, 0.03]` | `0.008` | `0.15` | `37.28 px` |
| `wide_fov_urban` | `[340, 340]` | `[320, 240]` | `86.53° / 70.44°` | `[-0.18, 0.05]` | `0.006` | `0.25` | `8.93 px` |
| `long_range_tele` | `[1850, 1850]` | `[320, 240]` | `19.63° / 14.78°` | `[-0.04, 0.01]` | `0.004` | `0.08` | `48.56 px` |

- **Optical Distortion & Noise Modeling:** `createCustomCameraSensor` parameterizes `RadialDistortion` (`[k1, k2]`) on `cameraIntrinsics` / `.Intrinsics` alongside `sensorNoiseStd` and `vignetteStrength`. `SyntheticCameraRenderer.m` reads `cameraProfileMeta` from `cameraCfg` and applies radial optical vignetting around the principal point (`1 - min(0.85, vignetteStrength) * rNorm^2`, floored at `0.35`) plus deterministic Gaussian readout noise (`sigmaDN = 255 * sensorNoiseStd`, seeded per frame via `RandStream('mt19937ar', ...)`), while keeping `default_fcw` bit-for-bit identical to the `FCWDemoMonoCameraSensor.mat` baseline.

### Multi-Fidelity Vehicle Dynamics (`EgoVehiclePlant.m`)
`EgoVehiclePlant` and `stepEgoVehiclePlant(egoPose, accelCmd, steerCmd, dt, cfg)` support 3 selectable fidelity levels via `cfg.fidelity` (or `options.vehicleFidelity` in `runClosedLoopScenario` / `runDemo`), preserving `[x, y, z, yawDeg, speed, accel]` and outputting `[fidelity, vy, yawRateRad, slipAngleDeg, frontLoadN, rearLoadN]`:

1. **`kinematic`** *(default)*: Exact kinematic bicycle model (`wheelbase = 2.8 m`) with instantaneous actuator response and zero aero/rolling drag.
2. **`lagged_aero`**: Adds first-order powertrain/brake actuator lag (`tauAccel = 0.22 s`, `tauBrake = 0.14 s`), aerodynamic drag (`rho = 1.225 kg/m³`, `Cd = 0.30`, `frontalArea = 2.25 m²`, `mass = 1650 kg`), rolling resistance (`Crr = 0.012`), and optional `gradeDeg`.
3. **`dynamic_bicycle`**: RK4 sub-stepped (`dtSub <= 0.002 s`) 3-DOF planar dynamic bicycle (`mass = 1650 kg`, `Iz = 2850 kg·m²`, `lf = 1.32 m`, `lr = 1.48 m`, `cgHeight = 0.54 m`, `Cf = 75000 N/rad`, `Cr = 82000 N/rad`) with longitudinal weight transfer under acceleration/braking, Pacejka-like `tanh` lateral tire saturation, combined friction-circle longitudinal/lateral grip cap scaled by `roadFriction` (`mu`, default `0.90` dry or `0.62` wet on `weather_rain`), actuator lag, aero/rolling drag, and smooth low-speed blend (`v <= 0.5 m/s`).

Headless pure-plant verification metrics from [`results/advanced_comparison.json`](results/advanced_comparison.json) (`mode = "headless_plant_and_optics"`):

| Dynamics Case | Road Friction (`mu`) | `22 m/s` Braking Dist (`-6.0 m/s²`) | `25 m/s` `5 s` Coast Speed Drop | `18 m/s` `3.5°` Corner Peak `\|slip\|` | Max Front / Min Rear Load (`N`) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| `kinematic` | `0.90` | `40.34 m` | `0.00 m/s` | `0.00°` | `10,465.0 / 5,721.5` |
| `lagged_aero` | `0.90` | `41.64 m` | `1.28 m/s` | `0.00°` | `10,525.7 / 5,660.8` |
| `dynamic_bicycle` (Dry) | `0.90` | `41.66 m` | `1.33 m/s` | `1.94°` | `10,523.9 / 5,662.6` |
| `dynamic_bicycle` (Wet) | `0.62` | `44.74 m` | `1.33 m/s` | `2.84°` | `10,365.5 / 5,821.0` |

> **Headless vs. MATLAB Browser Scope:** `results/advanced_comparison.json` and `tests/testAdvancedModels.m` (`7/7` passing) were verified in headless `/MATLAB/bin/matlab -batch` mode without `Automated_Driving_Toolbox` or `Image_Toolbox`. Full closed-loop camera/dynamics comparisons (`results/fig4_advanced_comparison.png`) and the 19 toolbox-dependent tests in suites 1–4 require MATLAB Desktop/Browser with the listed toolboxes.

---

## Project Structure

- [`runDemo.m`](runDemo.m) — Interactive/headless 16:9 `'dashboard'`, `'3d'`, and `'2d'` simulation & AVI/MP4 exporter supporting `cameraProfile`, `vehicleFidelity`, and `roadFriction`.
- [`runVideoShowcase.m`](runVideoShowcase.m) — Showcase runner exporting 20 fps `'2d'`, `'3d'`, and `'dashboard'` AVI+MP4 videos and `fig1`..`fig4` PNGs.
- [`runProject.m`](runProject.m) — Top-level pipeline: builds `.slx` models, runs all 11 benchmark presets, and generates `results/` metrics and PNG figures.
- **Scene & Environment (`src/scene/`)**
  - [`createUSCityIntersectionScenario.m`](src/scene/createUSCityIntersectionScenario.m) — Builds `drivingScenario` + `sim3d_USCityBlock.jpg` map/spatial-reference configurations for all 11 presets, with `options.cameraProfile` support.
  - [`TrafficLightRig.m`](src/scene/TrafficLightRig.m) — 3D traffic light geometries (`hanging_vertical`, `hanging_horizontal`, `pole_vertical`, `multi_orientation`) and signal phase helpers.
  - [`TreeOccluder.m`](src/scene/TreeOccluder.m) — Roadside trunks and multi-lobe foliage canopies (`none`, `baseline`, `partial`, `heavy`).
  - [`WeatherModel.m`](src/scene/WeatherModel.m) — Atmospheric presets (`clear`, `rain`, `fog`, `glare`).
- **Sensors (`src/sensors/`)**
  - [`createCustomCameraSensor.m`](src/sensors/createCustomCameraSensor.m) — Calibrated camera profile factory (`default_fcw`, `ar0233_automotive`, `wide_fov_urban`, `long_range_tele`) with `monoCamera` or headless struct fallback.
  - [`SyntheticCameraRenderer.m`](src/sensors/SyntheticCameraRenderer.m) & [`renderCameraFrame.m`](src/sensors/renderCameraFrame.m) — 3D-to-2D projective pinhole (`480x640`) and fisheye camera renderer with US City Block ground texture, buildings, vehicles, lights, tree occlusion, weather effects, radial optical vignetting, and deterministic Gaussian readout noise.
  - [`MultiSensorSuite.m`](src/sensors/MultiSensorSuite.m) — Wraps `visionDetectionGenerator`, `drivingRadarDataGenerator`, and `lidarPointCloudGenerator` augmented with 3D traffic light and tree point clouds.
- **Perception & Fusion (`src/perception/`)**
  - [`detectTrafficLightState.m`](src/perception/detectTrafficLightState.m) — Pixel-only traffic light state (`0=Unknown, 1=Green, 2=Yellow, 3=Red`) and bounding-box detector with adaptive haze/glare normalization, CLAHE, HSV/LAB/opponent segmentation, dark-housing verification, fisheye fallback, and temporal hysteresis.
  - [`fuseIntersectionPerception.m`](src/perception/fuseIntersectionPerception.m) — Fuses vision + radar detections via `multiObjectTracker` (`initcvkf`/`initcvekf`) for lead-vehicle tracking, and projects camera rays into `pcsegdist`-clustered LiDAR point clouds for 3D traffic light and stop-line distance estimation.
- **Stateflow & Control (`src/stateflow/`, `src/control/`)**
  - [`buildTLNModels.m`](src/stateflow/buildTLNModels.m) — Programmatically builds `models/tln_closed_loop_sf.slx` with `TrafficLightController`, `EgoNegotiationPlanner`, and `Longitudinal Controller Stanley`.
  - [`stepTLNStateflow.m`](src/stateflow/stepTLNStateflow.m) — Discrete Stateflow-synchronized traffic light & ego negotiation step function.
  - [`LongitudinalNegotiationController.m`](src/control/LongitudinalNegotiationController.m) & [`stepLongitudinalController.m`](src/control/stepLongitudinalController.m) — MPC (`mpcmove`) + kinematic safety shield + Stanley lateral path tracker.
  - [`EgoVehiclePlant.m`](src/control/EgoVehiclePlant.m) & [`stepEgoVehiclePlant.m`](src/control/stepEgoVehiclePlant.m) — Multi-fidelity vehicle plant (`kinematic`, `lagged_aero`, and 3-DOF `dynamic_bicycle` with load transfer & wet/dry grip).
- **Unreal Engine Sim3D (`src/unreal/`)**
  - [`buildUnrealSim3DModel.m`](src/unreal/buildUnrealSim3DModel.m) — Builds `models/tln_unreal_sim3d.slx` targeting `US City Block` with weather configuration, `EgoVehicle3D`, `LeadVehicle3D`, `PinholeCamera3D`, `FisheyeCamera3D`, `Lidar3D`, dynamic traffic light actors, and Stateflow control.
  - [`runUnrealScene3D.m`](src/unreal/runUnrealScene3D.m) — Standalone `sim3d.World` runner with preset/`lightMode`/`treeLevel` rig & tree spawning and hardware Vulkan SM5 / GPU preflight check.
- **Evaluation & Tests (`src/eval/`, `tests/`)**
  - [`runClosedLoopScenario.m`](src/eval/runClosedLoopScenario.m), [`runBenchmarkSuite.m`](src/eval/runBenchmarkSuite.m), [`plotBenchmarkResults.m`](src/eval/plotBenchmarkResults.m), [`runAdvancedComparison.m`](src/eval/runAdvancedComparison.m)
  - [`runAllTests.m`](tests/runAllTests.m) — Executes all **26** `matlab.unittest` tests across 5 suites: `testSceneSensors` (5), `testPerceptionFusion` (5), `testStateflowControl` (5), `testClosedLoopIntegration` (4) *(verified in licensed MATLAB Browser)*, and [`testAdvancedModels.m`](tests/testAdvancedModels.m) (7) *(verified 7/7 passing in headless `-batch`)*.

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
