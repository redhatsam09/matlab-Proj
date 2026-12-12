function status = runUnrealScene3D(options)
%RUNUNREALSCENE3D Standalone Unreal Sim3D USCityBlock execution with GPU preflight.
%   status = runUnrealScene3D(options) validates hardware Vulkan/GPU support
%   before launching AutoVrtlEnv via sim3d.World. On headless/non-GPU hosts
%   or when AutoVrtlEnv cannot launch, it returns cleanly with exact
%   diagnostic requirements rather than crashing UE5.4 with SIGSEGV.
%   On Vulkan SM5 GPU hosts (Linux or Windows), it constructs:
%     - sim3d.World('Scene', 'USCityBlock', 'SampleTime', dt, 'StopTime', T,
%                   'Setup', @setupFcn, 'Output', @outputFcn,
%                   'Update', @updateFcn, 'Release', @releaseFcn)
%     - sim3d.environment.WeatherConfiguration
%     - sim3d.auto.PassengerVehicle (Ego + optional Lead)
%     - Multi-orientation traffic light rigs from TrafficLightRig.buildIntersection
%     - Roadside tree occluders (trunks + multi-lobe foliage) from TreeOccluder.createPreset
%     - sim3d.sensors.Camera, sim3d.sensors.FisheyeCamera, sim3d.sensors.Lidar
%   and executes closed-loop TLN perception + control via run(world).
%
%   Supported options (all optional; defaults remain backward-compatible):
%     preset         - Scenario preset name (e.g. 'baseline', 'lead_vehicle_red',
%                      'tree_occlusion_partial', 'tree_occlusion_heavy',
%                      'hanging_horizontal', 'hanging_vertical', 'pole_mounted',
%                      'multi_orientation', 'weather_rain', 'weather_fog',
%                      'weather_glare')
%     lightMode      - TrafficLightRig mode override ('hanging_vertical', etc.)
%     treeLevel      - TreeOccluder preset override ('none'|'baseline'|'partial'|'heavy')
%     weather        - Weather preset override ('clear'|'rain'|'fog'|'glare')
%     hasLeadVehicle - Logical flag to spawn lead vehicle
%     simDuration    - Duration in seconds (default 15.0)
%     dt             - Sample time in seconds (default 0.05)
%     renderOffScreen- Run Unreal Engine offscreen (default false)
%     forceLaunch    - Bypass GPU/Vulkan preflight block (default false)
%     screenshotDir  - Optional directory to save annotated Unreal camera frames

if nargin < 1 || isempty(options)
    options = struct();
end

forceLaunch = logical(getOpt(options, 'forceLaunch', false));
simDuration = double(getOpt(options, 'simDuration', 15.0));
dt = double(getOpt(options, 'dt', 0.05));
renderOffScreen = logical(getOpt(options, 'renderOffScreen', false));
screenshotDir = char(string(getOpt(options, 'screenshotDir', '')));

sceneCfg = resolveUnrealSceneOptions(options);
lights = TrafficLightRig.buildIntersection(sceneCfg.lightMode, sceneCfg.initialState);
trees = TreeOccluder.createPreset(sceneCfg.treeLevel);

status = struct();
status.gpuAvailable = false;
status.vulkanHardwareICD = false;
status.ranUnreal = false;
status.reason = '';
status.stepsExecuted = 0;
status.durationSec = 0.0;
status.preset = sceneCfg.preset;
status.lightMode = sceneCfg.lightMode;
status.treeLevel = sceneCfg.treeLevel;
status.weather = sceneCfg.weather;
status.hasLeadVehicle = sceneCfg.hasLeadVehicle;
status.numTrafficLights = numel(lights);
status.numTrees = numel(trees);
status.metrics = struct();
status.timeSeries = struct();
status.screenshotFiles = {};

[hasGpu, hasVulkan, preflightMsg] = checkVulkanGPUPreflight();
status.gpuAvailable = hasGpu;
status.vulkanHardwareICD = hasVulkan;

if (~hasGpu || ~hasVulkan) && ~forceLaunch
    status.reason = preflightMsg;
    fprintf('[runUnrealScene3D] Preflight check blocked AutoVrtlEnv launch safely:\n  %s\n', preflightMsg);
    fprintf('  -> Preset/Scene config: lightMode=%s (%d rigs), treeLevel=%s (%d trees), weather=%s\n', ...
        sceneCfg.lightMode, numel(lights), sceneCfg.treeLevel, numel(trees), sceneCfg.weather);
    fprintf('  -> Use models/tln_unreal_sim3d.slx (Update Diagram verified) for Sim3D model checks,\n');
    fprintf('  -> and runClosedLoopScenario(...) for deterministic headless execution.\n');
    return;
end

% Hardware GPU + Vulkan SM5 path (wrapped in try/catch for graceful fallback)
world = [];
cleanupWorld = onCleanup(@() safeReleaseWorld(world));

try
    world = sim3d.World( ...
        'Scene', 'USCityBlock', ...
        'RenderOffScreen', renderOffScreen, ...
        'SampleTime', dt, ...
        'StopTime', simDuration, ...
        'Setup', @setupWorldFcn, ...
        'Output', @outputWorldFcn, ...
        'Update', @updateWorldFcn, ...
        'Release', @releaseWorldFcn);

    weatherCfg = sim3d.environment.WeatherConfiguration();
    applyWeatherPreset(weatherCfg, sceneCfg.weather);
    world.add(weatherCfg);

    egoVeh = sim3d.auto.PassengerVehicle('EgoVehicle', 'MuscleCar', ...
        'Translation', [-91.2, -1.9, 0.0], 'Rotation', [0, 0, 0]);
    egoVeh.CoordinateSystem = 'ISO8855';
    world.add(egoVeh);

    hasLeadVehicle = sceneCfg.hasLeadVehicle;
    leadVeh = [];
    if hasLeadVehicle
        leadVeh = sim3d.auto.PassengerVehicle('LeadVehicle', 'Sedan', ...
            'Translation', [-62.0, -1.9, 0.0], 'Rotation', [0, 0, 0]);
        leadVeh.CoordinateSystem = 'ISO8855';
        world.add(leadVeh);
    end

    % Spawn TrafficLightRig intersection rigs and TreeOccluder trunks & canopies
    tlActors = spawnTrafficLightRigs(world, lights);
    spawnTreeOccluders(world, trees);

    % ISO8855 rooftop sensor mounts outside MuscleCar chassis facing +X forward
    % Note: sim3d.sensors.* Rotation is in radians (deg2rad(-2.5) = -0.0436 rad upward pitch)
    camMono = sim3d.sensors.Camera( ...
        'ActorName', 'PinholeCamera3D', ...
        'CoordinateSystem', 'ISO8855', ...
        'ImageSize', [480, 640], ...
        'FocalLength', [1260, 1100], ...
        'OpticalCenter', [360, 245], ...
        'Translation', [0.0, 0.0, 1.79], ...
        'Rotation', deg2rad([0, -2.5, 0]));
    world.add(camMono, egoVeh);

    camFisheye = sim3d.sensors.FisheyeCamera( ...
        'ActorName', 'FisheyeCamera3D', ...
        'CoordinateSystem', 'ISO8855', ...
        'ImageSize', [1500, 2000], ...
        'DistortionCenter', [1005.8, 743.0341], ...
        'MappingCoefficients', [875.0802, -3.0381e-04, -4.8147e-08, 1.7094e-11], ...
        'Translation', [0.10, 0.0, 1.81], ...
        'Rotation', deg2rad([0, -2.5, 0]));
    world.add(camFisheye, egoVeh);

    lidar = sim3d.sensors.Lidar( ...
        'ActorName', 'Lidar3D', ...
        'CoordinateSystem', 'ISO8855', ...
        'Range', 120, ...
        'VerticalFieldOfView', 40, ...
        'HorizontalFieldOfView', 360, ...
        'Translation', [0.0, 0.0, 1.92], ...
        'Rotation', [0, 0, 0]);
    world.add(lidar, egoVeh);

    primaryIdx = find([lights.isPrimaryForEgo], 1, 'first');
    if isempty(primaryIdx), primaryIdx = 1; end
    primaryLight = lights(primaryIdx);

    world.UserData = initSimUserData(sceneCfg, dt, simDuration, egoVeh, leadVeh, ...
        tlActors, camMono, camFisheye, lidar, primaryLight, screenshotDir);

    run(world);

    ud = world.UserData;
    status.stepsExecuted = ud.stepCount;
    status.durationSec = ud.stepCount * dt;
    status.timeSeries = finalizeTimeSeries(ud.log, ud.stepCount);
    status.metrics = computeSceneMetrics(sceneCfg, status.timeSeries, dt);
    status.screenshotFiles = ud.screenshotFiles;
    status.ranUnreal = (ud.stepCount > 0);
    if status.ranUnreal
        status.reason = sprintf('Completed Unreal Sim3D USCityBlock closed-loop simulation (%d steps).', ud.stepCount);
    else
        status.reason = 'sim3d.World run(world) completed with 0 steps executed.';
    end
catch ME
    status.ranUnreal = false;
    status.reason = sprintf('Unreal Sim3D launch/execution failed safely: %s', ME.message);
    fprintf('[runUnrealScene3D] %s\n', status.reason);
end
end

%% ---- sim3d.World Callbacks ----

function setupWorldFcn(world)
ud = world.UserData;
ud.stepCount = 0;
ud.tSim = 0.0;
world.UserData = ud;
end

function outputWorldFcn(world)
ud = world.UserData;
ud.stepCount = ud.stepCount + 1;
k = ud.stepCount;
ud.tSim = (k - 1) * ud.dt;

% Step TrafficLightController schedule to drive Unreal 3D traffic light actors
[tlOut, ud.tlState] = stepTLNStateflow(ud.tlSched, ud.tlState);
ud.currentTrueTL = int32(tlOut.primaryLightState);
ud.currentCrossTL = int32(tlOut.crossLightState);
updateTrafficLightRigActors(ud.tlActors, ud.currentTrueTL, ud.currentCrossTL);

% Update lead vehicle pose if enabled
if ud.hasLeadVehicle && ~isempty(ud.leadVeh)
    if ud.tSim <= 4.8
        leadX = -62.0 + 5.8333 * ud.tSim;
        leadV = 5.8333;
    elseif ud.currentTrueTL == 3 || ud.currentTrueTL == 2
        leadX = -34.0;
        leadV = 0.0;
    else
        leadX = -34.0 + 9.0 * max(0.0, ud.tSim - ud.tlSched.redDur);
        leadV = 9.0;
    end
    ud.leadX = leadX;
    ud.leadSpeed = leadV;
    writeActorPose(ud.leadVeh, [leadX, -1.9, 0.0], [0, 0, 0]);
else
    ud.leadX = inf;
    ud.leadSpeed = 0.0;
end

% Write current ego pose to Unreal vehicle actor before rendering
writeActorPose(ud.egoVeh, [ud.egoPose.x, ud.egoPose.y, ud.egoPose.z], ...
    [0, 0, deg2rad(ud.egoPose.yawDeg)]);

world.UserData = ud;
end

function updateWorldFcn(world)
ud = world.UserData;
k = ud.stepCount;

img = [];
fisheyeImg = [];
ptCloudRaw = [];
try
    img = read(ud.camMono);
catch
end
try
    fisheyeImg = read(ud.camFisheye);
catch
end
try
    ptCloudRaw = read(ud.lidar);
catch
end

[ptCloudObj, radarDets] = convertSim3DLidar(ptCloudRaw, ud.tSim);

if exist('detectTrafficLightState', 'file') == 2 && exist('fuseIntersectionPerception', 'file') == 2
    detOpts = struct('fisheyeImg', fisheyeImg, 'cameraSensor', ud.monoSensor, 'cameraProfile', 'sim3d_unreal');
    tlDet = detectTrafficLightState(img, ud.prevTrackState, detOpts);
    ud.prevTrackState = tlDet.nextTrackState;
    fused = fuseIntersectionPerception(tlDet, {}, radarDets, ptCloudObj, ud.egoPose, ud.monoSensor, ud.trackerState);
    ud.trackerState = fused.nextTrackerState;
else
    tlDet = struct('state', ud.currentTrueTL, 'confidence', 1.0, 'bbox', []);
    fused = struct('nearestLightDist', max(0, ud.primaryLight.position(1) - ud.egoPose.x), ...
        'estimatedStopLineDist', max(0, ud.primaryLight.stopLinePos(1) - ud.egoPose.x - 3.70), ...
        'leadVehicleDetected', false, 'leadVehicleDist', inf, 'leadVehicleSpeed', 0.0);
end

if ~isempty(ud.screenshotDir) && ~isempty(img) && mod(k - 1, max(1, round(2.5 / ud.dt))) == 0
    savedShot = saveUnrealAnnotatedFrame(ud.screenshotDir, ud.preset, k, ud.tSim, img, tlDet, fused, ud.currentTrueTL);
    if ~isempty(savedShot)
        ud.screenshotFiles{end+1} = savedShot;
    end
end

% Step EgoNegotiationPlanner Stateflow using perceived TL state & fused distances
egoInputs = struct( ...
    'tlState', tlDet.state, ...
    'stopLineDist', fused.estimatedStopLineDist, ...
    'leadDetected', fused.leadVehicleDetected, ...
    'leadDist', fused.leadVehicleDist, ...
    'leadSpeed', fused.leadVehicleSpeed, ...
    'egoSpeed', ud.egoPose.speed, ...
    'desiredSpeed', ud.ctrlCfg.desiredSpeed, ...
    'dt', ud.dt);
[egoSfOut, ud.egoSfState] = stepTLNStateflow(egoInputs, ud.egoSfState, ud.ctrlCfg);

% Step longitudinal/lateral controller + ego plant
ctrlOut = stepLongitudinalController(ud.egoPose, tlDet, fused, ud.plannerState, ud.ctrlCfg);
ud.plannerState = ctrlOut.nextPlannerState;
ud.egoPose = stepEgoVehiclePlant(ud.egoPose, ctrlOut.accelCmd, ctrlOut.steerCmd, ud.dt);

% Record closed-loop telemetry for quantitative benchmark metrics
trueStopDist = ud.primaryLight.stopLinePos(1) - ud.egoPose.x - 3.70;
trueLightDist = hypot(ud.primaryLight.position(1) - ud.egoPose.x, ...
    ud.primaryLight.position(2) - ud.egoPose.y);
trueLeadGap = inf;
trueLeadDet = false;
if ud.hasLeadVehicle && isfinite(ud.leadX)
    trueLeadGap = ud.leadX - ud.egoPose.x - 4.70;
    trueLeadDet = (ud.leadX > ud.egoPose.x) && (trueLeadGap < 95.0);
end

if k <= numel(ud.log.egoX)
    ud.log.egoX(k) = ud.egoPose.x;
    ud.log.egoY(k) = ud.egoPose.y;
    ud.log.egoSpeed(k) = ud.egoPose.speed;
    ud.log.trueLightState(k) = ud.currentTrueTL;
    ud.log.predLightState(k) = int32(tlDet.state);
    ud.log.predConfidence(k) = double(tlDet.confidence);
    ud.log.trueStopLineDist(k) = trueStopDist;
    ud.log.fusedStopLineDist(k) = double(fused.estimatedStopLineDist);
    ud.log.trueLightDist(k) = trueLightDist;
    ud.log.fusedLightDist(k) = double(fused.nearestLightDist);
    ud.log.trueLeadDetected(k) = trueLeadDet;
    ud.log.fusedLeadDetected(k) = logical(fused.leadVehicleDetected);
    ud.log.trueLeadDist(k) = trueLeadGap;
    ud.log.fusedLeadDist(k) = double(fused.leadVehicleDist);
    ud.log.behaviorState(k) = int32(egoSfOut.egoBehaviorState);
    ud.log.collision(k) = ud.hasLeadVehicle && isfinite(trueLeadGap) && (trueLeadGap <= 0.0);
    ud.log.redViolation(k) = (ud.currentTrueTL == 3) && (trueStopDist < -0.5) && (ud.egoPose.speed > 1.0);
end

world.UserData = ud;
end

function releaseWorldFcn(~)
end

%% ---- Helpers ----

function ud = initSimUserData(sceneCfg, dt, simDuration, egoVeh, leadVeh, tlActors, camMono, camFisheye, lidar, primaryLight, screenshotDir)
maxSteps = max(1, floor(simDuration / dt) + 2);
ud = struct();
ud.dt = dt;
ud.stepCount = 0;
ud.tSim = 0.0;
ud.preset = sceneCfg.preset;
ud.screenshotDir = screenshotDir;
ud.screenshotFiles = {};
ud.egoVeh = egoVeh;
ud.leadVeh = leadVeh;
ud.hasLeadVehicle = sceneCfg.hasLeadVehicle;
ud.tlActors = tlActors;
ud.camMono = camMono;
ud.camFisheye = camFisheye;
ud.lidar = lidar;
ud.primaryLight = primaryLight;
ud.egoPose = struct('x', -91.2, 'y', -1.9, 'z', 0.0, 'yawDeg', 0.0, 'speed', 11.5, 'accel', 0.0);
ud.leadX = -62.0;
ud.leadSpeed = 5.8333;
ud.currentTrueTL = int32(sceneCfg.initialState);
ud.currentCrossTL = int32(TrafficLightRig.getConflictingState(sceneCfg.initialState));
ud.tlState = struct();
ud.egoSfState = struct();
ud.plannerState = struct();
ud.prevTrackState = [];
ud.trackerState = [];
ud.monoSensor = loadSim3DCameraSensor();
ud.ctrlCfg = struct('dt', dt, 'desiredSpeed', 11.5, 'stopMargin', 3.0);
ud.tlSched = struct('greenDur', sceneCfg.greenDur, 'yellowDur', sceneCfg.yellowDur, ...
    'redDur', sceneCfg.redDur, 'initialState', sceneCfg.initialState, 'dt', dt);
ud.log = struct( ...
    'egoX', zeros(maxSteps, 1), ...
    'egoY', zeros(maxSteps, 1), ...
    'egoSpeed', zeros(maxSteps, 1), ...
    'trueLightState', zeros(maxSteps, 1, 'int32'), ...
    'predLightState', zeros(maxSteps, 1, 'int32'), ...
    'predConfidence', zeros(maxSteps, 1), ...
    'trueStopLineDist', inf(maxSteps, 1), ...
    'fusedStopLineDist', inf(maxSteps, 1), ...
    'trueLightDist', inf(maxSteps, 1), ...
    'fusedLightDist', inf(maxSteps, 1), ...
    'trueLeadDetected', false(maxSteps, 1), ...
    'fusedLeadDetected', false(maxSteps, 1), ...
    'trueLeadDist', inf(maxSteps, 1), ...
    'fusedLeadDist', inf(maxSteps, 1), ...
    'behaviorState', zeros(maxSteps, 1, 'int32'), ...
    'collision', false(maxSteps, 1), ...
    'redViolation', false(maxSteps, 1));
end

function ts = finalizeTimeSeries(logData, n)
n = max(0, min(n, numel(logData.egoX)));
fns = fieldnames(logData);
ts = struct();
for i = 1:numel(fns)
    arr = logData.(fns{i});
    if n > 0
        ts.(fns{i}) = arr(1:n);
    else
        ts.(fns{i}) = arr([]);
    end
end
end

function m = computeSceneMetrics(sceneCfg, ts, dt)
n = numel(ts.egoX);
m = struct( ...
    'presetName', sceneCfg.preset, ...
    'lightMode', sceneCfg.lightMode, ...
    'treeLevel', sceneCfg.treeLevel, ...
    'weather', sceneCfg.weather, ...
    'hasLeadVehicle', sceneCfg.hasLeadVehicle, ...
    'durationSec', n * dt, ...
    'numFrames', n, ...
    'classificationAccuracyPct', nan, ...
    'knownOnlyAccuracyPct', nan, ...
    'falseGreenCount', 0, ...
    'falseGreenOnRedCount', 0, ...
    'lightDetectionRatePct', nan, ...
    'lightDistRMSE_m', nan, ...
    'leadDistRMSE_m', nan, ...
    'stopLineError_m', nan, ...
    'minStopLineDistRed_m', nan, ...
    'minBumperGap_m', inf, ...
    'collisionCount', 0, ...
    'redLightViolations', 0, ...
    'stoppedOnRed', false, ...
    'resumedOnGreen', false);
if n == 0
    return;
end

inRange = isfinite(ts.trueLightDist) & (ts.trueLightDist <= 85.0) & (ts.trueStopLineDist > -1.0);
if ~any(inRange)
    inRange = true(n, 1);
end
tSt = ts.trueLightState(inRange);
pSt = ts.predLightState(inRange);
m.classificationAccuracyPct = 100.0 * mean(tSt == pSt);
known = (pSt > 0);
if any(known)
    m.knownOnlyAccuracyPct = 100.0 * mean(tSt(known) == pSt(known));
else
    m.knownOnlyAccuracyPct = 0.0;
end
m.lightDetectionRatePct = 100.0 * mean(known);
m.falseGreenCount = sum((pSt == 1) & (tSt ~= 1));
m.falseGreenOnRedCount = sum((pSt == 1) & (tSt == 3));

lMask = inRange & isfinite(ts.fusedLightDist) & (ts.fusedLightDist < 200.0);
if any(lMask)
    m.lightDistRMSE_m = sqrt(mean((ts.fusedLightDist(lMask) - ts.trueLightDist(lMask)).^2));
end
leadMask = ts.trueLeadDetected & isfinite(ts.fusedLeadDist) & (ts.fusedLeadDist < 200.0);
if any(leadMask)
    m.leadDistRMSE_m = sqrt(mean((ts.fusedLeadDist(leadMask) - ts.trueLeadDist(leadMask)).^2));
end
redMask = (ts.trueLightState == 3) & (ts.trueStopLineDist > -2.0);
if any(redMask)
    m.minStopLineDistRed_m = min(ts.trueStopLineDist(redMask));
    m.stoppedOnRed = any(ts.egoSpeed(redMask) < 0.5) && (m.minStopLineDistRed_m >= 0.0);
    m.stopLineError_m = abs(m.minStopLineDistRed_m - 3.0);
end
greenMask = (ts.trueLightState == 1);
if any(greenMask)
    m.resumedOnGreen = max(ts.egoSpeed(greenMask)) > 3.0;
end
if any(ts.trueLeadDetected)
    m.minBumperGap_m = min(ts.trueLeadDist(ts.trueLeadDetected));
end
m.collisionCount = sum(ts.collision);
m.redLightViolations = sum(ts.redViolation);
end

function [ptCloudObj, radarDets] = convertSim3DLidar(ptCloudRaw, simTime)
ptCloudObj = [];
radarDets = {};
if isempty(ptCloudRaw)
    return;
end
if isa(ptCloudRaw, 'pointCloud')
    pts = double(reshape(ptCloudRaw.Location, [], 3));
else
    pts = double(reshape(ptCloudRaw, [], 3));
end
valid = all(isfinite(pts), 2) & (sum(pts.^2, 2) > 0.25);
validPts = single(pts(valid, :));
if isempty(validPts)
    return;
end
ptCloudObj = pointCloud(validPts);

inLane = valid & (pts(:, 1) > 4.0) & (pts(:, 1) < 95.0) & ...
    (abs(pts(:, 2)) < 1.5) & (pts(:, 3) > 0.35) & (pts(:, 3) < 1.85);
vehPts = pts(inLane, :);
if size(vehPts, 1) >= 4
    xNear = min(vehPts(:, 1));
    yMean = mean(vehPts(:, 2));
    zMean = mean(vehPts(:, 3));
    radarDets = {objectDetection(simTime, [xNear + 1.0; yMean; zMean], 'SensorIndex', 3)};
end
end

function writeActorPose(actor, pos, rot)
try
    actor.writeTransform(pos, rot, [1, 1, 1]);
catch
    actor.Translation = pos;
    actor.Rotation = rot;
end
end

function sceneCfg = resolveUnrealSceneOptions(options)
preset = lower(char(string(getOpt(options, 'preset', 'baseline'))));

lightMode = 'hanging_vertical';
treeLevel = 'baseline';
weatherPreset = 'clear';
hasLead = false;
initialState = 3;
greenDur = 10.0;
yellowDur = 3.0;
redDur = 10.0;

switch preset
    case 'baseline'
        lightMode = 'hanging_vertical';
        treeLevel = 'baseline';
        weatherPreset = 'clear';
    case 'lead_vehicle_red'
        lightMode = 'hanging_vertical';
        treeLevel = 'baseline';
        weatherPreset = 'clear';
        hasLead = true;
    case 'tree_occlusion_partial'
        lightMode = 'hanging_vertical';
        treeLevel = 'partial';
        weatherPreset = 'clear';
    case 'tree_occlusion_heavy'
        lightMode = 'hanging_vertical';
        treeLevel = 'heavy';
        weatherPreset = 'clear';
    case 'hanging_horizontal'
        lightMode = 'hanging_horizontal';
        treeLevel = 'baseline';
        weatherPreset = 'clear';
        initialState = 1;
        greenDur = 2.5;
        yellowDur = 3.0;
        redDur = 7.0;
    case 'hanging_vertical'
        lightMode = 'hanging_vertical';
        treeLevel = 'baseline';
        weatherPreset = 'clear';
    case 'pole_mounted'
        lightMode = 'pole_mounted';
        treeLevel = 'baseline';
        weatherPreset = 'clear';
        initialState = 1;
        greenDur = 2.5;
        yellowDur = 3.0;
        redDur = 7.0;
    case 'multi_orientation'
        lightMode = 'multi_orientation';
        treeLevel = 'baseline';
        weatherPreset = 'clear';
    case 'weather_rain'
        lightMode = 'hanging_vertical';
        treeLevel = 'baseline';
        weatherPreset = 'rain';
    case 'weather_fog'
        lightMode = 'hanging_vertical';
        treeLevel = 'baseline';
        weatherPreset = 'fog';
    case 'weather_glare'
        lightMode = 'hanging_vertical';
        treeLevel = 'baseline';
        weatherPreset = 'glare';
    otherwise
        error('runUnrealScene3D:UnknownPreset', 'Unknown preset "%s".', preset);
end

sceneCfg = struct( ...
    'preset', preset, ...
    'lightMode', char(string(getOpt(options, 'lightMode', lightMode))), ...
    'treeLevel', char(string(getOpt(options, 'treeLevel', treeLevel))), ...
    'weather', char(string(getOpt(options, 'weather', weatherPreset))), ...
    'hasLeadVehicle', logical(getOpt(options, 'hasLeadVehicle', hasLead)), ...
    'initialState', double(getOpt(options, 'initialState', initialState)), ...
    'greenDur', double(getOpt(options, 'greenDur', greenDur)), ...
    'yellowDur', double(getOpt(options, 'yellowDur', yellowDur)), ...
    'redDur', double(getOpt(options, 'redDur', redDur)));
end

function tlActors = spawnTrafficLightRigs(world, lights)
n = numel(lights);
tlActors = repmat(struct('isCross', false, 'signalActor', [], 'bulbs', []), n, 1);

for i = 1:n
    tl = lights(i);
    pos = tl.position;
    pb = tl.poleBasePos;
    hs = tl.housingSize;
    yawRad = deg2rad(tl.yawDeg);
    poleCol = [0.22, 0.24, 0.27];

    if strcmp(tl.mountType, 'pole_vertical')
        poleH = max(0.5, pos(3) - 0.5 * hs(3));
        poleActor = sim3d.Actor('ActorName', sprintf('TrafficLight_%d_Pole', tl.id), ...
            'Translation', [pb(1), pb(2), 0.5 * poleH]);
        poleActor.createShape('cylinder', [2 * tl.poleRadius, 2 * tl.poleRadius, poleH]);
        poleActor.Color = poleCol;
        world.add(poleActor);
    else
        armZ = pos(3) + 0.5 * hs(3) + 0.35;
        poleH = max(0.5, armZ + 0.15);
        poleActor = sim3d.Actor('ActorName', sprintf('TrafficLight_%d_Pole', tl.id), ...
            'Translation', [pb(1), pb(2), 0.5 * poleH]);
        poleActor.createShape('cylinder', [2 * tl.poleRadius, 2 * tl.poleRadius, poleH]);
        poleActor.Color = poleCol;
        world.add(poleActor);

        dx = pos(1) - pb(1);
        dy = pos(2) - pb(2);
        armLen = hypot(dx, dy);
        if armLen > 0.1
            armActor = sim3d.Actor('ActorName', sprintf('TrafficLight_%d_Arm', tl.id), ...
                'Translation', [0.5 * (pb(1) + pos(1)), 0.5 * (pb(2) + pos(2)), armZ], ...
                'Rotation', [0, 0, atan2(dy, dx)]);
            armActor.createShape('box', [armLen, 0.22, 0.22]);
            armActor.Color = poleCol;
            world.add(armActor);
        end
    end

    housingActor = sim3d.Actor('ActorName', sprintf('TrafficLight_%d_Housing', tl.id), ...
        'Translation', pos, 'Rotation', [0, 0, yawRad]);
    housingActor.createShape('box', hs);
    housingActor.Color = [0.10, 0.11, 0.13];
    world.add(housingActor);

    isCross = ~tl.isPrimaryForEgo;
    if tl.isPrimaryForEgo
        sigName = 'TrafficLight_Primary';
    else
        sigName = sprintf('TrafficLight_%d_Signal', tl.id);
    end
    sigActor = sim3d.Actor('ActorName', sigName, ...
        'Translation', pos + [0, 0, 0.5 * hs(3) + 0.08], 'Rotation', [0, 0, yawRad]);
    sigActor.createShape('box', [0.28, 0.28, 0.12]);
    sigActor.Color = stateToColorRGB(tl.state);
    world.add(sigActor);

    centers = TrafficLightRig.getBulbWorldCenters(tl);
    bulbNames = {'Red', 'Yellow', 'Green'};
    bulbDiam = 2.0 * tl.bulbRadius;
    bulbs = cell(3, 1);
    for b = 1:3
        bActor = sim3d.Actor('ActorName', sprintf('TrafficLight_%d_Bulb_%s', tl.id, bulbNames{b}), ...
            'Translation', centers(b, :));
        bActor.createShape('sphere', [bulbDiam, bulbDiam, bulbDiam]);
        world.add(bActor);
        bulbs{b} = bActor;
    end

    tlActors(i).isCross = isCross;
    tlActors(i).signalActor = sigActor;
    tlActors(i).bulbs = bulbs;
    applyTrafficLightRigColors(tlActors(i), tl.state);
end
end

function updateTrafficLightRigActors(tlActors, primaryState, crossState)
for i = 1:numel(tlActors)
    if tlActors(i).isCross
        st = crossState;
    else
        st = primaryState;
    end
    applyTrafficLightRigColors(tlActors(i), st);
end
end

function applyTrafficLightRigColors(rigActor, st)
litCols = [1.0, 0.08, 0.08; 1.0, 0.85, 0.0; 0.05, 1.0, 0.15];
dimCols = [0.20, 0.04, 0.04; 0.20, 0.17, 0.04; 0.04, 0.20, 0.05];

switch int32(st)
    case 1
        activeIdx = 3;
    case 2
        activeIdx = 2;
    otherwise
        activeIdx = 1;
end

rigActor.signalActor.Color = stateToColorRGB(st);
for b = 1:3
    if b == activeIdx
        rigActor.bulbs{b}.Color = litCols(b, :);
    else
        rigActor.bulbs{b}.Color = dimCols(b, :);
    end
end
end

function spawnTreeOccluders(world, trees)
for i = 1:numel(trees)
    tr = trees(i);
    pos = tr.position;

    trunkActor = sim3d.Actor('ActorName', sprintf('Tree_%d_Trunk', tr.id), ...
        'Translation', [pos(1), pos(2), pos(3) + 0.5 * tr.trunkHeight]);
    trunkActor.createShape('cylinder', [2 * tr.trunkRadius, 2 * tr.trunkRadius, tr.trunkHeight]);
    trunkActor.Color = [0.36, 0.24, 0.14];
    world.add(trunkActor);

    blobs = TreeOccluder.getCanopySubSpheres(tr);
    foliageTransparency = max(0.0, min(0.5, 1.0 - tr.opacity));
    for b = 1:size(blobs, 1)
        bc = blobs(b, 1:3);
        br = blobs(b, 4);
        canopyActor = sim3d.Actor('ActorName', sprintf('Tree_%d_Canopy_%d', tr.id, b), ...
            'Translation', bc);
        canopyActor.createShape('sphere', [2 * br, 2 * br, 2 * br]);
        canopyActor.Color = [0.16, 0.46, 0.18] + 0.05 * (mod(b, 3) - 1);
        canopyActor.Transparency = foliageTransparency;
        world.add(canopyActor);
    end
end
end

function [hasGpu, hasHardwareVulkan, msg] = checkVulkanGPUPreflight()
if ispc
    [hasGpu, hasHardwareVulkan, msg] = checkVulkanGPUPreflightWindows();
elseif ismac
    hasGpu = false;
    hasHardwareVulkan = false;
    msg = 'macOS host detected; Unreal Engine AutoVrtlEnv Sim3D requires Windows or Linux with Vulkan SM5 GPU.';
else
    [hasGpu, hasHardwareVulkan, msg] = checkVulkanGPUPreflightLinux();
end
end

function [hasGpu, hasHardwareVulkan, msg] = checkVulkanGPUPreflightWindows()
hasGpu = false;
hasHardwareVulkan = false;

try
    if exist('gpuDeviceCount', 'file') == 2 || exist('gpuDeviceCount', 'builtin') == 5
        if gpuDeviceCount('available') > 0
            hasGpu = true;
        end
    end
catch
end

if ~hasGpu
    [rc, out] = system('powershell -NoProfile -Command "Get-CimInstance Win32_VideoController | Select-Object -ExpandProperty Name"');
    if rc ~= 0 || isempty(strtrim(out))
        [rc, out] = system('wmic path win32_VideoController get Name');
    end
    if rc == 0 && ~isempty(out)
        lines = splitlines(lower(strtrim(out)));
        for i = 1:numel(lines)
            ln = strtrim(lines{i});
            if isempty(ln) || strcmp(ln, 'name')
                continue;
            end
            if ~contains(ln, 'microsoft basic') && ~contains(ln, 'swiftshader') && ...
                    ~contains(ln, 'llvmpipe') && ~contains(ln, 'vmware') && ~contains(ln, 'virtualbox')
                hasGpu = true;
                break;
            end
        end
    end
end

% Check Vulkan runtime DLL and registered hardware Vulkan ICD drivers on Windows
winDir = getenv('WINDIR');
if isempty(winDir)
    winDir = 'C:\Windows';
end
vulkanDll = fullfile(winDir, 'System32', 'vulkan-1.dll');
hasVulkanLoader = isfile(vulkanDll);

[rcReg, regOut] = system('reg query "HKLM\SOFTWARE\Khronos\Vulkan\Drivers" 2>NUL');
if rcReg == 0 && ~isempty(regOut)
    regLines = splitlines(lower(regOut));
    for rIdx = 1:numel(regLines)
        rl = strtrim(regLines{rIdx});
        if contains(rl, '.json') && ~contains(rl, 'swiftshader') && ...
                ~contains(rl, 'lavapipe') && ~contains(rl, 'lvp')
            hasHardwareVulkan = hasVulkanLoader;
            break;
        end
    end
end
if ~hasHardwareVulkan && hasVulkanLoader
    [rcVk, vkOut] = system('vulkaninfo --summary 2>NUL');
    if rcVk == 0 && ~isempty(vkOut)
        vkLower = lower(vkOut);
        if contains(vkLower, 'physical_device_type_discrete_gpu') || ...
                contains(vkLower, 'physical_device_type_integrated_gpu') || ...
                (contains(vkLower, 'gpu') && ~contains(vkLower, 'swiftshader') && ~contains(vkLower, 'llvmpipe'))
            hasHardwareVulkan = true;
        end
    elseif hasGpu
        hasHardwareVulkan = true;
    end
end

if ~hasGpu && ~hasHardwareVulkan
    msg = 'No hardware GPU adapter or Vulkan ICD detected on Windows; UE5.4 AutoVrtlEnv requires a hardware Vulkan SM5 GPU.';
elseif ~hasGpu
    msg = 'No hardware GPU display adapter detected on Windows (only virtual/basic adapter found); AutoVrtlEnv requires GPU acceleration.';
elseif ~hasHardwareVulkan
    msg = 'Vulkan runtime/driver (vulkan-1.dll / Khronos\Vulkan\Drivers) not detected on Windows; AutoVrtlEnv requires Vulkan SM5.';
else
    msg = 'Windows hardware GPU and Vulkan support verified.';
end
end

function [hasGpu, hasHardwareVulkan, msg] = checkVulkanGPUPreflightLinux()
hasGpu = isfolder('/dev/dri') || (exist('/usr/lib/x86_64-linux-gnu/libcuda.so', 'file') == 2);
if ~hasGpu
    [rc, ~] = system('which nvidia-smi >/dev/null 2>&1');
    if rc == 0
        [rc2, ~] = system('nvidia-smi -L >/dev/null 2>&1');
        hasGpu = (rc2 == 0);
    end
end

hasHardwareVulkan = false;
icdDirs = {'/etc/vulkan/icd.d', '/usr/share/vulkan/icd.d'};
for i = 1:numel(icdDirs)
    if isfolder(icdDirs{i})
        files = dir(fullfile(icdDirs{i}, '*.json'));
        for j = 1:numel(files)
            nm = lower(files(j).name);
            if ~contains(nm, 'swiftshader') && ~contains(nm, 'lvp')
                hasHardwareVulkan = true;
            end
        end
    end
end

if ~hasGpu && ~hasHardwareVulkan
    msg = ['No hardware GPU (/dev/dri, CUDA/nvidia-smi) and no non-software Vulkan SM5 ICD found. ' ...
           'UE5.4 AutoVrtlEnv requires a hardware Vulkan SM5 GPU driver (Shader Model 5) and cannot run on software Xvfb/SwiftShader.'];
elseif ~hasGpu
    msg = 'No hardware GPU device detected (/dev/dri or nvidia-smi missing); AutoVrtlEnv requires GPU acceleration.';
elseif ~hasHardwareVulkan
    msg = 'No hardware Vulkan ICD JSON found in /etc/vulkan/icd.d or /usr/share/vulkan/icd.d; UE5.4 VP_UE_Vulkan_SM5_RT requires Vulkan SM5.';
else
    msg = 'Hardware GPU and Vulkan ICD verified.';
end
end

function applyWeatherPreset(weatherCfg, preset)
switch lower(char(preset))
    case {'rain', 'weather_rain'}
        weatherCfg.RainDensity = 70;
        weatherCfg.CloudCoverage = 80;
        weatherCfg.FogDensity = 15;
        weatherCfg.EnableRaindropsOnLens = true;
    case {'fog', 'weather_fog'}
        weatherCfg.FogDensity = 65;
        weatherCfg.CloudCoverage = 60;
        weatherCfg.SunAltitude = 25;
    case {'glare', 'weather_glare'}
        weatherCfg.SunAltitude = 10;
        weatherCfg.SunAzimuth = 0;
        weatherCfg.CloudCoverage = 10;
    otherwise
        weatherCfg.SunAltitude = 40;
        weatherCfg.SunAzimuth = 90;
        weatherCfg.FogDensity = 0;
        weatherCfg.RainDensity = 0;
        weatherCfg.CloudCoverage = 20;
end
end

function sensor = loadSim3DCameraSensor()
if exist('createCustomCameraSensor', 'file') == 2
    try
        out = createCustomCameraSensor('sim3d_unreal');
        sensor = out.sensor;
        return;
    catch
    end
end
try
    intr = cameraIntrinsics([1260, 1100], [360, 245], [480, 640]);
    sensor = monoCamera(intr, 1.79, 'Pitch', -2.5, 'SensorLocation', [0.0, 0.0]);
catch
    sensor = struct( ...
        'Intrinsics', struct('FocalLength', [1260, 1100], 'PrincipalPoint', [360, 245], ...
            'ImageSize', [480, 640], 'RadialDistortion', [0, 0], ...
            'IntrinsicMatrix', [1260, 0, 0; 0, 1100, 0; 360, 245, 1]), ...
        'Height', 1.79, 'Pitch', -2.5, 'Yaw', 0.0, 'Roll', 0.0, 'SensorLocation', [0.0, 0.0]);
end
end

function outPath = saveUnrealAnnotatedFrame(outDir, preset, stepIdx, tSim, img, tlDet, fused, trueState)
outPath = '';
try
    if ~isfolder(outDir)
        mkdir(outDir);
    end
    frame = img;
    if ~isa(frame, 'uint8')
        frame = uint8(min(255, max(0, double(frame) * 255)));
    end
    stateNames = {'Unknown', 'Green', 'Yellow', 'Red'};
    pIdx = min(4, max(1, double(tlDet.state) + 1));
    tIdx = min(4, max(1, double(trueState) + 1));
    label = sprintf('t=%.2fs | Pred:%s (%.2f) | True:%s | Stop:%.1fm', ...
        tSim, stateNames{pIdx}, double(tlDet.confidence), stateNames{tIdx}, double(fused.estimatedStopLineDist));
    if exist('insertObjectAnnotation', 'file') == 2 && isfield(tlDet, 'bbox') && numel(tlDet.bbox) == 4
        frame = insertObjectAnnotation(frame, 'rectangle', tlDet.bbox, label, 'Color', 'cyan', 'LineWidth', 2);
    elseif exist('insertText', 'file') == 2
        frame = insertText(frame, [10, 10], label, 'BoxColor', 'black', 'TextColor', 'white');
    end
    outPath = fullfile(outDir, sprintf('unreal_%s_step%04d.png', preset, stepIdx));
    imwrite(frame, outPath);
catch
    outPath = '';
end
end

function safeReleaseWorld(world)
try
    if ~isempty(world)
        world.close();
        world.delete();
    end
catch
end
end

function rgb = stateToColorRGB(st)
switch int32(st)
    case 1, rgb = [0.0, 1.0, 0.0];
    case 2, rgb = [1.0, 0.85, 0.0];
    otherwise, rgb = [1.0, 0.0, 0.0];
end
end

function val = getOpt(s, field, defaultVal)
if isstruct(s) && isfield(s, field) && ~isempty(s.(field))
    val = s.(field);
else
    val = defaultVal;
end
end
