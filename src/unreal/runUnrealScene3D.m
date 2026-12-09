function status = runUnrealScene3D(options)
%RUNUNREALSCENE3D Standalone Unreal Sim3D USCityBlock execution with GPU preflight.
%   status = runUnrealScene3D(options) validates hardware Vulkan/GPU support
%   before launching AutoVrtlEnv via sim3d.World. On headless/non-GPU hosts,
%   it returns cleanly with exact diagnostic requirements rather than
%   crashing UE5.4 with SIGSEGV. On Vulkan SM5 GPU hosts, it constructs:
%     - sim3d.World('Scene', sim3d.scene.USCityBlock())
%     - sim3d.environment.WeatherConfiguration
%     - sim3d.auto.PassengerVehicle (Ego + optional Lead)
%     - Multi-orientation traffic light rigs from TrafficLightRig.buildIntersection
%     - Roadside tree occluders (trunks + multi-lobe foliage) from TreeOccluder.createPreset
%     - sim3d.sensors.Camera, sim3d.sensors.FisheyeCamera, sim3d.sensors.Lidar
%   and executes closed-loop TLN control via stepTLNStateflow +
%   stepLongitudinalController + stepEgoVehiclePlant.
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
%     forceLaunch    - Bypass GPU/Vulkan preflight block (default false)

if nargin < 1 || isempty(options)
    options = struct();
end

forceLaunch = logical(getOpt(options, 'forceLaunch', false));
simDuration = double(getOpt(options, 'simDuration', 15.0));
dt = double(getOpt(options, 'dt', 0.05));

sceneCfg = resolveUnrealSceneOptions(options);
lights = TrafficLightRig.buildIntersection(sceneCfg.lightMode, 3);
trees = TreeOccluder.createPreset(sceneCfg.treeLevel);

status = struct();
status.gpuAvailable = false;
status.vulkanHardwareICD = false;
status.ranUnreal = false;
status.reason = '';
status.stepsExecuted = 0;
status.preset = sceneCfg.preset;
status.lightMode = sceneCfg.lightMode;
status.treeLevel = sceneCfg.treeLevel;
status.weather = sceneCfg.weather;
status.numTrafficLights = numel(lights);
status.numTrees = numel(trees);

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

% Hardware GPU + Vulkan SM5 path
world = [];
cleanupWorld = onCleanup(@() safeReleaseWorld(world));

sceneObj = sim3d.scene.USCityBlock();
world = sim3d.World('Scene', sceneObj);

weatherCfg = sim3d.environment.WeatherConfiguration();
applyWeatherPreset(weatherCfg, sceneCfg.weather);
world.add(weatherCfg);

egoVeh = sim3d.auto.PassengerVehicle('EgoVehicle', 'MuscleCar', ...
    'Translation', [-91.2, -1.9, 0.0], 'Rotation', [0, 0, 0]);
world.add(egoVeh);

hasLeadVehicle = sceneCfg.hasLeadVehicle;
leadVeh = [];
if hasLeadVehicle
    leadVeh = sim3d.auto.PassengerVehicle('LeadVehicle', 'Sedan', ...
        'Translation', [-62.0, -1.9, 0.0], 'Rotation', [0, 0, 0]);
    world.add(leadVeh);
end

% Spawn TrafficLightRig intersection rigs and TreeOccluder trunks & canopies
tlActors = spawnTrafficLightRigs(world, lights);
spawnTreeOccluders(world, trees);

camMono = sim3d.sensors.Camera(1, ...
    'ImageSize', [480, 640], ...
    'FocalLength', [1260, 1100], ...
    'OpticalCenter', [360, 245], ...
    'Translation', [1.4, 0, 1.45], ...
    'Rotation', [0, -1.25, 0]);
camMono.attachTo(egoVeh);

camFisheye = sim3d.sensors.FisheyeCamera(2, ...
    'ImageSize', [1500, 2000], ...
    'DistortionCenter', [1005.8, 743.0341], ...
    'MappingCoefficients', [875.0802, -3.0381e-04, -4.8147e-08, 1.7094e-11], ...
    'Translation', [1.4, 0, 1.45]);
camFisheye.attachTo(egoVeh);

lidar = sim3d.sensors.Lidar(3, ...
    'Range', 120, ...
    'VerticalFieldOfView', 40, ...
    'HorizontalFieldOfView', 360, ...
    'Translation', [0.2, 0, 1.8]);
lidar.attachTo(egoVeh);

world.start();

egoPose = struct('x', -91.2, 'y', -1.9, 'z', 0.0, 'yawDeg', 0.0, 'speed', 11.5, 'accel', 0.0);
sfState = struct();
plannerState = struct();
prevTrackState = [];
trackerState = [];
monoSensor = loadMonoSensorFallback();
ctrlCfg = struct('dt', dt, 'desiredSpeed', 11.5, 'stopMargin', 3.0);
tlSched = struct('greenDur', 10.0, 'yellowDur', 3.0, 'redDur', 10.0, 'initialState', 3, 'dt', dt);

numSteps = max(1, floor(simDuration / dt));
for k = 1:numSteps
    world.step();
    img = camMono.read();
    fisheyeImg = camFisheye.read();
    ptCloud = lidar.read();

    [sfOut, sfState] = stepTLNStateflow(tlSched, sfState);
    updateTrafficLightRigActors(tlActors, sfOut.primaryLightState, sfOut.crossLightState);

    if hasLeadVehicle && ~isempty(leadVeh)
        tSim = (k - 1) * dt;
        if tSim <= 4.8
            leadX = -62.0 + 5.8333 * tSim;
        elseif sfOut.primaryLightState == 3 || sfOut.primaryLightState == 2
            leadX = -34.0;
        else
            leadX = -34.0 + 9.0 * max(0.0, tSim - tlSched.redDur);
        end
        leadVeh.writeTransform([leadX, -1.9, 0.0], [0, 0, 0], [1, 1, 1]);
    end

    if exist('detectTrafficLightState', 'file') == 2 && exist('fuseIntersectionPerception', 'file') == 2
        tlDet = detectTrafficLightState(img, prevTrackState, struct('fisheyeImg', fisheyeImg));
        prevTrackState = tlDet.nextTrackState;
        fused = fuseIntersectionPerception(tlDet, [], [], ptCloud, egoPose, monoSensor, trackerState);
        trackerState = fused.nextTrackerState;
    else
        tlDet = struct('state', sfOut.primaryLightState, 'confidence', 1.0);
        fused = struct('estimatedStopLineDist', max(0, -31.2 - egoPose.x - 2.35), ...
            'leadVehicleDetected', false, 'leadVehicleDist', inf, 'leadVehicleSpeed', inf);
    end

    ctrlOut = stepLongitudinalController(egoPose, tlDet, fused, plannerState, ctrlCfg);
    plannerState = ctrlOut.nextPlannerState;
    egoPose = stepEgoVehiclePlant(egoPose, ctrlOut.accelCmd, ctrlOut.steerCmd, dt);

    egoVeh.writeTransform([egoPose.x, egoPose.y, egoPose.z], [0, 0, deg2rad(egoPose.yawDeg)], [1, 1, 1]);
    status.stepsExecuted = k;
end

status.ranUnreal = true;
status.reason = 'Completed Unreal Sim3D USCityBlock closed-loop simulation.';
end

%% ---- Helpers ----

function sceneCfg = resolveUnrealSceneOptions(options)
preset = lower(char(string(getOpt(options, 'preset', ''))));

lightMode = 'hanging_vertical';
treeLevel = 'baseline';
weatherPreset = 'clear';
hasLead = false;

if ~isempty(preset)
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
        case 'hanging_vertical'
            lightMode = 'hanging_vertical';
            treeLevel = 'baseline';
            weatherPreset = 'clear';
        case 'pole_mounted'
            lightMode = 'pole_mounted';
            treeLevel = 'baseline';
            weatherPreset = 'clear';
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
end

sceneCfg = struct( ...
    'preset', preset, ...
    'lightMode', char(string(getOpt(options, 'lightMode', lightMode))), ...
    'treeLevel', char(string(getOpt(options, 'treeLevel', treeLevel))), ...
    'weather', char(string(getOpt(options, 'weather', weatherPreset))), ...
    'hasLeadVehicle', logical(getOpt(options, 'hasLeadVehicle', hasLead)));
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

    % Support pole (and cantilever mast arm for overhead hanging mounts)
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

    % Oriented traffic signal housing
    housingActor = sim3d.Actor('ActorName', sprintf('TrafficLight_%d_Housing', tl.id), ...
        'Translation', pos, 'Rotation', [0, 0, yawRad]);
    housingActor.createShape('box', hs);
    housingActor.Color = [0.10, 0.11, 0.13];
    world.add(housingActor);

    % Dynamic signal beacon actor whose .Color directly tracks primary/cross state
    isCross = (tl.state ~= 3);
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

    % 3 glowing bulb actors [Red; Yellow; Green] on the front face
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

    % Cylindrical tree trunk
    trunkActor = sim3d.Actor('ActorName', sprintf('Tree_%d_Trunk', tr.id), ...
        'Translation', [pos(1), pos(2), pos(3) + 0.5 * tr.trunkHeight]);
    trunkActor.createShape('cylinder', [2 * tr.trunkRadius, 2 * tr.trunkRadius, tr.trunkHeight]);
    trunkActor.Color = [0.36, 0.24, 0.14];
    world.add(trunkActor);

    % Multi-lobe foliage canopy spheres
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
        weatherCfg.RainDensity = 0.7;
        weatherCfg.CloudCoverage = 0.8;
        weatherCfg.FogDensity = 0.15;
        weatherCfg.EnableRaindropsOnLens = true;
    case {'fog', 'weather_fog'}
        weatherCfg.FogDensity = 0.65;
        weatherCfg.CloudCoverage = 0.6;
        weatherCfg.SunAltitude = 25;
    case {'glare', 'weather_glare'}
        weatherCfg.SunAltitude = 10;
        weatherCfg.SunAzimuth = 0;
        weatherCfg.CloudCoverage = 0.1;
    otherwise
        weatherCfg.SunAltitude = 40;
        weatherCfg.SunAzimuth = 90;
        weatherCfg.FogDensity = 0.0;
        weatherCfg.RainDensity = 0.0;
        weatherCfg.CloudCoverage = 0.2;
end
end

function sensor = loadMonoSensorFallback()
p = '/MATLAB/toolbox/driving/core/drivingdata/FCWDemoMonoCameraSensor.mat';
if isfile(p)
    m = load(p);
    sensor = m.sensor;
else
    sensor = [];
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
