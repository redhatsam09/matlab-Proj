function status = runUnrealScene3D(options)
%RUNUNREALSCENE3D Standalone Unreal Sim3D USCityBlock execution with GPU preflight.
%   status = runUnrealScene3D(options) validates hardware Vulkan/GPU support
%   before launching AutoVrtlEnv via sim3d.World. On headless/non-GPU hosts,
%   it returns cleanly with exact diagnostic requirements rather than
%   crashing UE5.4 with SIGSEGV. On Vulkan SM5 GPU hosts, it constructs:
%     - sim3d.World('Scene', 'USCityBlock')
%     - sim3d.scene.USCityBlock
%     - sim3d.environment.WeatherConfiguration
%     - sim3d.auto.PassengerVehicle
%     - sim3d.sensors.Camera, sim3d.sensors.FisheyeCamera, sim3d.sensors.Lidar
%   and executes closed-loop TLN control via stepTLNStateflow +
%   stepLongitudinalController + stepEgoVehiclePlant.

if nargin < 1 || isempty(options)
    options = struct();
end

forceLaunch = logical(getOpt(options, 'forceLaunch', false));
weatherPreset = char(getOpt(options, 'weather', 'clear'));
simDuration = double(getOpt(options, 'simDuration', 15.0));
dt = double(getOpt(options, 'dt', 0.05));

status = struct();
status.gpuAvailable = false;
status.vulkanHardwareICD = false;
status.ranUnreal = false;
status.reason = '';
status.stepsExecuted = 0;

[hasGpu, hasVulkan, preflightMsg] = checkVulkanGPUPreflight();
status.gpuAvailable = hasGpu;
status.vulkanHardwareICD = hasVulkan;

if (~hasGpu || ~hasVulkan) && ~forceLaunch
    status.reason = preflightMsg;
    fprintf('[runUnrealScene3D] Preflight check blocked AutoVrtlEnv launch safely:\n  %s\n', preflightMsg);
    fprintf('  -> Use models/tln_unreal_sim3d.slx (Update Diagram verified) for Sim3D model checks,\n');
    fprintf('  -> and runClosedLoopScenario(...) for deterministic headless execution.\n');
    return;
end

% Hardware GPU + Vulkan SM5 path
world = [];
cleanupWorld = onCleanup(@() safeReleaseWorld(world)); %#ok<NASGU>

sceneObj = sim3d.scene.USCityBlock();
world = sim3d.World('Scene', sceneObj);

weatherCfg = sim3d.environment.WeatherConfiguration();
applyWeatherPreset(weatherCfg, weatherPreset);
world.add(weatherCfg);

egoVeh = sim3d.auto.PassengerVehicle('EgoVehicle', 'MuscleCar', ...
    'Translation', [-91.2, -1.9, 0.0], 'Rotation', [0, 0, 0]);
world.add(egoVeh);

hasLeadVehicle = logical(getOpt(options, 'hasLeadVehicle', false));
leadVeh = [];
if hasLeadVehicle
    leadVeh = sim3d.auto.PassengerVehicle('LeadVehicle', 'Sedan', ...
        'Translation', [-62.0, -1.9, 0.0], 'Rotation', [0, 0, 0]);
    world.add(leadVeh);
end

% Create primary & cross-street traffic light actors whose colors track Stateflow
tlPrimary = sim3d.Actor('ActorName', 'TrafficLight_Primary', ...
    'Translation', [-11.2, -1.9, 5.5]);
tlPrimary.createShape('box', [0.4, 1.2, 0.4]);
tlPrimary.Color = [1.0, 0.0, 0.0];
world.add(tlPrimary);

tlCross = sim3d.Actor('ActorName', 'TrafficLight_Cross', ...
    'Translation', [-20.6, 8.5, 5.5], 'Rotation', [0, 0, pi/2]);
tlCross.createShape('box', [0.4, 1.2, 0.4]);
tlCross.Color = [0.0, 1.0, 0.0];
world.add(tlCross);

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
    tlPrimary.Color = stateToColorRGB(sfOut.primaryLightState);
    tlCross.Color   = stateToColorRGB(sfOut.crossLightState);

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
    case 'rain'
        weatherCfg.RainDensity = 0.7;
        weatherCfg.CloudCoverage = 0.8;
        weatherCfg.FogDensity = 0.15;
        weatherCfg.EnableRaindropsOnLens = true;
    case 'fog'
        weatherCfg.FogDensity = 0.65;
        weatherCfg.CloudCoverage = 0.6;
        weatherCfg.SunAltitude = 25;
    case 'glare'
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
