function res = runClosedLoopScenario(presetName, options)
%RUNCLOSEDLOOPSCENARIO Execute full closed-loop TLN simulation for one scenario preset.
%   res = runClosedLoopScenario(presetName, options) runs timestep-by-timestep:
%   Stateflow TL phase -> drivingScenario advance -> SyntheticCameraRenderer +
%   MultiSensorSuite -> detectTrafficLightState -> fuseIntersectionPerception ->
%   LongitudinalNegotiationController (with Stateflow negotiation) -> EgoVehiclePlant.
%
%   Optional options fields:
%     UseStateflowModel / useStateflowModel - false (default, fast MATLAB Stateflow
%       equivalent for benchmark speed) or true (also executes tln_closed_loop_sf.slx
%       and records parity telemetry in res.stateflowModelParity).

if nargin < 1 || isempty(presetName)
    presetName = 'baseline';
end
if nargin < 2 || isempty(options)
    options = struct();
end

presetName = char(string(presetName));
verbose = getOpt(options, 'verbose', false);
saveFrames = getOpt(options, 'saveFrames', true);
useSimulinkTLSchedule = getOpt(options, 'useStateflowSchedule', true);
useStateflowModel = logical(getOpt(options, 'useStateflowModel', ...
    getOpt(options, 'UseStateflowModel', false)));
progressFcn = getOpt(options, 'progressFcn', []);
if ~isempty(progressFcn) && ~isa(progressFcn, 'function_handle')
    progressFcn = [];
end
cameraProfile = lower(strtrim(char(string(getOpt(options, 'cameraProfile', 'default_fcw')))));
vehicleFidelity = lower(strtrim(char(string(getOpt(options, 'vehicleFidelity', 'kinematic')))));
if isfield(options, 'roadFriction') && ~isempty(options.roadFriction) && isfinite(options.roadFriction)
    roadFriction = double(options.roadFriction);
elseif ~strcmp(vehicleFidelity, 'kinematic') && strcmpi(presetName, 'weather_rain')
    roadFriction = 0.62;
else
    roadFriction = 0.90;
end
plantCfg = struct('fidelity', vehicleFidelity, 'roadFriction', roadFriction);
options.cameraProfile = cameraProfile;

cfg = createUSCityIntersectionScenario(presetName, options);
dt = cfg.dt;
simDuration = cfg.simDuration;
if isfield(options, 'maxDuration') && ~isempty(options.maxDuration)
    simDuration = min(simDuration, options.maxDuration);
end
numSteps = max(1, floor(simDuration / dt) + 1);
if isfield(options, 'maxSteps') && ~isempty(options.maxSteps)
    numSteps = min(numSteps, options.maxSteps);
end

cameraCfg = resolveCameraConfig(cfg);
cameraSensor = extractCameraSensor(cameraCfg);

suite = MultiSensorSuite(cfg);
scenario = cfg.scenario;
lights = cfg.lights;
trees = cfg.trees;
weather = cfg.weather;

egoPose = normalizeEgoPose(cfg.egoInitialPose);
egoPose.fidelity = vehicleFidelity;
primaryLightIdx = findPrimaryLightIndex(lights);

prevTrackState = [];
trackerState = [];
plannerState = [];
sfState = [];

ctrlCfg = buildControllerConfig(cfg, lights(primaryLightIdx));

% Preallocate time-series arrays
timeVec = ((0:numSteps-1) * dt)';
egoX = zeros(numSteps, 1);
egoY = zeros(numSteps, 1);
egoZ = zeros(numSteps, 1);
egoYawDeg = zeros(numSteps, 1);
egoSpeed = zeros(numSteps, 1);
egoAccel = zeros(numSteps, 1);
egoVy = zeros(numSteps, 1);
egoYawRateRad = zeros(numSteps, 1);
egoSlipAngleDeg = zeros(numSteps, 1);

trueLightState = zeros(numSteps, 1, 'int32');
predLightState = zeros(numSteps, 1, 'int32');
predConfidence = zeros(numSteps, 1);
predBbox = nan(numSteps, 4);

trueLightDist = inf(numSteps, 1);
fusedLightDist = inf(numSteps, 1);
trueStopLineDist = inf(numSteps, 1);
fusedStopLineDist = inf(numSteps, 1);

trueLeadDetected = false(numSteps, 1);
trueLeadDist = inf(numSteps, 1);
trueLeadSpeed = zeros(numSteps, 1);
trueLeadPose = nan(numSteps, 3);

fusedLeadDetected = false(numSteps, 1);
fusedLeadDist = inf(numSteps, 1);
fusedLeadSpeed = zeros(numSteps, 1);
fusedLeadPose = nan(numSteps, 3);

behaviorState = zeros(numSteps, 1, 'int32');
behaviorLabel = cell(numSteps, 1);
targetSpeed = zeros(numSteps, 1);
accelCmd = zeros(numSteps, 1);
steerCmd = zeros(numSteps, 1);

occlusionFraction = zeros(numSteps, 1);
collision = false(numSteps, 1);
redViolation = false(numSteps, 1);
crossedStopLineOnRed = false;

% Capture frames at strategic checkpoints + transition points
captureIndices = unique([1, round(linspace(1, numSteps, 8))]);
captureIndices = captureIndices(captureIndices >= 1 & captureIndices <= numSteps);
sampleFramesCell = cell(1, numSteps);
numCaptured = 0;

egoVehicleDims = getEgoDims(scenario);
simTic = tic;

for k = 1:numSteps
    t = timeVec(k);

    % 1. Advance traffic light phase schedule (Stateflow-aligned)
    [lights, sfState] = updateTrafficLightsAtTime(lights, cfg.tlPhaseSchedule, t, dt, sfState, useSimulinkTLSchedule);

    % 2. Advance drivingScenario for non-ego actors, then enforce closed-loop ego pose
    if k > 1
        advanceScenarioSafe(scenario);
    end
    syncEgoActorPose(scenario, egoPose);

    leadVehicles = extractLeadVehicles(scenario);

    % 3. Render synthetic camera & step multi-sensor suite
    [img, fisheyeImg, gtMeta] = invokeRenderCameraFrame(egoPose, lights, leadVehicles, trees, weather, cameraCfg);
    [visionDets, radarDets, ptCloud] = suite.step(scenario, egoPose, lights, trees, weather);

    % 4. Perception: traffic light state detection + multi-sensor fusion
    percOpts = struct('fisheyeImg', fisheyeImg, 'weather', weather, 'cameraSensor', cameraSensor);
    tlDet = detectTrafficLightState(img, prevTrackState, percOpts);
    if isfield(tlDet, 'nextTrackState')
        prevTrackState = tlDet.nextTrackState;
    end

    fused = fuseIntersectionPerception(tlDet, visionDets, radarDets, ptCloud, egoPose, cameraSensor, trackerState);
    if isfield(fused, 'nextTrackerState')
        trackerState = fused.nextTrackerState;
    end

    % 5. Stateflow negotiation + longitudinal/lateral controller
    ctrlOut = invokeLongitudinalController(egoPose, tlDet, fused, plannerState, ctrlCfg, sfState);
    if isfield(ctrlOut, 'nextPlannerState')
        plannerState = ctrlOut.nextPlannerState;
    end

    % 6. Record ground truth & estimated telemetry for current step
    pLight = lights(primaryLightIdx);
    egoX(k) = egoPose.x;
    egoY(k) = egoPose.y;
    egoZ(k) = egoPose.z;
    egoYawDeg(k) = egoPose.yawDeg;
    egoSpeed(k) = egoPose.speed;
    egoAccel(k) = egoPose.accel;
    egoVy(k) = egoPose.vy;
    egoYawRateRad(k) = egoPose.yawRateRad;
    egoSlipAngleDeg(k) = egoPose.slipAngleDeg;

    trueLightState(k) = int32(pLight.state);
    predLightState(k) = int32(tlDet.state);
    predConfidence(k) = double(tlDet.confidence);
    if isfield(tlDet, 'bbox') && numel(tlDet.bbox) == 4
        predBbox(k, :) = double(tlDet.bbox(:)');
    end

    [tLightDist, tStopDist] = computeGroundTruthLightMetrics(egoPose, pLight, egoVehicleDims);
    trueLightDist(k) = tLightDist;
    trueStopLineDist(k) = tStopDist;

    fusedLightDist(k) = getFieldOrDefault(fused, 'nearestLightDist', inf);
    fusedStopLineDist(k) = getFieldOrDefault(fused, 'estimatedStopLineDist', inf);

    [hasLead, gapM, leadSpd, leadPosYaw, isColliding] = computeGroundTruthLeadMetrics(egoPose, egoVehicleDims, leadVehicles, scenario);
    trueLeadDetected(k) = hasLead;
    trueLeadDist(k) = gapM;
    trueLeadSpeed(k) = leadSpd;
    trueLeadPose(k, :) = leadPosYaw;
    collision(k) = isColliding;

    fusedLeadDetected(k) = logical(getFieldOrDefault(fused, 'leadVehicleDetected', false));
    fusedLeadDist(k) = double(getFieldOrDefault(fused, 'leadVehicleDist', inf));
    fusedLeadSpeed(k) = double(getFieldOrDefault(fused, 'leadVehicleSpeed', 0));
    fPose = getFieldOrDefault(fused, 'leadVehiclePoseWorld', [nan, nan, nan]);
    if numel(fPose) >= 3
        fusedLeadPose(k, :) = double(fPose(1:3));
    end

    behaviorState(k) = int32(getFieldOrDefault(ctrlOut, 'egoBehaviorState', 1));
    behaviorLabel{k} = char(string(getFieldOrDefault(ctrlOut, 'egoBehaviorLabel', behaviorStateToLabel(behaviorState(k)))));
    targetSpeed(k) = double(getFieldOrDefault(ctrlOut, 'targetSpeed', 0));
    accelCmd(k) = double(getFieldOrDefault(ctrlOut, 'accelCmd', 0));
    steerCmd(k) = double(getFieldOrDefault(ctrlOut, 'steerCmd', 0));

    occlusionFraction(k) = extractPrimaryOcclusion(gtMeta, pLight.id);

    % Check red-light stop-line crossing violation (ego front crosses stop line while Red)
    if k > 1 && trueStopLineDist(k-1) >= -0.5 && trueStopLineDist(k) < -0.5 && trueLightState(k) == 3 && egoSpeed(k) > 0.5
        crossedStopLineOnRed = true;
    elseif trueStopLineDist(k) >= -0.5 || trueStopLineDist(k) < -22.0
        crossedStopLineOnRed = false;
    end
    if crossedStopLineOnRed && trueLightState(k) == 3 && egoSpeed(k) > 0.5
        redViolation(k) = true;
    end

    % Capture key frames (scheduled checkpoints + phase transition / occlusion peak)
    isStateTransition = (k > 1) && (trueLightState(k) ~= trueLightState(k-1));
    if saveFrames && (ismember(k, captureIndices) || isStateTransition)
        sf.step = k;
        sf.time = t;
        sf.img = img;
        sf.trueState = trueLightState(k);
        sf.predState = predLightState(k);
        sf.confidence = predConfidence(k);
        sf.bbox = predBbox(k, :);
        sf.trueLightDist = trueLightDist(k);
        sf.fusedLightDist = fusedLightDist(k);
        sf.trueLeadDist = trueLeadDist(k);
        sf.fusedLeadDist = fusedLeadDist(k);
        sf.behaviorState = behaviorState(k);
        sf.behaviorLabel = behaviorLabel{k};
        sf.egoSpeed = egoSpeed(k);
        sf.occlusionFraction = occlusionFraction(k);
        if isStateTransition
            sf.tag = sprintf('transition_to_%s', stateToLabel(sf.trueState));
        else
            sf.tag = sprintf('t_%.1fs', t);
        end
        numCaptured = numCaptured + 1;
        sampleFramesCell{numCaptured} = sf;
    end

    if verbose && mod(k, 40) == 1
        fprintf('[%s] t=%.2fs v=%.2fm/s trueTL=%s predTL=%s(%.2f) lightDist=%.1f(%.1f) beh=%s\n', ...
            presetName, t, egoSpeed(k), stateToLabel(trueLightState(k)), ...
            stateToLabel(predLightState(k)), predConfidence(k), ...
            trueLightDist(k), fusedLightDist(k), behaviorLabel{k});
    end

    % 7. Step EgoVehiclePlant for next timestep
    if k < numSteps
        nextPose = invokeEgoPlant(egoPose, accelCmd(k), steerCmd(k), dt, plantCfg);
        egoPose = normalizeEgoPose(nextPose);
    end

    if ~isempty(progressFcn) && (k == 1 || mod(k, 10) == 0 || k == numSteps)
        try
            progressFcn(k, numSteps, toc(simTic));
        catch
        end
    end
end

% Compute concise per-run summary metrics
if numCaptured > 0
    sampleFrames = [sampleFramesCell{1:numCaptured}];
else
    sampleFrames = struct('step', {}, 'time', {}, 'img', {}, 'trueState', {}, ...
        'predState', {}, 'confidence', {}, 'bbox', {}, 'trueLightDist', {}, ...
        'fusedLightDist', {}, 'trueLeadDist', {}, 'fusedLeadDist', {}, ...
        'behaviorState', {}, 'behaviorLabel', {}, 'egoSpeed', {}, ...
        'occlusionFraction', {}, 'tag', {});
end
metrics = computeScenarioMetrics(presetName, timeVec, egoSpeed, trueLightState, predLightState, ...
    trueLightDist, fusedLightDist, trueStopLineDist, trueLeadDetected, trueLeadDist, fusedLeadDist, ...
    behaviorState, collision, redViolation, occlusionFraction, ctrlCfg);

res = struct();
res.presetName = presetName;
res.config = struct( ...
    'cameraProfile', cameraProfile, ...
    'vehicleFidelity', vehicleFidelity, ...
    'roadFriction', roadFriction, ...
    'useStateflowModel', useStateflowModel);
res.cfg = sanitizeCfgForSave(cfg);
res.dt = dt;
res.numSteps = numSteps;
res.time = timeVec;
res.ego = struct('x', egoX, 'y', egoY, 'z', egoZ, 'yawDeg', egoYawDeg, ...
    'speed', egoSpeed, 'accel', egoAccel, 'vy', egoVy, ...
    'yawRateRad', egoYawRateRad, 'slipAngleDeg', egoSlipAngleDeg, ...
    'accelCmd', accelCmd, 'steerCmd', steerCmd);
res.light = struct('trueState', trueLightState, 'predState', predLightState, ...
    'confidence', predConfidence, 'bbox', predBbox, ...
    'trueDist', trueLightDist, 'fusedDist', fusedLightDist, ...
    'trueStopLineDist', trueStopLineDist, 'fusedStopLineDist', fusedStopLineDist, ...
    'occlusionFraction', occlusionFraction, ...
    'primaryPosition', lights(primaryLightIdx).position, ...
    'stopLinePos', lights(primaryLightIdx).stopLinePos);
res.lead = struct('trueDetected', trueLeadDetected, 'trueDist', trueLeadDist, ...
    'trueSpeed', trueLeadSpeed, 'truePose', trueLeadPose, ...
    'fusedDetected', fusedLeadDetected, 'fusedDist', fusedLeadDist, ...
    'fusedSpeed', fusedLeadSpeed, 'fusedPose', fusedLeadPose);
res.control = struct('behaviorState', behaviorState, 'behaviorLabel', {behaviorLabel}, ...
    'targetSpeed', targetSpeed, 'accelCmd', accelCmd, 'steerCmd', steerCmd);
res.safety = struct('collision', collision, 'redViolation', redViolation);
res.timeSeries = struct( ...
    'time', timeVec, ...
    'egoX', egoX, ...
    'egoY', egoY, ...
    'egoZ', egoZ, ...
    'egoYawDeg', egoYawDeg, ...
    'egoSpeed', egoSpeed, ...
    'egoAccel', egoAccel, ...
    'trueLightState', trueLightState, ...
    'predLightState', predLightState, ...
    'predConfidence', predConfidence, ...
    'trueLightDist', trueLightDist, ...
    'fusedLightDist', fusedLightDist, ...
    'trueStopLineDist', trueStopLineDist, ...
    'fusedStopLineDist', fusedStopLineDist, ...
    'trueLeadDist', trueLeadDist, ...
    'fusedLeadDist', fusedLeadDist, ...
    'behaviorState', behaviorState, ...
    'targetSpeed', targetSpeed, ...
    'accelCmd', accelCmd, ...
    'steerCmd', steerCmd, ...
    'collision', collision, ...
    'redViolation', redViolation);
res.sampleFrames = sampleFrames;
res.metrics = metrics;
if useStateflowModel
    res.stateflowModelParity = runStateflowModelParityCheck(simDuration, res, verbose);
end
end

%% ---- Local Helpers ----

function val = getOpt(s, field, defaultVal)
if isstruct(s) && isfield(s, field) && ~isempty(s.(field))
    val = s.(field);
else
    val = defaultVal;
end
end

function val = getFieldOrDefault(s, field, defaultVal)
if isstruct(s) && isfield(s, field) && ~isempty(s.(field))
    val = s.(field);
else
    val = defaultVal;
end
end

function pose = normalizeEgoPose(p)
pose = struct();
pose.x = double(getFieldOrDefault(p, 'x', 0));
pose.y = double(getFieldOrDefault(p, 'y', 0));
pose.z = double(getFieldOrDefault(p, 'z', 0));
pose.yawDeg = double(getFieldOrDefault(p, 'yawDeg', 0));
pose.speed = double(getFieldOrDefault(p, 'speed', 0));
pose.accel = double(getFieldOrDefault(p, 'accel', 0));
pose.vy = double(getFieldOrDefault(p, 'vy', 0));
pose.yawRateRad = double(getFieldOrDefault(p, 'yawRateRad', 0));
pose.slipAngleDeg = double(getFieldOrDefault(p, 'slipAngleDeg', 0));
pose.frontLoadN = double(getFieldOrDefault(p, 'frontLoadN', 0));
pose.rearLoadN = double(getFieldOrDefault(p, 'rearLoadN', 0));
if isstruct(p) && isfield(p, 'fidelity') && ~isempty(p.fidelity)
    pose.fidelity = char(string(p.fidelity));
end
end

function camCfg = resolveCameraConfig(cfg)
camCfg = struct('renderFisheye', true);
if isfield(cfg, 'cameraCfg') && isstruct(cfg.cameraCfg)
    camCfg = cfg.cameraCfg;
    camCfg.renderFisheye = true;
    if ~isfield(camCfg, 'cameraProfileMeta') && isfield(cfg, 'cameraProfile') && isstruct(cfg.cameraProfile)
        camCfg.cameraProfileMeta = cfg.cameraProfile;
    end
    return;
end
if isfield(cfg, 'cameraSensor') && ~isempty(cfg.cameraSensor)
    camCfg.cameraSensor = cfg.cameraSensor;
else
    monoPath = fullfile(matlabroot, 'toolbox', 'driving', 'core', 'drivingdata', 'FCWDemoMonoCameraSensor.mat');
    if isfile(monoPath)
        m = load(monoPath);
        camCfg.cameraSensor = m.sensor;
    end
end
if isfield(cfg, 'usCityMap') && ~isempty(cfg.usCityMap)
    camCfg.usCityMap = cfg.usCityMap;
end
if isfield(cfg, 'cameraProfile') && isstruct(cfg.cameraProfile)
    camCfg.cameraProfileMeta = cfg.cameraProfile;
end
end

function camSensor = extractCameraSensor(camCfg)
if isa(camCfg, 'monoCamera')
    camSensor = camCfg;
elseif isstruct(camCfg) && isfield(camCfg, 'cameraSensor')
    camSensor = camCfg.cameraSensor;
elseif isstruct(camCfg) && isfield(camCfg, 'monoSensor')
    camSensor = camCfg.monoSensor;
elseif isstruct(camCfg) && isfield(camCfg, 'sensor')
    camSensor = camCfg.sensor;
else
    m = load(fullfile(matlabroot, 'toolbox', 'driving', 'core', 'drivingdata', 'FCWDemoMonoCameraSensor.mat'));
    camSensor = m.sensor;
end
end

function idx = findPrimaryLightIndex(lights)
idx = 1;
if isempty(lights)
    return;
end
if isfield(lights, 'isPrimaryForEgo')
    primaryMask = arrayfun(@(l) logical(l.isPrimaryForEgo), lights);
    found = find(primaryMask, 1, 'first');
    if ~isempty(found)
        idx = found;
        return;
    end
end
if isfield(lights, 'yawDeg')
    [~, idx] = min(abs(wrapTo180Local([lights.yawDeg])));
end
end

function ctrlCfg = buildControllerConfig(cfg, primaryLight)
ctrlCfg = struct();
ctrlCfg.dt = cfg.dt;
ctrlCfg.refPath = getFieldOrDefault(cfg, 'refPath', [-80 0; 80 0]);
ctrlCfg.desiredSpeed = getFieldOrDefault(cfg.egoInitialPose, 'speed', 12.0);
if ctrlCfg.desiredSpeed < 5.0
    ctrlCfg.desiredSpeed = 12.0;
end
ctrlCfg.stopLinePos = primaryLight.stopLinePos;
ctrlCfg.targetStopMargin = 3.0;
ctrlCfg.minLeadGap = 4.5;
ctrlCfg.maxAccel = 2.5;
ctrlCfg.maxDecel = -5.5;
end

function [lights, sfState] = updateTrafficLightsAtTime(lights, sched, t, dt, sfState, useSF)
if useSF && exist('stepTLNStateflow', 'file') == 2
    try
        [primaryState, crossState, sfState] = invokeStepTLNLight(sched, t, dt, sfState);
        for i = 1:numel(lights)
            if isfield(lights(i), 'isPrimaryForEgo') && ~lights(i).isPrimaryForEgo && abs(wrapTo180Local(lights(i).yawDeg)) > 45
                lights(i).state = crossState;
            elseif abs(wrapTo180Local(lights(i).yawDeg)) > 45
                lights(i).state = crossState;
            else
                lights(i).state = primaryState;
            end
        end
        return;
    catch
        % Fallback cleanly to deterministic schedule if stepTLNStateflow signature differs
    end
end

[primaryState, crossState] = evalScheduleDeterministic(sched, t);
for i = 1:numel(lights)
    if abs(wrapTo180Local(lights(i).yawDeg)) > 45
        lights(i).state = crossState;
    else
        lights(i).state = primaryState;
    end
end
end

function [primaryState, crossState, sfState] = invokeStepTLNLight(sched, t, dt, sfState) %#ok<INUSL>
sfInputs = struct('tlPhaseSchedule', sched, 'dt', dt, 'updateTrafficLight', true);
[sfOut, sfState] = stepTLNStateflow(sfInputs, sfState, struct('dt', dt));
primaryState = int32(sfOut.primaryLightState);
crossState = int32(sfOut.crossLightState);
end

function [primaryState, crossState] = evalScheduleDeterministic(sched, t)
gDur = double(getFieldOrDefault(sched, 'greenDur', 4.0));
yDur = double(getFieldOrDefault(sched, 'yellowDur', 2.0));
rDur = double(getFieldOrDefault(sched, 'redDur', 6.0));
initState = int32(getFieldOrDefault(sched, 'initialState', 3));

cycle = gDur + yDur + rDur;
if cycle <= 0
    primaryState = initState;
    crossState = int32(3);
    return;
end

switch initState
    case 1 % Green first
        offset = 0;
    case 2 % Yellow first
        offset = gDur;
    otherwise % Red first
        offset = gDur + yDur;
end

tMod = mod(t + offset, cycle);
if tMod < gDur
    primaryState = int32(1);
    crossState = int32(3);
elseif tMod < gDur + yDur
    primaryState = int32(2);
    crossState = int32(3);
else
    primaryState = int32(3);
    % Cross street gets Green while primary is Red (except last 1.5s all-red/yellow)
    tInRed = tMod - (gDur + yDur);
    if tInRed < max(0.5, rDur - 2.0)
        crossState = int32(1);
    elseif tInRed < max(1.0, rDur - 0.5)
        crossState = int32(2);
    else
        crossState = int32(3);
    end
end
end

function advanceScenarioSafe(scenario)
if isempty(scenario)
    return;
end
try
    if scenario.IsRunning
        advance(scenario);
    end
catch
    % Keep final actor poses if scenario has ended
end
end

function syncEgoActorPose(scenario, egoPose)
if isempty(scenario) || isempty(scenario.Actors)
    return;
end
egoActor = scenario.Actors(1);
yawRad = deg2rad(egoPose.yawDeg);
vx = egoPose.speed * cos(yawRad) - egoPose.vy * sin(yawRad);
vy = egoPose.speed * sin(yawRad) + egoPose.vy * cos(yawRad);
egoActor.Position = [egoPose.x, egoPose.y, egoPose.z];
egoActor.Velocity = [vx, vy, 0];
egoActor.Yaw = egoPose.yawDeg;
end

function leadVehicles = extractLeadVehicles(scenario)
leadVehicles = struct('ActorID', {}, 'Position', {}, 'Velocity', {}, 'Yaw', {}, ...
    'Length', {}, 'Width', {}, 'Height', {}, 'RearOverhang', {}, 'ClassID', {});
if isempty(scenario) || numel(scenario.Actors) <= 1
    return;
end
numOther = numel(scenario.Actors) - 1;
template = struct('ActorID', 0, 'Position', [0 0 0], 'Velocity', [0 0 0], 'Yaw', 0, ...
    'Length', 4.7, 'Width', 1.8, 'Height', 1.4, 'RearOverhang', 1.0, 'ClassID', 1);
leadVehicles = repmat(template, 1, numOther);
for i = 2:numel(scenario.Actors)
    a = scenario.Actors(i);
    lv = template;
    lv.ActorID = a.ActorID;
    lv.Position = a.Position;
    lv.Velocity = a.Velocity;
    lv.Yaw = a.Yaw;
    lv.Length = a.Length;
    lv.Width = a.Width;
    lv.Height = a.Height;
    lv.RearOverhang = a.RearOverhang;
    lv.ClassID = a.ClassID;
    leadVehicles(i - 1) = lv;
end
end

function [img, fisheyeImg, gtMeta] = invokeRenderCameraFrame(egoPose, lights, leadVehicles, trees, weather, cameraCfg)
if exist('renderCameraFrame', 'file') == 2
    [img, fisheyeImg, gtMeta] = renderCameraFrame(egoPose, lights, leadVehicles, trees, weather, cameraCfg);
elseif exist('SyntheticCameraRenderer', 'class') == 8
    [img, fisheyeImg, gtMeta] = SyntheticCameraRenderer.renderCameraFrame(egoPose, lights, leadVehicles, trees, weather, cameraCfg);
else
    error('runClosedLoopScenario:MissingRenderer', 'Neither renderCameraFrame nor SyntheticCameraRenderer found on path.');
end
end

function ctrlOut = invokeLongitudinalController(egoPose, tlDet, fused, plannerState, ctrlCfg, sfState) %#ok<INUSD>
if exist('stepLongitudinalController', 'file') == 2
    ctrlOut = stepLongitudinalController(egoPose, tlDet, fused, plannerState, ctrlCfg);
elseif exist('LongitudinalNegotiationController', 'class') == 8
    ctrlOut = LongitudinalNegotiationController.step(egoPose, tlDet, fused, plannerState, ctrlCfg);
else
    error('runClosedLoopScenario:MissingController', 'Neither stepLongitudinalController nor LongitudinalNegotiationController found on path.');
end
end

function nextPose = invokeEgoPlant(egoPose, accelCmd, steerCmd, dt, plantCfg)
if exist('EgoVehiclePlant', 'class') == 8
    nextPose = EgoVehiclePlant.stepEgoVehiclePlant(egoPose, accelCmd, steerCmd, dt, plantCfg);
elseif exist('stepEgoVehiclePlant', 'file') == 2
    nextPose = stepEgoVehiclePlant(egoPose, accelCmd, steerCmd, dt, plantCfg);
else
    error('runClosedLoopScenario:MissingPlant', 'Neither stepEgoVehiclePlant nor EgoVehiclePlant found on path.');
end
end

function dims = getEgoDims(scenario)
dims = struct('Length', 4.7, 'Width', 1.8, 'RearOverhang', 1.0, 'FrontOverhang', 3.7);
if ~isempty(scenario) && ~isempty(scenario.Actors)
    a = scenario.Actors(1);
    dims.Length = double(a.Length);
    dims.Width = double(a.Width);
    dims.RearOverhang = double(a.RearOverhang);
    dims.FrontOverhang = dims.Length - dims.RearOverhang;
end
end

function [lightDist, stopLineDist] = computeGroundTruthLightMetrics(egoPose, pLight, egoDims)
dxL = pLight.position(1) - egoPose.x;
dyL = pLight.position(2) - egoPose.y;
lightDist = hypot(dxL, dyL);

yawRad = deg2rad(egoPose.yawDeg);
fwd = [cos(yawRad), sin(yawRad)];
dStop = [pLight.stopLinePos(1) - egoPose.x, pLight.stopLinePos(2) - egoPose.y];
stopLineDist = dot(dStop, fwd) - egoDims.FrontOverhang;
end

function [hasLead, gapM, leadSpeed, leadPoseYaw, isColliding] = computeGroundTruthLeadMetrics(egoPose, egoDims, leadVehicles, scenario) %#ok<INUSD>
hasLead = false;
gapM = inf;
leadSpeed = 0;
leadPoseYaw = [nan, nan, nan];
isColliding = false;

if isempty(leadVehicles)
    return;
end

yawRad = deg2rad(egoPose.yawDeg);
fwd = [cos(yawRad), sin(yawRad)];
lat = [-sin(yawRad), cos(yawRad)];
egoCenterOffset = 0.5 * egoDims.Length - egoDims.RearOverhang;

bestGap = inf;
for i = 1:numel(leadVehicles)
    lv = leadVehicles(i);
    lvLen = double(getFieldOrDefault(lv, 'Length', 4.7));
    lvWid = double(getFieldOrDefault(lv, 'Width', 1.8));
    lvRear = double(getFieldOrDefault(lv, 'RearOverhang', 1.0));
    lvYawRad = deg2rad(double(getFieldOrDefault(lv, 'Yaw', 0)));
    lvFwd = [cos(lvYawRad), sin(lvYawRad)];
    lvCenterOffset = 0.5 * lvLen - lvRear;

    relRear = [lv.Position(1) - egoPose.x, lv.Position(2) - egoPose.y];
    longDist = dot(relRear, fwd);
    latDist = abs(dot(relRear, lat));

    egoCenter = [egoPose.x, egoPose.y] + egoCenterOffset * fwd;
    lvCenter = [lv.Position(1), lv.Position(2)] + lvCenterOffset * lvFwd;
    relCenter = lvCenter - egoCenter;
    centerLong = abs(dot(relCenter, fwd));
    centerLat = abs(dot(relCenter, lat));

    bumperGap = longDist - egoDims.FrontOverhang - lvRear;

    % Check physical collision overlap in ego local frame
    if centerLong < (egoDims.Length + lvLen) * 0.49 && centerLat < (egoDims.Width + lvWid) * 0.49
        isColliding = true;
    end

    % In-lane ahead of ego
    if longDist > 0 && latDist <= 2.2
        hasLead = true;
        if bumperGap < bestGap
            bestGap = bumperGap;
            gapM = bumperGap;
            leadSpeed = norm(lv.Velocity(1:2));
            leadPoseYaw = [lv.Position(1), lv.Position(2), lv.Yaw];
        end
    end
end
end

function occ = extractPrimaryOcclusion(gtMeta, primaryId)
occ = 0;
if ~isstruct(gtMeta)
    return;
end
if isfield(gtMeta, 'primaryOcclusionFraction')
    occ = double(gtMeta.primaryOcclusionFraction);
elseif isfield(gtMeta, 'lights') && isstruct(gtMeta.lights) && ~isempty(gtMeta.lights)
    if isfield(gtMeta.lights, 'id')
        idx = find([gtMeta.lights.id] == primaryId, 1, 'first');
    else
        idx = 1;
    end
    if ~isempty(idx) && isfield(gtMeta.lights(idx), 'occlusionFraction')
        occ = double(gtMeta.lights(idx).occlusionFraction);
    end
elseif isfield(gtMeta, 'occlusionFractions') && ~isempty(gtMeta.occlusionFractions)
    occ = double(gtMeta.occlusionFractions(1));
end
end

function cfgOut = sanitizeCfgForSave(cfg)
cfgOut = struct();
fields = {'name', 'dt', 'simDuration', 'egoInitialPose', 'refPath', 'lights', ...
    'trees', 'weather', 'tlPhaseSchedule', 'usCityMap'};
for i = 1:numel(fields)
    f = fields{i};
    if isfield(cfg, f)
        cfgOut.(f) = cfg.(f);
    end
end
end

function m = computeScenarioMetrics(presetName, timeVec, egoSpeed, trueTL, predTL, ...
    trueLDist, fusedLDist, trueStopDist, trueLeadDet, trueLeadDist, fusedLeadDist, ...
    behState, collision, redViolation, occFrac, ctrlCfg)

% Valid perception frames: light within realistic forward range (<= 85m) and ahead of stop line
inRangeMask = isfinite(trueLDist) & (trueLDist <= 85) & (trueStopDist > -1.0);
if ~any(inRangeMask)
    inRangeMask = true(size(trueTL));
end

validKnownMask = inRangeMask & (predTL > 0);
overallAcc = 100 * mean(predTL(inRangeMask) == trueTL(inRangeMask));
if any(validKnownMask)
    knownAcc = 100 * mean(predTL(validKnownMask) == trueTL(validKnownMask));
else
    knownAcc = 0;
end

% False green: predicted Green (1) when true is Red (3) or Yellow (2)
falseGreenOnRed = sum(inRangeMask & (trueTL == 3) & (predTL == 1));
falseGreenCount = sum(inRangeMask & ismember(trueTL, [2, 3]) & (predTL == 1));

% Light distance RMSE (for detected finite distances in range)
lDistMask = inRangeMask & isfinite(fusedLDist) & (fusedLDist < 200);
if any(lDistMask)
    lightDistRMSE = sqrt(mean((fusedLDist(lDistMask) - trueLDist(lDistMask)).^2));
    lightDetectRate = 100 * mean(lDistMask(inRangeMask));
else
    lightDistRMSE = inf;
    lightDetectRate = 0;
end

% Lead distance RMSE
leadMask = trueLeadDet & isfinite(fusedLeadDist) & (fusedLeadDist < 200);
if any(leadMask)
    leadDistRMSE = sqrt(mean((fusedLeadDist(leadMask) - trueLeadDist(leadMask)).^2));
else
    leadDistRMSE = inf;
end

% Stop-line margin & error during Red phase
redApproachMask = (trueTL == 3) & (trueStopDist < 25) & (trueStopDist > -10);
if any(redApproachMask)
    minStopLineDistRed = min(trueStopDist(redApproachMask));
    stoppedMask = redApproachMask & (egoSpeed < 0.4);
    if any(stoppedMask)
        stopLineMargin = mean(trueStopDist(stoppedMask));
        stoppedOnRed = true;
    else
        stopLineMargin = minStopLineDistRed;
        stoppedOnRed = false;
    end
    stopLineError = abs(stopLineMargin - ctrlCfg.targetStopMargin);
else
    minStopLineDistRed = min(trueStopDist);
    stopLineMargin = inf;
    stopLineError = inf;
    stoppedOnRed = false;
end

% Resumed on Green after stopping (or proceeded cleanly on Green)
greenIdx = find(trueTL == 1);
if ~isempty(greenIdx)
    resumedOnGreen = any(egoSpeed(greenIdx) > 3.0) || any(behState(greenIdx) == 5);
else
    resumedOnGreen = false;
end

if any(trueLeadDet)
    minBumperGap = min(trueLeadDist(trueLeadDet));
else
    minBumperGap = inf;
end

m = struct();
m.presetName = presetName;
m.durationSec = timeVec(end);
m.numFrames = numel(timeVec);
m.evalFrames = sum(inRangeMask);
m.classificationAccuracyPct = overallAcc;
m.knownOnlyAccuracyPct = knownAcc;
m.falseGreenCount = falseGreenCount;
m.falseGreenOnRedCount = falseGreenOnRed;
m.lightDetectionRatePct = lightDetectRate;
m.lightDistRMSE_m = lightDistRMSE;
m.leadDistRMSE_m = leadDistRMSE;
m.stopLineMargin_m = stopLineMargin;
m.stopLineError_m = stopLineError;
m.minStopLineDistRed_m = minStopLineDistRed;
m.minBumperGap_m = minBumperGap;
m.minBumperGap = minBumperGap;
m.collisionCount = sum(collision);
m.zeroCollision = ~any(collision);
m.redLightViolations = sum(redViolation);
m.stoppedOnRed = stoppedOnRed;
m.resumedOnGreen = resumedOnGreen;
m.meanOcclusionPct = 100 * mean(occFrac(inRangeMask));
m.maxOcclusionPct = 100 * max(occFrac(inRangeMask));
end

function lbl = stateToLabel(st)
switch int32(st)
    case 1, lbl = 'Green';
    case 2, lbl = 'Yellow';
    case 3, lbl = 'Red';
    otherwise, lbl = 'Unknown';
end
end

function lbl = behaviorStateToLabel(b)
switch int32(b)
    case 1, lbl = 'Cruise';
    case 2, lbl = 'FollowLead';
    case 3, lbl = 'ApproachStop';
    case 4, lbl = 'StoppedAtLight';
    case 5, lbl = 'ProceedGreen';
    otherwise, lbl = 'Unknown';
end
end

function a = wrapTo180Local(a)
a = mod(a + 180, 360) - 180;
end

function sfRes = runStateflowModelParityCheck(simDuration, matlabRes, verbose)
thisDir = fileparts(mfilename('fullpath'));
projectRoot = fileparts(fileparts(thisDir));
modelPath = fullfile(projectRoot, 'models', 'tln_closed_loop_sf.slx');

sfRes = struct( ...
    'executed', false, ...
    'modelPath', modelPath, ...
    'errorMessage', '', ...
    'simTimeEnd', 0.0, ...
    'observedLightStates', int32([]), ...
    'observedBehaviorStates', int32([]), ...
    'matlabBehaviorStates', unique(matlabRes.control.behaviorState(:)', 'stable'), ...
    'minSpeed', 0.0, ...
    'maxSpeed', 0.0, ...
    'finalSpeed', 0.0, ...
    'finalX', 0.0, ...
    'minStopLineDistRed', inf, ...
    'stoppedBeforeLine', false, ...
    'sharedBehaviorStates', int32([]), ...
    'bothStoppedOnRed', false);

if ~isfile(modelPath)
    sfRes.errorMessage = 'models/tln_closed_loop_sf.slx not found';
    return;
end

[~, mdlName] = fileparts(modelPath);
wasLoaded = bdIsLoaded(mdlName);
cleanupMdl = onCleanup(@() closeModelIfLoadedHere(mdlName, wasLoaded)); %#ok<NASGU>

try
    if ~wasLoaded
        load_system(modelPath);
    end
    simOut = sim(mdlName, 'StopTime', sprintf('%.6g', simDuration), 'ReturnWorkspaceOutputs', 'on');
    sfRes.executed = true;

    tout = [];
    try
        tout = simOut.tout;
    catch
    end
    if ~isempty(tout)
        sfRes.simTimeEnd = double(tout(end));
    end

    logs = struct();
    try
        ds = simOut.logsout;
        if isa(ds, 'Simulink.SimulationData.Dataset')
            for i = 1:ds.numElements
                el = ds.getElement(i);
                nm = matlab.lang.makeValidName(el.Name);
                logs.(nm) = squeeze(el.Values.Data);
            end
        end
    catch
    end

    if isfield(logs, 'primaryLightState') && ~isempty(logs.primaryLightState)
        st = int32(logs.primaryLightState(:));
        sfRes.observedLightStates = unique(st, 'stable')';
    end
    if isfield(logs, 'egoBehaviorState') && ~isempty(logs.egoBehaviorState)
        bs = int32(logs.egoBehaviorState(:));
        sfRes.observedBehaviorStates = unique(bs, 'stable')';
        sfRes.sharedBehaviorStates = intersect(sfRes.matlabBehaviorStates, sfRes.observedBehaviorStates);
    end
    if isfield(logs, 'egoSpeed') && ~isempty(logs.egoSpeed)
        sp = double(logs.egoSpeed(:));
        sfRes.minSpeed = min(sp);
        sfRes.maxSpeed = max(sp);
        sfRes.finalSpeed = sp(end);
    end
    if isfield(logs, 'egoX') && ~isempty(logs.egoX)
        ex = double(logs.egoX(:));
        sfRes.finalX = ex(end);
    end
    if isfield(logs, 'stopLineDist') && ~isempty(logs.stopLineDist)
        sd = double(logs.stopLineDist(:));
        if isfield(logs, 'primaryLightState') && numel(logs.primaryLightState) == numel(sd)
            redMask = (int32(logs.primaryLightState(:)) == 3) & (sd > -2.0);
        else
            redMask = (sd > -2.0);
        end
        if any(redMask)
            sfRes.minStopLineDistRed = min(sd(redMask));
        else
            sfRes.minStopLineDistRed = min(sd);
        end
        sfRes.stoppedBeforeLine = (sfRes.minSpeed < 0.5) && isfinite(sfRes.minStopLineDistRed) && (sfRes.minStopLineDistRed >= 0);
        sfRes.bothStoppedOnRed = sfRes.stoppedBeforeLine && logical(matlabRes.metrics.stoppedOnRed);
    end

    if verbose
        fprintf('[StateflowModelParity] %s executed=1 tEnd=%.2fs slMinStopRed=%.2fm slBeh=%s | mlStopped=%d\n', ...
            mdlName, sfRes.simTimeEnd, sfRes.minStopLineDistRed, ...
            mat2str(double(sfRes.observedBehaviorStates)), logical(matlabRes.metrics.stoppedOnRed));
    end
catch ME
    sfRes.executed = false;
    sfRes.errorMessage = ME.message;
end
end

function closeModelIfLoadedHere(mdlName, wasLoaded)
if ~wasLoaded && bdIsLoaded(mdlName)
    close_system(mdlName, 0);
end
end
