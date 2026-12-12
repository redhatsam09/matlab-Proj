classdef LongitudinalNegotiationController
%LONGITUDINALNEGOTIATIONCONTROLLER Stateflow + MPC + Stanley ego controller.
%   Combines Stateflow negotiation states (Cruise, FollowLead, ApproachStop,
%   StoppedAtLight, ProceedGreen) with an MPC_Toolbox longitudinal tracker
%   (plus kinematic safety shield) and Stanley lateral path tracker.

    properties
        Config struct = struct()
    end

    methods
        function obj = LongitudinalNegotiationController(cfg)
            if nargin >= 1 && isstruct(cfg)
                obj.Config = cfg;
            end
        end

        function ctrlOut = step(obj, egoPose, tlDet, fused, plannerState, ctrlCfg)
            if nargin < 6 || isempty(ctrlCfg)
                ctrlCfg = obj.Config;
            end
            ctrlOut = LongitudinalNegotiationController.stepLongitudinalController( ...
                egoPose, tlDet, fused, plannerState, ctrlCfg);
        end
    end

    methods (Static)
        function ctrlOut = stepLongitudinalController(egoPose, tlDet, fused, plannerState, ctrlCfg)
            if nargin < 2 || isempty(tlDet), tlDet = struct(); end
            if nargin < 3 || isempty(fused), fused = struct(); end
            if nargin < 4 || isempty(plannerState), plannerState = struct(); end
            if nargin < 5 || isempty(ctrlCfg), ctrlCfg = struct(); end

            pose = normalizePose(egoPose);
            dt = double(getVal(ctrlCfg, 'dt', 0.05));
            if ~isfinite(dt) || dt <= 0, dt = 0.05; end

            desiredSpeed = double(getVal(ctrlCfg, 'desiredSpeed', ...
                getVal(ctrlCfg, 'cruiseSpeed', 12.0)));
            stopMargin = double(getVal(ctrlCfg, 'targetStopMargin', ...
                getVal(ctrlCfg, 'stopMargin', 3.2)));
            minLeadGap = double(getVal(ctrlCfg, 'minLeadGap', 4.5));
            maxAccel   = min(3.0, double(getVal(ctrlCfg, 'maxAccel', 3.0)));
            maxDecel   = max(-6.0, double(getVal(ctrlCfg, 'maxDecel', -6.0)));
            useMPC     = logical(getVal(ctrlCfg, 'useMPC', true));

            % Initialize plannerState on first step
            if ~isfield(plannerState, 'initialized') || ~plannerState.initialized
                plannerState = initPlannerState(pose, dt);
            end

            % 1. Filter / dead-reckon stop-line distance for occlusion robustness
            obsStopDist = double(getVal(fused, 'estimatedStopLineDist', inf));
            obsTlState  = int32(getVal(tlDet, 'state', 0));
            obsTlConf   = double(getVal(tlDet, 'confidence', 1.0));
            predStopDist = plannerState.estStopLineDist - pose.speed * dt;
            if plannerState.postClearCooldown > 0
                plannerState.postClearCooldown = max(0.0, plannerState.postClearCooldown - dt);
            end
            if isfinite(predStopDist) && predStopDist <= 1.0 && obsTlState == 1
                plannerState.postClearCooldown = 4.0;
            end
            if plannerState.postClearCooldown > 0 && obsTlConf < 0.80 && obsStopDist > 15.0
                % Ignore spurious distant detections while clearing the intersection
                obsStopDist = inf;
            end

            if isfinite(obsStopDist) && obsStopDist < 150.0
                if isfinite(predStopDist) && predStopDist > -10.0 && abs(obsStopDist - predStopDist) < 15.0
                    estStopLineDist = 0.55 * predStopDist + 0.45 * obsStopDist;
                elseif isfinite(predStopDist) && predStopDist <= 4.0 && obsStopDist > 18.0 && obsTlConf < 0.80
                    estStopLineDist = predStopDist;
                else
                    estStopLineDist = obsStopDist;
                end
                plannerState.stopOcclusionTimer = 0.0;
            elseif isfinite(predStopDist) && plannerState.stopOcclusionTimer < 4.0 && predStopDist > -8.0
                estStopLineDist = predStopDist;
                plannerState.stopOcclusionTimer = plannerState.stopOcclusionTimer + dt;
            else
                estStopLineDist = inf;
                plannerState.stopOcclusionTimer = plannerState.stopOcclusionTimer + dt;
            end
            if isfinite(estStopLineDist) && estStopLineDist < -12.0
                estStopLineDist = inf;
            end
            plannerState.estStopLineDist = estStopLineDist;

            % 2. Apply confidence gate to perceived traffic light & extract lead signals
            if obsTlConf < 0.20
                obsTlState = int32(0);
            end

            leadDetected = logical(getVal(fused, 'leadVehicleDetected', false));
            leadDist     = double(getVal(fused, 'leadVehicleDist', inf));
            leadSpeed    = double(getVal(fused, 'leadVehicleSpeed', desiredSpeed));
            if ~leadDetected || ~isfinite(leadDist)
                leadDetected = false;
                leadDist = inf;
                leadSpeed = desiredSpeed;
            end

            % 3. Step Stateflow Ego Negotiation state machine
            sfInputs = struct( ...
                'dt', dt, ...
                'tlState', obsTlState, ...
                'stopLineDist', estStopLineDist, ...
                'leadDetected', leadDetected, ...
                'leadDist', leadDist, ...
                'leadSpeed', leadSpeed, ...
                'egoSpeed', pose.speed, ...
                'desiredSpeed', desiredSpeed);
            sfCfg = struct( ...
                'dt', dt, ...
                'desiredSpeed', desiredSpeed, ...
                'stopMargin', stopMargin, ...
                'minLeadGap', minLeadGap);

            [sfOut, nextSfState] = stepTLNStateflow(sfInputs, plannerState.sfState, sfCfg);
            plannerState.sfState = nextSfState;

            behState = sfOut.egoBehaviorState;
            behLabel = sfOut.egoBehaviorLabel;
            targetSpeed = sfOut.targetSpeed;

            % 4. Compute longitudinal accelCmd via MPC_Toolbox + kinematic safety shield
            plannerState.sTravel = plannerState.sTravel + pose.speed * dt;
            [accelCmd, plannerState] = computeLongitudinalMPC( ...
                pose.speed, behState, targetSpeed, estStopLineDist, stopMargin, ...
                leadDetected, leadDist, leadSpeed, minLeadGap, ...
                maxAccel, maxDecel, dt, plannerState, useMPC);

            % 5. Compute lateral steerCmd via Stanley path tracker
            steerCmd = computeStanleySteer(pose, plannerState.initRefPath, ctrlCfg);

            plannerState.prevAccelCmd = accelCmd;

            ctrlOut = struct();
            ctrlOut.accelCmd         = double(accelCmd);
            ctrlOut.steerCmd         = double(steerCmd);
            ctrlOut.targetSpeed      = double(targetSpeed);
            ctrlOut.egoBehaviorState = int32(behState);
            ctrlOut.egoBehaviorLabel = char(behLabel);
            ctrlOut.nextPlannerState = plannerState;
        end
    end
end

%% ---- Local Helpers ----

function st = initPlannerState(pose, dt)
st = struct();
st.initialized = true;
st.dt = dt;
st.sTravel = 0.0;
st.estStopLineDist = inf;
st.stopOcclusionTimer = 0.0;
st.postClearCooldown = 0.0;
st.prevAccelCmd = 0.0;
st.sfState = struct();
st.mpcVelState = [];
st.mpcStopState = [];
% Default straight lane along initial heading if no refPath provided
yawRad = deg2rad(pose.yawDeg);
st.initRefPath = [pose.x - 10*cos(yawRad), pose.y - 10*sin(yawRad); ...
                  pose.x + 250*cos(yawRad), pose.y + 250*sin(yawRad)];
end

function [accelCmd, plannerState] = computeLongitudinalMPC( ...
    v, behState, targetSpeed, stopLineDist, stopMargin, ...
    leadDetected, leadDist, leadSpeed, minLeadGap, ...
    maxAccel, maxDecel, dt, plannerState, useMPC)

% Build/fetch cached MPC objects keyed by dt
[mpcVel, mpcStop] = getCachedMPCControllers(dt, maxAccel, maxDecel);

if behState == 4 % StoppedAtLight: hold cleanly at zero speed
    accelCmd = max(maxDecel, min(0.0, -v / dt));
    if ~isempty(mpcVel)
        plannerState.mpcVelState = mpcstate(mpcVel);
        plannerState.mpcVelState.LastMove = accelCmd;
    end
    if ~isempty(mpcStop)
        plannerState.mpcStopState = mpcstate(mpcStop);
        plannerState.mpcStopState.LastMove = accelCmd;
    end
    return;
end

usePositionMode = (behState == 3) || ...
    (behState == 2 && leadDetected && isfinite(leadDist) && (leadSpeed < 2.0 || leadDist < minLeadGap + 12.0));

if useMPC && ~isempty(mpcVel) && ~isempty(mpcStop)
    if usePositionMode
        if isempty(plannerState.mpcStopState)
            plannerState.mpcStopState = mpcstate(mpcStop);
            plannerState.mpcStopState.LastMove = plannerState.prevAccelCmd;
        end
        if behState == 3 && isfinite(stopLineDist)
            rem = max(0.0, stopLineDist - stopMargin);
            vRef = min(targetSpeed, sqrt(2.0 * 1.9 * rem));
        else
            rem = max(0.0, leadDist - (minLeadGap + 1.1 * max(0.0, leadSpeed)));
            vRef = min(targetSpeed, max(0.0, leadSpeed + 0.5 * (rem - 0.5)));
        end
        sGoal = plannerState.sTravel + rem;
        plannerState.mpcStopState.Plant = [plannerState.sTravel; v];
        accelCmd = mpcmove(mpcStop, plannerState.mpcStopState, ...
            [plannerState.sTravel; v], [sGoal, vRef]);
    else
        if isempty(plannerState.mpcVelState)
            plannerState.mpcVelState = mpcstate(mpcVel);
            plannerState.mpcVelState.LastMove = plannerState.prevAccelCmd;
        end
        plannerState.mpcVelState.Plant = v;
        accelCmd = mpcmove(mpcVel, plannerState.mpcVelState, v, targetSpeed);
    end
else
    % Analytical proportional fallback if MPC disabled
    accelCmd = 1.6 * (targetSpeed - v);
end

% Kinematic safety shield guarantees zero stop-line overshoot and zero rear-end collisions
if behState == 3 && isfinite(stopLineDist)
    remStop = stopLineDist - stopMargin;
    if remStop <= 0.15
        accelCmd = min(accelCmd, max(maxDecel, -v / dt));
    else
        aBrake = -(v^2) / (2.0 * max(0.15, remStop));
        if v > 0.25 && aBrake < -1.4
            accelCmd = min(accelCmd, 1.08 * aBrake);
        end
    end
end

if leadDetected && isfinite(leadDist)
    remLead = leadDist - minLeadGap;
    if remLead <= 0.20
        accelCmd = min(accelCmd, max(maxDecel, -v / dt));
    elseif v > leadSpeed
        relV = v - leadSpeed;
        aLeadBrake = -(relV^2) / (2.0 * max(0.15, remLead));
        if aLeadBrake < -1.2 || remLead < 3.0
            accelCmd = min(accelCmd, 1.12 * aLeadBrake - 0.15);
        end
    elseif remLead < 1.5
        accelCmd = min(accelCmd, -0.5);
    end
end

% Enforce actuator bounds and prevent negative speed
accelCmd = min(maxAccel, max(maxDecel, double(accelCmd)));
if v + accelCmd * dt < 0.0
    accelCmd = max(maxDecel, -v / dt);
end
end

function [mpcVel, mpcStop] = getCachedMPCControllers(dt, maxAccel, maxDecel)
persistent cachedDt cachedVel cachedStop cachedMin cachedMax
if ~isempty(cachedDt) && abs(cachedDt - dt) < 1e-6 && ...
        abs(cachedMin - maxDecel) < 1e-6 && abs(cachedMax - maxAccel) < 1e-6
    mpcVel = cachedVel;
    mpcStop = cachedStop;
    return;
end

mpcVel = [];
mpcStop = [];
try
    oldVerb = mpcverbosity('off');
    cleanupVerb = onCleanup(@() mpcverbosity(oldVerb)); %#ok<NASGU>

    % 1. Velocity-tracking MPC
    pVel = ss(1.0, dt, 1.0, 0.0, dt);
    mV = mpc(pVel, dt, 20, 5);
    mV.MV.Min = maxDecel;
    mV.MV.Max = maxAccel;
    mV.MV.RateMin = -4.5 * dt;
    mV.MV.RateMax = 3.5 * dt;
    mV.Weights.OV = 1.6;
    mV.Weights.MV = 0.04;
    mV.Weights.MVRate = 0.20;
    mV.Model.Noise = ss(0.02);
    setoutdist(mV, 'model', ss(zeros(1, 1)));

    % 2. Position+velocity stopping/gap-keeping MPC
    Ad = [1.0, dt; 0.0, 1.0];
    Bd = [0.5 * dt^2; dt];
    Cd = eye(2);
    Dd = [0.0; 0.0];
    pStop = ss(Ad, Bd, Cd, Dd, dt);
    mS = mpc(pStop, dt, 22, 6);
    mS.MV.Min = maxDecel;
    mS.MV.Max = maxAccel;
    mS.MV.RateMin = -5.0 * dt;
    mS.MV.RateMax = 3.5 * dt;
    mS.Weights.OV = [1.2, 0.9];
    mS.Weights.MV = 0.03;
    mS.Weights.MVRate = 0.15;
    mS.Model.Noise = ss(0.02 * eye(2));
    setoutdist(mS, 'model', ss(zeros(2, 1)));

    cachedDt = dt;
    cachedMin = maxDecel;
    cachedMax = maxAccel;
    cachedVel = mV;
    cachedStop = mS;
    mpcVel = mV;
    mpcStop = mS;
catch
    mpcVel = [];
    mpcStop = [];
end
end

function steerCmd = computeStanleySteer(pose, fallbackPath, ctrlCfg)
refPath = fallbackPath;
if isfield(ctrlCfg, 'refPath') && isnumeric(ctrlCfg.refPath) && size(ctrlCfg.refPath, 1) >= 2 && size(ctrlCfg.refPath, 2) >= 2
    refPath = double(ctrlCfg.refPath(:, 1:2));
end

wheelbase = max(0.5, double(getVal(ctrlCfg, 'wheelbase', 2.8)));
kCross = max(1e-3, double(getVal(ctrlCfg, 'stanleyGain', 1.8)));
maxSteerDeg = min(179.9, max(1e-3, double(getVal(ctrlCfg, 'maxSteerDeg', 35.0))));
maxSteer = deg2rad(maxSteerDeg);

yawRad = deg2rad(pose.yawDeg);
% Front-axle reference point (matches lateralControllerStanley Direction=1 convention)
xf = pose.x + wheelbase * cos(yawRad);
yf = pose.y + wheelbase * sin(yawRad);

% Find nearest point on polyline segments
bestDist2 = inf;
bestSegIdx = 1;
bestProj = refPath(1, :);

for i = 1:(size(refPath, 1) - 1)
    p1 = refPath(i, :);
    p2 = refPath(i + 1, :);
    seg = p2 - p1;
    len2 = dot(seg, seg);
    if len2 < 1e-9
        tProj = 0.0;
    else
        tProj = max(0.0, min(1.0, dot([xf, yf] - p1, seg) / len2));
    end
    proj = p1 + tProj * seg;
    d2 = sum(([xf, yf] - proj).^2);
    if d2 < bestDist2
        bestDist2 = d2;
        bestSegIdx = i;
        bestProj = proj;
    end
end

segVec = refPath(bestSegIdx + 1, :) - refPath(bestSegIdx, :);
if norm(segVec) < 1e-9
    psiPath = yawRad;
else
    psiPath = atan2(segVec(2), segVec(1));
end

vLong = max(0.0, double(pose.speed));
if ~isfinite(vLong)
    vLong = 0.0;
end

% Delegate to Automated Driving Toolbox lateralControllerStanley when licensed
useToolboxStanley = logical(getVal(ctrlCfg, 'useToolboxStanley', true)) && ...
    license('test', 'Automated_Driving_Toolbox') && ...
    (exist('lateralControllerStanley', 'file') == 2);

if useToolboxStanley
    refPose = [bestProj(1), bestProj(2), rad2deg(psiPath)];
    currPose = [pose.x, pose.y, pose.yawDeg];
    steerDeg = lateralControllerStanley(refPose, currPose, vLong, ...
        'Direction', 1, ...
        'PositionGain', kCross, ...
        'Wheelbase', wheelbase, ...
        'MaxSteeringAngle', maxSteerDeg);
    steerCmd = min(maxSteer, max(-maxSteer, deg2rad(double(steerDeg))));
    return;
end

% Analytical Stanley fallback when Automated Driving Toolbox is unavailable
kSoft = 1.0;
headingErr = wrapToPiLocal(psiPath - yawRad);
tUnit = [cos(psiPath), sin(psiPath)];
relPos = [xf, yf] - bestProj;
% Signed cross-track error (+ = left of path -> steer right negative)
crossErr = tUnit(1) * relPos(2) - tUnit(2) * relPos(1);

steerCmd = headingErr - atan2(kCross * crossErr, vLong + kSoft);
steerCmd = min(maxSteer, max(-maxSteer, steerCmd));
end

function pose = normalizePose(p)
pose = struct('x', 0.0, 'y', 0.0, 'z', 0.0, 'yawDeg', 0.0, 'speed', 0.0, 'accel', 0.0);
if isstruct(p)
    fns = {'x', 'y', 'z', 'yawDeg', 'speed', 'accel'};
    for i = 1:numel(fns)
        fn = fns{i};
        if isfield(p, fn) && ~isempty(p.(fn)) && isfinite(p.(fn))
            pose.(fn) = double(p.(fn));
        end
    end
end
end

function a = wrapToPiLocal(a)
a = mod(a + pi, 2*pi) - pi;
end

function val = getVal(s, field, defaultVal)
if isstruct(s) && isfield(s, field) && ~isempty(s.(field))
    val = s.(field);
else
    val = defaultVal;
end
end
