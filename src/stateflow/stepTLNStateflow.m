function [out, nextState] = stepTLNStateflow(inputs, state, cfg)
%STEPTLNSTATEFLOW Discrete Stateflow-synchronized TL & ego negotiation step.
%   [out, nextState] = stepTLNStateflow(inputs, state, cfg) steps the
%   TrafficLightController (Green=1 -> Yellow=2 -> Red=3) and/or
%   EgoNegotiationPlanner (Cruise=1, FollowLead=2, ApproachStop=3,
%   StoppedAtLight=4, ProceedGreen=5) state machines by dt seconds.
%
%   Supported inputs struct fields (all optional with safe defaults):
%     Traffic Light schedule:
%       greenDur, yellowDur, redDur, initialState (or tlPhaseSchedule struct)
%       updateTrafficLight (logical, default true if schedule fields present)
%     Ego Negotiation:
%       tlState        - 0=Unknown, 1=Green, 2=Yellow, 3=Red
%       stopLineDist   - distance from ego front bumper to stop line (m)
%       leadDetected   - logical flag
%       leadDist       - bumper-to-bumper distance to lead vehicle (m)
%       leadSpeed      - lead vehicle speed (m/s)
%       egoSpeed       - current ego speed (m/s)
%       desiredSpeed   - cruise speed (m/s)
%     Timing:
%       dt             - timestep (s, default 0.05)

if nargin < 1 || isempty(inputs)
    inputs = struct();
end
if nargin < 2 || isempty(state)
    state = struct();
end
if nargin < 3 || isempty(cfg)
    cfg = struct();
end

dt = getVal(inputs, 'dt', getVal(cfg, 'dt', getVal(state, 'dt', 0.05)));
if ~isfinite(dt) || dt <= 0
    dt = 0.05;
end

% Extract traffic light schedule if provided either directly or under tlPhaseSchedule
sched = struct();
if isfield(inputs, 'tlPhaseSchedule') && isstruct(inputs.tlPhaseSchedule)
    sched = inputs.tlPhaseSchedule;
elseif isfield(cfg, 'tlPhaseSchedule') && isstruct(cfg.tlPhaseSchedule)
    sched = cfg.tlPhaseSchedule;
else
    sched = inputs;
end

hasSchedule = isfield(sched, 'greenDur') || isfield(sched, 'yellowDur') || ...
              isfield(sched, 'redDur') || isfield(sched, 'initialState') || ...
              isfield(inputs, 'tlPhaseSchedule');

greenDur  = double(getVal(sched, 'greenDur',  getVal(cfg, 'greenDur',  4.0)));
yellowDur = double(getVal(sched, 'yellowDur', getVal(cfg, 'yellowDur', 2.0)));
redDur    = double(getVal(sched, 'redDur',    getVal(cfg, 'redDur',    6.0)));
initTL    = int32(getVal(sched, 'initialState', getVal(cfg, 'initialState', 3)));

% Initialize state on first step
if ~isfield(state, 'initialized') || ~state.initialized
    state = initStateStruct(initTL, dt);
end

% 1. Step Traffic Light Controller Stateflow logic (Green=1 -> Yellow=2 -> Red=3)
if hasSchedule || getVal(inputs, 'updateTrafficLight', false)
    [tlCur, crossCur, phaseElapsed] = stepTrafficLightChart( ...
        state.tlState, state.phaseElapsed, greenDur, yellowDur, redDur, dt, state.tlStepped);
    state.tlState = tlCur;
    state.crossState = crossCur;
    state.phaseElapsed = phaseElapsed;
    state.tlStepped = true;
end

% 2. Step Ego Negotiation Planner Stateflow logic
% If explicit tlState input is given, use it; otherwise use Traffic Light chart output
if isfield(inputs, 'tlState') && ~isempty(inputs.tlState)
    obsTlState = int32(inputs.tlState);
else
    obsTlState = state.tlState;
end

stopLineDist = double(getVal(inputs, 'stopLineDist', inf));
leadDetected = logical(getVal(inputs, 'leadDetected', false));
leadDist     = double(getVal(inputs, 'leadDist', inf));
leadSpeed    = double(getVal(inputs, 'leadSpeed', inf));
egoSpeed     = double(getVal(inputs, 'egoSpeed', 0.0));
desiredSpeed = double(getVal(inputs, 'desiredSpeed', ...
    getVal(cfg, 'desiredSpeed', getVal(cfg, 'cruiseSpeed', 12.0))));
stopMargin   = double(getVal(cfg, 'targetStopMargin', ...
    getVal(cfg, 'stopMargin', 3.0)));
minLeadGap   = double(getVal(cfg, 'minLeadGap', 4.5));

[behState, targetSpeed, state] = stepEgoNegotiationChart( ...
    state, obsTlState, stopLineDist, leadDetected, leadDist, leadSpeed, ...
    egoSpeed, desiredSpeed, stopMargin, minLeadGap, dt);

state.simTime = state.simTime + dt;

out = struct();
out.primaryLightState = int32(state.tlState);
out.crossLightState   = int32(state.crossState);
out.effectiveTlState  = int32(state.effectiveTlState);
out.egoBehaviorState  = int32(behState);
out.egoBehaviorLabel  = behaviorStateToLabel(behState);
out.targetSpeed       = double(targetSpeed);
out.nextState         = state;
nextState = state;
end

%% ---- Stateflow-synchronized Sub-Machines ----

function st = initStateStruct(initTL, dt)
if ~ismember(int32(initTL), int32([1, 2, 3]))
    initTL = int32(3);
end
st = struct();
st.initialized = true;
st.dt = dt;
st.simTime = 0.0;
st.tlState = int32(initTL);
if initTL == 3
    st.crossState = int32(1);
else
    st.crossState = int32(3);
end
st.phaseElapsed = 0.0;
st.tlStepped = false;

st.behaviorState = int32(1); % Cruise
st.proceedTimer = 0.0;
st.lastValidTlState = int32(0);
st.effectiveTlState = int32(0);
st.unknownHoldTimer = 0.0;
end

function [tlState, crossState, elapsed] = stepTrafficLightChart(tlState, elapsed, greenDur, yellowDur, redDur, dt, alreadyStepped)
% First call at t=0 returns initial state at elapsed=0 without prematurely advancing
if ~alreadyStepped
    elapsed = 0.0;
else
    elapsed = elapsed + dt;
end

epsT = 1e-9;
switch int32(tlState)
    case 1 % Green
        if elapsed + epsT >= greenDur
            tlState = int32(2);
            elapsed = max(0.0, elapsed - greenDur);
        end
    case 2 % Yellow
        if elapsed + epsT >= yellowDur
            tlState = int32(3);
            elapsed = max(0.0, elapsed - yellowDur);
        end
    otherwise % Red (3)
        if elapsed + epsT >= redDur
            tlState = int32(1);
            elapsed = max(0.0, elapsed - redDur);
        end
end

% Cross-street signal interlock with 1.5 s yellow / 0.5 s all-red clearance
if tlState == 3
    if elapsed < max(0.5, redDur - 2.0)
        crossState = int32(1);
    elseif elapsed < max(1.0, redDur - 0.5)
        crossState = int32(2);
    else
        crossState = int32(3);
    end
else
    crossState = int32(3);
end
end

function [beh, targetSpeed, st] = stepEgoNegotiationChart(st, obsTlState, stopLineDist, ...
    leadDetected, leadDist, leadSpeed, egoSpeed, desiredSpeed, stopMargin, minLeadGap, dt)

% Temporal persistence for Unknown(0) perception dropouts (e.g. heavy tree occlusion / glare)
if ismember(obsTlState, int32([1, 2, 3]))
    st.lastValidTlState = obsTlState;
    st.unknownHoldTimer = 0.0;
    effTl = obsTlState;
else
    st.unknownHoldTimer = st.unknownHoldTimer + dt;
    if st.lastValidTlState > 0 && st.unknownHoldTimer <= 2.5
        effTl = st.lastValidTlState;
    else
        effTl = int32(0);
    end
end
st.effectiveTlState = effTl;

% Stopping & lead constraints
if ~isfinite(leadDist), leadDist = 1e6; end
if ~isfinite(leadSpeed), leadSpeed = desiredSpeed; end

stopDistErr = stopLineDist - stopMargin;
approachHorizon = max(55.0, (egoSpeed^2) / 2.8 + 18.0);
leadHorizon = max(48.0, (egoSpeed^2) / 2.8 + minLeadGap + 15.0);

isRed = (effTl == 3);
% Stop on Yellow unless already so close to stop line that clearing safely is better
isNonClearingYellow = (effTl == 2) && isfinite(stopLineDist) && ...
    (stopLineDist > max(4.0, egoSpeed * 1.1));
mustStopLight = (isRed || isNonClearingYellow) && isfinite(stopLineDist) && ...
    (stopLineDist > -0.4) && (stopLineDist <= approachHorizon);

% Lead vehicle is binding when detected within range and closer than the stop-line target (or on Green)
hasBlockingLead = leadDetected && (leadDist < leadHorizon) && ...
    (~mustStopLight || (leadDist < max(0.0, stopDistErr) + 2.5));

beh = int32(st.behaviorState);

switch beh
    case 1 % Cruise
        st.proceedTimer = 0.0;
        if hasBlockingLead
            beh = int32(2); % FollowLead
        elseif mustStopLight
            beh = int32(3); % ApproachStop
        end

    case 2 % FollowLead
        st.proceedTimer = 0.0;
        if mustStopLight && ~hasBlockingLead
            beh = int32(3); % ApproachStop
        elseif ~hasBlockingLead
            if effTl == 1 && isfinite(stopLineDist) && stopLineDist > -4.0 && stopLineDist < 35.0
                beh = int32(5); % ProceedGreen
                st.proceedTimer = 0.0;
            else
                beh = int32(1); % Cruise
            end
        end

    case 3 % ApproachStop
        st.proceedTimer = 0.0;
        if hasBlockingLead && (leadDist < max(0.0, stopDistErr) + 1.5)
            beh = int32(2); % FollowLead
        elseif effTl == 1 || (isfinite(stopLineDist) && stopLineDist < -0.5)
            beh = int32(5); % ProceedGreen
            st.proceedTimer = 0.0;
        elseif ~mustStopLight && effTl == 0
            beh = int32(1); % Cruise
        elseif egoSpeed <= 0.30 && isfinite(stopLineDist) && (stopLineDist <= stopMargin + 2.5)
            beh = int32(4); % StoppedAtLight
        end

    case 4 % StoppedAtLight
        st.proceedTimer = 0.0;
        if effTl == 1
            if hasBlockingLead
                beh = int32(2); % FollowLead
            else
                beh = int32(5); % ProceedGreen
                st.proceedTimer = 0.0;
            end
        elseif hasBlockingLead && (leadDist < minLeadGap + 2.0)
            beh = int32(2); % FollowLead
        end

    case 5 % ProceedGreen
        st.proceedTimer = st.proceedTimer + dt;
        if hasBlockingLead
            beh = int32(2); % FollowLead
        elseif mustStopLight && isfinite(stopLineDist) && stopLineDist > 1.5
            beh = int32(3); % ApproachStop
        elseif (isfinite(stopLineDist) && stopLineDist < -5.0) || st.proceedTimer >= 3.5
            beh = int32(1); % Cruise
        end

    otherwise
        beh = int32(1);
end

% Compute state target speed
switch beh
    case 1 % Cruise
        if effTl == 0 && isfinite(stopLineDist) && stopLineDist > 0 && stopLineDist < 35.0
            % Mild caution if light never detected near intersection
            targetSpeed = min(desiredSpeed, max(6.0, 0.75 * desiredSpeed));
        else
            targetSpeed = desiredSpeed;
        end
    case 2 % FollowLead
        desiredGap = minLeadGap + 1.3 * max(0.0, egoSpeed);
        gapErr = leadDist - desiredGap;
        if leadSpeed < 0.5 && leadDist <= minLeadGap + 6.0
            vStop = sqrt(max(0.0, 2.0 * 2.0 * max(0.0, leadDist - minLeadGap)));
            targetSpeed = min(desiredSpeed, vStop);
        else
            targetSpeed = min(desiredSpeed, max(0.0, leadSpeed + 0.7 * gapErr));
        end
        if leadDist <= minLeadGap + 0.15
            targetSpeed = 0.0;
        end
    case 3 % ApproachStop
        rem = max(0.0, stopLineDist - stopMargin);
        targetSpeed = min(desiredSpeed, sqrt(2.0 * 2.1 * rem));
        if rem <= 0.15 && egoSpeed < 0.4
            targetSpeed = 0.0;
        end
    case 4 % StoppedAtLight
        targetSpeed = 0.0;
    case 5 % ProceedGreen
        targetSpeed = desiredSpeed;
    otherwise
        targetSpeed = desiredSpeed;
end

st.behaviorState = int32(beh);
end

function val = getVal(s, field, defaultVal)
if isstruct(s) && isfield(s, field) && ~isempty(s.(field))
    val = s.(field);
else
    val = defaultVal;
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
