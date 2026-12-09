function modelPath = buildTLNModels(options)
%BUILDTLNMODELS Programmatically build and save models/tln_closed_loop_sf.slx.
%   modelPath = buildTLNModels(options) creates the closed-loop Simulink &
%   Stateflow model containing:
%     1. TrafficLightController Stateflow chart (Green -> Yellow -> Red)
%     2. EgoNegotiationPlanner Stateflow chart (Cruise, FollowLead,
%        ApproachStop, StoppedAtLight, ProceedGreen)
%     3. Longitudinal Controller Stanley + discrete longitudinal plant

if nargin < 1 || isempty(options)
    options = struct();
end

thisDir = fileparts(mfilename('fullpath'));
projectRoot = fileparts(fileparts(thisDir));
modelsDir = getFieldDef(options, 'modelsDir', fullfile(projectRoot, 'models'));
if ~isfolder(modelsDir)
    mkdir(modelsDir);
end

mdl = 'tln_closed_loop_sf';
modelPath = fullfile(modelsDir, [mdl, '.slx']);

if bdIsLoaded(mdl)
    close_system(mdl, 0);
end
if isfile(modelPath)
    delete(modelPath);
end

load_system('simulink');
load_system('sflib');
load_system('drivingvehiclecontroller');

new_system(mdl);

% Configure fixed-step discrete solver & signal logging
set_param(mdl, ...
    'SolverType', 'Fixed-step', ...
    'Solver', 'FixedStepDiscrete', ...
    'FixedStep', '0.05', ...
    'StartTime', '0.0', ...
    'StopTime', num2str(getFieldDef(options, 'stopTime', 16.0)), ...
    'SignalLogging', 'on', ...
    'SignalLoggingName', 'logsout', ...
    'SaveTime', 'on', ...
    'TimeSaveName', 'tout', ...
    'ReturnWorkspaceOutputs', 'on');

% -------------------------------------------------------------------------
% 1. Traffic Light Schedule Parameters & Stateflow Chart
% -------------------------------------------------------------------------
greenDur  = getFieldDef(options, 'greenDur',  2.0);
yellowDur = getFieldDef(options, 'yellowDur', 2.0);
redDur    = getFieldDef(options, 'redDur',    6.0);

add_block('simulink/Sources/Constant', [mdl '/GreenDur'], ...
    'Value', num2str(greenDur), 'SampleTime', '0.05', ...
    'Position', [40, 60, 100, 90]);
add_block('simulink/Sources/Constant', [mdl '/YellowDur'], ...
    'Value', num2str(yellowDur), 'SampleTime', '0.05', ...
    'Position', [40, 110, 100, 140]);
add_block('simulink/Sources/Constant', [mdl '/RedDur'], ...
    'Value', num2str(redDur), 'SampleTime', '0.05', ...
    'Position', [40, 160, 100, 190]);

add_block('sflib/Chart', [mdl '/TrafficLightController'], ...
    'Position', [170, 50, 340, 200]);

rt = sfroot;
bdObj = rt.find('-isa', 'Simulink.BlockDiagram', 'Name', mdl);
tlChart = bdObj.find('-isa', 'Stateflow.Chart', 'Path', [mdl '/TrafficLightController']);
buildTrafficLightChart(tlChart);

add_line(mdl, 'GreenDur/1',  'TrafficLightController/1', 'autorouting', 'on');
add_line(mdl, 'YellowDur/1', 'TrafficLightController/2', 'autorouting', 'on');
add_line(mdl, 'RedDur/1',    'TrafficLightController/3', 'autorouting', 'on');

% -------------------------------------------------------------------------
% 2. Intersection Environment & Lead Vehicle Generator (MATLAB Function)
% -------------------------------------------------------------------------
add_block('simulink/Sources/Clock', [mdl '/SimClock'], ...
    'Position', [40, 310, 80, 340]);

add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/IntersectionEnv'], ...
    'Position', [170, 290, 340, 420]);

envEm = bdObj.find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/IntersectionEnv']);
envEm.Script = sprintf([ ...
    'function [stopLineDist, leadDetected, leadDist, leadSpeed] = IntersectionEnv(t, egoX)\n' ...
    '%% Compute front-bumper stop-line distance and deterministic early lead vehicle\n' ...
    'stopLineX = 65.0;\n' ...
    'frontOverhang = 2.35;\n' ...
    'stopLineDist = stopLineX - egoX - frontOverhang;\n' ...
    'if t < 1.8\n' ...
    '    leadDetected = 1.0;\n' ...
    '    leadSpeed = 9.0;\n' ...
    '    leadCenterX = 24.0 + leadSpeed * t;\n' ...
    '    leadDist = max(0.0, leadCenterX - egoX - 4.7);\n' ...
    'else\n' ...
    '    leadDetected = 0.0;\n' ...
    '    leadDist = 500.0;\n' ...
    '    leadSpeed = 12.0;\n' ...
    'end\n' ...
    'end\n']);

add_line(mdl, 'SimClock/1', 'IntersectionEnv/1', 'autorouting', 'on');

% -------------------------------------------------------------------------
% 3. Ego Negotiation Planner Stateflow Chart
% -------------------------------------------------------------------------
add_block('sflib/Chart', [mdl '/EgoNegotiationPlanner'], ...
    'Position', [440, 110, 650, 390]);
egoChart = bdObj.find('-isa', 'Stateflow.Chart', 'Path', [mdl '/EgoNegotiationPlanner']);
buildEgoNegotiationChart(egoChart);

add_line(mdl, 'TrafficLightController/1', 'EgoNegotiationPlanner/1', 'autorouting', 'on');
add_line(mdl, 'IntersectionEnv/1',        'EgoNegotiationPlanner/2', 'autorouting', 'on');
add_line(mdl, 'IntersectionEnv/2',        'EgoNegotiationPlanner/3', 'autorouting', 'on');
add_line(mdl, 'IntersectionEnv/3',        'EgoNegotiationPlanner/4', 'autorouting', 'on');
add_line(mdl, 'IntersectionEnv/4',        'EgoNegotiationPlanner/5', 'autorouting', 'on');

% -------------------------------------------------------------------------
% 4. Longitudinal Stanley Controller + Closed-Loop Plant
% -------------------------------------------------------------------------
add_block('drivingvehiclecontroller/Longitudinal Controller Stanley', ...
    [mdl '/LongitudinalController'], ...
    'Position', [740, 170, 910, 310]);
set_param([mdl '/LongitudinalController'], ...
    'Kp', '2.5', ...
    'Ki', '1.0', ...
    'SampleTime', '0.05', ...
    'MaxAcceleration', '3.0', ...
    'MaxDeceleration', '6.0');

add_block('simulink/Sources/Constant', [mdl '/ForwardDir'], ...
    'Value', '1', 'SampleTime', '0.05', ...
    'Position', [660, 240, 695, 265]);
add_block('simulink/Sources/Constant', [mdl '/ResetCtrl'], ...
    'Value', '0', 'SampleTime', '0.05', ...
    'Position', [660, 280, 695, 305]);

add_block('simulink/Math Operations/Subtract', [mdl '/NetAccel'], ...
    'Position', [960, 195, 995, 245]);

add_block('simulink/Discontinuities/Saturation', [mdl '/AccelSat'], ...
    'UpperLimit', '3.0', 'LowerLimit', '-6.0', ...
    'Position', [1030, 205, 1065, 235]);

add_block('simulink/Discrete/Discrete-Time Integrator', [mdl '/VelIntegrator'], ...
    'SampleTime', '0.05', ...
    'InitialCondition', '12.0', ...
    'LimitOutput', 'on', ...
    'LowerSaturationLimit', '0.0', ...
    'UpperSaturationLimit', '35.0', ...
    'Position', [1120, 202, 1170, 238]);

add_block('simulink/Discrete/Discrete-Time Integrator', [mdl '/PosIntegrator'], ...
    'SampleTime', '0.05', ...
    'InitialCondition', '0.0', ...
    'Position', [1235, 202, 1285, 238]);

add_line(mdl, 'EgoNegotiationPlanner/2', 'LongitudinalController/1', 'autorouting', 'on');
add_line(mdl, 'ForwardDir/1',            'LongitudinalController/3', 'autorouting', 'on');
add_line(mdl, 'ResetCtrl/1',             'LongitudinalController/4', 'autorouting', 'on');

add_line(mdl, 'LongitudinalController/1', 'NetAccel/1', 'autorouting', 'on');
add_line(mdl, 'LongitudinalController/2', 'NetAccel/2', 'autorouting', 'on');
add_line(mdl, 'NetAccel/1',               'AccelSat/1', 'autorouting', 'on');
add_line(mdl, 'AccelSat/1',               'VelIntegrator/1', 'autorouting', 'on');
add_line(mdl, 'VelIntegrator/1',          'PosIntegrator/1', 'autorouting', 'on');

% Feedback lines (no algebraic loops because integrators have no direct feedthrough)
add_line(mdl, 'VelIntegrator/1', 'LongitudinalController/2', 'autorouting', 'on');
add_line(mdl, 'VelIntegrator/1', 'EgoNegotiationPlanner/6',  'autorouting', 'on');
add_line(mdl, 'PosIntegrator/1', 'IntersectionEnv/2',        'autorouting', 'on');

% -------------------------------------------------------------------------
% 5. Outports & Signal Logging (logsout + yout compatibility)
% -------------------------------------------------------------------------
add_block('simulink/Sinks/Out1', [mdl '/OutPrimaryLight'], ...
    'Position', [410, 40, 440, 56]);
add_block('simulink/Sinks/Out1', [mdl '/OutBehaviorState'], ...
    'Position', [740, 80, 770, 96]);
add_block('simulink/Sinks/Out1', [mdl '/OutEgoSpeed'], ...
    'Position', [1240, 120, 1270, 136]);

add_line(mdl, 'TrafficLightController/1', 'OutPrimaryLight/1', 'autorouting', 'on');
add_line(mdl, 'EgoNegotiationPlanner/1',  'OutBehaviorState/1', 'autorouting', 'on');
add_line(mdl, 'VelIntegrator/1',          'OutEgoSpeed/1', 'autorouting', 'on');

% Mark key signals for logsout streaming with exact shared names
logSignal([mdl '/TrafficLightController'], 1, 'primaryLightState');
logSignal([mdl '/TrafficLightController'], 2, 'crossLightState');
logSignal([mdl '/EgoNegotiationPlanner'],  1, 'egoBehaviorState');
logSignal([mdl '/EgoNegotiationPlanner'],  2, 'targetSpeed');
logSignal([mdl '/IntersectionEnv'],        1, 'stopLineDist');
logSignal([mdl '/AccelSat'],               1, 'accelCmd');
logSignal([mdl '/VelIntegrator'],          1, 'egoSpeed');
logSignal([mdl '/PosIntegrator'],          1, 'egoX');

save_system(mdl, modelPath);
close_system(mdl, 0);
end

%% ---- Chart Builders ----

function buildTrafficLightChart(ch)
ch.ChartUpdate = 'DISCRETE';
ch.SampleTime = '0.05';

dG = Stateflow.Data(ch); dG.Name = 'greenDur';  dG.Scope = 'Input';  dG.DataType = 'double';
dY = Stateflow.Data(ch); dY.Name = 'yellowDur'; dY.Scope = 'Input';  dY.DataType = 'double';
dR = Stateflow.Data(ch); dR.Name = 'redDur';    dR.Scope = 'Input';  dR.DataType = 'double';
dP = Stateflow.Data(ch); dP.Name = 'primaryLightState'; dP.Scope = 'Output'; dP.DataType = 'int32';
dC = Stateflow.Data(ch); dC.Name = 'crossLightState';   dC.Scope = 'Output'; dC.DataType = 'int32';

% Disjoint non-overlapping state rects
sG = Stateflow.State(ch);
sG.Name = 'Green';
sG.Position = [60, 60, 180, 90];
sG.LabelString = sprintf('Green\nentry:\nprimaryLightState = int32(1);\ncrossLightState = int32(3);');

sY = Stateflow.State(ch);
sY.Name = 'Yellow';
sY.Position = [320, 60, 180, 90];
sY.LabelString = sprintf('Yellow\nentry:\nprimaryLightState = int32(2);\ncrossLightState = int32(3);');

sR = Stateflow.State(ch);
sR.Name = 'Red';
sR.Position = [190, 220, 180, 90];
sR.LabelString = sprintf('Red\nentry:\nprimaryLightState = int32(3);\ncrossLightState = int32(1);');

t0 = Stateflow.Transition(ch);
t0.Destination = sG;
t0.DestinationOClock = 9;
t0.SourceEndpoint = [20, 105];
t0.Midpoint = [40, 105];

tGY = Stateflow.Transition(ch);
tGY.Source = sG;
tGY.Destination = sY;
tGY.LabelString = '[after(greenDur, sec)]';

tYR = Stateflow.Transition(ch);
tYR.Source = sY;
tYR.Destination = sR;
tYR.LabelString = '[after(yellowDur, sec)]';

tRG = Stateflow.Transition(ch);
tRG.Source = sR;
tRG.Destination = sG;
tRG.LabelString = '[after(redDur, sec)]';
end

function buildEgoNegotiationChart(ch)
ch.ChartUpdate = 'DISCRETE';
ch.SampleTime = '0.05';

% Inputs (all referenced in transitions/actions)
dTL  = Stateflow.Data(ch); dTL.Name  = 'tlState';      dTL.Scope  = 'Input'; dTL.DataType  = 'int32';
dSL  = Stateflow.Data(ch); dSL.Name  = 'stopLineDist'; dSL.Scope  = 'Input'; dSL.DataType  = 'double';
dLD  = Stateflow.Data(ch); dLD.Name  = 'leadDetected'; dLD.Scope  = 'Input'; dLD.DataType  = 'double';
dLDs = Stateflow.Data(ch); dLDs.Name = 'leadDist';     dLDs.Scope = 'Input'; dLDs.DataType  = 'double';
dLSp = Stateflow.Data(ch); dLSp.Name = 'leadSpeed';    dLSp.Scope = 'Input'; dLSp.DataType  = 'double';
dESp = Stateflow.Data(ch); dESp.Name = 'egoSpeed';     dESp.Scope = 'Input'; dESp.DataType  = 'double';

% Outputs
dBeh = Stateflow.Data(ch); dBeh.Name = 'egoBehaviorState'; dBeh.Scope = 'Output'; dBeh.DataType = 'int32';
dVrf = Stateflow.Data(ch); dVrf.Name = 'targetSpeed';      dVrf.Scope = 'Output'; dVrf.DataType = 'double';

% Disjoint state positions (non-overlapping grid)
sCruise = Stateflow.State(ch);
sCruise.Name = 'Cruise';
sCruise.Position = [60, 50, 220, 100];
sCruise.LabelString = sprintf([ ...
    'Cruise\n' ...
    'entry, during:\n' ...
    'egoBehaviorState = int32(1);\n' ...
    'targetSpeed = 12.0;']);

sFollow = Stateflow.State(ch);
sFollow.Name = 'FollowLead';
sFollow.Position = [380, 50, 260, 100];
sFollow.LabelString = sprintf([ ...
    'FollowLead\n' ...
    'entry, during:\n' ...
    'egoBehaviorState = int32(2);\n' ...
    'targetSpeed = min(12.0, max(0.0, leadSpeed + 0.6 * (leadDist - (4.5 + 1.2 * egoSpeed))));']);

sApproach = Stateflow.State(ch);
sApproach.Name = 'ApproachStop';
sApproach.Position = [60, 230, 250, 110];
sApproach.LabelString = sprintf([ ...
    'ApproachStop\n' ...
    'entry, during:\n' ...
    'egoBehaviorState = int32(3);\n' ...
    'targetSpeed = min(12.0, sqrt(2.0 * 2.1 * max(0.0, stopLineDist - 3.0)));']);

sStopped = Stateflow.State(ch);
sStopped.Name = 'StoppedAtLight';
sStopped.Position = [380, 230, 220, 110];
sStopped.LabelString = sprintf([ ...
    'StoppedAtLight\n' ...
    'entry, during:\n' ...
    'egoBehaviorState = int32(4);\n' ...
    'targetSpeed = 0.0;']);

sProceed = Stateflow.State(ch);
sProceed.Name = 'ProceedGreen';
sProceed.Position = [220, 410, 230, 100];
sProceed.LabelString = sprintf([ ...
    'ProceedGreen\n' ...
    'entry, during:\n' ...
    'egoBehaviorState = int32(5);\n' ...
    'targetSpeed = 12.0;']);

% Default transition -> Cruise
tInit = Stateflow.Transition(ch);
tInit.Destination = sCruise;
tInit.DestinationOClock = 9;
tInit.SourceEndpoint = [20, 100];
tInit.Midpoint = [40, 100];

% Transitions from Cruise
tCF = Stateflow.Transition(ch);
tCF.Source = sCruise; tCF.Destination = sFollow;
tCF.LabelString = '[leadDetected > 0.5 && leadDist < 45.0]';

tCA = Stateflow.Transition(ch);
tCA.Source = sCruise; tCA.Destination = sApproach;
tCA.LabelString = '[(tlState == 3 || (tlState == 2 && stopLineDist > max(4.0, egoSpeed * 1.1))) && stopLineDist > -0.4 && stopLineDist <= 55.0]';

% Transitions from FollowLead
tFC = Stateflow.Transition(ch);
tFC.Source = sFollow; tFC.Destination = sCruise;
tFC.LabelString = '[leadDetected < 0.5 || leadDist >= 50.0]';

tFA = Stateflow.Transition(ch);
tFA.Source = sFollow; tFA.Destination = sApproach;
tFA.LabelString = '[(tlState == 3 || tlState == 2) && (leadDetected < 0.5 || leadDist > stopLineDist)]';

% Transitions from ApproachStop
tAS = Stateflow.Transition(ch);
tAS.Source = sApproach; tAS.Destination = sStopped;
tAS.LabelString = '[egoSpeed <= 0.35 && stopLineDist <= 5.5]';

tAP = Stateflow.Transition(ch);
tAP.Source = sApproach; tAP.Destination = sProceed;
tAP.LabelString = '[tlState == 1 || stopLineDist < -0.5]';

tAF = Stateflow.Transition(ch);
tAF.Source = sApproach; tAF.Destination = sFollow;
tAF.LabelString = '[leadDetected > 0.5 && leadDist < max(0.0, stopLineDist - 3.0)]';

% Transitions from StoppedAtLight
tSP = Stateflow.Transition(ch);
tSP.Source = sStopped; tSP.Destination = sProceed;
tSP.LabelString = '[tlState == 1]';

tSF = Stateflow.Transition(ch);
tSF.Source = sStopped; tSF.Destination = sFollow;
tSF.LabelString = '[leadDetected > 0.5 && leadDist < 6.0 && tlState == 1]';

% Transitions from ProceedGreen
tPC = Stateflow.Transition(ch);
tPC.Source = sProceed; tPC.Destination = sCruise;
tPC.LabelString = '[stopLineDist < -5.0]';

tPA = Stateflow.Transition(ch);
tPA.Source = sProceed; tPA.Destination = sApproach;
tPA.LabelString = '[(tlState == 3 || (tlState == 2 && stopLineDist > max(4.0, egoSpeed * 1.1))) && stopLineDist > 1.5 && stopLineDist <= 55.0]';

tPF = Stateflow.Transition(ch);
tPF.Source = sProceed; tPF.Destination = sFollow;
tPF.LabelString = '[leadDetected > 0.5 && leadDist < 45.0]';
end

function logSignal(blkPath, portIdx, sigName)
ph = get_param(blkPath, 'PortHandles');
p = ph.Outport(portIdx);
set_param(p, 'DataLogging', 'on', ...
    'DataLoggingNameMode', 'Custom', ...
    'DataLoggingName', sigName);
lineH = get_param(p, 'Line');
if ishandle(lineH) && lineH > 0
    set_param(lineH, 'Name', sigName);
end
end

function val = getFieldDef(s, field, defaultVal)
if isstruct(s) && isfield(s, field) && ~isempty(s.(field))
    val = s.(field);
else
    val = defaultVal;
end
end
