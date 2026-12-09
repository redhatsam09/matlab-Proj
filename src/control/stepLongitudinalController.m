function ctrlOut = stepLongitudinalController(egoPose, tlDet, fused, plannerState, ctrlCfg)
%STEPLONGITUDINALCONTROLLER Step closed-loop Stateflow+MPC+Stanley controller.
%   ctrlOut = stepLongitudinalController(egoPose, tlDet, fused, plannerState, ctrlCfg)
%   computes bounded accelCmd [-6, +3] m/s^2, steerCmd (rad), targetSpeed,
%   egoBehaviorState (1..5), egoBehaviorLabel, and nextPlannerState.

if nargin < 2, tlDet = struct(); end
if nargin < 3, fused = struct(); end
if nargin < 4, plannerState = struct(); end
if nargin < 5, ctrlCfg = struct(); end

ctrlOut = LongitudinalNegotiationController.stepLongitudinalController( ...
    egoPose, tlDet, fused, plannerState, ctrlCfg);
end
