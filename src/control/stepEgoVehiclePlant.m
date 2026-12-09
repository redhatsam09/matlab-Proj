function nextPose = stepEgoVehiclePlant(egoPose, accelCmd, steerCmd, dt, cfg)
%STEPEGOVEHICLEPLANT Step multi-fidelity ego vehicle plant over timestep dt.
%   nextPose = stepEgoVehiclePlant(egoPose, accelCmd, steerCmd, dt, cfg)
%   updates egoPose struct fields [x, y, z, yawDeg, speed, accel] and
%   returns fidelity-dependent dynamic states [fidelity, vy, yawRateRad,
%   slipAngleDeg, frontLoadN, rearLoadN].

if nargin < 4 || isempty(dt) || ~isfinite(dt) || dt <= 0
    dt = 0.05;
end
if nargin < 5 || isempty(cfg)
    cfg = struct();
end

nextPose = EgoVehiclePlant.stepEgoVehiclePlant(egoPose, accelCmd, steerCmd, dt, cfg);
end
