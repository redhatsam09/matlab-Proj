function nextPose = stepEgoVehiclePlant(egoPose, accelCmd, steerCmd, dt, cfg)
%STEPEGOVEHICLEPLANT Step bicycle kinematic ego plant over timestep dt.
%   nextPose = stepEgoVehiclePlant(egoPose, accelCmd, steerCmd, dt)
%   updates egoPose struct fields [x, y, z, yawDeg, speed, accel].

if nargin < 4
    dt = 0.05;
end
if nargin < 5
    cfg = struct();
end

nextPose = EgoVehiclePlant.stepEgoVehiclePlant(egoPose, accelCmd, steerCmd, dt, cfg);
end
