classdef EgoVehiclePlant
%EGOVEHICLEPLANT Kinematic bicycle vehicle plant for closed-loop TLN simulation.
%   Updates ego vehicle pose [x, y, z, yawDeg, speed, accel] over timestep dt
%   under bounded longitudinal acceleration and front-wheel steering inputs.

    properties
        Wheelbase (1,1) double = 2.8
        MaxAccel (1,1) double = 3.0
        MaxDecel (1,1) double = -6.0
        MaxSteerRad (1,1) double = deg2rad(35.0)
    end

    methods
        function obj = EgoVehiclePlant(cfg)
            if nargin >= 1 && isstruct(cfg)
                if isfield(cfg, 'wheelbase') && ~isempty(cfg.wheelbase)
                    obj.Wheelbase = double(cfg.wheelbase);
                end
                if isfield(cfg, 'maxAccel') && ~isempty(cfg.maxAccel)
                    obj.MaxAccel = double(cfg.maxAccel);
                end
                if isfield(cfg, 'maxDecel') && ~isempty(cfg.maxDecel)
                    obj.MaxDecel = double(cfg.maxDecel);
                end
                if isfield(cfg, 'maxSteerRad') && ~isempty(cfg.maxSteerRad)
                    obj.MaxSteerRad = double(cfg.maxSteerRad);
                end
            end
        end

        function nextPose = step(obj, egoPose, accelCmd, steerCmd, dt)
            nextPose = EgoVehiclePlant.integrateBicycle( ...
                egoPose, accelCmd, steerCmd, dt, ...
                obj.Wheelbase, obj.MaxAccel, obj.MaxDecel, obj.MaxSteerRad);
        end
    end

    methods (Static)
        function nextPose = stepEgoVehiclePlant(egoPose, accelCmd, steerCmd, dt, cfg)
            if nargin < 5
                cfg = struct();
            end
            plant = EgoVehiclePlant(cfg);
            nextPose = plant.step(egoPose, accelCmd, steerCmd, dt);
        end

        function nextPose = integrateBicycle(egoPose, accelCmd, steerCmd, dt, wheelbase, maxAccel, maxDecel, maxSteerRad)
            if nargin < 4 || isempty(dt) || ~isfinite(dt) || dt <= 0
                dt = 0.05;
            end
            if nargin < 5 || isempty(wheelbase), wheelbase = 2.8; end
            if nargin < 6 || isempty(maxAccel), maxAccel = 3.0; end
            if nargin < 7 || isempty(maxDecel), maxDecel = -6.0; end
            if nargin < 8 || isempty(maxSteerRad), maxSteerRad = deg2rad(35.0); end

            pose = normalizePoseInput(egoPose);

            if ~isfinite(accelCmd)
                accelCmd = 0.0;
            end
            if ~isfinite(steerCmd)
                steerCmd = 0.0;
            end

            aCmd = min(maxAccel, max(maxDecel, double(accelCmd)));
            delta = min(maxSteerRad, max(-maxSteerRad, double(steerCmd)));

            vPrev = max(0.0, pose.speed);
            vRaw = vPrev + aCmd * dt;
            if vRaw <= 0.0
                vNext = 0.0;
                aActual = (vNext - vPrev) / dt;
            else
                vNext = vRaw;
                aActual = aCmd;
            end

            vMid = 0.5 * (vPrev + vNext);
            yawRad = deg2rad(pose.yawDeg);
            yawRate = (vMid / wheelbase) * tan(delta);
            yawMid = yawRad + 0.5 * yawRate * dt;

            xNext = pose.x + vMid * cos(yawMid) * dt;
            yNext = pose.y + vMid * sin(yawMid) * dt;
            yawDegNext = mod(rad2deg(yawRad + yawRate * dt) + 180.0, 360.0) - 180.0;

            nextPose = struct( ...
                'x', xNext, ...
                'y', yNext, ...
                'z', pose.z, ...
                'yawDeg', yawDegNext, ...
                'speed', vNext, ...
                'accel', aActual);
        end
    end
end

function pose = normalizePoseInput(p)
if isnumeric(p) && numel(p) >= 5
    pose = struct( ...
        'x', double(p(1)), ...
        'y', double(p(2)), ...
        'z', double(p(3)), ...
        'yawDeg', double(p(4)), ...
        'speed', double(p(5)), ...
        'accel', 0.0);
    if numel(p) >= 6
        pose.accel = double(p(6));
    end
    return;
end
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
