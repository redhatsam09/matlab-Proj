classdef EgoVehiclePlant
%EGOVEHICLEPLANT Multi-fidelity vehicle plant for closed-loop TLN simulation.
%   Supports three selectable fidelity levels via cfg.fidelity or
%   egoPose.fidelity (default 'kinematic'):
%     1) 'kinematic'       - Exact kinematic bicycle model (default).
%     2) 'lagged_aero'     - First-order powertrain/brake actuator lag with
%                            aerodynamic drag, rolling resistance, and grade.
%     3) 'dynamic_bicycle' - 3-DOF planar dynamic bicycle model with
%                            longitudinal weight transfer, Pacejka-like tanh
%                            lateral tire saturation, combined longitudinal /
%                            lateral grip cap scaled by roadFriction (mu),
%                            actuator lag, and aero/rolling drag.
%
%   nextPose always preserves [x, y, z, yawDeg, speed, accel] and includes
%   [fidelity, vy, yawRateRad, slipAngleDeg, frontLoadN, rearLoadN].
%
%   Vehicle Dynamics Blockset (vehdynlibeom) alignment:
%     'dynamic_bicycle' uses the same ISO 8855 planar 3-DOF single-track
%     parameterization as 'vehdynlibeom/Vehicle Body 3DOF Single Track'
%     (Mass->m, Lf->a, Lr->b, CgHeight->h, Iz->Izz, Cf->Cy_f, Cr->Cy_r,
%     FrontalArea->Af, Cd->Cd, Gravity->g, RoadFriction->mu, GradeDeg->GndPlnPitch),
%     while adding high-level accelCmd actuator lag, rolling resistance, and
%     low-speed kinematic blending for fast step-by-step MATLAB execution.
%     Use EgoVehiclePlant.toVehicleDynamicsBlocksetParams(...) to export or
%     apply matching parameters to a Simulink VDBS block.

    properties
        Fidelity (1,:) char = 'kinematic'
        Wheelbase (1,1) double = 2.8
        MaxAccel (1,1) double = 3.0
        MaxDecel (1,1) double = -6.0
        MaxSteerRad (1,1) double = deg2rad(35.0)

        % Vehicle inertial and geometric parameters
        Mass (1,1) double = 1650.0
        Iz (1,1) double = 2850.0
        Lf (1,1) double = 1.32
        Lr (1,1) double = 1.48
        CgHeight (1,1) double = 0.54

        % Tire cornering stiffness and road friction
        Cf (1,1) double = 75000.0
        Cr (1,1) double = 82000.0
        RoadFriction (1,1) double = 0.90

        % Actuator lag and aerodynamic/rolling resistance parameters
        TauAccel (1,1) double = 0.22
        TauBrake (1,1) double = 0.14
        AirDensity (1,1) double = 1.225
        Cd (1,1) double = 0.30
        FrontalArea (1,1) double = 2.25
        Crr (1,1) double = 0.012
        GradeDeg (1,1) double = 0.0
        Gravity (1,1) double = 9.81
    end

    properties (Access = private)
        HasExplicitFidelity (1,1) logical = false
    end

    methods
        function obj = EgoVehiclePlant(cfg)
            if nargin >= 1 && isstruct(cfg)
                if isfield(cfg, 'fidelity') && ~isempty(cfg.fidelity)
                    obj.Fidelity = normalizeFidelity(cfg.fidelity);
                    obj.HasExplicitFidelity = true;
                end

                hasWb = isfield(cfg, 'wheelbase') && ~isempty(cfg.wheelbase) && isfinite(cfg.wheelbase);
                hasLf = isfield(cfg, 'lf') && ~isempty(cfg.lf) && isfinite(cfg.lf);
                hasLr = isfield(cfg, 'lr') && ~isempty(cfg.lr) && isfinite(cfg.lr);

                if hasWb
                    obj.Wheelbase = max(0.5, double(cfg.wheelbase));
                end
                if hasLf
                    obj.Lf = max(0.1, double(cfg.lf));
                end
                if hasLr
                    obj.Lr = max(0.1, double(cfg.lr));
                end

                if (hasLf || hasLr) && ~hasWb
                    obj.Wheelbase = obj.Lf + obj.Lr;
                elseif hasWb && ~hasLf && ~hasLr
                    obj.Lf = obj.Wheelbase * (1.32 / 2.8);
                    obj.Lr = obj.Wheelbase * (1.48 / 2.8);
                end

                obj.MaxAccel = readCfgScalar(cfg, {'maxAccel'}, obj.MaxAccel);
                obj.MaxDecel = readCfgScalar(cfg, {'maxDecel'}, obj.MaxDecel);
                obj.MaxSteerRad = readCfgScalar(cfg, {'maxSteerRad'}, obj.MaxSteerRad);
                obj.Mass = max(100.0, readCfgScalar(cfg, {'mass'}, obj.Mass));
                obj.Iz = max(100.0, readCfgScalar(cfg, {'Iz', 'iz'}, obj.Iz));
                obj.CgHeight = max(0.05, readCfgScalar(cfg, {'cgHeight'}, obj.CgHeight));
                obj.Cf = max(1000.0, readCfgScalar(cfg, {'Cf', 'cf'}, obj.Cf));
                obj.Cr = max(1000.0, readCfgScalar(cfg, {'Cr', 'cr'}, obj.Cr));
                obj.RoadFriction = max(0.05, readCfgScalar(cfg, {'roadFriction', 'mu'}, obj.RoadFriction));
                obj.TauAccel = max(0.0, readCfgScalar(cfg, {'tauAccel'}, obj.TauAccel));
                obj.TauBrake = max(0.0, readCfgScalar(cfg, {'tauBrake'}, obj.TauBrake));
                obj.AirDensity = max(0.0, readCfgScalar(cfg, {'rho', 'airDensity'}, obj.AirDensity));
                obj.Cd = max(0.0, readCfgScalar(cfg, {'Cd', 'cd'}, obj.Cd));
                obj.FrontalArea = max(0.0, readCfgScalar(cfg, {'frontalArea', 'area'}, obj.FrontalArea));
                obj.Crr = max(0.0, readCfgScalar(cfg, {'Crr', 'crr'}, obj.Crr));
                obj.GradeDeg = readCfgScalar(cfg, {'gradeDeg'}, obj.GradeDeg);
                obj.Gravity = max(0.1, readCfgScalar(cfg, {'gravity', 'g'}, obj.Gravity));
            end
        end

        function nextPose = step(obj, egoPose, accelCmd, steerCmd, dt, cfg)
            if nargin >= 6 && isstruct(cfg)
                obj = applyStepOverrides(obj, cfg);
            end
            if nargin < 5 || isempty(dt) || ~isfinite(dt) || dt <= 0
                dt = 0.05;
            end

            pose = normalizePoseInput(egoPose);
            mode = obj.Fidelity;
            if ~obj.HasExplicitFidelity && ~isempty(pose.fidelity)
                mode = normalizeFidelity(pose.fidelity);
            end

            switch mode
                case 'kinematic'
                    nextPose = EgoVehiclePlant.integrateBicycle( ...
                        pose, accelCmd, steerCmd, dt, ...
                        obj.Wheelbase, obj.MaxAccel, obj.MaxDecel, obj.MaxSteerRad, ...
                        obj.getParamsStruct());
                case 'lagged_aero'
                    nextPose = EgoVehiclePlant.integrateLaggedAero( ...
                        pose, accelCmd, steerCmd, dt, obj.getParamsStruct());
                case 'dynamic_bicycle'
                    nextPose = EgoVehiclePlant.integrateDynamicBicycle( ...
                        pose, accelCmd, steerCmd, dt, obj.getParamsStruct());
            end
        end
    end

    methods (Access = private)
        function params = getParamsStruct(obj)
            params = struct( ...
                'wheelbase', obj.Wheelbase, ...
                'maxAccel', obj.MaxAccel, ...
                'maxDecel', obj.MaxDecel, ...
                'maxSteerRad', obj.MaxSteerRad, ...
                'mass', obj.Mass, ...
                'Iz', obj.Iz, ...
                'lf', obj.Lf, ...
                'lr', obj.Lr, ...
                'cgHeight', obj.CgHeight, ...
                'Cf', obj.Cf, ...
                'Cr', obj.Cr, ...
                'roadFriction', obj.RoadFriction, ...
                'tauAccel', obj.TauAccel, ...
                'tauBrake', obj.TauBrake, ...
                'rho', obj.AirDensity, ...
                'Cd', obj.Cd, ...
                'frontalArea', obj.FrontalArea, ...
                'Crr', obj.Crr, ...
                'gradeDeg', obj.GradeDeg, ...
                'gravity', obj.Gravity);
        end

        function obj = applyStepOverrides(obj, cfg)
            if isfield(cfg, 'fidelity') && ~isempty(cfg.fidelity)
                obj.Fidelity = normalizeFidelity(cfg.fidelity);
                obj.HasExplicitFidelity = true;
            end
            obj.RoadFriction = max(0.05, readCfgScalar(cfg, {'roadFriction', 'mu'}, obj.RoadFriction));
            obj.GradeDeg = readCfgScalar(cfg, {'gradeDeg'}, obj.GradeDeg);
        end
    end

    methods (Static)
        function nextPose = stepEgoVehiclePlant(egoPose, accelCmd, steerCmd, dt, cfg)
            if nargin < 4 || isempty(dt) || ~isfinite(dt) || dt <= 0
                dt = 0.05;
            end
            if nargin < 5 || isempty(cfg)
                cfg = struct();
            end
            plant = EgoVehiclePlant(cfg);
            nextPose = plant.step(egoPose, accelCmd, steerCmd, dt);
        end

        function nextPose = integrateBicycle(egoPose, accelCmd, steerCmd, dt, wheelbase, maxAccel, maxDecel, maxSteerRad, params)
            if nargin < 4 || isempty(dt) || ~isfinite(dt) || dt <= 0
                dt = 0.05;
            end
            if nargin < 5 || isempty(wheelbase), wheelbase = 2.8; end
            if nargin < 6 || isempty(maxAccel), maxAccel = 3.0; end
            if nargin < 7 || isempty(maxDecel), maxDecel = -6.0; end
            if nargin < 8 || isempty(maxSteerRad), maxSteerRad = deg2rad(35.0); end
            if nargin < 9 || isempty(params)
                params = defaultParams();
            end

            pose = normalizePoseInput(egoPose);
            [aCmd, delta] = clampCommands(accelCmd, steerCmd, maxAccel, maxDecel, maxSteerRad);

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
            yawDegNext = wrapAngleDeg(rad2deg(yawRad + yawRate * dt));

            [frontLoadN, rearLoadN] = computeAxleLoads(aActual, params);

            nextPose = buildOutputPose( ...
                xNext, yNext, pose.z, yawDegNext, vNext, aActual, ...
                'kinematic', 0.0, yawRate, 0.0, frontLoadN, rearLoadN);
        end

        function nextPose = integrateLaggedAero(egoPose, accelCmd, steerCmd, dt, params)
            if nargin < 4 || isempty(dt) || ~isfinite(dt) || dt <= 0
                dt = 0.05;
            end
            if nargin < 5 || isempty(params)
                params = defaultParams();
            end

            pose = normalizePoseInput(egoPose);
            [aCmd, delta] = clampCommands(accelCmd, steerCmd, params.maxAccel, params.maxDecel, params.maxSteerRad);

            vPrev = max(0.0, pose.speed);
            aResist = computeResistiveDecel(vPrev, params);

            if aCmd < 0.0
                tau = params.tauBrake;
            else
                tau = params.tauAccel;
            end

            if vPrev <= 0.0 && aCmd <= aResist
                aTarget = 0.0;
            else
                aTarget = aCmd - aResist;
            end

            aFiltered = applyFirstOrderLag(pose.accel, aTarget, dt, tau);
            vRaw = vPrev + aFiltered * dt;
            if vRaw <= 0.0
                vNext = 0.0;
                aActual = (vNext - vPrev) / dt;
            else
                vNext = vRaw;
                aActual = aFiltered;
            end

            vMid = 0.5 * (vPrev + vNext);
            yawRad = deg2rad(pose.yawDeg);
            yawRate = (vMid / params.wheelbase) * tan(delta);
            yawMid = yawRad + 0.5 * yawRate * dt;

            xNext = pose.x + vMid * cos(yawMid) * dt;
            yNext = pose.y + vMid * sin(yawMid) * dt;
            yawDegNext = wrapAngleDeg(rad2deg(yawRad + yawRate * dt));

            [frontLoadN, rearLoadN] = computeAxleLoads(aActual, params);

            nextPose = buildOutputPose( ...
                xNext, yNext, pose.z, yawDegNext, vNext, aActual, ...
                'lagged_aero', 0.0, yawRate, 0.0, frontLoadN, rearLoadN);
        end

        function nextPose = integrateDynamicBicycle(egoPose, accelCmd, steerCmd, dt, params)
            if nargin < 4 || isempty(dt) || ~isfinite(dt) || dt <= 0
                dt = 0.05;
            end
            if nargin < 5 || isempty(params)
                params = defaultParams();
            end

            pose = normalizePoseInput(egoPose);
            [aCmd, delta] = clampCommands(accelCmd, steerCmd, params.maxAccel, params.maxDecel, params.maxSteerRad);

            vx = max(0.0, pose.speed);
            vy = pose.vy;
            r = pose.yawRateRad;
            x = pose.x;
            y = pose.y;
            yawRad = deg2rad(pose.yawDeg);
            axPrev = pose.accel;

            if aCmd < 0.0
                tau = params.tauBrake;
            else
                tau = params.tauAccel;
            end

            % Compute lagged actuator drive/brake acceleration once per step using
            % pose.accel minus current non-actuator longitudinal accelerations so
            % cornering drag and resistive forces never feed back into actuator lag.
            [Fx0, ~, ~, ~] = computeCombinedTireForces( ...
                vx, vy, r, delta, 0.0, 0.5 * params.mass * params.gravity, 0.5 * params.mass * params.gravity, params);
            aResist0 = computeResistiveDecel(vx, params);
            axInertial0 = (Fx0 / params.mass) - aResist0;
            [frontLoad0, rearLoad0] = computeAxleLoads(axInertial0, params);
            [~, ~, ~, FyF0] = computeCombinedTireForces( ...
                vx, vy, r, delta, 0.0, frontLoad0, rearLoad0, params);
            dExt0 = aResist0 + (FyF0 * sin(delta)) / params.mass - vy * r;
            aTargetNet = aCmd - dExt0;
            if vx <= 0.0 && aCmd <= aResist0
                aTargetNet = 0.0;
            end
            aCmdNet = applyFirstOrderLag(axPrev, aTargetNet, dt, tau);
            aDriveBrake = aCmdNet + dExt0;
            if aCmd == 0.0 && axPrev == 0.0
                aDriveBrake = 0.0;
            end
            aDriveBrake = min(params.maxAccel, max(params.maxDecel, aDriveBrake));
            if vx <= 0.0 && aDriveBrake <= 0.0
                aDriveBrake = 0.0;
            end

            % Sub-step integration keeps lateral/yaw tire dynamics stable at low speeds
            nSub = max(10, ceil(dt / 0.002));
            h = dt / nSub;

            vxStart = vx;
            axInertial = axPrev + vy * r;

            for k = 1:nSub
                aResist = computeResistiveDecel(vx, params);
                [frontLoadN, rearLoadN] = computeAxleLoads(axInertial, params);
                [FxTireBody, ~, ~, ~] = computeCombinedTireForces( ...
                    vx, vy, r, delta, aDriveBrake, frontLoadN, rearLoadN, params);
                axBody = (FxTireBody / params.mass) - aResist;

                % Smooth transition between kinematic (v <= 0.5 m/s) and 3-DOF dynamic (v >= 1.5 m/s)
                blend = min(1.0, max(0.0, (vx - 0.5) / 1.0));
                if blend <= 0.0
                    if vx <= 0.0 && axBody <= 0.0
                        axBody = 0.0;
                    end
                    vxNext = max(0.0, vx + axBody * h);
                    vMid = 0.5 * (vx + vxNext);
                    rKin = (vMid / params.wheelbase) * tan(delta);
                    vyNext = 0.0;
                    rNext = rKin;
                    yawMid = yawRad + 0.5 * rKin * h;
                    x = x + vMid * cos(yawMid) * h;
                    y = y + vMid * sin(yawMid) * h;
                    yawRad = yawRad + rKin * h;
                    if vxNext <= 0.0
                        axInertial = (vxNext - vx) / h;
                        rNext = 0.0;
                    else
                        axInertial = axBody;
                    end
                    vx = vxNext;
                    vy = vyNext;
                    r = rNext;
                else
                    [dvx1, dvy1, dr1, dx1, dy1, dpsi1] = dynamicDerivatives( ...
                        vx, vy, r, yawRad, delta, aDriveBrake, aResist, frontLoadN, rearLoadN, params);
                    [dvx2, dvy2, dr2, dx2, dy2, dpsi2] = dynamicDerivatives( ...
                        max(0.0, vx + 0.5 * h * dvx1), vy + 0.5 * h * dvy1, r + 0.5 * h * dr1, ...
                        yawRad + 0.5 * h * dpsi1, delta, aDriveBrake, aResist, frontLoadN, rearLoadN, params);
                    [dvx3, dvy3, dr3, dx3, dy3, dpsi3] = dynamicDerivatives( ...
                        max(0.0, vx + 0.5 * h * dvx2), vy + 0.5 * h * dvy2, r + 0.5 * h * dr2, ...
                        yawRad + 0.5 * h * dpsi2, delta, aDriveBrake, aResist, frontLoadN, rearLoadN, params);
                    [dvx4, dvy4, dr4, dx4, dy4, dpsi4] = dynamicDerivatives( ...
                        max(0.0, vx + h * dvx3), vy + h * dvy3, r + h * dr3, ...
                        yawRad + h * dpsi3, delta, aDriveBrake, aResist, frontLoadN, rearLoadN, params);

                    vxDyn = max(0.0, vx + (h / 6.0) * (dvx1 + 2.0 * dvx2 + 2.0 * dvx3 + dvx4));
                    vyDyn = vy + (h / 6.0) * (dvy1 + 2.0 * dvy2 + 2.0 * dvy3 + dvy4);
                    rDyn = r + (h / 6.0) * (dr1 + 2.0 * dr2 + 2.0 * dr3 + dr4);

                    if blend < 1.0
                        vMid = 0.5 * (vx + vxDyn);
                        rKin = (vMid / params.wheelbase) * tan(delta);
                        vy = blend * vyDyn;
                        r = blend * rDyn + (1.0 - blend) * rKin;
                        yawMid = yawRad + 0.5 * r * h;
                        x = x + (vMid * cos(yawMid) - vy * sin(yawMid)) * h;
                        y = y + (vMid * sin(yawMid) + vy * cos(yawMid)) * h;
                        yawRad = yawRad + r * h;
                    else
                        x = x + (h / 6.0) * (dx1 + 2.0 * dx2 + 2.0 * dx3 + dx4);
                        y = y + (h / 6.0) * (dy1 + 2.0 * dy2 + 2.0 * dy3 + dy4);
                        yawRad = yawRad + (h / 6.0) * (dpsi1 + 2.0 * dpsi2 + 2.0 * dpsi3 + dpsi4);
                        vy = vyDyn;
                        r = rDyn;
                    end

                    if vxDyn <= 0.0
                        axInertial = (vxDyn - vx) / h;
                        vy = 0.0;
                        r = 0.0;
                    else
                        axInertial = axBody;
                    end
                    vx = vxDyn;
                end
            end

            if vx <= 0.05
                vy = 0.0;
                if vx <= 0.0
                    r = 0.0;
                end
            end

            if vx > 0.1
                slipAngleDeg = rad2deg(atan2(vy, vx));
            else
                slipAngleDeg = 0.0;
            end

            aActual = (vx - vxStart) / dt;
            [frontLoadN, rearLoadN] = computeAxleLoads(axInertial, params);
            yawDegNext = wrapAngleDeg(rad2deg(yawRad));

            nextPose = buildOutputPose( ...
                x, y, pose.z, yawDegNext, vx, aActual, ...
                'dynamic_bicycle', vy, r, slipAngleDeg, frontLoadN, rearLoadN);
        end

        function vdbs = toVehicleDynamicsBlocksetParams(cfgOrPlant, initialPose)
            %TOVEHICLEDYNAMICSBLOCKSETPARAMS Map EgoVehiclePlant parameters to vehdynlibeom.
            %   vdbs = EgoVehiclePlant.toVehicleDynamicsBlocksetParams(cfgOrPlant, initialPose)
            %   returns parameter mappings aligned with Vehicle Dynamics Blockset
            %   'vehdynlibeom/Vehicle Body 3DOF Single Track' and
            %   'vehdynlibeom/Bicycle Model - Velocity Input'.
            if nargin < 1 || isempty(cfgOrPlant)
                plant = EgoVehiclePlant();
            elseif isa(cfgOrPlant, 'EgoVehiclePlant')
                plant = cfgOrPlant;
            else
                plant = EgoVehiclePlant(cfgOrPlant);
            end
            if nargin < 2 || isempty(initialPose)
                pose = normalizePoseInput(struct());
            else
                pose = normalizePoseInput(initialPose);
            end

            vdbs = struct();
            vdbs.referenceBlock = 'vehdynlibeom/Vehicle Body 3DOF Single Track';
            vdbs.kinematicReferenceBlock = 'vehdynlibeom/Bicycle Model - Velocity Input';
            vdbs.hasToolbox = logical(license('test', 'Vehicle_Dynamics_Blockset')) || ...
                (exist('vehdynlibeom', 'file') == 4);
            vdbs.blockParams = struct( ...
                'trackMode', 'Single (bicycle)', ...
                'CalphaMode', 'Constant', ...
                'm', num2str(plant.Mass, '%.6g'), ...
                'a', num2str(plant.Lf, '%.6g'), ...
                'b', num2str(plant.Lr, '%.6g'), ...
                'h', num2str(plant.CgHeight, '%.6g'), ...
                'Izz', num2str(plant.Iz, '%.6g'), ...
                'Cy_f', num2str(plant.Cf, '%.6g'), ...
                'Cy_r', num2str(plant.Cr, '%.6g'), ...
                'Af', num2str(plant.FrontalArea, '%.6g'), ...
                'Cd', num2str(plant.Cd, '%.6g'), ...
                'g', num2str(plant.Gravity, '%.6g'), ...
                'mu', num2str(plant.RoadFriction, '%.6g'), ...
                'GndPlnPitch', num2str(deg2rad(plant.GradeDeg), '%.6g'), ...
                'X_o', num2str(pose.x, '%.6g'), ...
                'Y_o', num2str(pose.y, '%.6g'), ...
                'xdot_o', num2str(pose.speed, '%.6g'), ...
                'ydot_o', num2str(pose.vy, '%.6g'), ...
                'psi_o', num2str(deg2rad(pose.yawDeg), '%.6g'), ...
                'r_o', num2str(pose.yawRateRad, '%.6g'));
            vdbs.notes = ['Aligned with vehdynlibeom/Vehicle Body 3DOF Single Track (ISO 8855: ' ...
                '+X forward, +Y left, +Z up).'];
        end

        function applyToVehicleBody3DOFBlock(blkPath, cfgOrPlant, initialPose)
            %APPLYTOVEHICLEBODY3DOFBLOCK Configure a Simulink VDBS 3DOF Single Track block.
            if nargin < 2, cfgOrPlant = []; end
            if nargin < 3, initialPose = []; end
            vdbs = EgoVehiclePlant.toVehicleDynamicsBlocksetParams(cfgOrPlant, initialPose);
            bp = vdbs.blockParams;
            fns = fieldnames(bp);
            args = cell(1, 2 * numel(fns));
            for i = 1:numel(fns)
                args{2*i - 1} = fns{i};
                args{2*i} = bp.(fns{i});
            end
            set_param(blkPath, args{:});
        end
    end
end

function [dvx, dvy, dr, dx, dy, dpsi] = dynamicDerivatives( ...
        vx, vy, r, yawRad, delta, aDriveBrake, aResist, frontLoadN, rearLoadN, params)
[FxTireBody, FyTireBody, MzTire] = computeCombinedTireForces( ...
    vx, vy, r, delta, aDriveBrake, frontLoadN, rearLoadN, params);

dvx = (FxTireBody / params.mass) - aResist + vy * r;
if vx <= 0.0 && dvx < 0.0
    dvx = 0.0;
end
dvy = (FyTireBody / params.mass) - vx * r;
dr = MzTire / params.Iz;

c = cos(yawRad);
s = sin(yawRad);
dx = vx * c - vy * s;
dy = vx * s + vy * c;
dpsi = r;
end

function [FxTireBody, FyTireBody, MzTire, FyF] = computeCombinedTireForces( ...
        vx, vy, r, delta, aDriveBrake, frontLoadN, rearLoadN, params)
vxSafe = max(0.5, vx);
mu = params.roadFriction;

% Front/rear slip angles (positive delta turns left -> positive alphaF)
alphaF = delta - atan2(vy + params.lf * r, vxSafe);
alphaR = -atan2(vy - params.lr * r, vxSafe);

FxTotalReq = params.mass * aDriveBrake;
if FxTotalReq < 0.0
    % Realistic front-biased brake proportioning (72% front / 28% rear)
    FxFReq = 0.72 * FxTotalReq;
    FxRReq = 0.28 * FxTotalReq;
else
    % Front-wheel drive distribution
    FxFReq = FxTotalReq;
    FxRReq = 0.0;
end

FxMaxF = mu * frontLoadN;
FxMaxR = mu * rearLoadN;

FxF = sign(FxFReq) * min(abs(FxFReq), FxMaxF);
FxR = sign(FxRReq) * min(abs(FxRReq), FxMaxR);

% Remaining lateral grip capacity on each axle via friction circle
FyMaxF = sqrt(max(0.0, FxMaxF^2 - FxF^2));
FyMaxR = sqrt(max(0.0, FxMaxR^2 - FxR^2));

% Pacejka-like tanh lateral saturation preserving linear Cf/Cr at small slip
if FyMaxF > 1.0
    FyF = FyMaxF * tanh((params.Cf * alphaF) / FyMaxF);
else
    FyF = 0.0;
end
if FyMaxR > 1.0
    FyR = FyMaxR * tanh((params.Cr * alphaR) / FyMaxR);
else
    FyR = 0.0;
end

cDel = cos(delta);
sDel = sin(delta);

FxTireBody = FxF * cDel - FyF * sDel + FxR;
FyTireBody = FxF * sDel + FyF * cDel + FyR;
MzTire = params.lf * (FxF * sDel + FyF * cDel) - params.lr * FyR;
end

function [frontLoadN, rearLoadN] = computeAxleLoads(ax, params)
L = max(0.5, params.lf + params.lr);
normalWeight = params.mass * params.gravity * cosd(params.gradeDeg);
staticFront = normalWeight * (params.lr / L);
dFz = (params.mass * ax * params.cgHeight) / L;
frontLoadN = min(0.95 * normalWeight, max(0.05 * normalWeight, staticFront - dFz));
rearLoadN = normalWeight - frontLoadN;
end

function aResist = computeResistiveDecel(v, params)
vPos = max(0.0, v);
aAero = 0.5 * params.rho * params.Cd * params.frontalArea * (vPos^2) / params.mass;
aRoll = params.Crr * params.gravity * cosd(params.gradeDeg);
aGrade = params.gravity * sind(params.gradeDeg);
aResist = aAero + aRoll + aGrade;
end

function aNext = applyFirstOrderLag(aPrev, aTarget, dt, tau)
if tau <= 0.0
    aNext = aTarget;
else
    alpha = 1.0 - exp(-dt / tau);
    aNext = aPrev + alpha * (aTarget - aPrev);
end
end

function [aCmd, delta] = clampCommands(accelCmd, steerCmd, maxAccel, maxDecel, maxSteerRad)
if ~isfinite(accelCmd)
    accelCmd = 0.0;
end
if ~isfinite(steerCmd)
    steerCmd = 0.0;
end
aCmd = min(maxAccel, max(maxDecel, double(accelCmd)));
delta = min(maxSteerRad, max(-maxSteerRad, double(steerCmd)));
end

function angDeg = wrapAngleDeg(rawDeg)
angDeg = mod(rawDeg + 180.0, 360.0) - 180.0;
end

function nextPose = buildOutputPose(x, y, z, yawDeg, speed, accel, fidelity, vy, yawRateRad, slipAngleDeg, frontLoadN, rearLoadN)
nextPose = struct( ...
    'x', x, ...
    'y', y, ...
    'z', z, ...
    'yawDeg', yawDeg, ...
    'speed', speed, ...
    'accel', accel, ...
    'fidelity', char(fidelity), ...
    'vy', vy, ...
    'yawRateRad', yawRateRad, ...
    'slipAngleDeg', slipAngleDeg, ...
    'frontLoadN', frontLoadN, ...
    'rearLoadN', rearLoadN);
end

function pose = normalizePoseInput(p)
if isnumeric(p) && numel(p) >= 5
    pose = struct( ...
        'x', finiteOrZero(p(1)), ...
        'y', finiteOrZero(p(2)), ...
        'z', finiteOrZero(p(3)), ...
        'yawDeg', finiteOrZero(p(4)), ...
        'speed', max(0.0, finiteOrZero(p(5))), ...
        'accel', 0.0, ...
        'vy', 0.0, ...
        'yawRateRad', 0.0, ...
        'fidelity', '');
    if numel(p) >= 6
        pose.accel = finiteOrZero(p(6));
    end
    return;
end
pose = struct( ...
    'x', 0.0, ...
    'y', 0.0, ...
    'z', 0.0, ...
    'yawDeg', 0.0, ...
    'speed', 0.0, ...
    'accel', 0.0, ...
    'vy', 0.0, ...
    'yawRateRad', 0.0, ...
    'fidelity', '');
if isstruct(p)
    fns = {'x', 'y', 'z', 'yawDeg', 'speed', 'accel', 'vy', 'yawRateRad'};
    for i = 1:numel(fns)
        fn = fns{i};
        if isfield(p, fn) && ~isempty(p.(fn)) && isfinite(p.(fn))
            pose.(fn) = double(p.(fn));
        end
    end
    pose.speed = max(0.0, pose.speed);
    if isfield(p, 'fidelity') && ~isempty(p.fidelity)
        pose.fidelity = normalizeFidelity(p.fidelity);
    end
end
end

function val = finiteOrZero(x)
if isfinite(x)
    val = double(x);
else
    val = 0.0;
end
end

function mode = normalizeFidelity(raw)
mode = lower(strtrim(char(string(raw))));
if isempty(mode)
    mode = 'kinematic';
    return;
end
if ~any(strcmp(mode, {'kinematic', 'lagged_aero', 'dynamic_bicycle'}))
    error('EgoVehiclePlant:InvalidFidelity', ...
        'Unsupported fidelity "%s". Expected kinematic, lagged_aero, or dynamic_bicycle.', mode);
end
end

function val = readCfgScalar(cfg, names, defaultVal)
val = defaultVal;
for i = 1:numel(names)
    fn = names{i};
    if isfield(cfg, fn) && ~isempty(cfg.(fn)) && isfinite(cfg.(fn))
        val = double(cfg.(fn));
        return;
    end
end
end

function params = defaultParams()
params = struct( ...
    'wheelbase', 2.8, ...
    'maxAccel', 3.0, ...
    'maxDecel', -6.0, ...
    'maxSteerRad', deg2rad(35.0), ...
    'mass', 1650.0, ...
    'Iz', 2850.0, ...
    'lf', 1.32, ...
    'lr', 1.48, ...
    'cgHeight', 0.54, ...
    'Cf', 75000.0, ...
    'Cr', 82000.0, ...
    'roadFriction', 0.90, ...
    'tauAccel', 0.22, ...
    'tauBrake', 0.14, ...
    'rho', 1.225, ...
    'Cd', 0.30, ...
    'frontalArea', 2.25, ...
    'Crr', 0.012, ...
    'gradeDeg', 0.0, ...
    'gravity', 9.81);
end
