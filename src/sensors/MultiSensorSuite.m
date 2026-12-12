classdef MultiSensorSuite < handle
    %MULTISENSORSUITE Wrapper around Driving Vision, Radar, and LiDAR sensors.
    %   Holds visionDetectionGenerator, drivingRadarDataGenerator ('Profiles'),
    %   and lidarPointCloudGenerator ('ActorProfiles'). Steps scenario sensors
    %   and augments the resulting pointCloud with 3D traffic light housings/poles
    %   and tree occluder point samples in ego-Cartesian coordinates.

    properties
        VisionDetector
        RadarGenerator
        LidarGenerator
        SampleTime (1,1) double = 0.05
        EgoActorID (1,1) double = 1
        MaxLidarRange (1,1) double = 120.0
    end

    properties (Access = private)
        LastSensorTime (1,1) double = -inf
        StepCount (1,1) double = 0
    end

    methods
        function obj = MultiSensorSuite(cfgOrScenario)
            %MULTISENSORSUITE Construct sensor suite from scenario config struct or drivingScenario.
            scenario = [];
            cameraSensor = [];
            if nargin >= 1 && ~isempty(cfgOrScenario)
                if isstruct(cfgOrScenario)
                    if isfield(cfgOrScenario, 'scenario')
                        scenario = cfgOrScenario.scenario;
                    end
                    if isfield(cfgOrScenario, 'cameraSensor')
                        cameraSensor = cfgOrScenario.cameraSensor;
                    end
                    if isfield(cfgOrScenario, 'dt') && ~isempty(cfgOrScenario.dt)
                        obj.SampleTime = double(cfgOrScenario.dt);
                    end
                elseif isa(cfgOrScenario, 'drivingScenario')
                    scenario = cfgOrScenario;
                end
            end

            if isempty(scenario)
                scenario = drivingScenario('SampleTime', obj.SampleTime);
                road(scenario, [-100 0 0; 100 0 0], 'Lanes', lanespec([1 1], 'Width', 3.8));
                vehicle(scenario, 'ClassID', 1, 'Position', [-91.2, -1.9, 0]);
            else
                obj.SampleTime = double(scenario.SampleTime);
            end

            if isempty(cameraSensor)
                d = fullfile(matlabroot, 'toolbox', 'driving', 'core', 'drivingdata');
                fcw = load(fullfile(d, 'FCWDemoMonoCameraSensor.mat'));
                cameraSensor = fcw.sensor;
            end

            profiles = actorProfiles(scenario);
            dt = obj.SampleTime;

            obj.VisionDetector = visionDetectionGenerator( ...
                'SensorIndex', 1, ...
                'UpdateInterval', dt, ...
                'SensorLocation', cameraSensor.SensorLocation, ...
                'Height', cameraSensor.Height, ...
                'Pitch', cameraSensor.Pitch, ...
                'Yaw', cameraSensor.Yaw, ...
                'Roll', cameraSensor.Roll, ...
                'Intrinsics', cameraSensor.Intrinsics, ...
                'MaxRange', obj.MaxLidarRange, ...
                'FalsePositivesPerImage', 0, ...
                'ActorProfiles', profiles);

            % IMPORTANT: drivingRadarDataGenerator requires 'Profiles' (not 'ActorProfiles')
            % and 'UpdateRate' (not 'UpdateInterval').
            obj.RadarGenerator = drivingRadarDataGenerator( ...
                'SensorIndex', 2, ...
                'UpdateRate', 1.0 / dt, ...
                'MountingLocation', [3.7, 0, 0.2], ...
                'Profiles', profiles, ...
                'TargetReportFormat', 'Detections', ...
                'HasFalseAlarms', false, ...
                'HasElevation', false, ...
                'RangeLimits', [0, obj.MaxLidarRange]);

            obj.LidarGenerator = lidarPointCloudGenerator( ...
                'SensorIndex', 3, ...
                'UpdateInterval', dt, ...
                'SensorLocation', [1.5, 0], ...
                'Height', 1.6, ...
                'ActorProfiles', profiles, ...
                'HasRoadsInputPort', true, ...
                'HasOrganizedOutput', false, ...
                'MaxRange', obj.MaxLidarRange);
        end

        function reset(obj)
            %RESET Reset internal sensor System objects and timing state.
            reset(obj.VisionDetector);
            reset(obj.RadarGenerator);
            reset(obj.LidarGenerator);
            obj.LastSensorTime = -inf;
            obj.StepCount = 0;
        end

        function [visionDets, radarDets, ptCloud] = step(obj, scenario, egoPose, lights, trees, weather)
            %STEP Step driving sensors and augment pointCloud with 3D lights and trees.
            if nargin < 4 || isempty(lights), lights = struct([]); end
            if nargin < 5 || isempty(trees), trees = struct([]); end
            if nargin < 6 || isempty(weather), weather = WeatherModel.create('clear'); end
            weather = WeatherModel.create(weather);

            obj.StepCount = obj.StepCount + 1;
            egoActor = obj.findEgoActor(scenario);

            if ~isempty(egoPose)
                egoStruct = obj.normalizeEgoPose(egoPose, egoActor);
                % Keep scenario ego actor synchronized when no fixed trajectory overrides it
                if ~isempty(egoActor)
                    egoActor.Position = [egoStruct.x, egoStruct.y, egoStruct.z];
                    egoActor.Yaw = egoStruct.yawDeg;
                    egoActor.Velocity = [egoStruct.speed * cosd(egoStruct.yawDeg), ...
                                         egoStruct.speed * sind(egoStruct.yawDeg), 0];
                end
            else
                egoStruct = obj.normalizeEgoPose([], egoActor);
            end

            tposes = targetPoses(egoActor);
            rm = roadMesh(egoActor);

            simTime = double(scenario.SimulationTime);
            if isfinite(obj.LastSensorTime) && simTime <= obj.LastSensorTime
                simTime = obj.LastSensorTime + obj.SampleTime;
            end
            obj.LastSensorTime = simTime;

            [vRaw, numVis, ~] = obj.VisionDetector(tposes, simTime);
            if numVis > 0
                visionDets = vRaw(1:numVis);
            else
                visionDets = {};
            end

            [rRaw, numRad, ~] = obj.RadarGenerator(tposes, simTime);
            if numRad > 0
                radarDets = rRaw(1:numRad);
            else
                radarDets = {};
            end

            [basePtCloud, ~] = obj.LidarGenerator(tposes, rm, simTime);
            basePts = double(basePtCloud.Location);
            finiteMask = all(isfinite(basePts), 2);
            basePts = basePts(finiteMask, :);

            % Generate 3D point samples for traffic lights and trees in ego coordinates
            rs = RandStream('mt19937ar', 'Seed', 7000 + obj.StepCount);
            lightPts = obj.sampleTrafficLightsEgo(lights, egoStruct, rs);
            treePts = obj.sampleTreesEgo(trees, egoStruct, rs);

            allPts = [basePts; lightPts; treePts];

            % Apply weather LiDAR noise, fog attenuation, and rain dropout/clutter
            allPts = obj.applyLidarWeather(allPts, weather, rs);

            if isempty(allPts)
                allPts = zeros(0, 3, 'single');
            end
            ptCloud = pointCloud(single(allPts));
        end
    end

    methods (Access = private)
        function egoActor = findEgoActor(obj, scenario)
            egoActor = [];
            if isempty(scenario) || isempty(scenario.Actors)
                return;
            end
            for i = 1:numel(scenario.Actors)
                if scenario.Actors(i).ActorID == obj.EgoActorID
                    egoActor = scenario.Actors(i);
                    return;
                end
            end
            egoActor = scenario.Actors(1);
        end

        function ego = normalizeEgoPose(~, egoPose, egoActor)
            if isstruct(egoPose)
                ego = struct( ...
                    'x', double(egoPose.x), ...
                    'y', double(egoPose.y), ...
                    'z', 0.0, ...
                    'yawDeg', double(egoPose.yawDeg), ...
                    'speed', 0.0);
                if isfield(egoPose, 'z') && ~isempty(egoPose.z), ego.z = double(egoPose.z); end
                if isfield(egoPose, 'speed') && ~isempty(egoPose.speed), ego.speed = double(egoPose.speed); end
            elseif ~isempty(egoPose)
                v = double(egoPose);
                ego = struct('x', v(1), 'y', v(2), 'z', 0.0, 'yawDeg', 0.0, 'speed', 0.0);
                if numel(v) >= 3, ego.z = v(3); end
                if numel(v) >= 4, ego.yawDeg = v(4); end
                if numel(v) >= 5, ego.speed = v(5); end
            elseif ~isempty(egoActor)
                ego = struct( ...
                    'x', double(egoActor.Position(1)), ...
                    'y', double(egoActor.Position(2)), ...
                    'z', double(egoActor.Position(3)), ...
                    'yawDeg', double(egoActor.Yaw), ...
                    'speed', norm(double(egoActor.Velocity(1:2))));
            else
                ego = struct('x', 0, 'y', 0, 'z', 0, 'yawDeg', 0, 'speed', 0);
            end
        end

        function ptsEgo = sampleTrafficLightsEgo(obj, lights, ego, rs)
            ptsWorld = zeros(0, 3);
            if isempty(lights)
                ptsEgo = zeros(0, 3);
                return;
            end
            egoOrigin = [ego.x, ego.y, ego.z];

            for i = 1:numel(lights)
                tl = lights(i);
                dist = norm(tl.position - egoOrigin);
                if dist > obj.MaxLidarRange || dist < 1.0
                    continue;
                end

                [fwd, lft, up] = TrafficLightRig.getAxes(tl.yawDeg);
                hd = 0.5 * tl.housingSize(1);
                hw = 0.5 * tl.housingSize(2);
                hh = 0.5 * tl.housingSize(3);

                % Dense grid on front face (-fwd) + side faces so pcsegdist forms tight elevated cluster
                nW = max(5, round(10 * tl.housingSize(2)));
                nH = max(5, round(10 * tl.housingSize(3)));
                [gw, gh] = meshgrid(linspace(-hw, hw, nW), linspace(-hh, hh, nH));
                frontPts = tl.position - hd * fwd + gw(:) * lft + gh(:) * up;

                % Left & right side faces
                nD = 4;
                [gd, ghs] = meshgrid(linspace(-hd, hd, nD), linspace(-hh, hh, max(4, round(nH/2))));
                sideL = tl.position + gd(:) * fwd + hw * lft + ghs(:) * up;
                sideR = tl.position + gd(:) * fwd - hw * lft + ghs(:) * up;

                % Support pole & gantry arm (sparse vertical spacing so housing cluster separates cleanly)
                pb = tl.poleBasePos;
                if strcmp(tl.mountType, 'pole_vertical')
                    zP = (0.2:0.35:(tl.position(3) - hh - 0.1))';
                    th = linspace(0, 2*pi, 7)'; th(end) = [];
                    polePts = [ ...
                        pb(1) + tl.poleRadius * repmat(cos(th), numel(zP), 1), ...
                        pb(2) + tl.poleRadius * repmat(sin(th), numel(zP), 1), ...
                        repelem(zP, numel(th))];
                    armPts = zeros(0, 3);
                else
                    gantryZ = tl.position(3) + hh + 0.35;
                    zP = (0.2:0.40:gantryZ)';
                    th = linspace(0, 2*pi, 7)'; th(end) = [];
                    polePts = [ ...
                        pb(1) + tl.poleRadius * repmat(cos(th), numel(zP), 1), ...
                        pb(2) + tl.poleRadius * repmat(sin(th), numel(zP), 1), ...
                        repelem(zP, numel(th))];
                    poleTop = [pb(1), pb(2), gantryZ];
                    armEnd = [tl.position(1), tl.position(2), gantryZ];
                    tArm = linspace(0, 1, 14)';
                    armPts = poleTop + tArm * (armEnd - poleTop);
                end

                objPts = [frontPts; sideL; sideR; polePts; armPts];
                % Realistic range noise
                objPts = objPts + 0.015 * randn(rs, size(objPts));
                ptsWorld = [ptsWorld; objPts]; %#ok<AGROW>
            end

            ptsEgo = obj.worldToEgo(ptsWorld, ego);
        end

        function ptsEgo = sampleTreesEgo(obj, trees, ego, rs)
            ptsWorld = zeros(0, 3);
            if isempty(trees)
                ptsEgo = zeros(0, 3);
                return;
            end
            egoOrigin = [ego.x, ego.y, ego.z];

            for i = 1:numel(trees)
                tr = trees(i);
                c = TreeOccluder.getCanopyCenter(tr);
                dist = norm(c - egoOrigin);
                if dist > obj.MaxLidarRange || dist < 1.0
                    continue;
                end

                % Trunk samples
                zT = linspace(0.15, tr.trunkHeight, 10)';
                angT = linspace(0, 2*pi, 9)'; angT(end) = [];
                trunkPts = [ ...
                    tr.position(1) + tr.trunkRadius * repmat(cos(angT), numel(zT), 1), ...
                    tr.position(2) + tr.trunkRadius * repmat(sin(angT), numel(zT), 1), ...
                    repelem(zT, numel(angT))];

                % Canopy foliage surface points across sub-spheres
                blobs = TreeOccluder.getCanopySubSpheres(tr);
                nCanopy = 140;
                idxB = randi(rs, size(blobs, 1), nCanopy, 1);
                u = rand(rs, nCanopy, 1) * 2 - 1;
                phi = rand(rs, nCanopy, 1) * 2 * pi;
                radScale = (0.72 + 0.28 * rand(rs, nCanopy, 1)) .* blobs(idxB, 4);
                sxy = sqrt(max(0, 1 - u.^2));
                canopyPts = blobs(idxB, 1:3) + radScale .* [sxy .* cos(phi), sxy .* sin(phi), u];

                ptsWorld = [ptsWorld; trunkPts; canopyPts]; %#ok<AGROW>
            end

            ptsEgo = obj.worldToEgo(ptsWorld, ego);
        end

        function ptsEgo = worldToEgo(~, ptsWorld, ego)
            if isempty(ptsWorld)
                ptsEgo = zeros(0, 3);
                return;
            end
            cy = cosd(ego.yawDeg);
            sy = sind(ego.yawDeg);
            R_world2ego = [cy, sy, 0; -sy, cy, 0; 0, 0, 1];
            shifted = ptsWorld - [ego.x, ego.y, ego.z];
            ptsEgo = (R_world2ego * shifted')';
        end

        function pts = applyLidarWeather(obj, pts, weather, rs)
            if isempty(pts)
                return;
            end
            ranges = sqrt(sum(pts.^2, 2));
            keep = ranges <= obj.MaxLidarRange;

            if weather.fogDensity > 0.01
                effMax = obj.MaxLidarRange * exp(-0.75 * weather.fogDensity);
                pKeep = exp(-0.012 * weather.fogDensity * max(0, ranges - 10));
                keep = keep & (ranges <= effMax) & (rand(rs, size(ranges)) <= pKeep);
            end

            if weather.rainIntensity > 0.01
                dropProb = 0.16 * weather.rainIntensity;
                keep = keep & (rand(rs, size(ranges)) >= dropProb);
            end

            pts = pts(keep, :);
            jitter = 0.01 + 0.04 * weather.fogDensity + 0.03 * weather.rainIntensity;
            if jitter > 0.01 && ~isempty(pts)
                pts = pts + jitter * randn(rs, size(pts));
            end

            if weather.rainIntensity > 0.2
                nClutter = round(12 * weather.rainIntensity);
                clutter = [ ...
                    2.5 + 14.0 * rand(rs, nClutter, 1), ...
                    -4.0 + 8.0 * rand(rs, nClutter, 1), ...
                    0.2 + 2.2 * rand(rs, nClutter, 1)];
                pts = [pts; clutter];
            end
        end
    end
end
