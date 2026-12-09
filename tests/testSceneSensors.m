classdef testSceneSensors < matlab.unittest.TestCase
% TESTSCENESENSORS Unit tests for US City Block scene builder, lights, trees, weather, and sensors.

    properties (Access = private)
        ProjectRoot char
        OriginalPath char
        MonoCameraSensor
        FisheyeIntrinsics
    end

    methods (TestClassSetup)
        function addProjectToPath(testCase)
            testsDir = fileparts(mfilename('fullpath'));
            testCase.ProjectRoot = fileparts(testsDir);
            testCase.OriginalPath = path();
            addpath(testCase.ProjectRoot);
            addpath(genpath(fullfile(testCase.ProjectRoot, 'src')));
            modelsDir = fullfile(testCase.ProjectRoot, 'models');
            if isfolder(modelsDir)
                addpath(modelsDir);
            end
            testCase.addTeardown(@() path(testCase.OriginalPath));

            monoMat = fullfile(matlabroot, 'toolbox', 'driving', 'core', 'drivingdata', 'FCWDemoMonoCameraSensor.mat');
            fishMat = fullfile(matlabroot, 'toolbox', 'driving', 'core', 'drivingdata', 'fisheyeCameraIntrinsics.mat');
            if isfile(monoMat)
                s = load(monoMat, 'sensor');
                testCase.MonoCameraSensor = s.sensor;
            end
            if isfile(fishMat)
                f = load(fishMat, 'intrinsics');
                testCase.FisheyeIntrinsics = f.intrinsics;
            end
        end
    end

    methods (Test)
        function testUSCityMapAndSpatialRef(testCase)
            cfg = createUSCityIntersectionScenario('baseline');
            testCase.verifyTrue(isfield(cfg, 'usCityMap'), 'cfg must contain usCityMap.');
            testCase.verifyTrue(isfield(cfg.usCityMap, 'imagePath') && isfile(cfg.usCityMap.imagePath), ...
                'usCityMap.imagePath must point to an existing image file.');
            testCase.verifyTrue(isfield(cfg.usCityMap, 'spatialRef') && isa(cfg.usCityMap.spatialRef, 'imref2d'), ...
                'usCityMap.spatialRef must be an imref2d object.');

            img = imread(cfg.usCityMap.imagePath);
            testCase.verifyEqual(ndims(img), 3, 'US City Block map image must be RGB.');
            testCase.verifyEqual(size(img, 3), 3, 'US City Block map image must have 3 color channels.');
            testCase.verifyEqual(cfg.usCityMap.spatialRef.ImageSize, [size(img, 1), size(img, 2)], ...
                'spatialRef.ImageSize must match US City Block map image dimensions.');
            testCase.verifyTrue(all(isfinite(cfg.usCityMap.spatialRef.XWorldLimits)) && ...
                diff(cfg.usCityMap.spatialRef.XWorldLimits) > 0, 'Invalid XWorldLimits.');
            testCase.verifyTrue(all(isfinite(cfg.usCityMap.spatialRef.YWorldLimits)) && ...
                diff(cfg.usCityMap.spatialRef.YWorldLimits) > 0, 'Invalid YWorldLimits.');
        end

        function testAllElevenScenarioPresets(testCase)
            presets = { ...
                'baseline', 'lead_vehicle_red', ...
                'tree_occlusion_partial', 'tree_occlusion_heavy', ...
                'hanging_horizontal', 'hanging_vertical', 'pole_mounted', 'multi_orientation', ...
                'weather_rain', 'weather_fog', 'weather_glare'};

            for k = 1:numel(presets)
                preset = presets{k};
                cfg = createUSCityIntersectionScenario(preset);
                testCase.verifyTrue(isstruct(cfg), ['Preset ', preset, ' must return struct.']);

                requiredFields = {'name', 'dt', 'simDuration', 'scenario', 'egoInitialPose', ...
                    'refPath', 'lights', 'trees', 'weather', 'tlPhaseSchedule', 'usCityMap'};
                for fIdx = 1:numel(requiredFields)
                    testCase.verifyTrue(isfield(cfg, requiredFields{fIdx}), ...
                        sprintf('Preset %s missing field %s.', preset, requiredFields{fIdx}));
                end

                testCase.verifyEqual(cfg.dt, 0.05, 'AbsTol', 1e-9, ...
                    sprintf('Preset %s dt must be 0.05 s.', preset));
                testCase.verifyGreaterThan(cfg.simDuration, 0, ...
                    sprintf('Preset %s simDuration must be > 0.', preset));
                testCase.verifyTrue(isa(cfg.scenario, 'drivingScenario'), ...
                    sprintf('Preset %s scenario must be a drivingScenario.', preset));
                testCase.verifyGreaterThanOrEqual(numel(cfg.scenario.Actors), 1, ...
                    sprintf('Preset %s must have ego actor.', preset));
                testCase.verifyEqual(cfg.scenario.Actors(1).ActorID, 1, ...
                    sprintf('Preset %s ego must have ActorID == 1.', preset));

                testCase.verifyTrue(all(isfield(cfg.egoInitialPose, {'x', 'y', 'z', 'yawDeg', 'speed'})), ...
                    sprintf('Preset %s egoInitialPose missing pose fields.', preset));
                testCase.verifyGreaterThanOrEqual(size(cfg.refPath, 1), 2, ...
                    sprintf('Preset %s refPath must have >= 2 waypoints.', preset));
                testCase.verifyGreaterThanOrEqual(size(cfg.refPath, 2), 2, ...
                    sprintf('Preset %s refPath must have >= 2 columns.', preset));
                testCase.verifyNotEmpty(cfg.lights, ...
                    sprintf('Preset %s must define traffic lights.', preset));
                testCase.verifyTrue(all(isfield(cfg.tlPhaseSchedule, ...
                    {'greenDur', 'yellowDur', 'redDur', 'initialState'})), ...
                    sprintf('Preset %s tlPhaseSchedule missing required fields.', preset));
            end

            % Verify realistic stopping approach distances in baseline & lead_vehicle_red
            for p = {'baseline', 'lead_vehicle_red'}
                cfg = createUSCityIntersectionScenario(p{1});
                primIdx = find([cfg.lights.isPrimaryForEgo], 1);
                testCase.verifyNotEmpty(primIdx, [p{1}, ' must mark a primary light for ego.']);
                stopLinePos = cfg.lights(primIdx).stopLinePos;
                approachDist = hypot(stopLinePos(1) - cfg.egoInitialPose.x, ...
                                     stopLinePos(2) - cfg.egoInitialPose.y);
                testCase.verifyGreaterThanOrEqual(approachDist, 35.0, ...
                    [p{1}, ' approach distance to stop line should allow realistic braking (>= 35 m).']);
                testCase.verifyLessThanOrEqual(approachDist, 95.0, ...
                    [p{1}, ' approach distance to stop line should be <= 95 m.']);
            end

            cfgLead = createUSCityIntersectionScenario('lead_vehicle_red');
            testCase.verifyGreaterThanOrEqual(numel(cfgLead.scenario.Actors), 2, ...
                'lead_vehicle_red must include at least one lead vehicle actor.');
        end

        function testLightsTreesAndWeatherConfigs(testCase)
            % Traffic light rig schema and mount/orientation presets
            cfgHangH = createUSCityIntersectionScenario('hanging_horizontal');
            cfgHangV = createUSCityIntersectionScenario('hanging_vertical');
            cfgPole  = createUSCityIntersectionScenario('pole_mounted');
            cfgMulti = createUSCityIntersectionScenario('multi_orientation');

            lightFields = {'id', 'mountType', 'position', 'stopLinePos', 'yawDeg', ...
                'housingSize', 'bulbRadius', 'state', 'isPrimaryForEgo'};
            for c = {cfgHangH, cfgHangV, cfgPole, cfgMulti}
                lights = c{1}.lights;
                for fIdx = 1:numel(lightFields)
                    testCase.verifyTrue(isfield(lights, lightFields{fIdx}), ...
                        ['Traffic light missing field ', lightFields{fIdx}]);
                end
            end

            primH = cfgHangH.lights(find([cfgHangH.lights.isPrimaryForEgo], 1));
            primV = cfgHangV.lights(find([cfgHangV.lights.isPrimaryForEgo], 1));
            primP = cfgPole.lights(find([cfgPole.lights.isPrimaryForEgo], 1));
            testCase.verifyEqual(char(primH.mountType), 'hanging_horizontal');
            testCase.verifyEqual(char(primV.mountType), 'hanging_vertical');
            testCase.verifyEqual(char(primP.mountType), 'pole_vertical');

            yaws = unique([cfgMulti.lights.yawDeg]);
            testCase.verifyGreaterThanOrEqual(numel(yaws), 2, ...
                'multi_orientation preset must contain lights with at least 2 distinct yaw angles.');

            % Tree occluders
            cfgPart = createUSCityIntersectionScenario('tree_occlusion_partial');
            cfgHeavy = createUSCityIntersectionScenario('tree_occlusion_heavy');
            treeFields = {'position', 'canopyRadius', 'trunkRadius', 'trunkHeight', 'opacity'};
            for c = {cfgPart, cfgHeavy}
                testCase.verifyNotEmpty(c{1}.trees, 'Tree occlusion preset must populate trees.');
                for fIdx = 1:numel(treeFields)
                    testCase.verifyTrue(isfield(c{1}.trees, treeFields{fIdx}), ...
                        ['Tree occluder missing field ', treeFields{fIdx}]);
                end
                testCase.verifyTrue(all([c{1}.trees.canopyRadius] > 0));
                testCase.verifyTrue(all([c{1}.trees.opacity] > 0 & [c{1}.trees.opacity] <= 1));
            end

            % Weather configurations
            weatherCases = { ...
                'weather_rain', 'rain', 'rainIntensity'; ...
                'weather_fog',  'fog',  'fogDensity'; ...
                'weather_glare','glare','glareIntensity'};
            weatherFields = {'name', 'rainIntensity', 'fogDensity', 'glareIntensity', ...
                'ambientScale', 'sunAltitudeDeg', 'sunAzimuthDeg'};
            for i = 1:size(weatherCases, 1)
                cfgW = createUSCityIntersectionScenario(weatherCases{i, 1});
                for fIdx = 1:numel(weatherFields)
                    testCase.verifyTrue(isfield(cfgW.weather, weatherFields{fIdx}), ...
                        ['Weather struct missing field ', weatherFields{fIdx}]);
                end
                testCase.verifyEqual(char(cfgW.weather.name), weatherCases{i, 2});
                testCase.verifyGreaterThan(cfgW.weather.(weatherCases{i, 3}), 0, ...
                    [weatherCases{i, 1}, ' must have positive ', weatherCases{i, 3}]);
            end
        end

        function testSyntheticCameraRendererOutputsAndDifferences(testCase)
            cfgBase = createUSCityIntersectionScenario('baseline');
            camCfg = testCase.buildCameraCfg(cfgBase);

            % Place ego at ~35 m before primary stop line for clear visibility
            egoPose = testCase.poseAtStopLineOffset(cfgBase, 35.0);
            leadVehicles = testCase.extractLeadVehicles(cfgBase.scenario);

            lightsRed = testCase.setPrimaryLightState(cfgBase.lights, 3);
            lightsYel = testCase.setPrimaryLightState(cfgBase.lights, 2);
            lightsGrn = testCase.setPrimaryLightState(cfgBase.lights, 1);

            [imgR, fishR, gtR] = testCase.callRenderer(egoPose, lightsRed, leadVehicles, cfgBase.trees, cfgBase.weather, camCfg);
            [imgY, ~, ~]       = testCase.callRenderer(egoPose, lightsYel, leadVehicles, cfgBase.trees, cfgBase.weather, camCfg);
            [imgG, ~, ~]       = testCase.callRenderer(egoPose, lightsGrn, leadVehicles, cfgBase.trees, cfgBase.weather, camCfg);

            testCase.verifyClass(imgR, 'uint8');
            testCase.verifyEqual(size(imgR), [480, 640, 3], 'Pinhole frame must be 480x640x3 uint8.');
            testCase.verifyGreaterThan(std(double(imgR(:))), 2.0, 'Rendered pinhole image must be non-constant.');

            testCase.verifyClass(fishR, 'uint8');
            testCase.verifyEqual(ndims(fishR), 3, 'Fisheye image must be RGB.');
            testCase.verifyEqual(size(fishR, 3), 3, 'Fisheye image must have 3 color channels.');
            testCase.verifyGreaterThan(std(double(fishR(:))), 2.0, 'Rendered fisheye image must be non-constant.');

            testCase.verifyTrue(isstruct(gtR), 'gtMeta output must be a struct.');

            % Pixel differences across Red / Yellow / Green states (global + localized at light bbox)
            diffRG = mean(abs(double(imgR(:)) - double(imgG(:))));
            diffRY = mean(abs(double(imgR(:)) - double(imgY(:))));
            diffGY = mean(abs(double(imgG(:)) - double(imgY(:))));
            testCase.verifyGreaterThan(diffRG, 0.005, 'Red and Green frames must show visible pixel differences.');
            testCase.verifyGreaterThan(diffRY, 0.005, 'Red and Yellow frames must show visible pixel differences.');
            testCase.verifyGreaterThan(diffGY, 0.005, 'Green and Yellow frames must show visible pixel differences.');
            testCase.verifyGreaterThanOrEqual(nnz(max(abs(double(imgR) - double(imgG)), [], 3) > 30), 20, ...
                'Bulb Red->Green switch must change >= 20 pixels strongly.');
            testCase.verifyGreaterThanOrEqual(nnz(max(abs(double(imgR) - double(imgY)), [], 3) > 30), 20, ...
                'Bulb Red->Yellow switch must change >= 20 pixels strongly.');
            testCase.verifyGreaterThanOrEqual(nnz(max(abs(double(imgG) - double(imgY)), [], 3) > 30), 20, ...
                'Bulb Green->Yellow switch must change >= 20 pixels strongly.');
            testCase.verifyGreaterThan(max(abs(double(imgR(:)) - double(imgG(:)))), 30, ...
                'Bulb color change must induce strong local pixel intensity change.');
            if isfield(gtR, 'primaryBbox') && numel(gtR.primaryBbox) == 4
                bb = round(gtR.primaryBbox);
                r1 = max(1, bb(2)); r2 = min(size(imgR, 1), bb(2) + bb(4));
                c1 = max(1, bb(1)); c2 = min(size(imgR, 2), bb(1) + bb(3));
                roiRG = mean(abs(double(imgR(r1:r2, c1:c2, :)) - double(imgG(r1:r2, c1:c2, :))), 'all');
                testCase.verifyGreaterThan(roiRG, 10.0, ...
                    'Traffic light ROI must exhibit strong color intensity change between Red and Green.');
            end

            % Pixel differences from tree occlusion
            cfgOcc = createUSCityIntersectionScenario('tree_occlusion_partial');
            lightsOcc = testCase.setPrimaryLightState(cfgOcc.lights, 3);
            [imgOcc, ~, ~] = testCase.callRenderer(egoPose, lightsOcc, leadVehicles, cfgOcc.trees, cfgOcc.weather, camCfg);
            testCase.verifyGreaterThan(mean(abs(double(imgOcc(:)) - double(imgR(:)))), 0.5, ...
                'Tree occluders must produce visible pixel differences.');

            % Pixel differences across weather modes
            weatherPresets = {'weather_rain', 'weather_fog', 'weather_glare'};
            for w = 1:numel(weatherPresets)
                cfgW = createUSCityIntersectionScenario(weatherPresets{w});
                lightsW = testCase.setPrimaryLightState(cfgW.lights, 3);
                [imgW, ~, ~] = testCase.callRenderer(egoPose, lightsW, leadVehicles, cfgW.trees, cfgW.weather, camCfg);
                testCase.verifyGreaterThan(mean(abs(double(imgW(:)) - double(imgR(:)))), 0.5, ...
                    [weatherPresets{w}, ' must produce visible pixel differences from clear weather.']);
            end
        end

        function testMultiSensorSuiteDetectionsAndPointCloud(testCase)
            % Test with lead_vehicle_red to verify vehicle detections + elevated light points
            cfgLead = createUSCityIntersectionScenario('lead_vehicle_red');
            suiteLead = MultiSensorSuite(cfgLead);
            egoPose = cfgLead.egoInitialPose;

            visionDets = {};
            radarDets = {};
            ptCloud = pointCloud(zeros(0, 3));
            for stepIdx = 1:5
                advance(cfgLead.scenario);
                poses = actorPoses(cfgLead.scenario);
                egoPose.x = poses(1).Position(1);
                egoPose.y = poses(1).Position(2);
                egoPose.z = poses(1).Position(3);
                egoPose.yawDeg = poses(1).Yaw;
                egoPose.speed = hypot(poses(1).Velocity(1), poses(1).Velocity(2));
                [visionDets, radarDets, ptCloud] = suiteLead.step( ...
                    cfgLead.scenario, egoPose, cfgLead.lights, cfgLead.trees, cfgLead.weather);
            end

            testCase.verifyTrue(iscell(visionDets) || isstruct(visionDets), ...
                'visionDets must be a cell or struct array.');
            testCase.verifyTrue(iscell(radarDets) || isstruct(radarDets), ...
                'radarDets must be a cell or struct array.');
            testCase.verifyNotEmpty(visionDets, 'visionDetectionGenerator should detect the lead vehicle.');
            testCase.verifyNotEmpty(radarDets, 'drivingRadarDataGenerator should detect the lead vehicle.');
            testCase.verifyTrue(isa(ptCloud, 'pointCloud'), 'ptCloud must be a pointCloud object.');
            testCase.verifyGreaterThan(ptCloud.Count, 1000, 'ptCloud should contain > 1000 points.');

            pts = reshape(ptCloud.Location, [], 3);
            validPts = pts(all(isfinite(pts), 2), :);
            testCase.verifyNotEmpty(validPts, 'ptCloud must contain finite 3D points.');
            elevatedCount = nnz(validPts(:, 3) > 2.2);
            testCase.verifyGreaterThan(elevatedCount, 10, ...
                'ptCloud must include elevated 3D points (z > 2.2 m) for traffic lights/trees.');

            % Also verify tree_occlusion_partial produces elevated tree/light points
            cfgTree = createUSCityIntersectionScenario('tree_occlusion_partial');
            suiteTree = MultiSensorSuite(cfgTree);
            advance(cfgTree.scenario);
            [~, ~, ptTree] = suiteTree.step( ...
                cfgTree.scenario, cfgTree.egoInitialPose, cfgTree.lights, cfgTree.trees, cfgTree.weather);
            testCase.verifyTrue(isa(ptTree, 'pointCloud'));
            ptsTree = reshape(ptTree.Location, [], 3);
            ptsTree = ptsTree(all(isfinite(ptsTree), 2), :);
            testCase.verifyGreaterThan(nnz(ptsTree(:, 3) > 2.2), 20, ...
                'Tree occlusion scenario ptCloud must contain elevated canopy/light points.');
        end
    end

    methods (Access = private)
        function camCfg = buildCameraCfg(testCase, cfg)
            if isfield(cfg, 'cameraCfg')
                camCfg = cfg.cameraCfg;
            else
                camCfg = struct();
                if isfield(cfg, 'cameraSensor') && ~isempty(cfg.cameraSensor)
                    camCfg.cameraSensor = cfg.cameraSensor;
                elseif ~isempty(testCase.MonoCameraSensor)
                    camCfg.cameraSensor = testCase.MonoCameraSensor;
                end
                if isfield(cfg, 'fisheyeIntrinsics') && ~isempty(cfg.fisheyeIntrinsics)
                    camCfg.fisheyeIntrinsics = cfg.fisheyeIntrinsics;
                elseif ~isempty(testCase.FisheyeIntrinsics)
                    camCfg.fisheyeIntrinsics = testCase.FisheyeIntrinsics;
                end
                if isfield(cfg, 'usCityMap')
                    camCfg.usCityMap = cfg.usCityMap;
                end
            end
        end

        function [img, fisheyeImg, gtMeta] = callRenderer(~, egoPose, lights, leadVehicles, trees, weather, camCfg)
            if exist('renderCameraFrame', 'file') == 2
                [img, fisheyeImg, gtMeta] = renderCameraFrame(egoPose, lights, leadVehicles, trees, weather, camCfg);
            elseif exist('SyntheticCameraRenderer', 'class') == 8
                m = methods('SyntheticCameraRenderer');
                if any(strcmp(m, 'renderCameraFrame'))
                    try
                        [img, fisheyeImg, gtMeta] = SyntheticCameraRenderer.renderCameraFrame( ...
                            egoPose, lights, leadVehicles, trees, weather, camCfg);
                    catch
                        r = SyntheticCameraRenderer();
                        [img, fisheyeImg, gtMeta] = r.renderCameraFrame( ...
                            egoPose, lights, leadVehicles, trees, weather, camCfg);
                    end
                else
                    r = SyntheticCameraRenderer();
                    [img, fisheyeImg, gtMeta] = r.render( ...
                        egoPose, lights, leadVehicles, trees, weather, camCfg);
                end
            else
                [img, fisheyeImg, gtMeta] = SyntheticCameraRenderer( ...
                    egoPose, lights, leadVehicles, trees, weather, camCfg);
            end
        end

        function pose = poseAtStopLineOffset(~, cfg, distBackMeters)
            primIdx = find([cfg.lights.isPrimaryForEgo], 1);
            stopPos = cfg.lights(primIdx).stopLinePos;
            pose = cfg.egoInitialPose;
            yawRad = deg2rad(pose.yawDeg);
            pose.x = stopPos(1) - distBackMeters * cos(yawRad);
            pose.y = stopPos(2) - distBackMeters * sin(yawRad);
        end

        function lightsOut = setPrimaryLightState(~, lightsIn, newState)
            lightsOut = lightsIn;
            for idx = 1:numel(lightsOut)
                if lightsOut(idx).isPrimaryForEgo
                    lightsOut(idx).state = newState;
                end
            end
        end

        function leadVehicles = extractLeadVehicles(~, scenario)
            poses = actorPoses(scenario);
            if numel(poses) <= 1
                leadVehicles = struct([]);
            else
                leadVehicles = poses(2:end);
            end
        end
    end
end
