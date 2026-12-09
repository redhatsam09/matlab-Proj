classdef testPerceptionFusion < matlab.unittest.TestCase
% TESTPERCEPTIONFUSION Unit tests for pixel-only traffic light detection and multi-sensor fusion.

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
        function testNoGroundTruthLeakageAndBaselineStates(testCase)
            % Static audit: detectTrafficLightState.m must use pixels only, never ground truth structs
            detPath = which('detectTrafficLightState');
            testCase.verifyNotEmpty(detPath, 'detectTrafficLightState.m must be on path.');
            srcText = fileread(detPath);
            forbiddenTokens = {'gtMeta', 'isPrimaryForEgo', 'tlPhaseSchedule', 'lights('};
            for idx = 1:numel(forbiddenTokens)
                testCase.verifyFalse(contains(srcText, forbiddenTokens{idx}), ...
                    ['detectTrafficLightState.m must not reference ground-truth token: ', forbiddenTokens{idx}]);
            end

            cfg = createUSCityIntersectionScenario('baseline');
            camCfg = testCase.buildCameraCfg(cfg);
            egoPose = testCase.poseAtStopLineOffset(cfg, 35.0);
            leadVehicles = testCase.extractLeadVehicles(cfg.scenario);

            expectedStates = [3, 2, 1];
            expectedLabels = {'Red', 'Yellow', 'Green'};

            for k = 1:numel(expectedStates)
                st = expectedStates(k);
                lights = testCase.setPrimaryLightState(cfg.lights, st);
                [img, ~, ~] = testCase.callRenderer(egoPose, lights, leadVehicles, cfg.trees, cfg.weather, camCfg);

                % Call with image ONLY (empty prevTrackState, no options)
                tlDet = detectTrafficLightState(img, []);
                testCase.verifyTrue(all(isfield(tlDet, ...
                    {'state', 'stateLabel', 'confidence', 'bbox', 'allCandidates', 'nextTrackState'})), ...
                    'tlDet missing required contract fields.');
                testCase.verifyClass(tlDet.state, 'int32');
                testCase.verifyEqual(tlDet.state, int32(st), ...
                    sprintf('Baseline %s frame misclassified as %s.', expectedLabels{k}, char(tlDet.stateLabel)));
                testCase.verifyEqual(char(tlDet.stateLabel), expectedLabels{k});
                testCase.verifyGreaterThan(tlDet.confidence, 0.3);
                testCase.verifyLessThanOrEqual(tlDet.confidence, 1.0);
                testCase.verifyEqual(numel(tlDet.bbox), 4, 'Detected traffic light bbox must be [x,y,w,h].');
                testCase.verifyTrue(all(tlDet.bbox(3:4) > 0), 'Detected bbox width/height must be positive.');
            end
        end

        function testDetectionAcrossMountsAndOrientations(testCase)
            mountPresets = {'hanging_horizontal', 'hanging_vertical', 'pole_mounted', 'multi_orientation'};
            statesToCheck = [3, 2, 1];
            stateNames = {'Red', 'Yellow', 'Green'};

            for p = 1:numel(mountPresets)
                preset = mountPresets{p};
                cfg = createUSCityIntersectionScenario(preset);
                camCfg = testCase.buildCameraCfg(cfg);
                egoPose = testCase.poseAtStopLineOffset(cfg, 35.0);
                leadVehicles = testCase.extractLeadVehicles(cfg.scenario);

                for sIdx = 1:numel(statesToCheck)
                    st = statesToCheck(sIdx);
                    lights = testCase.setPrimaryLightState(cfg.lights, st);
                    % In multi_orientation, give cross-street lights an opposing state to verify yaw filtering
                    if strcmp(preset, 'multi_orientation')
                        opposingState = 1;
                        if st == 1
                            opposingState = 3;
                        end
                        for lIdx = 1:numel(lights)
                            if ~lights(lIdx).isPrimaryForEgo
                                lights(lIdx).state = opposingState;
                            end
                        end
                    end

                    [img, fishImg, ~] = testCase.callRenderer(egoPose, lights, leadVehicles, cfg.trees, cfg.weather, camCfg);
                    opts = struct('fisheyeImg', fishImg);
                    tlDet = detectTrafficLightState(img, [], opts);
                    testCase.verifyEqual(tlDet.state, int32(st), ...
                        sprintf('Preset %s misclassified %s as %s.', preset, stateNames{sIdx}, char(tlDet.stateLabel)));
                end
            end
        end

        function testDetectionUnderOcclusionAndWeather(testCase)
            challengePresets = {'tree_occlusion_partial', 'weather_rain', 'weather_fog', 'weather_glare'};
            statesToCheck = [3, 2, 1];
            distances = [42.0, 34.0, 26.0];

            for p = 1:numel(challengePresets)
                preset = challengePresets{p};
                cfg = createUSCityIntersectionScenario(preset);
                camCfg = testCase.buildCameraCfg(cfg);
                leadVehicles = testCase.extractLeadVehicles(cfg.scenario);

                correctCount = 0;
                totalCount = 0;
                for sIdx = 1:numel(statesToCheck)
                    st = statesToCheck(sIdx);
                    lights = testCase.setPrimaryLightState(cfg.lights, st);
                    trackState = [];
                    for dIdx = 1:numel(distances)
                        egoPose = testCase.poseAtStopLineOffset(cfg, distances(dIdx));
                        [img, fishImg, ~] = testCase.callRenderer(egoPose, lights, leadVehicles, cfg.trees, cfg.weather, camCfg);
                        tlDet = detectTrafficLightState(img, trackState, struct('fisheyeImg', fishImg));
                        trackState = tlDet.nextTrackState;
                        totalCount = totalCount + 1;
                        if tlDet.state == int32(st)
                            correctCount = correctCount + 1;
                        end
                    end
                end
                acc = correctCount / totalCount;
                testCase.verifyGreaterThanOrEqual(acc, 0.85, ...
                    sprintf('Accuracy on %s too low: %.2f (%d/%d).', preset, acc, correctCount, totalCount));
            end
        end

        function testTemporalPersistenceAgainstFlicker(testCase)
            cfg = createUSCityIntersectionScenario('baseline');
            camCfg = testCase.buildCameraCfg(cfg);
            egoPose = testCase.poseAtStopLineOffset(cfg, 35.0);
            leadVehicles = testCase.extractLeadVehicles(cfg.scenario);
            lightsRed = testCase.setPrimaryLightState(cfg.lights, 3);

            [imgRed, ~, ~] = testCase.callRenderer(egoPose, lightsRed, leadVehicles, cfg.trees, cfg.weather, camCfg);
            trackState = [];
            for k = 1:4
                tlDet = detectTrafficLightState(imgRed, trackState);
                trackState = tlDet.nextTrackState;
                testCase.verifyEqual(tlDet.state, int32(3));
            end

            % Inject one blank occluded frame; temporal persistence should prevent spurious Green/Yellow flip
            blankImg = zeros(size(imgRed), 'uint8');
            tlBlank = detectTrafficLightState(blankImg, trackState);
            testCase.verifyNotEqual(tlBlank.state, int32(1), 'Single blank frame must not flip Red to Green.');
            testCase.verifyNotEqual(tlBlank.state, int32(2), 'Single blank frame must not flip Red to Yellow.');

            % Resume Red frame
            tlResume = detectTrafficLightState(imgRed, tlBlank.nextTrackState);
            testCase.verifyEqual(tlResume.state, int32(3));
        end

        function testFuseIntersectionPerception(testCase)
            cfg = createUSCityIntersectionScenario('lead_vehicle_red');
            camCfg = testCase.buildCameraCfg(cfg);
            suite = MultiSensorSuite(cfg);
            lights = testCase.setPrimaryLightState(cfg.lights, 3);

            trackerState = [];
            trackStateTL = [];
            fused = struct();
            egoPose = cfg.egoInitialPose;

            % Step enough frames for multiObjectTracker to confirm lead vehicle track
            for stepIdx = 1:15
                advance(cfg.scenario);
                poses = actorPoses(cfg.scenario);
                egoPose.x = poses(1).Position(1);
                egoPose.y = poses(1).Position(2);
                egoPose.z = poses(1).Position(3);
                egoPose.yawDeg = poses(1).Yaw;
                egoPose.speed = hypot(poses(1).Velocity(1), poses(1).Velocity(2));
                leadVehicles = poses(2:end);

                [img, fishImg, ~] = testCase.callRenderer(egoPose, lights, leadVehicles, cfg.trees, cfg.weather, camCfg);
                tlDet = detectTrafficLightState(img, trackStateTL, struct('fisheyeImg', fishImg));
                trackStateTL = tlDet.nextTrackState;

                [visionDets, radarDets, ptCloud] = suite.step( ...
                    cfg.scenario, egoPose, lights, cfg.trees, cfg.weather);
                fused = fuseIntersectionPerception( ...
                    tlDet, visionDets, radarDets, ptCloud, egoPose, testCase.MonoCameraSensor, trackerState);
                trackerState = fused.nextTrackerState;
            end

            fusedFields = {'nearestLightDist', 'nearestLightPosWorld', 'estimatedStopLineDist', ...
                'leadVehicleDetected', 'leadVehicleDist', 'leadVehicleSpeed', ...
                'leadVehiclePoseWorld', 'trackedObjects', 'nextTrackerState'};
            for fIdx = 1:numel(fusedFields)
                testCase.verifyTrue(isfield(fused, fusedFields{fIdx}), ...
                    ['fused missing field ', fusedFields{fIdx}]);
            end

            % Ground truth primary light distance
            primIdx = find([lights.isPrimaryForEgo], 1);
            trueLightPos = lights(primIdx).position;
            trueLightDist = hypot(trueLightPos(1) - egoPose.x, trueLightPos(2) - egoPose.y);
            testCase.verifyTrue(isfinite(fused.nearestLightDist), 'nearestLightDist must be finite when light detected.');
            testCase.verifyLessThanOrEqual(abs(fused.nearestLightDist - trueLightDist), 4.0, ...
                sprintf('nearestLightDist error too large: est=%.2f m vs true=%.2f m.', fused.nearestLightDist, trueLightDist));
            testCase.verifyEqual(numel(fused.nearestLightPosWorld), 3);

            % Ground truth lead vehicle distance (center-to-center or bumper-to-bumper within tight bound)
            poses = actorPoses(cfg.scenario);
            leadActor = cfg.scenario.Actors(2);
            leadPose = poses(2);
            egoActor = cfg.scenario.Actors(1);
            trueCenterDist = hypot(leadPose.Position(1) - egoPose.x, leadPose.Position(2) - egoPose.y);
            trueBumperGap = trueCenterDist - 0.5 * (egoActor.Length + leadActor.Length);
            trueLeadSpeed = hypot(leadPose.Velocity(1), leadPose.Velocity(2));

            testCase.verifyTrue(logical(fused.leadVehicleDetected), ...
                'fuseIntersectionPerception must detect lead vehicle in lead_vehicle_red.');
            testCase.verifyTrue(isfinite(fused.leadVehicleDist));
            % Allow comparing against bumper-to-bumper (preferred) or center distance within tight tolerance
            errBumper = abs(fused.leadVehicleDist - trueBumperGap);
            testCase.verifyLessThanOrEqual(errBumper, 3.0, ...
                sprintf('leadVehicleDist (bumper gap) error too large: est=%.2f m vs true=%.2f m.', fused.leadVehicleDist, trueBumperGap));
            testCase.verifyEqual(numel(fused.leadVehiclePoseWorld), 3);
            posErr = hypot(fused.leadVehiclePoseWorld(1) - leadPose.Position(1), ...
                           fused.leadVehiclePoseWorld(2) - leadPose.Position(2));
            testCase.verifyLessThanOrEqual(posErr, 3.0, ...
                sprintf('leadVehiclePoseWorld error too large: %.2f m.', posErr));
            testCase.verifyLessThanOrEqual(abs(fused.leadVehicleSpeed - trueLeadSpeed), 2.5, ...
                sprintf('leadVehicleSpeed error too large: est=%.2f vs true=%.2f m/s.', fused.leadVehicleSpeed, trueLeadSpeed));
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
                try
                    [img, fisheyeImg, gtMeta] = SyntheticCameraRenderer.renderCameraFrame( ...
                        egoPose, lights, leadVehicles, trees, weather, camCfg);
                catch
                    r = SyntheticCameraRenderer();
                    [img, fisheyeImg, gtMeta] = r.renderCameraFrame( ...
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
