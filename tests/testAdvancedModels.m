classdef testAdvancedModels < matlab.unittest.TestCase
% TESTADVANCEDMODELS Headless-safe unit tests for custom camera profiles,
%   multi-fidelity EgoVehiclePlant dynamics, and runAdvancedComparison.

    properties (Access = private)
        ProjectRoot char
        OriginalPath char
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
        end
    end

    methods (Test)
        function testCreateCustomCameraSensorAllProfiles(testCase)
            profiles = {'default_fcw', 'ar0233_automotive', 'wide_fov_urban', 'long_range_tele'};
            hfovs = zeros(1, numel(profiles));
            reqFields = {'sensor', 'profileName', 'description', 'hfovDeg', 'vfovDeg', ...
                'radialDistortion', 'sensorNoiseStd', 'vignetteStrength', 'usesToolboxObject'};

            for i = 1:numel(profiles)
                out = createCustomCameraSensor(profiles{i});
                testCase.verifyTrue(isstruct(out), [profiles{i}, ' must return a struct.']);
                for f = 1:numel(reqFields)
                    testCase.verifyTrue(isfield(out, reqFields{f}), ...
                        sprintf('%s missing field %s.', profiles{i}, reqFields{f}));
                end
                testCase.verifyEqual(char(out.profileName), profiles{i});
                testCase.verifyTrue(isfield(out.sensor, 'Intrinsics') || isprop(out.sensor, 'Intrinsics'), ...
                    [profiles{i}, ' sensor missing Intrinsics.']);
                testCase.verifyEqual(double(out.sensor.Intrinsics.ImageSize), [480, 640]);
                testCase.verifyGreaterThan(out.hfovDeg, 5.0);
                testCase.verifyLessThan(out.hfovDeg, 140.0);
                hfovs(i) = out.hfovDeg;
            end

            % Verify expected FOV ordering: wide > default_fcw > ar0233 > tele
            testCase.verifyGreaterThan(hfovs(3), hfovs(1), 'wide_fov_urban must exceed default_fcw HFOV.');
            testCase.verifyGreaterThan(hfovs(1), hfovs(2), 'default_fcw must exceed ar0233_automotive HFOV.');
            testCase.verifyGreaterThan(hfovs(2), hfovs(4), 'ar0233_automotive must exceed long_range_tele HFOV.');
            testCase.verifyGreaterThan(hfovs(3), 80.0, 'wide_fov_urban HFOV should be ~90 deg.');
            testCase.verifyLessThan(hfovs(4), 25.0, 'long_range_tele HFOV should be narrow.');

            % Verify default_fcw has zero readout noise & zero vignette; others > 0
            cDef = createCustomCameraSensor('default_fcw');
            cAr  = createCustomCameraSensor('ar0233_automotive');
            testCase.verifyEqual(cDef.sensorNoiseStd, 0.0, 'AbsTol', 1e-12);
            testCase.verifyEqual(cDef.vignetteStrength, 0.0, 'AbsTol', 1e-12);
            testCase.verifyGreaterThan(cAr.sensorNoiseStd, 0.0);
            testCase.verifyGreaterThan(cAr.vignetteStrength, 0.0);

            % Verify resolution scaling preserves HFOV while scaling focal length
            cScaled = createCustomCameraSensor('ar0233_automotive', struct('imageSize', [720, 1280]));
            testCase.verifyEqual(double(cScaled.sensor.Intrinsics.ImageSize), [720, 1280]);
            testCase.verifyEqual(double(cScaled.sensor.Intrinsics.FocalLength(1)), ...
                double(cAr.sensor.Intrinsics.FocalLength(1)) * 2.0, 'RelTol', 1e-6);
            testCase.verifyEqual(cScaled.hfovDeg, cAr.hfovDeg, 'AbsTol', 1e-4);

            % Verify invalid profile throws clear error
            testCase.verifyError(@() createCustomCameraSensor('nonexistent_cam'), ...
                'createCustomCameraSensor:UnknownProfile');
        end

        function testSyntheticCameraRendererOpticalEffects(testCase)
            egoPose = struct('x', -65.0, 'y', -1.75, 'z', 0.0, 'yawDeg', 0.0, 'speed', 10.0, 'accel', 0.0);
            lights = TrafficLightRig.buildIntersection('baseline', 3);
            trees = TreeOccluder.createPreset('none');
            weather = WeatherModel.create('clear');

            cDef = createCustomCameraSensor('default_fcw');
            cfgDef = struct('cameraSensor', cDef.sensor, 'cameraProfileMeta', cDef, ...
                'renderFisheye', false, 'drawBuildings', true, 'frameSeed', 42);
            [imgDef1, ~, ~] = SyntheticCameraRenderer.renderCameraFrame(egoPose, lights, [], trees, weather, cfgDef);
            cfgDef2 = cfgDef;
            cfgDef2.frameSeed = 999;
            [imgDef2, ~, ~] = SyntheticCameraRenderer.renderCameraFrame(egoPose, lights, [], trees, weather, cfgDef2);

            testCase.verifyEqual(size(imgDef1), [480, 640, 3]);
            testCase.verifyEqual(imgDef1, imgDef2, 'default_fcw clear frame should be noise-free across seeds.');

            % AR0233 should apply deterministic readout noise & radial vignette
            cAr = createCustomCameraSensor('ar0233_automotive');
            cfgArNoFx = struct('cameraSensor', cAr.sensor, 'renderFisheye', false, 'drawBuildings', true, 'frameSeed', 42);
            cfgArFx = struct('cameraSensor', cAr.sensor, 'cameraProfileMeta', cAr, ...
                'renderFisheye', false, 'drawBuildings', true, 'frameSeed', 42);
            [imgClean, ~, ~] = SyntheticCameraRenderer.renderCameraFrame(egoPose, lights, [], trees, weather, cfgArNoFx);
            [imgFxA, ~, ~]   = SyntheticCameraRenderer.renderCameraFrame(egoPose, lights, [], trees, weather, cfgArFx);
            [imgFxB, ~, ~]   = SyntheticCameraRenderer.renderCameraFrame(egoPose, lights, [], trees, weather, cfgArFx);

            testCase.verifyEqual(imgFxA, imgFxB, 'Optical noise must be deterministic for identical frameSeed.');
            testCase.verifyGreaterThan(mean(abs(double(imgFxA(:)) - double(imgClean(:)))), 0.5, ...
                'ar0233_automotive noise + vignette should measurably alter pixels.');

            % Corners should be darker on average with vignette than without
            cornerClean = mean(double(imgClean(1:40, 1:40, :)), 'all');
            cornerFx    = mean(double(imgFxA(1:40, 1:40, :)), 'all');
            testCase.verifyLessThan(cornerFx, cornerClean, 'Vignetting must darken image corners.');
        end

        function testEgoVehiclePlantKinematicCompatibility(testCase)
            pose0 = struct('x', -50.0, 'y', -1.75, 'z', 0.0, 'yawDeg', 0.0, 'speed', 12.0, 'accel', 0.0);
            nextDefault = stepEgoVehiclePlant(pose0, -2.0, 0.05, 0.05);
            nextKinCfg  = EgoVehiclePlant.stepEgoVehiclePlant(pose0, -2.0, 0.05, 0.05, struct('fidelity', 'kinematic'));
            nextDirect  = EgoVehiclePlant.integrateBicycle(pose0, -2.0, 0.05, 0.05);

            reqPoseFields = {'x', 'y', 'z', 'yawDeg', 'speed', 'accel', ...
                'fidelity', 'vy', 'yawRateRad', 'slipAngleDeg', 'frontLoadN', 'rearLoadN'};
            for f = 1:numel(reqPoseFields)
                testCase.verifyTrue(isfield(nextDefault, reqPoseFields{f}));
            end
            testCase.verifyEqual(char(nextDefault.fidelity), 'kinematic');
            testCase.verifyEqual(nextDefault.x, nextKinCfg.x, 'AbsTol', 1e-12);
            testCase.verifyEqual(nextDefault.x, nextDirect.x, 'AbsTol', 1e-12);
            testCase.verifyEqual(nextDefault.speed, nextDirect.speed, 'AbsTol', 1e-12);
            testCase.verifyEqual(nextDefault.vy, 0.0, 'AbsTol', 1e-12);
            testCase.verifyEqual(nextDefault.slipAngleDeg, 0.0, 'AbsTol', 1e-12);
        end

        function testEgoVehiclePlantLaggedAeroCoastDownAndLag(testCase)
            dt = 0.05;
            pose0 = struct('x', 0.0, 'y', 0.0, 'z', 0.0, 'yawDeg', 0.0, 'speed', 25.0, 'accel', 0.0);

            % 1-step actuator lag check
            pKin = EgoVehiclePlant.stepEgoVehiclePlant(pose0, 3.0, 0.0, dt, struct('fidelity', 'kinematic'));
            pLag = EgoVehiclePlant.stepEgoVehiclePlant(pose0, 3.0, 0.0, dt, struct('fidelity', 'lagged_aero'));
            testCase.verifyEqual(pKin.accel, 3.0, 'AbsTol', 1e-9);
            testCase.verifyGreaterThan(pLag.accel, 0.0);
            testCase.verifyLessThan(pLag.accel, pKin.accel, 'lagged_aero must lag behind kinematic step accel.');

            % 5 s coast-down check
            pK = pose0;
            pLFlat = pose0;
            pLUp = pose0;
            cfgFlat = struct('fidelity', 'lagged_aero', 'gradeDeg', 0.0);
            cfgUp = struct('fidelity', 'lagged_aero', 'gradeDeg', 3.0);
            for k = 1:100
                pK = stepEgoVehiclePlant(pK, 0.0, 0.0, dt, struct('fidelity', 'kinematic'));
                pLFlat = stepEgoVehiclePlant(pLFlat, 0.0, 0.0, dt, cfgFlat);
                pLUp = stepEgoVehiclePlant(pLUp, 0.0, 0.0, dt, cfgUp);
            end
            testCase.verifyEqual(pK.speed, 25.0, 'AbsTol', 1e-9);
            testCase.verifyLessThan(pLFlat.speed, 24.5, 'Aero/rolling drag must slow coasting vehicle.');
            testCase.verifyLessThan(pLUp.speed, pLFlat.speed - 1.5, 'Uphill grade must cause extra coast-down loss.');
        end

        function testEgoVehiclePlantDynamicBicycleWetVsDryBraking(testCase)
            dt = 0.05;
            pose0 = struct('x', 0.0, 'y', 0.0, 'z', 0.0, 'yawDeg', 0.0, 'speed', 25.0, 'accel', 0.0, ...
                'vy', 0.0, 'yawRateRad', 0.0);

            pDry = pose0;
            pWet = pose0;
            cfgDry = struct('fidelity', 'dynamic_bicycle', 'roadFriction', 0.90);
            cfgWet = struct('fidelity', 'dynamic_bicycle', 'roadFriction', 0.62);

            maxFrontDry = 0;
            minRearDry = inf;
            for k = 1:140
                pDry = stepEgoVehiclePlant(pDry, -6.0, 0.0, dt, cfgDry);
                pWet = stepEgoVehiclePlant(pWet, -6.0, 0.0, dt, cfgWet);
                maxFrontDry = max(maxFrontDry, pDry.frontLoadN);
                minRearDry = min(minRearDry, pDry.rearLoadN);
                testCase.verifyTrue(isfinite(pDry.x) && isfinite(pDry.speed) && isfinite(pDry.frontLoadN));
                testCase.verifyTrue(isfinite(pWet.x) && isfinite(pWet.speed) && isfinite(pWet.frontLoadN));
            end

            testCase.verifyLessThan(pDry.speed, 0.05, 'Dry braking should stop within 7 s.');
            testCase.verifyLessThan(pWet.speed, 0.05, 'Wet braking should stop within 7 s.');
            testCase.verifyGreaterThan(pWet.x, pDry.x + 2.0, ...
                'Wet road (mu=0.62) must result in longer braking distance than dry (mu=0.90).');
            testCase.verifyGreaterThan(maxFrontDry, minRearDry, ...
                'Braking must transfer longitudinal load onto the front axle.');
        end

        function testEgoVehiclePlantDynamicBicycleCorneringAndLowSpeed(testCase)
            dt = 0.05;
            steerRad = deg2rad(3.0);
            pose0 = struct('x', 0.0, 'y', 0.0, 'z', 0.0, 'yawDeg', 0.0, 'speed', 18.0, 'accel', 0.0, ...
                'vy', 0.0, 'yawRateRad', 0.0);

            pDry = pose0;
            pWet = pose0;
            cfgDry = struct('fidelity', 'dynamic_bicycle', 'roadFriction', 0.90);
            cfgWet = struct('fidelity', 'dynamic_bicycle', 'roadFriction', 0.62);
            for k = 1:40
                pDry = stepEgoVehiclePlant(pDry, 0.0, steerRad, dt, cfgDry);
                pWet = stepEgoVehiclePlant(pWet, 0.0, steerRad, dt, cfgWet);
            end

            testCase.verifyEqual(char(pDry.fidelity), 'dynamic_bicycle');
            testCase.verifyGreaterThan(abs(pDry.vy), 0.1, 'Cornering must induce non-zero lateral velocity.');
            testCase.verifyGreaterThan(abs(pDry.yawRateRad), 0.05, 'Cornering must induce positive yaw rate.');
            testCase.verifyGreaterThan(abs(pDry.slipAngleDeg), 0.3, 'Cornering must induce non-zero slip angle.');
            testCase.verifyGreaterThan(abs(pWet.slipAngleDeg), abs(pDry.slipAngleDeg), ...
                'Wet surface should exhibit larger body slip magnitude than dry during hard cornering.');

            % Low/zero-speed steering singularity check
            pLow = struct('x', 0.0, 'y', 0.0, 'z', 0.0, 'yawDeg', 0.0, 'speed', 0.0, 'accel', 0.0, ...
                'vy', 0.0, 'yawRateRad', 0.0);
            for k = 1:20
                pLow = EgoVehiclePlant.stepEgoVehiclePlant(pLow, 0.8, deg2rad(35.0), dt, cfgDry);
                vals = [pLow.x, pLow.y, pLow.yawDeg, pLow.speed, pLow.accel, ...
                    pLow.vy, pLow.yawRateRad, pLow.slipAngleDeg, pLow.frontLoadN, pLow.rearLoadN];
                testCase.verifyTrue(all(isfinite(vals)), 'Low-speed dynamic_bicycle must stay finite.');
            end
        end

        function testRunAdvancedComparisonHeadless(testCase)
            tmpDir = tempname;
            mkdir(tmpDir);
            testCase.addTeardown(@() rmdir(tmpDir, 's'));

            comp = runAdvancedComparison(struct( ...
                'resultsDir', tmpDir, ...
                'saveArtifacts', true, ...
                'runClosedLoop', false));

            testCase.verifyTrue(isstruct(comp));
            testCase.verifyEqual(numel(comp.cameraGeometry), 4);
            testCase.verifyEqual(numel(comp.dynamicsPlantBenchmark), 4);
            if desktop('-inuse')
                testCase.verifyTrue(isfile(comp.artifacts.fig4Path), 'fig4_advanced_comparison.png must be created in desktop mode.');
            end
            testCase.verifyTrue(isfile(comp.artifacts.jsonPath), 'advanced_comparison.json must be created.');

            decoded = jsondecode(fileread(comp.artifacts.jsonPath));
            testCase.verifyEqual(numel(decoded.cameraGeometry), 4);
            testCase.verifyEqual(numel(decoded.dynamicsPlantBenchmark), 4);
            testCase.verifyGreaterThan(decoded.dynamicsPlantBenchmark(4).brakingStopDist_m, ...
                decoded.dynamicsPlantBenchmark(3).brakingStopDist_m, ...
                'Wet braking distance must exceed dry braking distance in comparison output.');
        end
    end
end
