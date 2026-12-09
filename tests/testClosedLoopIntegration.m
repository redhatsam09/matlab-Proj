classdef testClosedLoopIntegration < matlab.unittest.TestCase
% TESTCLOSEDLOOPINTEGRATION End-to-end closed-loop integration and benchmark artifact verification.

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
        function testClosedLoopBaselineStopAndProceed(testCase)
            res = runClosedLoopScenario('baseline');
            testCase.verifyTrue(isstruct(res), 'runClosedLoopScenario must return a struct.');
            testCase.verifyNoNaNsInNumericFields(res, 'baseline');

            egoX = testCase.getFieldAny(res, {'egoX', 'x'});
            egoSpeed = testCase.getFieldAny(res, {'egoSpeed', 'speed', 'v'});
            trueState = testCase.getFieldAny(res, {'trueLightState', 'trueState', 'tlTrueState'});
            predState = testCase.getFieldAny(res, {'predLightState', 'predState', 'tlPredState'});

            testCase.verifyGreaterThan(numel(egoX), 20, 'Baseline time series too short.');
            testCase.verifyEqual(numel(egoX), numel(egoSpeed));
            testCase.verifyEqual(numel(trueState), numel(predState));

            trueStopDist = testCase.getFieldAny(res, {'trueStopLineDist'});
            trueLightDist = testCase.getFieldAny(res, {'trueLightDist'});
            % Evaluate forward-approach frames before crossing past the traffic light
            validMask = (trueState >= 1) & (trueState <= 3) & isfinite(trueLightDist) & ...
                (trueLightDist <= 85) & (trueStopDist > -1.0);
            testCase.verifyTrue(any(validMask), 'Baseline must have forward-approach evaluation frames.');
            acc = mean(predState(validMask) == trueState(validMask));
            testCase.verifyGreaterThanOrEqual(acc, 0.90, ...
                sprintf('Baseline closed-loop light classification accuracy too low: %.2f', acc));

            % Verify ego stops or slows nearly to zero during red and proceeds on green
            testCase.verifyLessThan(min(egoSpeed), 1.0, ...
                sprintf('Ego should stop/nearly stop for red light in baseline (min speed=%.2f m/s).', min(egoSpeed)));
            testCase.verifyGreaterThan(egoX(end), egoX(1) + 20.0, ...
                'Ego should make substantial forward progress once light turns green.');

            collisions = testCase.getFieldAny(res, {'collisions', 'collisionCount', 'numCollisions'});
            testCase.verifyEqual(double(collisions), 0, 'Baseline must have zero collisions.');
            if isfield(res, 'metrics')
                testCase.verifyTrue(logical(res.metrics.stoppedOnRed), 'Baseline must stop on Red.');
                testCase.verifyTrue(logical(res.metrics.resumedOnGreen), 'Baseline must resume on Green.');
                testCase.verifyEqual(double(res.metrics.redLightViolations), 0, ...
                    'Baseline must have zero red-light violations.');
            end
        end

        function testClosedLoopLeadVehicleNoCollision(testCase)
            res = runClosedLoopScenario('lead_vehicle_red');
            testCase.verifyTrue(isstruct(res));
            testCase.verifyNoNaNsInNumericFields(res, 'lead_vehicle_red');

            collisions = testCase.getFieldAny(res, {'collisions', 'collisionCount', 'numCollisions'});
            testCase.verifyEqual(double(collisions), 0, 'lead_vehicle_red must have zero collisions.');

            minGap = testCase.getFieldAny(res, {'minLeadGap', 'minBumperGap', 'minGap'});
            if ~isempty(minGap) && isfinite(minGap)
                testCase.verifyGreaterThanOrEqual(minGap, 2.0, ...
                    sprintf('Minimum bumper gap behind lead vehicle too small: %.2f m.', minGap));
            end

            egoSpeed = testCase.getFieldAny(res, {'egoSpeed', 'speed', 'v'});
            testCase.verifyLessThan(min(egoSpeed), 1.0, ...
                'Ego should come to a stop behind lead vehicle on red.');
        end

        function testClosedLoopOcclusionOrientationWeather(testCase)
            representativePresets = { ...
                'tree_occlusion_partial', ...
                'multi_orientation', ...
                'weather_rain', ...
                'weather_fog', ...
                'weather_glare'};

            for k = 1:numel(representativePresets)
                preset = representativePresets{k};
                res = runClosedLoopScenario(preset);
                testCase.verifyTrue(isstruct(res), [preset, ' must return struct.']);
                testCase.verifyNoNaNsInNumericFields(res, preset);

                collisions = testCase.getFieldAny(res, {'collisions', 'collisionCount', 'numCollisions'});
                testCase.verifyEqual(double(collisions), 0, [preset, ' must have zero collisions.']);

                trueState = testCase.getFieldAny(res, {'trueLightState', 'trueState', 'tlTrueState'});
                predState = testCase.getFieldAny(res, {'predLightState', 'predState', 'tlPredState'});
                trueStopDist = testCase.getFieldAny(res, {'trueStopLineDist'});
                trueLightDist = testCase.getFieldAny(res, {'trueLightDist'});
                validMask = (trueState >= 1) & (trueState <= 3) & isfinite(trueLightDist) & ...
                    (trueLightDist <= 85) & (trueStopDist > -1.0);
                testCase.verifyTrue(any(validMask), [preset, ' must have forward-approach evaluation frames.']);
                acc = mean(predState(validMask) == trueState(validMask));
                testCase.verifyGreaterThanOrEqual(acc, 0.85, ...
                    sprintf('%s closed-loop light accuracy too low: %.2f', preset, acc));
                if isfield(res, 'metrics')
                    testCase.verifyEqual(double(res.metrics.falseGreenOnRedCount), 0, ...
                        [preset, ' must have zero false-green-on-red detections.']);
                end
            end
        end

        function testBenchmarkOutputsAndPlotsExist(testCase)
            resultsDir = fullfile(testCase.ProjectRoot, 'results');
            csvPath  = fullfile(resultsDir, 'benchmark_metrics.csv');
            jsonPath = fullfile(resultsDir, 'benchmark_summary.json');
            matPath  = fullfile(resultsDir, 'benchmark_results.mat');

            testCase.verifyTrue(isfile(csvPath), ['Missing ', csvPath]);
            testCase.verifyTrue(isfile(jsonPath), ['Missing ', jsonPath]);
            testCase.verifyTrue(isfile(matPath), ['Missing ', matPath]);

            tbl = readtable(csvPath);
            testCase.verifyGreaterThanOrEqual(height(tbl), 11, ...
                'benchmark_metrics.csv must cover all 11 benchmark scenarios.');

            % Verify all numeric columns in CSV contain finite/non-NaN values (except Inf where target absent)
            varNames = tbl.Properties.VariableNames;
            for v = 1:numel(varNames)
                col = tbl.(varNames{v});
                if isnumeric(col)
                    testCase.verifyFalse(any(isnan(col)), ...
                        sprintf('NaN detected in benchmark_metrics.csv column %s.', varNames{v}));
                end
            end

            % Verify JSON parses cleanly and exercises Red, Yellow, and Green states
            summary = jsondecode(fileread(jsonPath));
            testCase.verifyTrue(isstruct(summary), 'benchmark_summary.json must decode to struct.');
            if isfield(summary, 'confusionMatrixRYG') && isfield(summary.confusionMatrixRYG, 'counts')
                cm = summary.confusionMatrixRYG.counts;
                testCase.verifyEqual(size(cm), [3, 3], 'confusionMatrixRYG must be 3x3.');
                testCase.verifyTrue(all(sum(cm, 2) > 0), ...
                    'confusionMatrixRYG must contain evaluated samples for all 3 states (Red, Yellow, Green).');
            end

            % Verify MAT loads cleanly
            matData = load(matPath);
            testCase.verifyNotEmpty(fieldnames(matData), 'benchmark_results.mat must not be empty.');

            % Verify all 3 required PNG plots exist and are valid readable high-res images
            pngFiles = { ...
                'fig1_uscity_trajectories.png', ...
                'fig2_perception_montage.png', ...
                'fig3_quantitative_analysis.png'};
            for p = 1:numel(pngFiles)
                fPath = fullfile(resultsDir, pngFiles{p});
                testCase.verifyTrue(isfile(fPath), ['Missing plot ', fPath]);
                info = dir(fPath);
                testCase.verifyGreaterThan(info.bytes, 10000, ...
                    ['Plot file suspiciously small: ', pngFiles{p}]);
                img = imread(fPath);
                testCase.verifyEqual(size(img, 3), 3, [pngFiles{p}, ' must be RGB PNG.']);
                testCase.verifyGreaterThanOrEqual(size(img, 1), 400, [pngFiles{p}, ' height too small.']);
                testCase.verifyGreaterThanOrEqual(size(img, 2), 600, [pngFiles{p}, ' width too small.']);
                testCase.verifyGreaterThan(std(double(img(:))), 5.0, [pngFiles{p}, ' appears blank.']);
            end
        end
    end

    methods (Access = private)
        function val = getFieldAny(~, s, candidates)
            for i = 1:numel(candidates)
                if isfield(s, candidates{i})
                    val = s.(candidates{i});
                    return;
                end
            end
            if isfield(s, 'metrics') && isstruct(s.metrics)
                for i = 1:numel(candidates)
                    if isfield(s.metrics, candidates{i})
                        val = s.metrics.(candidates{i});
                        return;
                    end
                end
            end
            if isfield(s, 'timeSeries') && isstruct(s.timeSeries)
                for i = 1:numel(candidates)
                    if isfield(s.timeSeries, candidates{i})
                        val = s.timeSeries.(candidates{i});
                        return;
                    end
                end
            end
            error('testClosedLoopIntegration:MissingField', ...
                'None of expected fields [%s] found in result struct.', strjoin(candidates, ', '));
        end

        function verifyNoNaNsInNumericFields(testCase, res, label)
            skipNaNAllowed = {'leadVehicleDist', 'nearestLightDist', 'estimatedStopLineDist', ...
                              'fusedLeadDist', 'trueLeadDist', 'fusedLightDist', 'leadPose', ...
                              'bbox', 'truePose', 'fusedPose'};
            testCase.checkStructNoNaN(res, label, skipNaNAllowed);
            if isfield(res, 'timeSeries') && isstruct(res.timeSeries)
                testCase.checkStructNoNaN(res.timeSeries, [label, '.timeSeries'], skipNaNAllowed);
            end
            if isfield(res, 'metrics') && isstruct(res.metrics)
                testCase.checkStructNoNaN(res.metrics, [label, '.metrics'], skipNaNAllowed);
            end
        end

        function checkStructNoNaN(testCase, s, prefix, skipNaNAllowed)
            fns = fieldnames(s);
            for i = 1:numel(fns)
                fn = fns{i};
                if any(contains(lower(fn), lower(skipNaNAllowed)))
                    continue;
                end
                val = s.(fn);
                if isnumeric(val) && ~isempty(val)
                    testCase.verifyFalse(any(isnan(val(:))), ...
                        sprintf('%s field %s contains NaN.', prefix, fn));
                end
            end
        end
    end
end
