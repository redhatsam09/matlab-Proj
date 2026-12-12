classdef testStateflowControl < matlab.unittest.TestCase
% TESTSTATEFLOWCONTROL Unit tests for Stateflow models, Unreal Sim3D model update, and longitudinal negotiation controller.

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
        function testSimulinkStateflowClosedLoopModel(testCase)
            repoSlxPath = fullfile(testCase.ProjectRoot, 'models', 'tln_closed_loop_sf.slx');
            testCase.verifyTrue(isfile(repoSlxPath), 'Committed models/tln_closed_loop_sf.slx must exist.');

            % Stage build in local temp directory to avoid /MATLAB Drive FUSE zip sync races
            stageDir = tempname;
            mkdir(stageDir);
            testCase.addTeardown(@() cleanupDirSafe(stageDir));

            buildTLNModels(struct('modelsDir', stageDir));
            slxPath = fullfile(stageDir, 'tln_closed_loop_sf.slx');
            testCase.verifyTrue(isfile(slxPath), 'tln_closed_loop_sf.slx must be generated.');

            mdl = 'tln_closed_loop_sf';
            if bdIsLoaded(mdl)
                close_system(mdl, 0);
            end
            load_system(slxPath);
            testCase.addTeardown(@() close_system(mdl, 0));

            % Verify US City Block geometry, schedule, and closed-loop PerceptionFusion wiring
            testCase.verifyEqual(str2double(get_param([mdl '/PosIntegrator'], 'InitialCondition')), -91.2, 'AbsTol', 1e-6, ...
                'PosIntegrator InitialCondition must match US City Block ego start (-91.2 m).');
            testCase.verifyEqual(str2double(get_param([mdl '/VelIntegrator'], 'InitialCondition')), 11.5, 'AbsTol', 1e-6, ...
                'VelIntegrator InitialCondition must match US City Block initial speed (11.5 m/s).');
            testCase.verifyEqual(str2double(get_param([mdl '/GreenDur'], 'Value')), 10.0, 'AbsTol', 1e-6);
            testCase.verifyEqual(str2double(get_param([mdl '/YellowDur'], 'Value')), 3.0, 'AbsTol', 1e-6);
            testCase.verifyEqual(str2double(get_param([mdl '/RedDur'], 'Value')), 10.0, 'AbsTol', 1e-6);

            rt = sfroot;
            mObj = rt.find('-isa', 'Simulink.BlockDiagram', 'Name', mdl);

            envEm = mObj.find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/IntersectionEnv']);
            testCase.verifyNotEmpty(envEm, 'tln_closed_loop_sf.slx must contain IntersectionEnv.');
            testCase.verifyTrue(contains(envEm.Script, 'stopLineX = -31.2'), ...
                'IntersectionEnv must align stopLineX to -31.2 m (US City Block).');

            percEm = mObj.find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/PerceptionFusion']);
            testCase.verifyNotEmpty(percEm, 'tln_closed_loop_sf.slx must contain PerceptionFusion.');
            testCase.verifyTrue(contains(percEm.Script, 'detectTrafficLightState') && ...
                contains(percEm.Script, 'fuseIntersectionPerception'), ...
                'PerceptionFusion must invoke detectTrafficLightState and fuseIntersectionPerception.');
            testCase.verifyTrue(testCase.isPortConnectedTo([mdl '/PerceptionFusion'], 1, [mdl '/EgoNegotiationPlanner'], 1), ...
                'PerceptionFusion/1 must feed EgoNegotiationPlanner/1 in closed loop.');

            % Verify Stateflow charts and states exist
            charts = mObj.find('-isa', 'Stateflow.Chart');
            testCase.verifyGreaterThanOrEqual(numel(charts), 2, ...
                'tln_closed_loop_sf.slx must contain Traffic Light and Ego Negotiation Stateflow charts.');

            allStateNames = {};
            for c = 1:numel(charts)
                st = charts(c).find('-isa', 'Stateflow.State');
                for s = 1:numel(st)
                    allStateNames{end+1} = char(st(s).Name); %#ok<AGROW>
                end
            end
            for req = {'Green', 'Yellow', 'Red', 'Cruise', 'FollowLead', 'ApproachStop', 'StoppedAtLight', 'ProceedGreen'}
                testCase.verifyTrue(any(strcmp(allStateNames, req{1})), ...
                    ['Missing Stateflow state in tln_closed_loop_sf.slx: ', req{1}]);
            end

            % Compile and simulate cleanly
            simOut = sim(mdl);
            testCase.verifyNotEmpty(simOut, 'sim() must return a SimulationOutput.');

            [tlSignal, egoStateSignal, speedSignal] = testCase.extractSimSignals(simOut);
            testCase.verifyNotEmpty(tlSignal, 'Logged traffic light Stateflow signal must exist.');
            testCase.verifyTrue(all(isfinite(tlSignal)));
            uniqueTL = unique(round(tlSignal(:)));
            testCase.verifyTrue(all(ismember([1, 2, 3], uniqueTL)), ...
                sprintf('Traffic light Stateflow chart must transition through Green(1), Yellow(2), Red(3). Found: %s', ...
                mat2str(uniqueTL)));

            percSignal = testCase.extractLoggedSignal(simOut, 'perceivedSignalState');
            testCase.verifyNotEmpty(percSignal, 'Logged perceivedSignalState from PerceptionFusion must exist.');
            egoXSignal = testCase.extractLoggedSignal(simOut, 'egoX');
            testCase.verifyNotEmpty(egoXSignal, 'Logged egoX signal must exist.');
            testCase.verifyGreaterThan(egoXSignal(end), egoXSignal(1) + 20.0, ...
                'Ego must advance along US City Block eastbound lane.');

            if ~isempty(egoStateSignal)
                testCase.verifyTrue(all(isfinite(egoStateSignal)));
                testCase.verifyGreaterThanOrEqual(numel(unique(round(egoStateSignal(:)))), 2, ...
                    'Ego negotiation Stateflow chart must exhibit state transitions during simulation.');
            end
            if ~isempty(speedSignal)
                testCase.verifyTrue(all(isfinite(speedSignal)));
                testCase.verifyGreaterThanOrEqual(min(speedSignal), -0.2, ...
                    'Ego speed must not go significantly negative.');
            end
        end

        function testUnrealSim3DModelUpdateDiagram(testCase)
            repoSlxPath = fullfile(testCase.ProjectRoot, 'models', 'tln_unreal_sim3d.slx');
            testCase.verifyTrue(isfile(repoSlxPath), 'Committed models/tln_unreal_sim3d.slx must exist.');

            % Stage build in local temp directory to avoid /MATLAB Drive FUSE zip sync races
            stageDir = tempname;
            mkdir(stageDir);
            testCase.addTeardown(@() cleanupDirSafe(stageDir));

            buildUnrealSim3DModel(struct('modelsDir', stageDir));
            slxPath = fullfile(stageDir, 'tln_unreal_sim3d.slx');
            testCase.verifyTrue(isfile(slxPath), 'tln_unreal_sim3d.slx must be generated.');

            mdl = 'tln_unreal_sim3d';
            if bdIsLoaded(mdl)
                close_system(mdl, 0);
            end
            load_system(slxPath);
            testCase.addTeardown(@() close_system(mdl, 0));

            % Verify required Sim3D blocks
            allBlks = find_system(mdl, 'LookUnderMasks', 'none', 'FollowLinks', 'off');
            refBlks = cellfun(@(b) getSafeParam(b, 'ReferenceBlock'), allBlks, 'UniformOutput', false);

            sceneIdx = find(contains(refBlks, 'Simulation 3D Scene Configuration'), 1);
            testCase.verifyNotEmpty(sceneIdx, 'Missing Simulation 3D Scene Configuration block.');
            testCase.verifyTrue(strcmpi(char(get_param(allBlks{sceneIdx}, 'SceneDesc')), 'US city block'), ...
                'Scene Configuration must select US city block.');
            testCase.verifyEqual(char(get_param(allBlks{sceneIdx}, 'ProjectFormat')), 'Default Scenes', ...
                'Scene Configuration must use cross-platform Default Scenes ProjectFormat.');

            testCase.verifyTrue(any(contains(refBlks, 'Simulation 3D Vehicle with Ground Following')), ...
                'Missing Simulation 3D Vehicle with Ground Following block.');
            testCase.verifyTrue(any(contains(refBlks, 'Simulation 3D Camera')), ...
                'Missing Simulation 3D Camera block.');
            testCase.verifyTrue(any(contains(refBlks, 'Simulation 3D Fisheye Camera')), ...
                'Missing Simulation 3D Fisheye Camera block.');
            testCase.verifyTrue(any(contains(refBlks, 'Simulation 3D Lidar')), ...
                'Missing Simulation 3D Lidar block.');
            testCase.verifyGreaterThanOrEqual(sum(contains(refBlks, 'Simulation 3D Vehicle with Ground Following')), 2, ...
                'tln_unreal_sim3d.slx must include both EgoVehicle3D and LeadVehicle3D.');
            testCase.verifyEqual(char(get_param([mdl '/TrafficLight_Primary'], 'InputsText')), ...
                'TrafficLight_Primary.Color', 'TrafficLight_Primary must expose dynamic Color input.');
            testCase.verifyEqual(char(get_param([mdl '/TrafficLight_Cross'], 'InputsText')), ...
                'TrafficLight_Cross.Color', 'TrafficLight_Cross must expose dynamic Color input.');

            % Verify no sensor Terminators remain and sensors wire into UnrealPerceptionFusion
            for termName = {'CamTerm', 'FishTerm', 'LidarTerm'}
                testCase.verifyEmpty(find_system(mdl, 'SearchDepth', 1, 'Name', termName{1}), ...
                    ['Legacy sensor terminator must be removed: ', termName{1}]);
            end

            testCase.verifyEqual(char(get_param([mdl '/EgoVehicle3D'], 'ActorTag')), 'EgoVehicle');
            testCase.verifyEqual(char(get_param([mdl '/EgoVehicle3D'], 'CoordinateSystem')), 'ISO8855');
            for sensName = {'PinholeCamera3D', 'FisheyeCamera3D', 'Lidar3D'}
                blk = [mdl '/' sensName{1}];
                testCase.verifyEqual(char(get_param(blk, 'CoordinateSystem')), 'ISO8855', ...
                    [sensName{1}, ' must use CoordinateSystem=''ISO8855''.']);
                testCase.verifyEqual(char(get_param(blk, 'mountLoc')), 'Roof center', ...
                    [sensName{1}, ' must mount on Roof center outside chassis.']);
            end

            mObj = sfroot().find('-isa', 'Simulink.BlockDiagram', 'Name', mdl);
            uPerc = mObj.find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/UnrealPerceptionFusion']);
            testCase.verifyNotEmpty(uPerc, 'tln_unreal_sim3d.slx must contain UnrealPerceptionFusion.');
            testCase.verifyTrue(contains(uPerc.Script, 'detectTrafficLightState') && ...
                contains(uPerc.Script, 'fuseIntersectionPerception'), ...
                'UnrealPerceptionFusion must invoke detectTrafficLightState and fuseIntersectionPerception.');

            testCase.verifyTrue(testCase.isPortConnectedTo([mdl '/PinholeCamera3D'], 1, [mdl '/UnrealPerceptionFusion'], 1), ...
                'PinholeCamera3D/1 must feed UnrealPerceptionFusion/1.');
            testCase.verifyTrue(testCase.isPortConnectedTo([mdl '/FisheyeCamera3D'], 1, [mdl '/UnrealPerceptionFusion'], 2), ...
                'FisheyeCamera3D/1 must feed UnrealPerceptionFusion/2.');
            testCase.verifyTrue(testCase.isPortConnectedTo([mdl '/Lidar3D'], 1, [mdl '/UnrealPerceptionFusion'], 3), ...
                'Lidar3D/1 must feed UnrealPerceptionFusion/3.');
            testCase.verifyTrue(testCase.isPortConnectedTo([mdl '/UnrealPerceptionFusion'], 1, [mdl '/EgoNegotiationPlanner'], 1), ...
                'UnrealPerceptionFusion/1 must feed EgoNegotiationPlanner/1.');

            testCase.verifyEqual(str2double(get_param([mdl '/PosXIntegrator'], 'InitialCondition')), -91.2, 'AbsTol', 1e-6);
            testCase.verifyEqual(str2double(get_param([mdl '/StopLineX'], 'Value')), -31.2, 'AbsTol', 1e-6);

            % Update Diagram must succeed cleanly without launching Unreal binary
            set_param(mdl, 'SimulationCommand', 'update');
            simStatus = get_param(mdl, 'SimulationStatus');
            testCase.verifyEqual(char(simStatus), 'stopped');
        end

        function testUnrealPreflightGuardAndApiUsage(testCase)
            status = runUnrealScene3D();
            testCase.verifyTrue(isstruct(status), 'runUnrealScene3D must return a status struct.');
            testCase.verifyFalse(status.ranUnreal, ...
                'runUnrealScene3D must block live AutoVrtlEnv launch on non-GPU container.');
            testCase.verifyNotEmpty(status.reason, ...
                'runUnrealScene3D preflight must report clear GPU/Vulkan diagnostic reason.');
            testCase.verifyTrue(all(isfield(status, {'gpuAvailable', 'vulkanHardwareICD', ...
                'numTrafficLights', 'numTrees', 'lightMode', 'treeLevel', 'weather'})));

            % Verify cross-platform preflight & R2026b sim3d.World API usage
            srcText = fileread(fullfile(testCase.ProjectRoot, 'src', 'unreal', 'runUnrealScene3D.m'));
            testCase.verifyTrue(contains(srcText, 'sim3d.World(') && contains(srcText, 'run(world)'), ...
                'runUnrealScene3D must use sim3d.World(..., Setup/Output/Update/Release) and run(world).');
            testCase.verifyTrue(contains(srcText, 'checkVulkanGPUPreflightWindows') && ...
                contains(srcText, 'checkVulkanGPUPreflightLinux') && contains(srcText, 'ispc'), ...
                'runUnrealScene3D must implement cross-platform GPU/Vulkan preflight for Windows and Linux.');
            testCase.verifyFalse(contains(srcText, 'world.start(') || contains(srcText, 'world.step(') || ...
                contains(srcText, 'sim3d.scene.USCityBlock()'), ...
                'runUnrealScene3D must not call removed world.start()/world.step() or 0-arg USCityBlock().');

            % Verify runUnrealBenchmark DryRun graceful fallback
            bench = runUnrealBenchmark('DryRun', true, ...
                'Presets', {'baseline', 'tree_occlusion_heavy', 'weather_rain'});
            testCase.verifyTrue(isstruct(bench));
            testCase.verifyFalse(bench.executed);
            testCase.verifyTrue(bench.dryRun);
            testCase.verifyEqual(numel(bench.perScene), 3);
            testCase.verifyNotEmpty(bench.reason);
        end

        function testNoHardcodedEnvironmentPaths(testCase)
            forbidden = { ...
                ['/MATLAB/toolbox/', 'driving/core/drivingdata'], ...
                ['/MATLAB Drive/', 'tln_project'], ...
                ['/MATLAB/bin/', 'matlab']};

            filesToCheck = { ...
                fullfile(testCase.ProjectRoot, 'README.md'), ...
                fullfile(testCase.ProjectRoot, 'runProject.m'), ...
                fullfile(testCase.ProjectRoot, 'runDemo.m'), ...
                fullfile(testCase.ProjectRoot, 'runVideoShowcase.m')};

            srcFiles = dir(fullfile(testCase.ProjectRoot, 'src', '**', '*.m'));
            testFiles = dir(fullfile(testCase.ProjectRoot, 'tests', '*.m'));
            for k = 1:numel(srcFiles)
                filesToCheck{end+1} = fullfile(srcFiles(k).folder, srcFiles(k).name); %#ok<AGROW>
            end
            for k = 1:numel(testFiles)
                filesToCheck{end+1} = fullfile(testFiles(k).folder, testFiles(k).name); %#ok<AGROW>
            end

            for i = 1:numel(filesToCheck)
                txt = fileread(filesToCheck{i});
                for j = 1:numel(forbidden)
                    testCase.verifyFalse(contains(txt, forbidden{j}), ...
                        sprintf('Forbidden hardcoded path "%s" found in %s', forbidden{j}, filesToCheck{i}));
                end
            end
        end

        function testControllerStopOnRedAndGoOnGreen(testCase)
            dt = 0.05;
            stopLineX = 50.0;
            egoPose = struct('x', 0.0, 'y', 0.0, 'z', 0.0, 'yawDeg', 0.0, 'speed', 12.0, 'accel', 0.0);
            plannerState = [];
            ctrlCfg = struct('dt', dt, 'cruiseSpeed', 12.0, 'stopMargin', 3.0);

            % Phase 1: Red light for 10 seconds -> must stop before stopLineX
            statesSeen = [];
            for k = 1:200
                remDist = stopLineX - egoPose.x;
                tlDet = struct('state', int32(3), 'stateLabel', 'Red', 'confidence', 0.95);
                fused = struct( ...
                    'nearestLightDist', max(0, remDist + 5.0), ...
                    'nearestLightPosWorld', [stopLineX + 5.0, 0, 5.5], ...
                    'estimatedStopLineDist', max(0, remDist), ...
                    'leadVehicleDetected', false, ...
                    'leadVehicleDist', Inf, ...
                    'leadVehicleSpeed', Inf, ...
                    'leadVehiclePoseWorld', [NaN, NaN, NaN]);

                ctrlOut = testCase.callController(egoPose, tlDet, fused, plannerState, ctrlCfg);
                plannerState = ctrlOut.nextPlannerState;
                testCase.verifyGreaterThanOrEqual(ctrlOut.accelCmd, -6.05);
                testCase.verifyLessThanOrEqual(ctrlOut.accelCmd, 3.05);
                statesSeen(end+1) = double(ctrlOut.egoBehaviorState); %#ok<AGROW>

                egoPose = testCase.callPlant(egoPose, ctrlOut.accelCmd, ctrlOut.steerCmd, dt);
            end

            marginBeforeStopLine = stopLineX - egoPose.x;
            testCase.verifyGreaterThan(marginBeforeStopLine, 1.0, ...
                sprintf('Ego overshot or got too close to Red stop line (margin=%.2f m).', marginBeforeStopLine));
            testCase.verifyLessThan(marginBeforeStopLine, 10.0, ...
                sprintf('Ego stopped unreasonably far from Red stop line (margin=%.2f m).', marginBeforeStopLine));
            testCase.verifyLessThan(egoPose.speed, 0.25, ...
                sprintf('Ego did not come to a stop on Red (speed=%.2f m/s).', egoPose.speed));
            testCase.verifyTrue(any(statesSeen == 3) || any(statesSeen == 4), ...
                'Controller must enter ApproachStop(3) or StoppedAtLight(4) on Red.');

            % Phase 2: Light turns Green -> ego must accelerate and cross stop line
            xBeforeGreen = egoPose.x;
            greenStates = [];
            for k = 1:160
                remDist = stopLineX - egoPose.x;
                tlDet = struct('state', int32(1), 'stateLabel', 'Green', 'confidence', 0.95);
                fused = struct( ...
                    'nearestLightDist', max(0, remDist + 5.0), ...
                    'nearestLightPosWorld', [stopLineX + 5.0, 0, 5.5], ...
                    'estimatedStopLineDist', remDist, ...
                    'leadVehicleDetected', false, ...
                    'leadVehicleDist', Inf, ...
                    'leadVehicleSpeed', Inf, ...
                    'leadVehiclePoseWorld', [NaN, NaN, NaN]);

                ctrlOut = testCase.callController(egoPose, tlDet, fused, plannerState, ctrlCfg);
                plannerState = ctrlOut.nextPlannerState;
                greenStates(end+1) = double(ctrlOut.egoBehaviorState); %#ok<AGROW>
                egoPose = testCase.callPlant(egoPose, ctrlOut.accelCmd, ctrlOut.steerCmd, dt);
            end

            testCase.verifyGreaterThan(egoPose.x, stopLineX + 2.0, ...
                sprintf('Ego failed to proceed through intersection on Green (x=%.2f m).', egoPose.x));
            testCase.verifyGreaterThan(egoPose.x - xBeforeGreen, 10.0);
            testCase.verifyTrue(any(greenStates == 5) || any(greenStates == 1), ...
                'Controller must transition to ProceedGreen(5) or Cruise(1) on Green.');
        end

        function testControllerStopBehindLeadVehicle(testCase)
            dt = 0.05;
            stopLineX = 55.0;
            leadRearX = 40.0;
            egoHalfLen = 2.35; % standard 4.7 m passenger car half-length
            egoPose = struct('x', 0.0, 'y', 0.0, 'z', 0.0, 'yawDeg', 0.0, 'speed', 12.0, 'accel', 0.0);
            plannerState = [];
            ctrlCfg = struct('dt', dt, 'cruiseSpeed', 12.0, 'stopMargin', 3.0);

            minGap = Inf;
            statesSeen = [];
            for k = 1:240
                gap = (leadRearX - (egoPose.x + egoHalfLen));
                minGap = min(minGap, gap);
                tlDet = struct('state', int32(3), 'stateLabel', 'Red', 'confidence', 0.95);
                fused = struct( ...
                    'nearestLightDist', max(0, (stopLineX + 5.0) - egoPose.x), ...
                    'nearestLightPosWorld', [stopLineX + 5.0, 0, 5.5], ...
                    'estimatedStopLineDist', max(0, stopLineX - egoPose.x), ...
                    'leadVehicleDetected', true, ...
                    'leadVehicleDist', max(0, gap), ...
                    'leadVehicleSpeed', 0.0, ...
                    'leadVehiclePoseWorld', [leadRearX + 2.35, 0.0, 0.0]);

                ctrlOut = testCase.callController(egoPose, tlDet, fused, plannerState, ctrlCfg);
                plannerState = ctrlOut.nextPlannerState;
                statesSeen(end+1) = double(ctrlOut.egoBehaviorState); %#ok<AGROW>
                egoPose = testCase.callPlant(egoPose, ctrlOut.accelCmd, ctrlOut.steerCmd, dt);
            end

            finalGap = leadRearX - (egoPose.x + egoHalfLen);
            testCase.verifyGreaterThanOrEqual(minGap, 3.0, ...
                sprintf('Ego got dangerously close or collided with lead vehicle (minGap=%.2f m).', minGap));
            testCase.verifyGreaterThanOrEqual(finalGap, 3.8, ...
                sprintf('Standstill gap behind stopped lead vehicle should be >= 4.0 m (got %.2f m).', finalGap));
            testCase.verifyLessThan(egoPose.speed, 0.25, ...
                sprintf('Ego did not stop behind lead vehicle (speed=%.2f m/s).', egoPose.speed));
            testCase.verifyTrue(any(statesSeen == 2), ...
                'Controller must enter FollowLead(2) state when approaching stopped lead vehicle.');
        end

        function testToolboxStanleyAndVDBSAlignment(testCase)
            % Verify lateralControllerStanley delegation produces smooth lateral tracking
            egoPose = struct('x', -50.0, 'y', -2.4, 'z', 0.0, 'yawDeg', 2.0, 'speed', 11.5, 'accel', 0.0);
            tlDet = struct('state', int32(1), 'stateLabel', 'Green', 'confidence', 0.95);
            fused = struct('nearestLightDist', 40.0, 'nearestLightPosWorld', [-11.2, -1.9, 5.5], ...
                'estimatedStopLineDist', 20.0, 'leadVehicleDetected', false, ...
                'leadVehicleDist', Inf, 'leadVehicleSpeed', Inf, 'leadVehiclePoseWorld', [NaN, NaN, NaN]);
            ctrlCfg = struct('dt', 0.05, 'cruiseSpeed', 11.5, 'refPath', [-100, -1.9; 40, -1.9], ...
                'useToolboxStanley', true);
            ctrlOut = testCase.callController(egoPose, tlDet, fused, [], ctrlCfg);
            testCase.verifyTrue(isfinite(ctrlOut.steerCmd));
            testCase.verifyGreaterThan(ctrlOut.steerCmd, 0.0, ...
                'Stanley controller must steer left (+steer) when ego is right of centerline.');

            % Verify Vehicle Dynamics Blockset (vehdynlibeom) parameter alignment
            vdbs = EgoVehiclePlant.toVehicleDynamicsBlocksetParams( ...
                struct('fidelity', 'dynamic_bicycle', 'roadFriction', 0.62), egoPose);
            testCase.verifyEqual(char(vdbs.referenceBlock), 'vehdynlibeom/Vehicle Body 3DOF Single Track');
            testCase.verifyEqual(str2double(vdbs.blockParams.mu), 0.62, 'AbsTol', 1e-9);
            testCase.verifyEqual(str2double(vdbs.blockParams.X_o), -50.0, 'AbsTol', 1e-9);
        end
    end

    methods (Access = private)
        function ctrlOut = callController(~, egoPose, tlDet, fused, plannerState, ctrlCfg)
            if exist('stepLongitudinalController', 'file') == 2
                ctrlOut = stepLongitudinalController(egoPose, tlDet, fused, plannerState, ctrlCfg);
            elseif exist('LongitudinalNegotiationController', 'class') == 8
                try
                    ctrlOut = LongitudinalNegotiationController.stepLongitudinalController( ...
                        egoPose, tlDet, fused, plannerState, ctrlCfg);
                catch
                    c = LongitudinalNegotiationController(ctrlCfg);
                    ctrlOut = c.step(egoPose, tlDet, fused, plannerState, ctrlCfg);
                end
            else
                ctrlOut = LongitudinalNegotiationController(egoPose, tlDet, fused, plannerState, ctrlCfg);
            end
        end

        function nextPose = callPlant(~, egoPose, accelCmd, steerCmd, dt)
            if exist('stepEgoVehiclePlant', 'file') == 2
                nextPose = stepEgoVehiclePlant(egoPose, accelCmd, steerCmd, dt);
            elseif exist('EgoVehiclePlant', 'class') == 8
                try
                    nextPose = EgoVehiclePlant.stepEgoVehiclePlant(egoPose, accelCmd, steerCmd, dt);
                catch
                    p = EgoVehiclePlant();
                    nextPose = p.step(egoPose, accelCmd, steerCmd, dt);
                end
            else
                nextPose = EgoVehiclePlant(egoPose, accelCmd, steerCmd, dt);
            end
        end

        function connected = isPortConnectedTo(~, srcBlk, srcPortIdx, dstBlk, dstPortIdx)
            connected = false;
            try
                srcPh = get_param(srcBlk, 'PortHandles');
                dstPh = get_param(dstBlk, 'PortHandles');
                lineH = get_param(srcPh.Outport(srcPortIdx), 'Line');
                if ishandle(lineH) && lineH > 0
                    dstHandles = get_param(lineH, 'DstPortHandle');
                    connected = any(dstHandles == dstPh.Inport(dstPortIdx));
                end
            catch
                connected = false;
            end
        end

        function sig = extractLoggedSignal(~, simOut, targetName)
            sig = [];
            if isprop(simOut, 'logsout') && ~isempty(simOut.logsout)
                ds = simOut.logsout;
                for i = 1:ds.numElements
                    el = ds.getElement(i);
                    if strcmpi(char(el.Name), targetName)
                        sig = double(el.Values.Data);
                        return;
                    end
                end
            end
        end

        function [tlSig, egoSig, spdSig] = extractSimSignals(~, simOut)
            tlSig = [];
            egoSig = [];
            spdSig = [];

            if isprop(simOut, 'logsout') && ~isempty(simOut.logsout)
                ds = simOut.logsout;
                for i = 1:ds.numElements
                    el = ds.getElement(i);
                    nm = lower(char(el.Name));
                    vals = double(el.Values.Data);
                    if contains(nm, 'light') || contains(nm, 'tlstate') || contains(nm, 'primarylight')
                        tlSig = vals;
                    elseif contains(nm, 'behavior') || contains(nm, 'egostate') || contains(nm, 'negotiation')
                        egoSig = vals;
                    elseif contains(nm, 'speed') || contains(nm, 'vel')
                        spdSig = vals;
                    end
                end
            end

            if isempty(tlSig) && isprop(simOut, 'yout') && ~isempty(simOut.yout)
                yt = simOut.yout;
                if isa(yt, 'Simulink.SimulationData.Dataset')
                    for i = 1:yt.numElements
                        el = yt.getElement(i);
                        nm = lower(char(el.Name));
                        vals = double(el.Values.Data);
                        if contains(nm, 'light') || contains(nm, 'tl')
                            tlSig = vals;
                        elseif contains(nm, 'behavior') || contains(nm, 'ego')
                            egoSig = vals;
                        elseif contains(nm, 'speed')
                            spdSig = vals;
                        end
                    end
                elseif isnumeric(yt)
                    tlSig = yt(:, 1);
                end
            end
        end
    end
end

function val = getSafeParam(blk, paramName)
    try
        val = get_param(blk, paramName);
    catch
        val = '';
    end
end

function cleanupDirSafe(d)
    if isfolder(d)
        try
            rmdir(d, 's');
        catch
        end
    end
end
