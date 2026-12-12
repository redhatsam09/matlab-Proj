function summary = runBenchmarkSuite(options)
%RUNBENCHMARKSUITE Run quantitative benchmark across all TLN project scenarios.
%   summary = runBenchmarkSuite(options) runs all 11 required presets plus the
%   Simulink/Stateflow closed-loop model and Unreal Sim3D diagram check, saving:
%   - results/benchmark_metrics.csv
%   - results/benchmark_summary.json
%   - results/benchmark_results.mat

if nargin < 1 || isempty(options)
    options = struct();
end

projectRoot = resolveProjectRoot();
resultsDir = getOpt(options, 'resultsDir', fullfile(projectRoot, 'results'));
if ~isfolder(resultsDir)
    mkdir(resultsDir);
end

scenarioList = { ...
    'baseline',                'Baseline'; ...
    'lead_vehicle_red',        'Baseline'; ...
    'tree_occlusion_partial',  'Tree Occlusion'; ...
    'tree_occlusion_heavy',    'Tree Occlusion'; ...
    'hanging_horizontal',      'Light Orientation'; ...
    'hanging_vertical',        'Light Orientation'; ...
    'pole_mounted',            'Light Orientation'; ...
    'multi_orientation',       'Light Orientation'; ...
    'weather_rain',            'Weather'; ...
    'weather_fog',             'Weather'; ...
    'weather_glare',           'Weather' ...
};

if isfield(options, 'presets') && ~isempty(options.presets)
    keep = ismember(scenarioList(:, 1), cellstr(string(options.presets)));
    scenarioList = scenarioList(keep, :);
end

shardOnly = logical(getOpt(options, 'shardOnly', false));
shardOutFile = char(string(getOpt(options, 'shardOutFile', '')));
shardFiles = getOpt(options, 'shardFiles', {});
useParallelShards = logical(getOpt(options, 'useParallelShards', true));
numShards = double(getOpt(options, 'numShards', 4));

numScenarios = size(scenarioList, 1);
scenarioResults = cell(numScenarios, 1);

if shardOnly
    for i = 1:numScenarios
        preset = scenarioList{i, 1};
        category = scenarioList{i, 2};
        fprintf('=== [Shard] Running scenario [%d/%d]: %s (%s) ===\n', i, numScenarios, preset, category);
        runOpts = options;
        runOpts.saveFrames = true;
        res = runClosedLoopScenario(preset, runOpts);
        res.category = category;
        scenarioResults{i} = res;
    end
    if ~isempty(shardOutFile)
        shardDir = fileparts(shardOutFile);
        if ~isempty(shardDir) && ~isfolder(shardDir)
            mkdir(shardDir);
        end
        save(shardOutFile, 'scenarioResults', 'scenarioList', '-v7.3');
        fprintf('Saved shard results (%d scenarios) -> %s\n', numScenarios, shardOutFile);
    end
    summary = struct('shardOnly', true, 'numScenarios', numScenarios, ...
        'shardOutFile', shardOutFile, 'scenarioResults', {scenarioResults});
    return;
end

if ~isempty(shardFiles)
    scenarioResults = loadShardFilesIntoOrder(shardFiles, scenarioList);
elseif useParallelShards && numScenarios >= 4 && isunix && isfile(resolveMatlabExecutable())
    scenarioResults = runShardedScenarios(projectRoot, scenarioList, options, numShards);
end

perScenarioMetrics = repmat(emptyMetricsRow(), numScenarios, 1);

% Confusion matrices:
% 4x4: rows/cols = [Unknown(0), Green(1), Yellow(2), Red(3)]
% 3x3 RYG: rows/cols = [Red(3), Yellow(2), Green(1)]
confMat4x4 = zeros(4, 4);
confMatRYG = zeros(3, 3);

allTrue = int32([]);
allPred = int32([]);
allLightErrSq = [];
allLeadErrSq = [];
allEvalFrames = 0;

for i = 1:numScenarios
    preset = scenarioList{i, 1};
    category = scenarioList{i, 2};
    if isempty(scenarioResults{i})
        fprintf('=== Running benchmark scenario [%d/%d]: %s (%s) ===\n', i, numScenarios, preset, category);
        runOpts = options;
        runOpts.saveFrames = true;
        res = runClosedLoopScenario(preset, runOpts);
        res.category = category;
        scenarioResults{i} = res;
    else
        res = scenarioResults{i};
        res.category = category;
        scenarioResults{i} = res;
        fprintf('=== Merged benchmark scenario [%d/%d]: %s (%s) ===\n', i, numScenarios, preset, category);
    end

    row = res.metrics;
    row.category = category;
    perScenarioMetrics(i) = orderMetricsRow(row);

    % Accumulate global confusion matrices over valid forward-approach frames
    inRange = isfinite(res.light.trueDist) & (res.light.trueDist <= 85) & (res.light.trueStopLineDist > -1.0);
    if ~any(inRange)
        inRange = true(size(res.light.trueState));
    end
    tSt = res.light.trueState(inRange);
    pSt = res.light.predState(inRange);

    allTrue = [allTrue; tSt(:)]; %#ok<AGROW>
    allPred = [allPred; pSt(:)]; %#ok<AGROW>
    allEvalFrames = allEvalFrames + numel(tSt);

    for j = 1:numel(tSt)
        ti = max(0, min(3, double(tSt(j)))) + 1;
        pi = max(0, min(3, double(pSt(j)))) + 1;
        confMat4x4(ti, pi) = confMat4x4(ti, pi) + 1;

        rygIdxT = stateToRYGIndex(tSt(j));
        rygIdxP = stateToRYGIndex(pSt(j));
        if rygIdxT > 0 && rygIdxP > 0
            confMatRYG(rygIdxT, rygIdxP) = confMatRYG(rygIdxT, rygIdxP) + 1;
        end
    end

    lMask = inRange & isfinite(res.light.fusedDist) & (res.light.fusedDist < 200);
    if any(lMask)
        allLightErrSq = [allLightErrSq; (res.light.fusedDist(lMask) - res.light.trueDist(lMask)).^2]; %#ok<AGROW>
    end

    leadMask = res.lead.trueDetected & isfinite(res.lead.fusedDist) & (res.lead.fusedDist < 200);
    if any(leadMask)
        allLeadErrSq = [allLeadErrSq; (res.lead.fusedDist(leadMask) - res.lead.trueDist(leadMask)).^2]; %#ok<AGROW>
    end
end

% Aggregate metrics
agg = struct();
agg.numScenarios = numScenarios;
agg.totalEvalFrames = allEvalFrames;
agg.overallAccuracyPct = 100 * mean(allTrue == allPred);
knownMask = (allPred > 0);
if any(knownMask)
    agg.knownOnlyAccuracyPct = 100 * mean(allTrue(knownMask) == allPred(knownMask));
else
    agg.knownOnlyAccuracyPct = 0;
end
agg.meanScenarioAccuracyPct = mean([perScenarioMetrics.classificationAccuracyPct]);
agg.totalFalseGreenCount = sum([perScenarioMetrics.falseGreenCount]);
agg.totalFalseGreenOnRedCount = sum([perScenarioMetrics.falseGreenOnRedCount]);
if ~isempty(allLightErrSq)
    agg.aggregateLightDistRMSE_m = sqrt(mean(allLightErrSq));
else
    agg.aggregateLightDistRMSE_m = nan;
end
if ~isempty(allLeadErrSq)
    agg.aggregateLeadDistRMSE_m = sqrt(mean(allLeadErrSq));
else
    agg.aggregateLeadDistRMSE_m = nan;
end

validStopErr = [perScenarioMetrics.stopLineError_m];
validStopErr = validStopErr(isfinite(validStopErr));
if ~isempty(validStopErr)
    agg.meanStopLineError_m = mean(validStopErr);
else
    agg.meanStopLineError_m = nan;
end

validGap = [perScenarioMetrics.minBumperGap_m];
validGap = validGap(isfinite(validGap));
if ~isempty(validGap)
    agg.minLeadBumperGap_m = min(validGap);
else
    agg.minLeadBumperGap_m = inf;
end

agg.totalCollisions = sum([perScenarioMetrics.collisionCount]);
agg.zeroCollisionsAllScenarios = all([perScenarioMetrics.zeroCollision]);
agg.totalRedViolations = sum([perScenarioMetrics.redLightViolations]);

% Run Simulink & Unreal model checks + Unreal quantitative benchmark
simulinkRun = runSimulinkClosedLoopCheck(projectRoot);
unrealCheck = runUnrealSim3DUpdateCheck(projectRoot);
unrealBenchmark = runUnrealBenchmarkCheck(resultsDir, options);

summary = struct();
summary.timestamp = char(datetime('now', 'Format', 'yyyy-MM-dd''T''HH:mm:ss'));
summary.aggregate = agg;
summary.perScenario = perScenarioMetrics;
summary.confusionMatrixRYG = struct('labels', {{'Red', 'Yellow', 'Green'}}, 'counts', confMatRYG);
summary.confusionMatrix4x4 = struct('labels', {{'Unknown', 'Green', 'Yellow', 'Red'}}, 'counts', confMat4x4);
summary.simulinkRun = simulinkRun;
summary.unrealCheck = unrealCheck;
summary.unrealBenchmark = unrealBenchmark;

% 1. Save CSV
csvPath = fullfile(resultsDir, 'benchmark_metrics.csv');
tbl = struct2table(perScenarioMetrics);
writetable(tbl, csvPath);

% 2. Save JSON (replace Inf/NaN safely for strict JSON compliance)
jsonPath = fullfile(resultsDir, 'benchmark_summary.json');
jsonText = jsonencode(sanitizeForJSON(summary), 'PrettyPrint', true);
fid = fopen(jsonPath, 'w');
if fid < 0
    error('runBenchmarkSuite:WriteError', 'Could not open %s for writing.', jsonPath);
end
fwrite(fid, jsonText, 'char');
fclose(fid);

% 3. Save MAT
matPath = fullfile(resultsDir, 'benchmark_results.mat');
save(matPath, 'summary', 'scenarioResults', '-v7.3');

fprintf('\n=== Benchmark Suite Complete ===\n');
fprintf('Overall Accuracy: %.2f%% (Known-only: %.2f%%) | False Green (Red/Total): %d/%d\n', ...
    agg.overallAccuracyPct, agg.knownOnlyAccuracyPct, agg.totalFalseGreenOnRedCount, agg.totalFalseGreenCount);
fprintf('Light Dist RMSE: %.3f m | Lead Dist RMSE: %.3f m | Zero Collisions: %d\n', ...
    agg.aggregateLightDistRMSE_m, agg.aggregateLeadDistRMSE_m, agg.zeroCollisionsAllScenarios);
fprintf('Simulink sim() OK: %d (stoppedBeforeLine=%d, minStopLineDistRed=%.2fm) | Unreal Sim3D update OK: %d\n', ...
    simulinkRun.success, simulinkRun.stoppedBeforeLine, simulinkRun.minStopLineDistRed, unrealCheck.updateSuccess);
if unrealBenchmark.executed
    uAgg = unrealBenchmark.aggregate;
    fprintf('Unreal Benchmark EXECUTED (%d/%d scenes): Accuracy=%.2f%% | FalseGreen(Red/Total)=%d/%d | Collisions=%d\n', ...
        uAgg.numExecuted, uAgg.numScenes, uAgg.overallAccuracyPct, ...
        uAgg.totalFalseGreenOnRedCount, uAgg.totalFalseGreenCount, uAgg.totalCollisions);
else
    fprintf('Unreal Benchmark: NOT EXECUTED (%s)\n', unrealBenchmark.reason);
end
fprintf('Saved:\n  %s\n  %s\n  %s\n', csvPath, jsonPath, matPath);
end

%% ---- Local Helpers ----

function root = resolveProjectRoot()
thisDir = fileparts(mfilename('fullpath'));
root = fileparts(fileparts(thisDir));
end

function val = getOpt(s, field, defaultVal)
if isstruct(s) && isfield(s, field) && ~isempty(s.(field))
    val = s.(field);
else
    val = defaultVal;
end
end

function idx = stateToRYGIndex(st)
switch int32(st)
    case 3, idx = 1; % Red
    case 2, idx = 2; % Yellow
    case 1, idx = 3; % Green
    otherwise, idx = 0;
end
end

function r = emptyMetricsRow()
r = struct( ...
    'presetName', '', ...
    'category', '', ...
    'durationSec', 0, ...
    'numFrames', 0, ...
    'evalFrames', 0, ...
    'classificationAccuracyPct', 0, ...
    'knownOnlyAccuracyPct', 0, ...
    'falseGreenCount', 0, ...
    'falseGreenOnRedCount', 0, ...
    'lightDetectionRatePct', 0, ...
    'lightDistRMSE_m', inf, ...
    'leadDistRMSE_m', inf, ...
    'stopLineMargin_m', inf, ...
    'stopLineError_m', inf, ...
    'minStopLineDistRed_m', inf, ...
    'minBumperGap_m', inf, ...
    'collisionCount', 0, ...
    'zeroCollision', true, ...
    'redLightViolations', 0, ...
    'stoppedOnRed', false, ...
    'resumedOnGreen', false, ...
    'meanOcclusionPct', 0, ...
    'maxOcclusionPct', 0);
end

function r = orderMetricsRow(m)
template = emptyMetricsRow();
fields = fieldnames(template);
r = template;
for i = 1:numel(fields)
    f = fields{i};
    if isfield(m, f)
        r.(f) = m.(f);
    end
end
end

function slRes = runSimulinkClosedLoopCheck(projectRoot)
slRes = struct('modelPath', '', 'success', false, 'errorMessage', '', ...
    'simTimeEnd', 0, 'lightTransitions', 0, 'observedStates', [], ...
    'observedBehaviorStates', [], 'minSpeed', nan, 'maxSpeed', nan, ...
    'minStopLineDist', nan, 'minStopLineDistRed', nan, 'stoppedBeforeLine', false);

modelPath = fullfile(projectRoot, 'models', 'tln_closed_loop_sf.slx');
if ~isfile(modelPath) && exist('buildTLNModels', 'file') == 2
    try
        buildTLNModels();
    catch ME
        slRes.errorMessage = ME.message;
        return;
    end
end
slRes.modelPath = modelPath;
if ~isfile(modelPath)
    slRes.errorMessage = 'models/tln_closed_loop_sf.slx not found';
    return;
end

try
    [~, mdlName] = fileparts(modelPath);
    if bdIsLoaded(mdlName)
        close_system(mdlName, 0);
    end
    try
        load_system(modelPath);
    catch
        if exist('buildTLNModels', 'file') == 2
            stageDir = tempname;
            mkdir(stageDir);
            cleanupStage = onCleanup(@() rmdirSafe(stageDir)); %#ok<NASGU>
            buildTLNModels(struct('modelsDir', stageDir));
            copyfile(fullfile(stageDir, 'tln_closed_loop_sf.slx'), modelPath, 'f');
            load_system(modelPath);
        else
            rethrow(lasterror); %#ok<LERR>
        end
    end
    simOut = sim(mdlName, 'ReturnWorkspaceOutputs', 'on');
    slRes.success = true;

    % Extract logged signals flexibly from Simulink.SimulationOutput
    logs = extractSimLogs(simOut);
    if isfield(logs, 'tout') && ~isempty(logs.tout)
        slRes.simTimeEnd = logs.tout(end);
    end
    if isfield(logs, 'primaryLightState') && ~isempty(logs.primaryLightState)
        st = logs.primaryLightState(:);
        slRes.observedStates = unique(st, 'stable')';
        slRes.lightTransitions = sum(diff(st) ~= 0);
    end
    if isfield(logs, 'egoBehaviorState') && ~isempty(logs.egoBehaviorState)
        bs = logs.egoBehaviorState(:);
        slRes.observedBehaviorStates = unique(bs, 'stable')';
    end
    if isfield(logs, 'egoSpeed') && ~isempty(logs.egoSpeed)
        sp = logs.egoSpeed(:);
        slRes.minSpeed = min(sp);
        slRes.maxSpeed = max(sp);
    end
    if isfield(logs, 'stopLineDist') && ~isempty(logs.stopLineDist)
        sd = logs.stopLineDist(:);
        slRes.minStopLineDist = min(sd);
        firstCrossIdx = find(sd <= -2.0, 1, 'first');
        if isempty(firstCrossIdx)
            preCrossMask = true(size(sd));
        else
            preCrossMask = false(size(sd));
            if firstCrossIdx > 1
                preCrossMask(1:firstCrossIdx - 1) = true;
            end
        end

        if isfield(logs, 'primaryLightState') && numel(logs.primaryLightState) == numel(sd)
            st = logs.primaryLightState(:);
            redApproachMask = (st == 3) & preCrossMask & (sd > -2.0);
            if ~any(redApproachMask)
                redApproachMask = (st == 3) & (sd > -2.0);
            end
            if any(redApproachMask)
                slRes.minStopLineDistRed = min(sd(redApproachMask));
            else
                slRes.minStopLineDistRed = slRes.minStopLineDist;
            end
        else
            redApproachMask = preCrossMask & (sd > -2.0);
            if any(redApproachMask)
                slRes.minStopLineDistRed = min(sd(redApproachMask));
            else
                slRes.minStopLineDistRed = slRes.minStopLineDist;
            end
        end

        if isfield(logs, 'egoSpeed') && numel(logs.egoSpeed) == numel(sd) && any(redApproachMask)
            spApproach = logs.egoSpeed(:);
            minRedApproachSpeed = min(spApproach(redApproachMask));
        else
            minRedApproachSpeed = slRes.minSpeed;
        end
        slRes.stoppedBeforeLine = isfinite(minRedApproachSpeed) && (minRedApproachSpeed < 0.5) && ...
            isfinite(slRes.minStopLineDistRed) && (slRes.minStopLineDistRed >= 0);
    end
    close_system(mdlName, 0);
catch ME
    slRes.success = false;
    slRes.errorMessage = ME.message;
end
end

function logs = extractSimLogs(simOut)
logs = struct();
try
    logs.tout = simOut.tout;
catch
end

try
    ds = simOut.logsout;
    if isa(ds, 'Simulink.SimulationData.Dataset')
        for i = 1:ds.numElements
            el = ds.getElement(i);
            nm = matlab.lang.makeValidName(el.Name);
            logs.(nm) = squeeze(el.Values.Data);
        end
    end
catch
end

% Also check top-level To Workspace variables on simOut
try
    vars = simOut.who;
    for i = 1:numel(vars)
        vn = vars{i};
        if strcmp(vn, 'logsout') || strcmp(vn, 'tout')
            continue;
        end
        val = simOut.(vn);
        if isa(val, 'timeseries')
            logs.(vn) = squeeze(val.Data);
        elseif isnumeric(val)
            logs.(vn) = val;
        end
    end
catch
end
end

function uRes = runUnrealSim3DUpdateCheck(projectRoot)
uRes = struct('modelPath', '', 'updateSuccess', false, 'errorMessage', '');
modelPath = fullfile(projectRoot, 'models', 'tln_unreal_sim3d.slx');
if ~isfile(modelPath) && exist('buildUnrealSim3DModel', 'file') == 2
    try
        buildUnrealSim3DModel();
    catch ME
        uRes.errorMessage = ME.message;
        return;
    end
end
uRes.modelPath = modelPath;
if ~isfile(modelPath)
    uRes.errorMessage = 'models/tln_unreal_sim3d.slx not found';
    return;
end

try
    [~, mdlName] = fileparts(modelPath);
    if ~bdIsLoaded(mdlName)
        load_system(modelPath);
    end
    set_param(mdlName, 'SimulationCommand', 'update');
    uRes.updateSuccess = true;
    close_system(mdlName, 0);
catch ME
    uRes.updateSuccess = false;
    uRes.errorMessage = ME.message;
end
end

function uBench = runUnrealBenchmarkCheck(resultsDir, options)
uBench = struct('available', false, 'executed', false, ...
    'reason', 'runUnrealBenchmark not found on path.', ...
    'dryRun', false, 'gpuAvailable', false, 'vulkanHardwareICD', false, ...
    'presets', {{}}, 'perScene', struct([]), 'aggregate', struct(), ...
    'savedFiles', struct());

if ~logical(getOpt(options, 'runUnrealBenchmark', true))
    uBench.reason = 'Skipped by options.runUnrealBenchmark=false.';
    return;
end
if exist('runUnrealBenchmark', 'file') ~= 2
    return;
end

uBench.available = true;
try
    args = {'SaveDir', resultsDir};
    if isfield(options, 'unrealDryRun') && ~isempty(options.unrealDryRun)
        args = [args, {'DryRun', logical(options.unrealDryRun)}];
    end
    if isfield(options, 'unrealPresets') && ~isempty(options.unrealPresets)
        args = [args, {'Presets', options.unrealPresets}];
    elseif isfield(options, 'presets') && ~isempty(options.presets)
        args = [args, {'Presets', options.presets}];
    end
    if isfield(options, 'maxDuration') && ~isempty(options.maxDuration)
        args = [args, {'SimDuration', double(options.maxDuration)}];
    end
    if isfield(options, 'dt') && ~isempty(options.dt)
        args = [args, {'Dt', double(options.dt)}];
    end

    raw = runUnrealBenchmark(args{:});
    if isstruct(raw)
        fn = fieldnames(raw);
        for k = 1:numel(fn)
            uBench.(fn{k}) = raw.(fn{k});
        end
        uBench.available = true;
        if ~isfield(uBench, 'executed')
            uBench.executed = false;
        end
        if ~isfield(uBench, 'reason')
            uBench.reason = '';
        end
    end
catch ME
    uBench.executed = false;
    uBench.reason = ME.message;
end
end

function matlabExe = resolveMatlabExecutable()
if ispc
    cand = fullfile(matlabroot, 'bin', 'matlab.exe');
    if ~isfile(cand)
        cand = fullfile(matlabroot, 'bin', 'matlab');
    end
else
    cand = fullfile(matlabroot, 'bin', 'matlab');
end
matlabExe = cand;
end

function scenarioResults = runShardedScenarios(projectRoot, scenarioList, options, numShards)
numScenarios = size(scenarioList, 1);
numShards = min(max(2, round(numShards)), numScenarios);
matlabExe = resolveMatlabExecutable();

shardWorkDir = tempname;
mkdir(shardWorkDir);
cleanupObj = onCleanup(@() rmdirSafe(shardWorkDir));

shardMatFiles = cell(numShards, 1);
shardScriptFiles = cell(numShards, 1);
shardLogFiles = cell(numShards, 1);

try
    totalCores = feature('numcores');
catch
    totalCores = 8;
end
threadsPerWorker = max(1, floor(totalCores / numShards));
tStart = tic;
fprintf('=== Launching %d parallel MATLAB benchmark shards (%d scenarios) ===\n', numShards, numScenarios);

launchShFile = fullfile(shardWorkDir, 'launch_shards.sh');
fidSh = fopen(launchShFile, 'w');
if fidSh < 0
    error('runBenchmarkSuite:ShardLauncherWriteError', 'Cannot write %s', launchShFile);
end
cleanupSh = onCleanup(@() fcloseSafe(fidSh));
fprintf(fidSh, '#!/usr/bin/env bash\npids=""\nrc=0\n');
for s = 1:numShards
    idx = s:numShards:numScenarios;
    shardPresets = scenarioList(idx, 1);
    shardMatFiles{s} = fullfile(shardWorkDir, sprintf('shard_%d.mat', s));
    shardScriptFiles{s} = fullfile(shardWorkDir, sprintf('run_shard_%d.m', s));
    shardLogFiles{s} = fullfile(shardWorkDir, sprintf('shard_%d.log', s));

    writeShardScript(shardScriptFiles{s}, projectRoot, shardPresets, shardMatFiles{s}, options, threadsPerWorker);
    fprintf('  Shard %d: [%s]\n', s, strjoin(shardPresets, ', '));
    fprintf(fidSh, '"%s" -licmode onlinelicensing -batch "run(''%s'')" > "%s" 2>&1 &\npids="$pids $!"\n', ...
        matlabExe, strrep(shardScriptFiles{s}, '''', ''''''), shardLogFiles{s});
    if s < numShards
        fprintf(fidSh, 'sleep 3\n');
    end
end
fprintf(fidSh, 'for p in $pids; do\n  wait "$p" || rc=1\ndone\nexit $rc\n');
fclose(fidSh);

[exitCode, sysOut] = system(sprintf('bash "%s"', launchShFile));
fprintf('=== Parallel shards finished in %.1fs (exitCode=%d) ===\n', toc(tStart), exitCode);
if exitCode ~= 0 && ~isempty(sysOut)
    fprintf('Shard launcher output:\n%s\n', sysOut);
end

scenarioResults = loadShardFilesIntoOrder(shardMatFiles, scenarioList);
missingIdx = find(cellfun(@isempty, scenarioResults));
if ~isempty(missingIdx)
    warning('runBenchmarkSuite:ShardPartialFallback', ...
        '%d scenario(s) missing from shard outputs; falling back to sequential for missing entries.', numel(missingIdx));
    for s = 1:numShards
        if isfile(shardLogFiles{s})
            fprintf('--- Log %s ---\n%s\n', shardLogFiles{s}, fileread(shardLogFiles{s}));
        end
    end
end
end

function writeShardScript(scriptPath, projectRoot, shardPresets, outMatPath, options, numThreads)
fid = fopen(scriptPath, 'w');
if fid < 0
    error('runBenchmarkSuite:ShardScriptWriteError', 'Cannot write %s', scriptPath);
end
cleanupFile = onCleanup(@() fcloseSafe(fid));

fprintf(fid, 'maxNumCompThreads(%d);\n', numThreads);
fprintf(fid, 'addpath(''%s'');\n', strrep(projectRoot, '''', ''''''));
fprintf(fid, 'addpath(genpath(''%s''));\n', strrep(fullfile(projectRoot, 'src'), '''', ''''''));
fprintf(fid, 'if isfolder(''%s''), addpath(''%s''); end\n', ...
    strrep(fullfile(projectRoot, 'models'), '''', ''''''), ...
    strrep(fullfile(projectRoot, 'models'), '''', ''''''));
fprintf(fid, 'opts = struct();\n');
fprintf(fid, 'opts.shardOnly = true;\n');
fprintf(fid, 'opts.useParallelShards = false;\n');
fprintf(fid, 'opts.shardOutFile = ''%s'';\n', strrep(outMatPath, '''', ''''''));
quotedPresets = cellfun(@(p) sprintf('''%s''', strrep(p, '''', '''''')), shardPresets, 'UniformOutput', false);
fprintf(fid, 'opts.presets = {%s};\n', strjoin(quotedPresets, ', '));
if isfield(options, 'maxDuration') && ~isempty(options.maxDuration)
    fprintf(fid, 'opts.maxDuration = %.12g;\n', double(options.maxDuration));
end
if isfield(options, 'maxSteps') && ~isempty(options.maxSteps)
    fprintf(fid, 'opts.maxSteps = %d;\n', round(double(options.maxSteps)));
end
if isfield(options, 'useStateflowSchedule') && ~isempty(options.useStateflowSchedule)
    fprintf(fid, 'opts.useStateflowSchedule = %d;\n', logical(options.useStateflowSchedule));
end
if isfield(options, 'verbose') && ~isempty(options.verbose)
    fprintf(fid, 'opts.verbose = %d;\n', logical(options.verbose));
end
fprintf(fid, 'runBenchmarkSuite(opts);\n');
end

function scenarioResults = loadShardFilesIntoOrder(shardFiles, scenarioList)
numScenarios = size(scenarioList, 1);
scenarioResults = cell(numScenarios, 1);
presetNames = scenarioList(:, 1);

for s = 1:numel(shardFiles)
    f = char(string(shardFiles{s}));
    if isempty(f) || ~isfile(f)
        continue;
    end
    try
        d = load(f, 'scenarioResults');
        if ~isfield(d, 'scenarioResults') || ~iscell(d.scenarioResults)
            continue;
        end
        for k = 1:numel(d.scenarioResults)
            res = d.scenarioResults{k};
            if isstruct(res) && isfield(res, 'presetName')
                idx = find(strcmp(presetNames, res.presetName), 1, 'first');
                if ~isempty(idx)
                    scenarioResults{idx} = res;
                end
            end
        end
    catch ME
        warning('runBenchmarkSuite:ShardLoadError', 'Failed loading shard %s: %s', f, ME.message);
    end
end
end

function rmdirSafe(d)
if isfolder(d)
    try
        rmdir(d, 's');
    catch
    end
end
end

function fcloseSafe(fid)
if fid >= 0
    try
        fclose(fid);
    catch
    end
end
end

function out = sanitizeForJSON(in)
if isstruct(in)
    out = in;
    for k = 1:numel(out)
        fn = fieldnames(out(k));
        for j = 1:numel(fn)
            f = fn{j};
            out(k).(f) = sanitizeForJSON(out(k).(f));
        end
    end
elseif isnumeric(in)
    out = in;
    if any(~isfinite(out(:)))
        % Convert array with NaN/Inf to cell or finite sentinel; jsonencode turns NaN/Inf into null
        out = double(out);
    end
else
    out = in;
end
end
