function results = runUnrealBenchmark(varargin)
%RUNUNREALBENCHMARK Quantitative benchmark across Unreal Sim3D USCityBlock scenes.
%   results = runUnrealBenchmark(Name=Value) runs quantitative closed-loop
%   perception and control analysis across Unreal Engine USCityBlock presets
%   covering baseline, lead vehicle, tree occlusion, traffic light rig
%   orientations, and weather conditions via runUnrealScene3D.
%
%   On headless / non-GPU hosts where AutoVrtlEnv cannot render, or when
%   DryRun=true, it returns cleanly with results.executed = false and a
%   clear diagnostic results.reason without crashing.
%
%   Name-Value Arguments (or options struct):
%     Presets         - Cell/string array of preset names, or 'subset' for
%                       4-scene subset (baseline, tree_occlusion_heavy,
%                       multi_orientation, weather_rain); default: all 11
%     SaveDir         - Directory to save unreal_benchmark_*.{mat,json,csv}
%                       (default: '' = do not write disk artifacts)
%     ScreenshotDir   - Optional directory for annotated Unreal camera frames
%     DryRun          - Logical flag to validate config/preflight without
%                       launching AutoVrtlEnv (default: false)
%     SimDuration     - Simulation duration in seconds per scene (default: 15.0)
%     Dt              - Sample time in seconds (default: 0.05)
%     RenderOffScreen - Run Unreal Engine offscreen (default: true)
%     ForceLaunch     - Pass forceLaunch=true to runUnrealScene3D (default: false)

opts = parseBenchmarkArgs(varargin{:});

catalog = getUnrealPresetCatalog();
if isempty(opts.Presets)
    selectedIdx = 1:size(catalog, 1);
elseif (ischar(opts.Presets) || (isstring(opts.Presets) && isscalar(opts.Presets))) && ...
        strcmpi(char(string(opts.Presets)), 'subset')
    req = {'baseline', 'tree_occlusion_heavy', 'multi_orientation', 'weather_rain'};
    selectedIdx = zeros(1, numel(req));
    for i = 1:numel(req)
        selectedIdx(i) = find(strcmpi(catalog(:, 1), req{i}), 1, 'first');
    end
else
    req = cellstr(string(opts.Presets));
    selectedIdx = zeros(1, numel(req));
    for i = 1:numel(req)
        hit = find(strcmpi(catalog(:, 1), req{i}), 1, 'first');
        if isempty(hit)
            error('runUnrealBenchmark:UnknownPreset', ...
                'Unknown Unreal preset "%s". Valid presets: %s', ...
                req{i}, strjoin(catalog(:, 1)', ', '));
        end
        selectedIdx(i) = hit;
    end
end
selectedCatalog = catalog(selectedIdx, :);
numScenes = size(selectedCatalog, 1);

results = struct();
results.executed = false;
results.reason = '';
results.dryRun = opts.DryRun;
results.gpuAvailable = false;
results.vulkanHardwareICD = false;
results.timestamp = char(datetime('now', 'Format', 'yyyy-MM-dd''T''HH:mm:ss'));
results.presets = selectedCatalog(:, 1)';
results.perScene = repmat(emptySceneRow(), numScenes, 1);
results.aggregate = emptyAggregate(numScenes);
results.savedFiles = struct('matPath', '', 'jsonPath', '', 'csvPath', '');

preflightBlocked = false;
preflightReason = '';

for i = 1:numScenes
    presetName = selectedCatalog{i, 1};
    category = selectedCatalog{i, 2};
    row = emptySceneRow();
    row.presetName = presetName;
    row.category = category;

    if opts.DryRun
        % Validate preset configuration via runUnrealScene3D preflight on first item
        if i == 1
            st = runUnrealScene3D(struct('preset', presetName, 'simDuration', opts.SimDuration, ...
                'dt', opts.Dt, 'renderOffScreen', opts.RenderOffScreen, 'forceLaunch', false));
            results.gpuAvailable = st.gpuAvailable;
            results.vulkanHardwareICD = st.vulkanHardwareICD;
            if ~st.gpuAvailable || ~st.vulkanHardwareICD
                preflightReason = st.reason;
            else
                preflightReason = 'Hardware GPU and Vulkan ICD verified.';
            end
            row = populateSceneMetadata(row, st);
        else
            meta = resolvePresetMetadata(presetName);
            row = populateSceneMetadata(row, meta);
        end
        row.executed = false;
        row.reason = sprintf('DryRun=true: skipped AutoVrtlEnv launch (%s)', preflightReason);
        results.perScene(i) = row;
        continue;
    end

    if preflightBlocked
        meta = resolvePresetMetadata(presetName);
        row = populateSceneMetadata(row, meta);
        row.executed = false;
        row.reason = preflightReason;
        results.perScene(i) = row;
        continue;
    end

    st = runUnrealScene3D(struct( ...
        'preset', presetName, ...
        'simDuration', opts.SimDuration, ...
        'dt', opts.Dt, ...
        'renderOffScreen', opts.RenderOffScreen, ...
        'forceLaunch', opts.ForceLaunch, ...
        'screenshotDir', opts.ScreenshotDir));

    if i == 1
        results.gpuAvailable = st.gpuAvailable;
        results.vulkanHardwareICD = st.vulkanHardwareICD;
    end

    row = populateSceneMetadata(row, st);
    row.executed = logical(st.ranUnreal);
    row.stepsExecuted = double(st.stepsExecuted);
    row.durationSec = double(st.durationSec);
    row.reason = char(string(st.reason));

    if st.ranUnreal && isstruct(st.metrics) && ~isempty(fieldnames(st.metrics))
        m = st.metrics;
        row.classificationAccuracyPct = m.classificationAccuracyPct;
        row.knownOnlyAccuracyPct = m.knownOnlyAccuracyPct;
        row.falseGreenCount = m.falseGreenCount;
        row.falseGreenOnRedCount = m.falseGreenOnRedCount;
        row.lightDetectionRatePct = m.lightDetectionRatePct;
        row.lightDistRMSE_m = m.lightDistRMSE_m;
        row.leadDistRMSE_m = m.leadDistRMSE_m;
        row.stopLineError_m = m.stopLineError_m;
        row.minStopLineDistRed_m = m.minStopLineDistRed_m;
        row.minBumperGap_m = m.minBumperGap_m;
        row.collisionCount = m.collisionCount;
        row.redLightViolations = m.redLightViolations;
        row.stoppedOnRed = logical(m.stoppedOnRed);
        row.resumedOnGreen = logical(m.resumedOnGreen);
    elseif (~st.gpuAvailable || ~st.vulkanHardwareICD) && ~opts.ForceLaunch
        preflightBlocked = true;
        preflightReason = char(string(st.reason));
    end

    results.perScene(i) = row;
end

execMask = [results.perScene.executed];
numExecuted = sum(execMask);
results.executed = (numExecuted > 0);
results.aggregate = computeAggregate(results.perScene);

if opts.DryRun
    results.executed = false;
    results.reason = sprintf('DryRun requested across %d Unreal preset(s); skipped live AutoVrtlEnv launch. %s', ...
        numScenes, preflightReason);
elseif results.executed
    results.reason = sprintf('Completed %d/%d Unreal Sim3D USCityBlock preset(s).', numExecuted, numScenes);
elseif ~isempty(preflightReason)
    results.reason = preflightReason;
else
    firstReason = results.perScene(1).reason;
    if isempty(firstReason)
        firstReason = 'Unreal Sim3D execution did not complete any scene steps.';
    end
    results.reason = firstReason;
end

if ~isempty(opts.SaveDir)
    results.savedFiles = saveArtifacts(opts.SaveDir, results);
end
end

%% ---- Helpers ----

function opts = parseBenchmarkArgs(varargin)
opts = struct( ...
    'Presets', {{}}, ...
    'SaveDir', '', ...
    'ScreenshotDir', '', ...
    'DryRun', false, ...
    'SimDuration', 15.0, ...
    'Dt', 0.05, ...
    'RenderOffScreen', true, ...
    'ForceLaunch', false);

if nargin == 1 && isstruct(varargin{1})
    s = varargin{1};
    fn = fieldnames(s);
    for i = 1:numel(fn)
        opts = assignOption(opts, fn{i}, s.(fn{i}));
    end
    return;
end

if mod(nargin, 2) ~= 0
    error('runUnrealBenchmark:InvalidArgs', 'Arguments must be an options struct or Name-Value pairs.');
end
for i = 1:2:nargin
    opts = assignOption(opts, varargin{i}, varargin{i+1});
end
end

function opts = assignOption(opts, key, val)
k = lower(char(string(key)));
switch k
    case 'presets'
        opts.Presets = val;
    case {'savedir', 'resultsdir'}
        opts.SaveDir = char(string(val));
    case {'screenshotdir', 'screenshotsdir'}
        opts.ScreenshotDir = char(string(val));
    case 'dryrun'
        opts.DryRun = logical(val);
    case {'simduration', 'maxduration'}
        opts.SimDuration = double(val);
    case 'dt'
        opts.Dt = double(val);
    case 'renderoffscreen'
        opts.RenderOffScreen = logical(val);
    case 'forcelaunch'
        opts.ForceLaunch = logical(val);
    otherwise
        error('runUnrealBenchmark:UnknownOption', 'Unknown option "%s".', char(string(key)));
end
end

function catalog = getUnrealPresetCatalog()
catalog = { ...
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
end

function meta = resolvePresetMetadata(presetName)
meta = struct('lightMode', 'hanging_vertical', 'treeLevel', 'baseline', ...
    'weather', 'clear', 'hasLeadVehicle', false);
switch lower(char(presetName))
    case 'lead_vehicle_red'
        meta.hasLeadVehicle = true;
    case 'tree_occlusion_partial'
        meta.treeLevel = 'partial';
    case 'tree_occlusion_heavy'
        meta.treeLevel = 'heavy';
    case 'hanging_horizontal'
        meta.lightMode = 'hanging_horizontal';
    case 'pole_mounted'
        meta.lightMode = 'pole_mounted';
    case 'multi_orientation'
        meta.lightMode = 'multi_orientation';
    case 'weather_rain'
        meta.weather = 'rain';
    case 'weather_fog'
        meta.weather = 'fog';
    case 'weather_glare'
        meta.weather = 'glare';
end
end

function row = populateSceneMetadata(row, src)
if isfield(src, 'lightMode'),      row.lightMode = char(string(src.lightMode)); end
if isfield(src, 'treeLevel'),      row.treeLevel = char(string(src.treeLevel)); end
if isfield(src, 'weather'),        row.weather = char(string(src.weather)); end
if isfield(src, 'hasLeadVehicle'), row.hasLeadVehicle = logical(src.hasLeadVehicle); end
end

function row = emptySceneRow()
row = struct( ...
    'presetName', '', ...
    'category', '', ...
    'lightMode', '', ...
    'treeLevel', '', ...
    'weather', '', ...
    'hasLeadVehicle', false, ...
    'executed', false, ...
    'stepsExecuted', 0, ...
    'durationSec', 0.0, ...
    'reason', '', ...
    'classificationAccuracyPct', nan, ...
    'knownOnlyAccuracyPct', nan, ...
    'falseGreenCount', 0, ...
    'falseGreenOnRedCount', 0, ...
    'lightDetectionRatePct', nan, ...
    'lightDistRMSE_m', nan, ...
    'leadDistRMSE_m', nan, ...
    'stopLineError_m', nan, ...
    'minStopLineDistRed_m', nan, ...
    'minBumperGap_m', inf, ...
    'collisionCount', 0, ...
    'redLightViolations', 0, ...
    'stoppedOnRed', false, ...
    'resumedOnGreen', false);
end

function agg = emptyAggregate(numScenes)
agg = struct( ...
    'numScenes', numScenes, ...
    'numExecuted', 0, ...
    'overallAccuracyPct', nan, ...
    'knownOnlyAccuracyPct', nan, ...
    'totalFalseGreenCount', 0, ...
    'totalFalseGreenOnRedCount', 0, ...
    'meanLightDistRMSE_m', nan, ...
    'meanLeadDistRMSE_m', nan, ...
    'meanStopLineError_m', nan, ...
    'totalCollisions', 0, ...
    'totalRedViolations', 0);
end

function agg = computeAggregate(perScene)
agg = emptyAggregate(numel(perScene));
execMask = [perScene.executed];
agg.numExecuted = sum(execMask);
if agg.numExecuted == 0
    return;
end
ex = perScene(execMask);
acc = [ex.classificationAccuracyPct];
kAcc = [ex.knownOnlyAccuracyPct];
lRmse = [ex.lightDistRMSE_m];
ldRmse = [ex.leadDistRMSE_m];
slErr = [ex.stopLineError_m];

if any(isfinite(acc)),    agg.overallAccuracyPct = mean(acc(isfinite(acc))); end
if any(isfinite(kAcc)),   agg.knownOnlyAccuracyPct = mean(kAcc(isfinite(kAcc))); end
if any(isfinite(lRmse)),  agg.meanLightDistRMSE_m = mean(lRmse(isfinite(lRmse))); end
if any(isfinite(ldRmse)), agg.meanLeadDistRMSE_m = mean(ldRmse(isfinite(ldRmse))); end
if any(isfinite(slErr)),  agg.meanStopLineError_m = mean(slErr(isfinite(slErr))); end

agg.totalFalseGreenCount = sum([ex.falseGreenCount]);
agg.totalFalseGreenOnRedCount = sum([ex.falseGreenOnRedCount]);
agg.totalCollisions = sum([ex.collisionCount]);
agg.totalRedViolations = sum([ex.redLightViolations]);
end

function savedFiles = saveArtifacts(saveDir, results)
if ~isfolder(saveDir)
    mkdir(saveDir);
end
matPath = fullfile(saveDir, 'unreal_benchmark_results.mat');
jsonPath = fullfile(saveDir, 'unreal_benchmark_summary.json');
csvPath = fullfile(saveDir, 'unreal_benchmark_metrics.csv');

save(matPath, 'results', '-v7.3');

jsonText = jsonencode(results, 'PrettyPrint', true);
fid = fopen(jsonPath, 'w');
if fid >= 0
    fwrite(fid, jsonText, 'char');
    fclose(fid);
else
    jsonPath = '';
end

try
    tbl = struct2table(results.perScene);
    writetable(tbl, csvPath);
catch
    csvPath = '';
end

savedFiles = struct('matPath', matPath, 'jsonPath', jsonPath, 'csvPath', csvPath);
end
