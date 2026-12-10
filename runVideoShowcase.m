function out = runVideoShowcase(options)
%RUNVIDEOSHOWCASE Generate complete 2D/3D/dashboard demo videos and figures.
%   out = runVideoShowcase(options) exports smooth AVI + H.264 MP4 animations
%   across requested runDemo viewModes ('2d', '3d', 'dashboard') and
%   generates publication-grade figures (fig1..fig4) in outDir.
%
%   Options:
%     presetName       - Scenario preset (default 'lead_vehicle_red')
%     modes            - Cell/string array of viewModes (default {'2d','3d','dashboard'})
%     frameStride      - Step stride for runDemo (default 1 -> 20 fps at dt=0.05s)
%     maxDuration      - Simulation duration in seconds (default 16.0)
%     exportMp4        - Transcode AVI to H.264 MP4 via ffmpeg (default true)
%     runFigures       - Generate fig1..fig4 PNGs (default true)
%     rebuildBenchmark - Re-run 11-scenario benchmark even if MAT exists (default false)
%     outDir           - Output directory (default <projectRoot>/results)
%     visible          - 'on' (default) or 'off'
%     cameraProfile    - Camera profile passed to runDemo (default 'default_fcw')
%     vehicleFidelity  - Vehicle plant fidelity passed to runDemo (default 'kinematic')

if nargin < 1 || isempty(options)
    options = struct();
end

projectRoot = fileparts(mfilename('fullpath'));
cd(projectRoot);
addpath(genpath(fullfile(projectRoot, 'src')), fullfile(projectRoot, 'models'));
addpath(projectRoot);

presetName       = char(string(getOpt(options, 'presetName', 'lead_vehicle_red')));
modes            = cellstr(string(getOpt(options, 'modes', {'2d', '3d', 'dashboard'})));
frameStride      = max(1, round(double(getOpt(options, 'frameStride', 1))));
maxDuration      = double(getOpt(options, 'maxDuration', 16.0));
exportMp4        = logical(getOpt(options, 'exportMp4', true));
runFigures       = logical(getOpt(options, 'runFigures', true));
rebuildBenchmark = logical(getOpt(options, 'rebuildBenchmark', false));
outDir           = char(string(getOpt(options, 'outDir', fullfile(projectRoot, 'results'))));
visibleMode      = getOpt(options, 'visible', 'on');
cameraProfile    = char(string(getOpt(options, 'cameraProfile', 'default_fcw')));
vehicleFidelity  = char(string(getOpt(options, 'vehicleFidelity', 'kinematic')));

if ~isfolder(outDir)
    mkdir(outDir);
end

fprintf('=== TLN Video Showcase Starting (%s | outDir=%s) ===\n', presetName, outDir);

numModes = numel(modes);
aviFiles = cell(numModes, 1);
mp4Files = cell(numModes, 1);
demoResults = struct();
videosByMode = struct();

for i = 1:numModes
    modeStr = lower(strtrim(modes{i}));
    if strcmp(modeStr, 'dashboard')
        vidPath = fullfile(outDir, sprintf('demo_%s.avi', presetName));
    else
        vidPath = fullfile(outDir, sprintf('demo_%s_%s.avi', presetName, modeStr));
    end

    demoOpts = struct( ...
        'viewMode', modeStr, ...
        'frameStride', frameStride, ...
        'pauseSec', 0, ...
        'maxDuration', maxDuration, ...
        'saveVideo', true, ...
        'videoPath', vidPath, ...
        'exportMp4', exportMp4, ...
        'visible', visibleMode, ...
        'closeOnFinish', true, ...
        'cameraProfile', cameraProfile, ...
        'vehicleFidelity', vehicleFidelity);

    fprintf('[Showcase %d/%d] Exporting %s video...\n', i, numModes, modeStr);
    res = runDemo(presetName, demoOpts);

    aviFiles{i} = res.videoPath;
    mp4Files{i} = res.mp4Path;

    modeKey = matlab.lang.makeValidName(['mode_' modeStr]);
    demoResults.(modeKey) = res;
    videosByMode.(modeKey) = struct('viewMode', modeStr, 'avi', res.videoPath, 'mp4', res.mp4Path);
end

plotFiles = struct('fig1', '', 'fig2', '', 'fig3', '');
fig4Path = '';
advJsonPath = '';
advComp = struct();

if runFigures
    matInOut = fullfile(outDir, 'benchmark_results.mat');
    matDefault = fullfile(projectRoot, 'results', 'benchmark_results.mat');
    if rebuildBenchmark
        fprintf('[Showcase] Rebuilding 11-scenario benchmark suite...\n');
        runBenchmarkSuite(struct('resultsDir', outDir));
        benchInput = matInOut;
    elseif isfile(matInOut)
        benchInput = matInOut;
    elseif isfile(matDefault)
        benchInput = matDefault;
    else
        fprintf('[Showcase] benchmark_results.mat missing; running benchmark suite...\n');
        runBenchmarkSuite(struct('resultsDir', outDir));
        benchInput = matInOut;
    end

    fprintf('[Showcase] Generating fig1..fig3 in %s...\n', outDir);
    plotFiles = plotBenchmarkResults(benchInput, outDir);

    fprintf('[Showcase] Generating fig4_advanced_comparison.png in %s...\n', outDir);
    advComp = runAdvancedComparison(struct( ...
        'savePlot', true, ...
        'saveArtifacts', true, ...
        'resultsDir', outDir));
    if isfield(advComp, 'artifacts')
        fig4Path = advComp.artifacts.fig4Path;
        advJsonPath = advComp.artifacts.jsonPath;
    end
end

out = struct();
out.projectRoot = projectRoot;
out.outDir = outDir;
out.presetName = presetName;
out.modes = modes;
out.videos = videosByMode;
out.aviFiles = aviFiles;
out.mp4Files = mp4Files;
out.plotFiles = plotFiles;
out.fig4Path = fig4Path;
out.advancedJsonPath = advJsonPath;
out.advancedComparison = advComp;
out.demoResults = demoResults;

fprintf('=== TLN Video Showcase Complete ===\n');
end

function val = getOpt(s, field, defaultVal)
if isstruct(s) && isfield(s, field) && ~isempty(s.(field))
    val = s.(field);
else
    val = defaultVal;
end
end
