function out = runProject(options)
%RUNPROJECT Top-level entry point for Traffic Light Negotiation & Perception project.
%   out = runProject(options) adds all project paths, builds Simulink/Stateflow
%   and Unreal Sim3D models, executes the full 11-scenario benchmark suite, and
%   generates publication-grade headless PNG plots under results/.

if nargin < 1 || isempty(options)
    options = struct();
end

projectRoot = fileparts(mfilename('fullpath'));
addProjectPaths(projectRoot);

modelsDir = fullfile(projectRoot, 'models');
resultsDir = fullfile(projectRoot, 'results');
if ~isfolder(modelsDir), mkdir(modelsDir); end
if ~isfolder(resultsDir), mkdir(resultsDir); end

rebuildModels = true;
if isfield(options, 'rebuildModels')
    rebuildModels = logical(options.rebuildModels);
end

fprintf('=== TLN Project Pipeline Starting ===\n');
fprintf('Project root: %s\n', projectRoot);

% 1. Build Simulink/Stateflow closed-loop model
sfModelPath = fullfile(modelsDir, 'tln_closed_loop_sf.slx');
if rebuildModels || ~isfile(sfModelPath)
    if exist('buildTLNModels', 'file') == 2
        fprintf('Building Simulink/Stateflow model via buildTLNModels()...\n');
        buildModelSafely(@buildTLNModels, modelsDir, 'tln_closed_loop_sf.slx');
    else
        warning('runProject:MissingBuildTLN', 'buildTLNModels not found on path.');
    end
end

% 2. Build Unreal Engine Sim3D model
uModelPath = fullfile(modelsDir, 'tln_unreal_sim3d.slx');
if rebuildModels || ~isfile(uModelPath)
    if exist('buildUnrealSim3DModel', 'file') == 2
        fprintf('Building Unreal Sim3D model via buildUnrealSim3DModel()...\n');
        buildModelSafely(@buildUnrealSim3DModel, modelsDir, 'tln_unreal_sim3d.slx');
    else
        warning('runProject:MissingBuildUnreal', 'buildUnrealSim3DModel not found on path.');
    end
end

% 3. Run full quantitative benchmark suite
options.resultsDir = resultsDir;
summary = runBenchmarkSuite(options);

% 4. Generate publication-grade headless plots
plotFiles = plotBenchmarkResults(summary, resultsDir);

out = struct();
out.projectRoot = projectRoot;
out.summary = summary;
out.plotFiles = plotFiles;
out.resultsFiles = struct( ...
    'csv', fullfile(resultsDir, 'benchmark_metrics.csv'), ...
    'json', fullfile(resultsDir, 'benchmark_summary.json'), ...
    'mat', fullfile(resultsDir, 'benchmark_results.mat'), ...
    'fig1', plotFiles.fig1, ...
    'fig2', plotFiles.fig2, ...
    'fig3', plotFiles.fig3);
if isfield(plotFiles, 'figUnreal') && ~isempty(plotFiles.figUnreal)
    out.resultsFiles.figUnreal = plotFiles.figUnreal;
end

fprintf('=== TLN Project Pipeline Finished ===\n');
end

function buildModelSafely(builderFcn, modelsDir, slxFilename)
% Build SLX in a local temp folder before copying to MATLAB Drive to avoid FUSE zip sync races.
stageDir = tempname;
mkdir(stageDir);
cleanupObj = onCleanup(@() cleanupTempDir(stageDir));
builderFcn(struct('modelsDir', stageDir));
srcPath = fullfile(stageDir, slxFilename);
dstPath = fullfile(modelsDir, slxFilename);
if isfile(srcPath)
    [~, mdlName] = fileparts(slxFilename);
    if bdIsLoaded(mdlName)
        close_system(mdlName, 0);
    end
    copyfile(srcPath, dstPath, 'f');
else
    builderFcn(struct('modelsDir', modelsDir));
end
end

function cleanupTempDir(d)
if isfolder(d)
    try
        rmdir(d, 's');
    catch
    end
end
end

function addProjectPaths(projectRoot)
subDirs = { ...
    fullfile(projectRoot, 'src', 'scene'), ...
    fullfile(projectRoot, 'src', 'sensors'), ...
    fullfile(projectRoot, 'src', 'perception'), ...
    fullfile(projectRoot, 'src', 'stateflow'), ...
    fullfile(projectRoot, 'src', 'control'), ...
    fullfile(projectRoot, 'src', 'unreal'), ...
    fullfile(projectRoot, 'src', 'eval'), ...
    fullfile(projectRoot, 'models'), ...
    fullfile(projectRoot, 'results') ...
};
for i = 1:numel(subDirs)
    if isfolder(subDirs{i})
        addpath(subDirs{i});
    end
end
addpath(projectRoot);
end
