function plotFiles = plotBenchmarkResults(benchmarkInput, outDir)
%PLOTBENCHMARKRESULTS Generate publication-grade headless PNG plots for TLN benchmark.
%   plotFiles = plotBenchmarkResults(benchmarkInput, outDir) accepts either:
%   - path to benchmark_results.mat
%   - summary struct (will load benchmark_results.mat in outDir/results if needed)
%   - or no args (defaults to results/benchmark_results.mat)
%   Saves:
%   - fig1_uscity_trajectories.png
%   - fig2_perception_montage.png
%   - fig3_quantitative_analysis.png

projectRoot = resolveProjectRoot();
if nargin < 2 || isempty(outDir)
    outDir = fullfile(projectRoot, 'results');
end
if ~isfolder(outDir)
    mkdir(outDir);
end

[summary, scenarioResults] = loadBenchmarkInputs(benchmarkInput, outDir);

fig1Path = fullfile(outDir, 'fig1_uscity_trajectories.png');
fig2Path = fullfile(outDir, 'fig2_perception_montage.png');
fig3Path = fullfile(outDir, 'fig3_quantitative_analysis.png');

generateFig1Trajectories(summary, scenarioResults, fig1Path);
generateFig2PerceptionMontage(summary, scenarioResults, fig2Path);
generateFig3QuantitativeAnalysis(summary, fig3Path);

figUnrealPath = '';
if isfield(summary, 'unrealBenchmark') && isstruct(summary.unrealBenchmark)
    uBench = summary.unrealBenchmark;
    if isfield(uBench, 'executed') && logical(uBench.executed) && ...
            isfield(uBench, 'perScene') && ~isempty(uBench.perScene)
        figUnrealPath = fullfile(outDir, 'fig_unreal_comparison.png');
        generateFigUnrealComparison(summary, uBench, figUnrealPath);
    elseif isfield(uBench, 'reason') && ~isempty(uBench.reason)
        fprintf('[Info] Unreal benchmark not executed (%s); skipping fig_unreal_comparison.png.\n', ...
            char(string(uBench.reason)));
    end
end

plotFiles = struct('fig1', fig1Path, 'fig2', fig2Path, 'fig3', fig3Path, 'figUnreal', figUnrealPath);
fprintf('Generated plots:\n  %s\n  %s\n  %s\n', fig1Path, fig2Path, fig3Path);
if ~isempty(figUnrealPath) && isfile(figUnrealPath)
    fprintf('  %s\n', figUnrealPath);
end
end

%% ---- Input Resolution ----

function [summary, scenarioResults] = loadBenchmarkInputs(benchmarkInput, outDir)
defaultMat = fullfile(outDir, 'benchmark_results.mat');
if nargin < 1 || isempty(benchmarkInput)
    data = load(defaultMat, 'summary', 'scenarioResults');
    summary = data.summary;
    scenarioResults = data.scenarioResults;
elseif ischar(benchmarkInput) || isstring(benchmarkInput)
    data = load(char(benchmarkInput), 'summary', 'scenarioResults');
    summary = data.summary;
    scenarioResults = data.scenarioResults;
elseif isstruct(benchmarkInput) && isfield(benchmarkInput, 'summary') && isfield(benchmarkInput, 'scenarioResults')
    summary = benchmarkInput.summary;
    scenarioResults = benchmarkInput.scenarioResults;
elseif isstruct(benchmarkInput) && isfield(benchmarkInput, 'aggregate')
    summary = benchmarkInput;
    if isfile(defaultMat)
        data = load(defaultMat, 'scenarioResults');
        scenarioResults = data.scenarioResults;
    else
        scenarioResults = {};
    end
else
    error('plotBenchmarkResults:InvalidInput', 'Unsupported input type for plotBenchmarkResults.');
end
end

function root = resolveProjectRoot()
thisDir = fileparts(mfilename('fullpath'));
root = fileparts(fileparts(thisDir));
end

%% ---- Figure 1: US City Block Map + Trajectories & Negotiation Timeline ----

function generateFig1Trajectories(summary, scenarioResults, outPath) %#ok<INUSL>
resBase = findScenarioByName(scenarioResults, 'baseline');
resLead = findScenarioByName(scenarioResults, 'lead_vehicle_red');
if isempty(resBase) && ~isempty(scenarioResults)
    resBase = scenarioResults{1};
end
if isempty(resLead) && numel(scenarioResults) >= 2
    resLead = scenarioResults{2};
end

[mapImg, spatialRef] = loadUSCityMapAssets(resBase);

f = figure('Visible', 'off', 'Color', 'w', 'Position', [50, 50, 1650, 950]);
cleanupObj = onCleanup(@() closeSafe(f));

tl = tiledlayout(f, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, 'US City Block Closed-Loop Traffic Light Negotiation Trajectories & Stateflow Behavior', ...
    'FontSize', 15, 'FontWeight', 'bold', 'Color', [0.1 0.1 0.15]);

% Row 1: Baseline
ax1 = nexttile(tl, 1);
plotMapAndTrajectory(ax1, resBase, mapImg, spatialRef, 'Baseline: US City Block Top-Down Trajectory');

ax2 = nexttile(tl, 2);
plotTimelinePanel(ax2, resBase, 'Baseline: Speed, Stop-Line Gap & Stateflow Phases');

% Row 2: Lead Vehicle Red
ax3 = nexttile(tl, 3);
if ~isempty(resLead)
    plotMapAndTrajectory(ax3, resLead, mapImg, spatialRef, 'Lead Vehicle at Red: Top-Down Trajectory');
else
    title(ax3, 'Lead Vehicle Scenario Unavailable');
    axis(ax3, 'off');
end

ax4 = nexttile(tl, 4);
if ~isempty(resLead)
    plotTimelinePanel(ax4, resLead, 'Lead Vehicle at Red: Speed, Bumper Gap & Stateflow Phases');
else
    axis(ax4, 'off');
end

exportgraphics(f, outPath, 'Resolution', 200);
end

function plotMapAndTrajectory(ax, res, mapImg, spatialRef, panelTitle)
axes(ax);
hold(ax, 'on');

if ~isempty(mapImg) && ~isempty(spatialRef)
    imshow(mapImg, spatialRef, 'Parent', ax);
    axis(ax, 'on');
    set(ax, 'YDir', 'normal', 'XAxisLocation', 'bottom', 'YAxisLocation', 'left');
else
    set(ax, 'Color', [0.18 0.20 0.23]);
end

% Determine zoom bounds covering ego trajectory, lights, and stop line
xs = res.ego.x(:);
ys = res.ego.y(:);
if isfield(res.light, 'primaryPosition')
    xs = [xs; res.light.primaryPosition(1)];
    ys = [ys; res.light.primaryPosition(2)];
end
if isfield(res.cfg, 'lights') && ~isempty(res.cfg.lights)
    for i = 1:numel(res.cfg.lights)
        xs = [xs; res.cfg.lights(i).position(1)]; %#ok<AGROW>
        ys = [ys; res.cfg.lights(i).position(2)]; %#ok<AGROW>
    end
end
if any(res.lead.trueDetected)
    lp = res.lead.truePose(res.lead.trueDetected, 1:2);
    xs = [xs; lp(:, 1)];
    ys = [ys; lp(:, 2)];
end

xMin = min(xs) - 18; xMax = max(xs) + 22;
yMin = min(ys) - 22; yMax = max(ys) + 22;
% Keep aspect ratio sensible
if (yMax - yMin) < 40
    ym = 0.5 * (yMin + yMax);
    yMin = ym - 22;
    yMax = ym + 22;
end

% Reference path
if isfield(res.cfg, 'refPath') && ~isempty(res.cfg.refPath)
    rp = res.cfg.refPath;
    plot(ax, rp(:, 1), rp(:, 2), '--', 'Color', [0.85 0.85 0.85], 'LineWidth', 1.4, 'DisplayName', 'Ref Path');
end

% Stop line
if isfield(res.light, 'stopLinePos') && numel(res.light.stopLinePos) >= 2
    sl = res.light.stopLinePos;
    plot(ax, [sl(1), sl(1)], [sl(2)-3.5, sl(2)+3.5], '-', 'Color', [1.0 0.25 0.25], 'LineWidth', 3.2, 'DisplayName', 'Stop Line');
end

% Traffic lights
if isfield(res.cfg, 'lights') && ~isempty(res.cfg.lights)
    for i = 1:numel(res.cfg.lights)
        L = res.cfg.lights(i);
        mk = '^';
        sz = 85;
        fc = [1.0 0.75 0.1];
        if isfield(L, 'isPrimaryForEgo') && L.isPrimaryForEgo
            mk = 's'; sz = 110; fc = [1.0 0.2 0.2];
        end
        if i == 1
            scatter(ax, L.position(1), L.position(2), sz, mk, 'MarkerFaceColor', fc, ...
                'MarkerEdgeColor', 'w', 'LineWidth', 1.2, 'DisplayName', 'Traffic Light');
        else
            scatter(ax, L.position(1), L.position(2), sz, mk, 'MarkerFaceColor', fc, ...
                'MarkerEdgeColor', 'w', 'LineWidth', 1.2, 'HandleVisibility', 'off');
        end
    end
end

% Lead vehicle trajectory if present
if any(res.lead.trueDetected)
    lp = res.lead.truePose(res.lead.trueDetected, 1:2);
    plot(ax, lp(:, 1), lp(:, 2), '-', 'Color', [0.98 0.55 0.15], 'LineWidth', 2.4, 'DisplayName', 'Lead Vehicle');
    scatter(ax, lp(1, 1), lp(1, 2), 65, 'd', 'MarkerFaceColor', [0.98 0.55 0.15], ...
        'MarkerEdgeColor', 'k', 'DisplayName', 'Lead Start');
end

% Ego trajectory colored by speed
scatter(ax, res.ego.x, res.ego.y, 18, res.ego.speed, 'filled', 'DisplayName', 'Ego Speed (m/s)');
cb = colorbar(ax);
cb.Label.String = 'Speed (m/s)';
colormap(ax, turbo);
clim(ax, [0, max(12, max(res.ego.speed) + 0.5)]);

plot(ax, res.ego.x(1), res.ego.y(1), 'go', 'MarkerSize', 8, 'MarkerFaceColor', [0.1 0.85 0.2], ...
    'MarkerEdgeColor', 'k', 'DisplayName', 'Ego Start');
plot(ax, res.ego.x(end), res.ego.y(end), 'co', 'MarkerSize', 8, 'MarkerFaceColor', [0.1 0.75 1.0], ...
    'MarkerEdgeColor', 'k', 'DisplayName', 'Ego End');

xlim(ax, [xMin, xMax]);
ylim(ax, [yMin, yMax]);
axis(ax, 'equal');
xlim(ax, [xMin, xMax]);
ylim(ax, [yMin, yMax]);
grid(ax, 'on');
ax.GridAlpha = 0.25;
xlabel(ax, 'World X [m]');
ylabel(ax, 'World Y [m]');
title(ax, panelTitle, 'FontSize', 11, 'FontWeight', 'bold');
legend(ax, 'Location', 'best', 'FontSize', 8, 'TextColor', 'k', 'Color', [1 1 1 0.88]);
hold(ax, 'off');
end

function plotTimelinePanel(ax, res, panelTitle)
axes(ax);
hold(ax, 'on');

t = res.time;
trueTL = res.light.trueState;
maxY = max([16, max(res.ego.speed) + 4, 22]);

% Draw shaded background bands for true traffic light state
drawLightPhaseBands(ax, t, trueTL, [0, maxY]);

% Primary curves on left axis
yyaxis(ax, 'left');
h1 = plot(ax, t, res.ego.speed, '-', 'Color', [0.05 0.30 0.75], 'LineWidth', 2.2, 'DisplayName', 'Ego Speed (m/s)');
h2 = plot(ax, t, res.control.targetSpeed, '--', 'Color', [0.10 0.60 0.90], 'LineWidth', 1.5, 'DisplayName', 'Target Speed (m/s)');
h3 = stairs(ax, t, double(res.control.behaviorState) * 2.5, '-', 'Color', [0.45 0.15 0.70], 'LineWidth', 1.6, 'DisplayName', 'SF Behavior (x2.5)');
ylabel(ax, 'Speed [m/s] / Stateflow Level');
ylim(ax, [0, maxY]);
ax.YColor = [0.05 0.25 0.65];

% Distance curves on right axis
yyaxis(ax, 'right');
stopClip = min(res.light.trueStopLineDist, 80);
h4 = plot(ax, t, stopClip, '-', 'Color', [0.85 0.20 0.20], 'LineWidth', 1.8, 'DisplayName', 'Stop-Line Dist (m)');
yline(ax, 0, ':', 'Color', [0.7 0.1 0.1], 'LineWidth', 1.2, 'HandleVisibility', 'off');
handles = [h1, h2, h3, h4];

if any(res.lead.trueDetected)
    leadClip = res.lead.trueDist;
    leadClip(~res.lead.trueDetected | leadClip > 80) = nan;
    h5 = plot(ax, t, leadClip, '-.', 'Color', [0.90 0.45 0.05], 'LineWidth', 1.9, 'DisplayName', 'Lead Bumper Gap (m)');
    handles = [handles, h5];
end
ylabel(ax, 'Longitudinal Distance [m]');
ylim(ax, [-5, 85]);
ax.YColor = [0.70 0.18 0.15];

xlim(ax, [t(1), t(end)]);
grid(ax, 'on');
ax.GridAlpha = 0.25;
xlabel(ax, 'Simulation Time [s]');
title(ax, panelTitle, 'FontSize', 11, 'FontWeight', 'bold');
legend(ax, handles, 'Location', 'northeast', 'FontSize', 8, 'NumColumns', 2);

% Add concise Stateflow behavior key along bottom-left
if isfinite(res.metrics.minBumperGap_m)
    gapStr = sprintf('%.2fm', res.metrics.minBumperGap_m);
else
    gapStr = 'N/A';
end
text(ax, t(1) + 0.02*(t(end)-t(1)), 76, ...
    sprintf('StopMargin=%.2fm | MinGap=%s | Acc=%.1f%% | Collisions=%d', ...
    res.metrics.stopLineMargin_m, gapStr, ...
    res.metrics.classificationAccuracyPct, res.metrics.collisionCount), ...
    'FontSize', 8.5, 'FontWeight', 'bold', 'BackgroundColor', [1 1 1 0.85], ...
    'EdgeColor', [0.7 0.7 0.7], 'Margin', 3);

hold(ax, 'off');
end

function drawLightPhaseBands(ax, t, states, yRange)
if isempty(t)
    return;
end
edges = [1; find(diff(states) ~= 0) + 1; numel(t) + 1];
for i = 1:numel(edges)-1
    i1 = edges(i);
    i2 = min(numel(t), edges(i+1));
    st = states(i1);
    switch int32(st)
        case 1, col = [0.80 0.96 0.82]; % Green tint
        case 2, col = [0.99 0.95 0.78]; % Yellow tint
        case 3, col = [0.99 0.84 0.84]; % Red tint
        otherwise, col = [0.92 0.92 0.92];
    end
    t0 = t(i1);
    t1 = t(i2);
    if t1 > t0
        patch(ax, [t0 t1 t1 t0], [yRange(1) yRange(1) yRange(2) yRange(2)], col, ...
            'EdgeColor', 'none', 'FaceAlpha', 0.45, 'HandleVisibility', 'off');
    end
end
end

%% ---- Figure 2: Perception Montage across All Categories ----

function generateFig2PerceptionMontage(summary, scenarioResults, outPath)
numScen = numel(scenarioResults);
f = figure('Visible', 'off', 'Color', 'w', 'Position', [40, 40, 1750, 1180]);
cleanupObj = onCleanup(@() closeSafe(f));

tl = tiledlayout(f, 3, 4, 'TileSpacing', 'compact', 'Padding', 'compact');
tl.OuterPosition = [0.005, 0.005, 0.99, 0.935];
annotation(f, 'textbox', [0.01, 0.942, 0.98, 0.052], ...
    'String', 'Synthetic Camera Perception Montage: Occlusions, Light Orientations & Weather Conditions', ...
    'EdgeColor', 'none', 'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle', ...
    'FontSize', 15, 'FontWeight', 'bold', 'Color', [0.1 0.1 0.15]);

for i = 1:min(11, numScen)
    res = scenarioResults{i};
    ax = nexttile(tl, i);
    fr = pickRepresentativeFrame(res);
    if isempty(fr)
        axis(ax, 'off');
        title(ax, strrep(res.presetName, '_', '\_'));
        continue;
    end

    imshow(fr.img, 'Parent', ax);
    hold(ax, 'on');

    [imgH, imgW, ~] = size(fr.img);
    predCol = stateColor(fr.predState);

    % Draw detection bounding box
    if numel(fr.bbox) == 4 && all(isfinite(fr.bbox)) && fr.bbox(3) > 1 && fr.bbox(4) > 1
        rectangle(ax, 'Position', fr.bbox, 'EdgeColor', predCol, 'LineWidth', 2.4);
        lblX = max(4, fr.bbox(1));
        lblY = max(18, fr.bbox(2) - 8);
        text(ax, lblX, lblY, sprintf('%s (%.2f)', stateLabel(fr.predState), fr.confidence), ...
            'Color', 'w', 'FontSize', 8.5, 'FontWeight', 'bold', ...
            'BackgroundColor', predCol * 0.75, 'Margin', 2);
    end

    % Bottom status overlay bar
    distStr = sprintf('d=%.1fm (GT %.1fm)', fr.fusedLightDist, fr.trueLightDist);
    if ~isfinite(fr.fusedLightDist)
        distStr = sprintf('d=Inf (GT %.1fm)', fr.trueLightDist);
    end
    extraStr = '';
    if isfinite(fr.trueLeadDist) && fr.trueLeadDist < 120
        extraStr = sprintf(' | Lead %.1fm', fr.trueLeadDist);
    elseif fr.occlusionFraction > 0.01
        extraStr = sprintf(' | Occ %.0f%%', 100 * fr.occlusionFraction);
    end

    overlayTxt = sprintf('Pred: %s | True: %s | %s%s', ...
        stateLabel(fr.predState), stateLabel(fr.trueState), distStr, extraStr);
    text(ax, 6, imgH - 12, overlayTxt, 'Color', 'w', 'FontSize', 8, 'FontWeight', 'bold', ...
        'BackgroundColor', [0.05 0.05 0.08 0.80], 'Margin', 2.5, 'VerticalAlignment', 'bottom');

    catLabel = '';
    if isfield(res, 'category')
        catLabel = sprintf(' [%s]', res.category);
    end
    title(ax, sprintf('%s%s', strrep(res.presetName, '_', '\_'), catLabel), ...
        'FontSize', 10, 'FontWeight', 'bold');
    xlim(ax, [0.5, imgW + 0.5]);
    ylim(ax, [0.5, imgH + 0.5]);
    hold(ax, 'off');
end

% Tile 12: Legend & Aggregate Summary Card
axLeg = nexttile(tl, 12);
axis(axLeg, 'off');
hold(axLeg, 'on');
rectangle(axLeg, 'Position', [0.02 0.04 0.96 0.92], 'FaceColor', [0.96 0.97 0.99], ...
    'EdgeColor', [0.75 0.78 0.84], 'LineWidth', 1.2, 'Curvature', 0.04);

text(axLeg, 0.08, 0.88, 'Perception & Fusion Summary', 'FontSize', 11.5, 'FontWeight', 'bold', 'Color', [0.1 0.15 0.25]);

agg = summary.aggregate;
summaryLines = { ...
    sprintf('Scenarios Evaluated: %d (%d frames)', agg.numScenarios, agg.totalEvalFrames), ...
    sprintf('Overall Accuracy: %.1f%% (Known: %.1f%%)', agg.overallAccuracyPct, agg.knownOnlyAccuracyPct), ...
    sprintf('False Green Count: %d (On Red: %d)', agg.totalFalseGreenCount, agg.totalFalseGreenOnRedCount), ...
    sprintf('Light Dist RMSE: %.2f m', agg.aggregateLightDistRMSE_m), ...
    sprintf('Lead Dist RMSE: %.2f m', agg.aggregateLeadDistRMSE_m), ...
    sprintf('Mean Stop-Line Err: %.2f m', agg.meanStopLineError_m), ...
    sprintf('Total Collisions: %d', agg.totalCollisions) ...
};
for k = 1:numel(summaryLines)
    text(axLeg, 0.08, 0.78 - (k-1)*0.085, summaryLines{k}, 'FontSize', 9.2, 'Color', [0.15 0.15 0.2]);
end

% Bbox color key
keyColors = {[0.95 0.15 0.15], [0.95 0.78 0.05], [0.10 0.78 0.22], [0.55 0.55 0.60]};
keyLabels = {'Red', 'Yellow', 'Green', 'Unknown'};
for k = 1:4
    xk = 0.08 + (k-1)*0.22;
    rectangle(axLeg, 'Position', [xk, 0.10, 0.05, 0.06], 'FaceColor', keyColors{k}, 'EdgeColor', 'k');
    text(axLeg, xk + 0.065, 0.13, keyLabels{k}, 'FontSize', 8.5, 'FontWeight', 'bold');
end
xlim(axLeg, [0 1]);
ylim(axLeg, [0 1]);
hold(axLeg, 'off');

exportgraphics(f, outPath, 'Resolution', 200);
end

function fr = pickRepresentativeFrame(res)
fr = [];
if ~isfield(res, 'sampleFrames') || isempty(res.sampleFrames)
    return;
end
frames = res.sampleFrames;
scores = zeros(numel(frames), 1);
for i = 1:numel(frames)
    s = 0;
    if isfinite(frames(i).trueLightDist) && frames(i).trueLightDist >= 12 && frames(i).trueLightDist <= 55
        s = s + 5;
    end
    if frames(i).predState > 0 && frames(i).predState == frames(i).trueState
        s = s + 4;
    end
    if numel(frames(i).bbox) == 4 && all(isfinite(frames(i).bbox))
        s = s + 3;
    end
    if contains(res.presetName, 'occlusion') && frames(i).occlusionFraction > 0.05
        s = s + 4;
    end
    if frames(i).trueState == 3 % Red is iconic for negotiation
        s = s + 2;
    elseif frames(i).trueState == 2
        s = s + 1.5;
    end
    scores(i) = s;
end
[~, bestIdx] = max(scores);
fr = frames(bestIdx);
end

%% ---- Figure 3: Quantitative Analysis ----

function generateFig3QuantitativeAnalysis(summary, outPath)
perScen = summary.perScenario;
names = arrayfun(@(x) strrep(x.presetName, '_', ' '), perScen, 'UniformOutput', false);
cats = arrayfun(@(x) x.category, perScen, 'UniformOutput', false);
n = numel(perScen);

acc = [perScen.classificationAccuracyPct];
lightRMSE = [perScen.lightDistRMSE_m];
lightRMSE(~isfinite(lightRMSE)) = nan;
leadRMSE = [perScen.leadDistRMSE_m];
leadRMSE(~isfinite(leadRMSE)) = nan;
stopMargin = [perScen.stopLineMargin_m];
stopMargin(~isfinite(stopMargin)) = nan;
bumperGap = [perScen.minBumperGap_m];
bumperGap(~isfinite(bumperGap)) = nan;

f = figure('Visible', 'off', 'Color', 'w', 'Position', [50, 50, 1650, 1080]);
cleanupObj = onCleanup(@() closeSafe(f));

tl = tiledlayout(f, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
tl.OuterPosition = [0.005, 0.005, 0.99, 0.940];
annotation(f, 'textbox', [0.01, 0.946, 0.98, 0.048], ...
    'String', 'Quantitative Evaluation Across Occlusion, Orientation & Weather Scenarios', ...
    'EdgeColor', 'none', 'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle', ...
    'FontSize', 15, 'FontWeight', 'bold', 'Color', [0.1 0.1 0.15]);

% (a) Classification Accuracy
ax1 = nexttile(tl, 1);
hold(ax1, 'on');
barColors = zeros(n, 3);
for i = 1:n
    barColors(i, :) = categoryColor(cats{i});
end
b1 = bar(ax1, 1:n, acc, 'FaceColor', 'flat', 'EdgeColor', [0.2 0.2 0.2]);
b1.CData = barColors;
yline(ax1, summary.aggregate.overallAccuracyPct, '--k', 'LineWidth', 1.4, 'HandleVisibility', 'off');
for i = 1:n
    text(ax1, i, acc(i) + 1.8, sprintf('%.1f', acc(i)), 'HorizontalAlignment', 'center', 'FontSize', 8, 'FontWeight', 'bold');
end
xticks(ax1, 1:n);
xticklabels(ax1, names);
xtickangle(ax1, 30);
ylim(ax1, [0, 112]);
ylabel(ax1, 'Accuracy [%]');
title(ax1, sprintf('(a) Classification Accuracy by Scenario (Overall: %.1f%%)', summary.aggregate.overallAccuracyPct), ...
    'FontSize', 11.5, 'FontWeight', 'bold');
grid(ax1, 'on');
ax1.GridAlpha = 0.25;
hold(ax1, 'off');

% (b) Distance Estimation RMSE (Light & Lead Vehicle)
ax2 = nexttile(tl, 2);
hold(ax2, 'on');
rmseMat = [lightRMSE(:), leadRMSE(:)];
b2 = bar(ax2, 1:n, rmseMat, 'grouped');
b2(1).FaceColor = [0.18 0.48 0.80];
b2(2).FaceColor = [0.92 0.48 0.15];
xticks(ax2, 1:n);
xticklabels(ax2, names);
xtickangle(ax2, 30);
ylabel(ax2, 'Distance RMSE [m]');
maxR = max([lightRMSE(:); leadRMSE(:); 2], [], 'omitnan');
ylim(ax2, [0, maxR * 1.25]);
title(ax2, '(b) Sensor-Fused Distance Estimation RMSE', 'FontSize', 11.5, 'FontWeight', 'bold');
legend(ax2, {'Traffic Light Dist RMSE', 'Lead Vehicle Dist RMSE'}, 'Location', 'northwest', 'FontSize', 9);
grid(ax2, 'on');
ax2.GridAlpha = 0.25;
hold(ax2, 'off');

% (c) Red / Yellow / Green (+ Unknown) Confusion Matrix
ax3 = nexttile(tl, 3);
plotConfusionMatrixPanel(ax3, summary);

% (d) Safety Margins: Stop-Line Margin & Min Bumper Gap
ax4 = nexttile(tl, 4);
hold(ax4, 'on');
safeMat = [stopMargin(:), bumperGap(:)];
b4 = bar(ax4, 1:n, safeMat, 'grouped');
b4(1).FaceColor = [0.16 0.68 0.44];
b4(2).FaceColor = [0.55 0.30 0.72];
yline(ax4, 0, '-r', 'LineWidth', 1.4, 'Label', 'Stop Line (0 m)', 'LabelVerticalAlignment', 'bottom');
yline(ax4, 4.0, '--', 'Color', [0.45 0.20 0.60], 'LineWidth', 1.3, 'Label', 'Min Safe Gap (4 m)');
xticks(ax4, 1:n);
xticklabels(ax4, names);
xtickangle(ax4, 30);
ylabel(ax4, 'Clearance [m]');
maxS = max([stopMargin(:); bumperGap(:); 6], [], 'omitnan');
minS = min([0; stopMargin(:); bumperGap(:)], [], 'omitnan');
ylim(ax4, [min(-1.0, minS - 0.5), maxS * 1.22]);
title(ax4, sprintf('(d) Negotiation Safety Margins (Total Collisions: %d)', summary.aggregate.totalCollisions), ...
    'FontSize', 11.5, 'FontWeight', 'bold');
legend(ax4, {'Stop-Line Margin on Red (m)', 'Min Lead Bumper Gap (m)'}, 'Location', 'northwest', 'FontSize', 9);
grid(ax4, 'on');
ax4.GridAlpha = 0.25;
hold(ax4, 'off');

exportgraphics(f, outPath, 'Resolution', 200);
end

function plotConfusionMatrixPanel(ax, summary)
axes(ax);
if isfield(summary, 'confusionMatrix4x4')
    % Reorder [Unknown(1), Green(2), Yellow(3), Red(4)] -> [Red(4), Yellow(3), Green(2), Unknown(1)]
    c4 = summary.confusionMatrix4x4.counts;
    order = [4, 3, 2, 1];
    cm = c4(order, order);
    labels = {'Red', 'Yellow', 'Green', 'Unknown'};
else
    cm = summary.confusionMatrixRYG.counts;
    labels = summary.confusionMatrixRYG.labels;
end

rowSums = sum(cm, 2);
rowPct = zeros(size(cm));
for r = 1:size(cm, 1)
    if rowSums(r) > 0
        rowPct(r, :) = 100 * cm(r, :) / rowSums(r);
    end
end

imagesc(ax, rowPct);
colormap(ax, parula);
clim(ax, [0, 100]);
cb = colorbar(ax);
cb.Label.String = 'Row Recall [%]';

numCls = numel(labels);
xticks(ax, 1:numCls);
yticks(ax, 1:numCls);
xticklabels(ax, labels);
yticklabels(ax, labels);
xlabel(ax, 'Predicted State');
ylabel(ax, 'True State');
title(ax, sprintf('(c) Confusion Matrix (False Greens on Red/Yel: %d/%d)', ...
    summary.aggregate.totalFalseGreenOnRedCount, summary.aggregate.totalFalseGreenCount), ...
    'FontSize', 11.5, 'FontWeight', 'bold');

for r = 1:numCls
    for c = 1:numCls
        val = rowPct(r, c);
        if val > 55
            txtCol = 'k';
        else
            txtCol = 'w';
        end
        text(ax, c, r, sprintf('%.1f%%\n(%d)', val, cm(r, c)), ...
            'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle', ...
            'FontSize', 9, 'FontWeight', 'bold', 'Color', txtCol);
    end
end
end

%% ---- Shared Utilities ----

function [mapImg, spatialRef] = loadUSCityMapAssets(res)
mapImg = [];
spatialRef = [];
drivingDataDir = fullfile(matlabroot, 'toolbox', 'driving', 'core', 'drivingdata');
imgPath = fullfile(drivingDataDir, 'sim3d_USCityBlock.jpg');
refPath = fullfile(drivingDataDir, 'sim3d_SpatialReferences.mat');

if ~isempty(res) && isfield(res, 'cfg') && isfield(res.cfg, 'usCityMap')
    uMap = res.cfg.usCityMap;
    if isfield(uMap, 'imagePath') && isfile(uMap.imagePath)
        imgPath = uMap.imagePath;
    end
    if isfield(uMap, 'spatialRef') && ~isempty(uMap.spatialRef)
        spatialRef = uMap.spatialRef;
    end
end

if isfile(imgPath)
    mapImg = imread(imgPath);
end
if isempty(spatialRef) && isfile(refPath)
    s = load(refPath);
    if isfield(s, 'spatialReference') && isfield(s.spatialReference, 'USCityBlock')
        spatialRef = s.spatialReference.USCityBlock;
    end
end
end

function res = findScenarioByName(scenarioResults, name)
res = [];
for i = 1:numel(scenarioResults)
    if isstruct(scenarioResults{i}) && isfield(scenarioResults{i}, 'presetName') ...
            && strcmp(scenarioResults{i}.presetName, name)
        res = scenarioResults{i};
        return;
    end
end
end

function c = categoryColor(catName)
switch char(string(catName))
    case 'Baseline'
        c = [0.16 0.48 0.80];
    case 'Tree Occlusion'
        c = [0.20 0.66 0.36];
    case 'Light Orientation'
        c = [0.58 0.32 0.74];
    case 'Weather'
        c = [0.90 0.50 0.16];
    otherwise
        c = [0.45 0.45 0.50];
end
end

function c = stateColor(st)
switch int32(st)
    case 1, c = [0.12 0.85 0.25];
    case 2, c = [1.00 0.82 0.05];
    case 3, c = [0.95 0.18 0.18];
    otherwise, c = [0.65 0.65 0.70];
end
end

function lbl = stateLabel(st)
switch int32(st)
    case 1, lbl = 'Green';
    case 2, lbl = 'Yellow';
    case 3, lbl = 'Red';
    otherwise, lbl = 'Unknown';
end
end

function closeSafe(f)
if isgraphics(f)
    close(f);
end
end

%% ---- Optional Figure: Synthetic vs Unreal Sim3D Comparison ----

function generateFigUnrealComparison(summary, uBench, outPath)
perSyn = summary.perScenario;
perUnr = uBench.perScene;

synNames = arrayfun(@(x) char(string(x.presetName)), perSyn, 'UniformOutput', false);
unrNames = arrayfun(@(x) char(string(x.presetName)), perUnr, 'UniformOutput', false);
[commonNames, idxSyn, idxUnr] = intersect(synNames, unrNames, 'stable');
if isempty(commonNames)
    return;
end

n = numel(commonNames);
labels = cellfun(@(s) strrep(s, '_', ' '), commonNames, 'UniformOutput', false);

synAcc = arrayfun(@(x) double(x.classificationAccuracyPct), perSyn(idxSyn));
unrAcc = arrayfun(@(x) double(x.classificationAccuracyPct), perUnr(idxUnr));

synRMSE = arrayfun(@(x) double(x.lightDistRMSE_m), perSyn(idxSyn));
unrRMSE = arrayfun(@(x) double(x.lightDistRMSE_m), perUnr(idxUnr));
synRMSE(~isfinite(synRMSE)) = nan;
unrRMSE(~isfinite(unrRMSE)) = nan;

synStopErr = arrayfun(@(x) double(x.stopLineError_m), perSyn(idxSyn));
unrStopErr = arrayfun(@(x) double(x.stopLineError_m), perUnr(idxUnr));
synStopErr(~isfinite(synStopErr)) = nan;
unrStopErr(~isfinite(unrStopErr)) = nan;

f = figure('Visible', 'off', 'Color', 'w', 'Position', [60, 60, 1550, 920]);
cleanupObj = onCleanup(@() closeSafe(f));

tl = tiledlayout(f, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, 'Closed-Loop Benchmark: Synthetic Camera Renderer vs Unreal Engine Sim3D', ...
    'FontSize', 15, 'FontWeight', 'bold', 'Color', [0.10 0.12 0.16]);

% (a) Classification Accuracy
ax1 = nexttile(tl, 1);
hold(ax1, 'on');
b1 = bar(ax1, 1:n, [synAcc(:), unrAcc(:)], 'grouped');
b1(1).FaceColor = [0.18 0.48 0.82];
b1(2).FaceColor = [0.16 0.68 0.44];
xticks(ax1, 1:n);
xticklabels(ax1, labels);
xtickangle(ax1, 28);
ylim(ax1, [0, 112]);
ylabel(ax1, 'Accuracy [%]');
title(ax1, '(a) Traffic Light Classification Accuracy', 'FontWeight', 'bold');
legend(ax1, {'Synthetic Renderer', 'Unreal Sim3D'}, 'Location', 'southoutside', 'Orientation', 'horizontal');
grid(ax1, 'on');
hold(ax1, 'off');

% (b) Traffic Light Distance RMSE
ax2 = nexttile(tl, 2);
hold(ax2, 'on');
b2 = bar(ax2, 1:n, [synRMSE(:), unrRMSE(:)], 'grouped');
b2(1).FaceColor = [0.18 0.48 0.82];
b2(2).FaceColor = [0.90 0.50 0.16];
xticks(ax2, 1:n);
xticklabels(ax2, labels);
xtickangle(ax2, 28);
ylabel(ax2, 'Light Distance RMSE [m]');
title(ax2, '(b) Fused Traffic Light Distance RMSE', 'FontWeight', 'bold');
legend(ax2, {'Synthetic Renderer', 'Unreal Sim3D'}, 'Location', 'southoutside', 'Orientation', 'horizontal');
grid(ax2, 'on');
hold(ax2, 'off');

% (c) Stop-Line Stopping Error
ax3 = nexttile(tl, 3);
hold(ax3, 'on');
b3 = bar(ax3, 1:n, [synStopErr(:), unrStopErr(:)], 'grouped');
b3(1).FaceColor = [0.18 0.48 0.82];
b3(2).FaceColor = [0.58 0.32 0.74];
xticks(ax3, 1:n);
xticklabels(ax3, labels);
xtickangle(ax3, 28);
ylabel(ax3, 'Stop-Line Error [m]');
title(ax3, '(c) Stop-Line Stopping Error', 'FontWeight', 'bold');
legend(ax3, {'Synthetic Renderer', 'Unreal Sim3D'}, 'Location', 'southoutside', 'Orientation', 'horizontal');
grid(ax3, 'on');
hold(ax3, 'off');

% (d) Aggregate Summary Card
ax4 = nexttile(tl, 4);
axis(ax4, 'off');
hold(ax4, 'on');
rectangle(ax4, 'Position', [0.02 0.04 0.96 0.92], 'FaceColor', [0.96 0.97 0.99], ...
    'EdgeColor', [0.75 0.78 0.84], 'LineWidth', 1.2, 'Curvature', 0.04);
text(ax4, 0.07, 0.88, 'Aggregate Synthetic vs Unreal Summary', 'FontSize', 12, 'FontWeight', 'bold');

sAgg = summary.aggregate;
uAgg = uBench.aggregate;
lines = { ...
    sprintf('Matched Scenarios: %d (Unreal executed: %d/%d)', n, uAgg.numExecuted, uAgg.numScenes), ...
    sprintf('Overall Accuracy: Synthetic %.1f%% | Unreal %.1f%%', sAgg.overallAccuracyPct, uAgg.overallAccuracyPct), ...
    sprintf('Known-Only Accuracy: Synthetic %.1f%% | Unreal %.1f%%', sAgg.knownOnlyAccuracyPct, uAgg.knownOnlyAccuracyPct), ...
    sprintf('False Green on Red: Synthetic %d | Unreal %d', sAgg.totalFalseGreenOnRedCount, uAgg.totalFalseGreenOnRedCount), ...
    sprintf('Mean Light Dist RMSE: Synthetic %.2fm | Unreal %.2fm', sAgg.aggregateLightDistRMSE_m, uAgg.meanLightDistRMSE_m), ...
    sprintf('Mean Stop-Line Err: Synthetic %.2fm | Unreal %.2fm', sAgg.meanStopLineError_m, uAgg.meanStopLineError_m), ...
    sprintf('Total Collisions: Synthetic %d | Unreal %d', sAgg.totalCollisions, uAgg.totalCollisions) ...
};
for k = 1:numel(lines)
    text(ax4, 0.07, 0.76 - (k-1)*0.095, lines{k}, 'FontSize', 10, 'Color', [0.12 0.14 0.18]);
end
xlim(ax4, [0 1]);
ylim(ax4, [0 1]);
hold(ax4, 'off');

exportgraphics(f, outPath, 'Resolution', 200);
end
