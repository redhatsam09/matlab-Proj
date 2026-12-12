function res = runDemo(presetName, options)
%RUNDEMO Rich 3D City + Dashcam Perception + Telemetry Hackathon Demo.
%   res = runDemo() runs the 'lead_vehicle_red' scenario and displays a
%   16:9 synchronized live simulation window containing:
%     1. Rich 3D US City Block Chase World (aerial street texture, 3D city
%        buildings, 3D multi-lobe trees, 3D gantry/pole traffic lights with
%        glowing R/Y/G bulbs, sculpted Ego & Lead vehicles with wheels,
%        windshields, roof LiDAR & glowing brake lights, 3D LiDAR point-cloud
%        & scan rings, subtle rain/fog/glare weather visuals, plus sensor rays)
%     2. 3D Synthetic Dashcam with real-time traffic light bounding box,
%        predicted state & confidence, and fused distance HUD
%     3. 2D US City Block Top-Down Map with vehicle trail & signal status
%     4. Live Speed, Stateflow Behavior & Sensor-Fusion Distance Telemetry
%
%   Presets:
%     'lead_vehicle_red' (default), 'baseline', 'tree_occlusion_partial',
%     'tree_occlusion_heavy', 'hanging_horizontal', 'hanging_vertical',
%     'pole_mounted', 'multi_orientation', 'weather_rain', 'weather_fog',
%     'weather_glare'
%
%   Options:
%     viewMode        - 'dashboard' (default: 3D + Dashcam + Map + Telemetry),
%                       '3d' (full-frame 3D City Chase + compact HUD), or
%                       '2d' (full-frame 2D Dashcam + Map + Telemetry + Stateflow)
%     frameStride     - Render every Nth 0.05s step (default 3 -> 0.15s/frame)
%     pauseSec        - Delay between frames in seconds (default 0.02)
%     maxDuration     - Simulation duration in seconds (default 16.0)
%     saveVideo       - true to export AVI video (default false)
%     videoPath       - Optional custom .avi output path (default:
%                       results/demo_<preset>.avi for 'dashboard', or
%                       results/demo_<preset>_<viewMode>.avi for '2d'/'3d')
%     exportMp4       - true to transcode AVI to H.264 .mp4 via ffmpeg when
%                       saveVideo is true (default false)
%     visible         - 'on' (default) or 'off' for headless video capture
%     closeOnFinish   - true to close figure after finishing (default false)
%     useCache        - true (default) to replay precomputed
%                       results/benchmark_results.mat when cameraProfile is
%                       'default_fcw', vehicleFidelity is 'kinematic', and
%                       roadFriction is auto; false forces live simulation
%     openSimulink    - true to also open tln_closed_loop_sf.slx (default false)
%     cameraProfile   - 'default_fcw' (default), 'ar0233_automotive',
%                       'wide_fov_urban', or 'long_range_tele'
%     vehicleFidelity - 'kinematic' (default), 'lagged_aero', or 'dynamic_bicycle'
%     roadFriction    - Optional tire-road friction mu (auto 0.62 in rain)
%
%   Examples:
%     runDemo
%     runDemo('weather_rain')
%     runDemo('tree_occlusion_heavy')
%     runDemo('weather_rain', struct('cameraProfile', 'ar0233_automotive', 'vehicleFidelity', 'dynamic_bicycle'))
%     runDemo('lead_vehicle_red', struct('viewMode', '3d', 'saveVideo', true, 'exportMp4', true, 'frameStride', 1))

if nargin < 1 || isempty(presetName)
    presetName = 'lead_vehicle_red';
end
if nargin < 2 || isempty(options)
    options = struct();
end

projectRoot = fileparts(mfilename('fullpath'));
cd(projectRoot);
addpath(genpath(fullfile(projectRoot, 'src')), fullfile(projectRoot, 'models'));

viewMode        = lower(strtrim(char(string(getOpt(options, 'viewMode', 'dashboard')))));
if ~ismember(viewMode, {'dashboard', '3d', '2d'})
    error('runDemo:InvalidViewMode', ...
        'Unsupported viewMode ''%s''. Expected ''dashboard'', ''3d'', or ''2d''.', viewMode);
end
frameStride     = max(1, round(double(getOpt(options, 'frameStride', 3))));
pauseSec        = double(getOpt(options, 'pauseSec', 0.02));
maxDuration     = double(getOpt(options, 'maxDuration', 16.0));
saveVideo       = logical(getOpt(options, 'saveVideo', false));
videoPathOpt    = strtrim(char(string(getOpt(options, 'videoPath', ''))));
exportMp4       = logical(getOpt(options, 'exportMp4', false));
visibleMode     = normalizeVisibleOpt(getOpt(options, 'visible', 'on'));
closeOnFinish   = logical(getOpt(options, 'closeOnFinish', false));
useCache        = logical(getOpt(options, 'useCache', true));
openSimulink    = logical(getOpt(options, 'openSimulink', false));
cameraProfile   = lower(strtrim(char(string(getOpt(options, 'cameraProfile', 'default_fcw')))));
vehicleFidelity = lower(strtrim(char(string(getOpt(options, 'vehicleFidelity', 'kinematic')))));
roadFrictionOpt = getOpt(options, 'roadFriction', []);

% Open 16:9 widescreen figure immediately with live splash status
dashFig = figure('Visible', visibleMode, 'Color', [0.10 0.11 0.14], ...
    'Name', sprintf('TLN %s Demo - %s', upper(viewMode), char(presetName)), ...
    'Position', [30, 40, 1440, 810]);
axInit = axes(dashFig, 'Visible', 'off', 'XLim', [0 1], 'YLim', [0 1]);
text(axInit, 0.5, 0.62, sprintf('Building %s Simulation: %s', upper(viewMode), strrep(char(presetName), '_', ' ')), ...
    'HorizontalAlignment', 'center', 'FontSize', 17, 'FontWeight', 'bold', 'Color', [0.95 0.96 0.98], 'Interpreter', 'none');
hProgTxt = text(axInit, 0.5, 0.49, 'Checking cached benchmark results...', ...
    'HorizontalAlignment', 'center', 'FontSize', 12, 'Color', [0.74 0.80 0.88], 'Interpreter', 'none');
rectangle(axInit, 'Position', [0.22, 0.37, 0.56, 0.045], 'Curvature', 0.25, ...
    'FaceColor', [0.18 0.21 0.27], 'EdgeColor', [0.38 0.44 0.54], 'LineWidth', 1.2);
hProgFill = rectangle(axInit, 'Position', [0.22, 0.37, 0.006, 0.045], 'Curvature', 0.25, ...
    'FaceColor', [0.18 0.68 0.96], 'EdgeColor', 'none');
drawnow;

res = [];
if useCache
    res = tryLoadCachedResult(projectRoot, presetName, maxDuration, cameraProfile, vehicleFidelity, roadFrictionOpt);
end

if isempty(res)
    fprintf('=== Running TLN Demo Simulation (%s | mode=%s | cam=%s | plant=%s) ===\n', ...
        char(presetName), viewMode, cameraProfile, vehicleFidelity);
    set(hProgTxt, 'String', 'Initializing closed-loop Camera + LiDAR + Radar + Stateflow...');
    drawnow;
    simOpts = struct('verbose', true, 'saveFrames', false, 'maxDuration', maxDuration, ...
        'cameraProfile', cameraProfile, 'vehicleFidelity', vehicleFidelity, ...
        'progressFcn', @(k, nSteps, elapsed) updateSplashProgress(dashFig, hProgTxt, hProgFill, k, nSteps, elapsed));
    if ~isempty(roadFrictionOpt)
        simOpts.roadFriction = roadFrictionOpt;
    end
    res = runClosedLoopScenario(presetName, simOpts);
else
    fprintf('=== Loaded Cached TLN Demo (%s | mode=%s | steps=%d | t=0..%.2fs) ===\n', ...
        char(presetName), viewMode, res.numSteps, res.time(end));
    set(hProgFill, 'Position', [0.22, 0.37, 0.56, 0.045]);
    set(hProgTxt, 'String', sprintf('Loaded cached trajectory (%d steps). Rendering %s view...', res.numSteps, upper(viewMode)));
    drawnow;
end

cfg = createUSCityIntersectionScenario(presetName, struct('simDuration', maxDuration, 'cameraProfile', cameraProfile));
if isfield(res, 'config') && isstruct(res.config)
    simCfgInfo = res.config;
else
    simCfgInfo = struct('cameraProfile', cameraProfile, 'vehicleFidelity', vehicleFidelity, 'roadFriction', 0.90);
end

if ~isvalid(dashFig)
    return;
end
clf(dashFig);

if openSimulink && exist('tln_closed_loop_sf', 'file') == 4
    try
        open_system('tln_closed_loop_sf');
    catch ME
        warning('runDemo:SimulinkOpen', 'Could not open tln_closed_loop_sf: %s', ME.message);
    end
end

% Optional AVI/MP4 video export
vidPath = '';
mp4Path = '';
vidWriter = [];
vidCleanup = []; %#ok<NASGU>
if saveVideo
    if ~isempty(videoPathOpt)
        vidPath = videoPathOpt;
        vidDir = fileparts(vidPath);
        if ~isempty(vidDir) && ~isfolder(vidDir)
            mkdir(vidDir);
        end
    else
        resultsDir = fullfile(projectRoot, 'results');
        if ~isfolder(resultsDir), mkdir(resultsDir); end
        if strcmp(viewMode, 'dashboard')
            vidPath = fullfile(resultsDir, sprintf('demo_%s.avi', char(presetName)));
        else
            vidPath = fullfile(resultsDir, sprintf('demo_%s_%s.avi', char(presetName), viewMode));
        end
    end
    vidWriter = VideoWriter(vidPath, 'Motion JPEG AVI');
    vidWriter.FrameRate = max(6, round(1 / (cfg.dt * frameStride)));
    open(vidWriter);
    vidCleanup = onCleanup(@() closeVideoSafe(vidWriter));
    fprintf('Recording %s demo video -> %s (%d fps)\n', viewMode, vidPath, vidWriter.FrameRate);
end

% =========================================================================
% Isolated UIPanel Layout (prevents 3D perspective bleed into 2D/title panels)
% =========================================================================
hdrPanel = uipanel('Parent', dashFig, 'Units', 'normalized', ...
    'Position', [0.0, 0.935, 1.0, 0.065], 'BorderType', 'none', ...
    'BackgroundColor', [0.07 0.08 0.11]);
axHdr = axes('Parent', hdrPanel, 'Units', 'normalized', 'Position', [0 0 1 1], ...
    'Visible', 'off', 'XLim', [0 1], 'YLim', [0 1]);
sgTitleHandle = text(axHdr, 0.5, 0.5, buildBannerTitle(presetName, 0, res.light.trueState(1), ...
    res.control.behaviorLabel{1}, res.ego.speed(1), simCfgInfo), ...
    'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle', ...
    'FontSize', 11.5, 'FontWeight', 'bold', 'Color', [0.96 0.97 0.99], 'Interpreter', 'none');

lights = cfg.lights;
primaryIdx = findPrimaryLight(lights);
lights = setLightsAtState(lights, res.light.trueState(1));

scene3D = [];
camPanel = [];
mapPanel = [];
telPanel = [];
sfPanel = [];

switch viewMode
    case 'dashboard'
        panel3D = uipanel('Parent', dashFig, 'Units', 'normalized', ...
            'Position', [0.004, 0.005, 0.588, 0.925], 'BorderType', 'none', ...
            'BackgroundColor', [0.10 0.11 0.14]);
        ax3D = axes('Parent', panel3D, 'Units', 'normalized', ...
            'Position', [0.006, 0.006, 0.988, 0.988], ...
            'Clipping', 'on', 'ClippingStyle', 'rectangle');
        scene3D = build3DCityWorld(ax3D, panel3D, cfg, lights, primaryIdx, simCfgInfo);

        panel2D = uipanel('Parent', dashFig, 'Units', 'normalized', ...
            'Position', [0.596, 0.005, 0.400, 0.925], 'BorderType', 'none', ...
            'BackgroundColor', [0.10 0.11 0.14]);
        tl2D = tiledlayout(panel2D, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
        camPanel = initDashcamPanel(nexttile(tl2D, 1), cfg, res, lights);
        mapPanel = initTopDownMapPanel(nexttile(tl2D, 2), cfg, res, lights, primaryIdx);
        telPanel = initTelemetryPanel(nexttile(tl2D, 3), res);

    case '3d'
        panel3D = uipanel('Parent', dashFig, 'Units', 'normalized', ...
            'Position', [0.004, 0.005, 0.992, 0.925], 'BorderType', 'none', ...
            'BackgroundColor', [0.10 0.11 0.14]);
        ax3D = axes('Parent', panel3D, 'Units', 'normalized', ...
            'Position', [0.006, 0.006, 0.988, 0.988], ...
            'Clipping', 'on', 'ClippingStyle', 'rectangle');
        scene3D = build3DCityWorld(ax3D, panel3D, cfg, lights, primaryIdx, simCfgInfo);

    case '2d'
        panel2D = uipanel('Parent', dashFig, 'Units', 'normalized', ...
            'Position', [0.004, 0.005, 0.992, 0.925], 'BorderType', 'none', ...
            'BackgroundColor', [0.10 0.11 0.14]);
        tl2D = tiledlayout(panel2D, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
        camPanel = initDashcamPanel(nexttile(tl2D, 1), cfg, res, lights);
        mapPanel = initTopDownMapPanel(nexttile(tl2D, 2), cfg, res, lights, primaryIdx);
        telPanel = initTelemetryPanel(nexttile(tl2D, 3), res);
        sfPanel  = initStateflowPanel(nexttile(tl2D, 4), res, simCfgInfo);
end

% =========================================================================
% Animation Loop
% =========================================================================
stepList = unique([1:frameStride:res.numSteps, res.numSteps]);
for idx = 1:numel(stepList)
    if ~isvalid(dashFig)
        break;
    end
    k = stepList(idx);

    lights = setLightsAtState(lights, res.light.trueState(k));
    egoPoseK = buildEgoPoseAtStep(res, k);
    leadK = buildLeadAtStep(res, k);

    if ~isempty(scene3D)
        update3DCityWorld(scene3D, egoPoseK, leadK, lights, primaryIdx, res.light.predState(k), ...
            res.light.fusedDist(k), res.lead.fusedDist(k), idx, res.control.behaviorLabel{k});
    end
    if ~isempty(camPanel)
        updateDashcamPanel(camPanel, res, k, egoPoseK, leadK, lights, cfg);
    end
    if ~isempty(mapPanel)
        updateTopDownMapPanel(mapPanel, res, k);
    end
    if ~isempty(telPanel)
        updateTelemetryPanel(telPanel, res, k);
    end
    if ~isempty(sfPanel)
        updateStateflowPanel(sfPanel, res, k);
    end

    set(sgTitleHandle, 'String', buildBannerTitle(presetName, res.time(k), ...
        res.light.trueState(k), res.control.behaviorLabel{k}, res.ego.speed(k), simCfgInfo));

    if ~isempty(vidWriter)
        drawnow;
        writeVideo(vidWriter, getframe(dashFig));
    else
        drawnow limitrate;
    end
    if pauseSec > 0
        pause(pauseSec);
    end
end

if ~isempty(vidWriter)
    closeVideoSafe(vidWriter);
    clear vidCleanup;
    if exportMp4 && isfile(vidPath)
        mp4Path = transcodeAviToMp4(vidPath);
    end
end

res.videoPath = vidPath;
res.mp4Path = mp4Path;

if closeOnFinish && isvalid(dashFig)
    close(dashFig);
end

fprintf('=== Demo Complete | Accuracy: %.1f%% | Collisions: %d | Red Violations: %d ===\n', ...
    res.metrics.classificationAccuracyPct, res.metrics.collisionCount, res.metrics.redLightViolations);
end

%% ========================================================================
%  2D DASHBOARD PANELS (DASHCAM, TOP-DOWN MAP, TELEMETRY, STATEFLOW)
% ========================================================================

function cp = initDashcamPanel(axCam, cfg, res, lights)
camCfg = struct('cameraSensor', cfg.cameraSensor, 'usCityMap', cfg.usCityMap, ...
    'renderFisheye', false, 'drawBuildings', true);
if isfield(cfg, 'cameraProfile') && isstruct(cfg.cameraProfile)
    camCfg.cameraProfileMeta = cfg.cameraProfile;
end
initPose = buildEgoPoseAtStep(res, 1);
initLead = buildLeadAtStep(res, 1);
[initImg, ~, ~] = SyntheticCameraRenderer.renderCameraFrame( ...
    initPose, lights, initLead, cfg.trees, cfg.weather, camCfg);

imgH = size(initImg, 1);
hCamImg = imshow(initImg, 'Parent', axCam);
hold(axCam, 'on');
hBbox = rectangle(axCam, 'Position', [1 1 1 1], 'EdgeColor', 'g', 'LineWidth', 2.2, 'Visible', 'off');
hCamBadge = text(axCam, 12, 24, '', 'Color', 'w', 'FontSize', 9, 'FontWeight', 'bold', ...
    'BackgroundColor', [0.1 0.1 0.1], 'Margin', 3, 'Interpreter', 'none');
hCamHud = text(axCam, 12, max(24, imgH - 22), '', 'Color', 'w', 'FontSize', 8.5, 'FontWeight', 'bold', ...
    'BackgroundColor', [0.05 0.05 0.08], 'Margin', 3, 'Interpreter', 'none');
title(axCam, 'Ego Dashcam Perception (CV + Temporal Hysteresis)', ...
    'FontSize', 10, 'FontWeight', 'bold', 'Color', [0.92 0.94 0.97]);
cleanAxesUI(axCam);
hold(axCam, 'off');

cp = struct('camCfg', camCfg, 'hCamImg', hCamImg, 'hBbox', hBbox, ...
    'hCamBadge', hCamBadge, 'hCamHud', hCamHud);
end

function updateDashcamPanel(cp, res, k, egoPoseK, leadK, lights, cfg)
[imgK, ~, ~] = SyntheticCameraRenderer.renderCameraFrame( ...
    egoPoseK, lights, leadK, cfg.trees, cfg.weather, cp.camCfg);
set(cp.hCamImg, 'CData', imgK);
bb = res.light.bbox(k, :);
predSt = res.light.predState(k);
if all(isfinite(bb)) && bb(3) > 1 && bb(4) > 1
    set(cp.hBbox, 'Position', bb, 'EdgeColor', stateColor(predSt), 'Visible', 'on');
else
    set(cp.hBbox, 'Visible', 'off');
end
set(cp.hCamBadge, 'String', sprintf('PRED: %s (%.2f) | TRUE: %s', ...
    stateName(predSt), res.light.confidence(k), stateName(res.light.trueState(k))), ...
    'BackgroundColor', 0.65 * stateColor(predSt));
if res.lead.trueDetected(k)
    leadStr = sprintf(' | Lead: %.1fm', res.lead.fusedDist(k));
else
    leadStr = '';
end
set(cp.hCamHud, 'String', sprintf('t=%.2fs | v=%.1fm/s | %s | Light: %.1fm%s', ...
    res.time(k), res.ego.speed(k), res.control.behaviorLabel{k}, res.light.fusedDist(k), leadStr));
end

function mp = initTopDownMapPanel(axMap, cfg, res, lights, primaryIdx)
hold(axMap, 'on');
if isfile(cfg.usCityMap.imagePath)
    mapImg = imread(cfg.usCityMap.imagePath);
    imshow(mapImg, cfg.usCityMap.spatialRef, 'Parent', axMap);
    axis(axMap, 'on');
    set(axMap, 'YDir', 'normal');
else
    set(axMap, 'Color', [0.18 0.20 0.23]);
end
plot(axMap, cfg.refPath(:, 1), cfg.refPath(:, 2), '--', 'Color', [0.85 0.85 0.85], 'LineWidth', 1.1);
slPos = lights(primaryIdx).stopLinePos;
plot(axMap, [slPos(1) slPos(1)], [slPos(2)-3.5 slPos(2)+3.5], '-', 'Color', [1 0.25 0.25], 'LineWidth', 2.8);
tlPos = lights(primaryIdx).position;
hMapTL = scatter(axMap, tlPos(1), tlPos(2), 115, 's', 'MarkerFaceColor', stateColor(res.light.trueState(1)), ...
    'MarkerEdgeColor', 'w', 'LineWidth', 1.4);
hMapTrail = plot(axMap, res.ego.x(1), res.ego.y(1), '-', 'Color', [0.15 0.78 1.0], 'LineWidth', 2.4);
hMapEgo = scatter(axMap, res.ego.x(1), res.ego.y(1), 95, 'o', 'MarkerFaceColor', [0.15 0.55 0.98], ...
    'MarkerEdgeColor', 'w', 'LineWidth', 1.3);
hMapLead = scatter(axMap, nan, nan, 85, 'd', 'MarkerFaceColor', [1.0 0.55 0.1], ...
    'MarkerEdgeColor', 'k', 'LineWidth', 1.2);
xlim(axMap, [-102, 52]);
ylim(axMap, [-22, 22]);
grid(axMap, 'on');
axMap.GridAlpha = 0.25;
set(axMap, 'XColor', [0.82 0.85 0.90], 'YColor', [0.82 0.85 0.90]);
title(axMap, 'US City Block Top-Down Map', 'FontSize', 10, 'FontWeight', 'bold', 'Color', [0.92 0.94 0.97]);
cleanAxesUI(axMap);
hold(axMap, 'off');

mp = struct('hMapTL', hMapTL, 'hMapTrail', hMapTrail, 'hMapEgo', hMapEgo, 'hMapLead', hMapLead);
end

function updateTopDownMapPanel(mp, res, k)
set(mp.hMapTL, 'MarkerFaceColor', stateColor(res.light.trueState(k)));
set(mp.hMapTrail, 'XData', res.ego.x(1:k), 'YData', res.ego.y(1:k));
set(mp.hMapEgo, 'XData', res.ego.x(k), 'YData', res.ego.y(k));
if res.lead.trueDetected(k)
    set(mp.hMapLead, 'XData', res.lead.truePose(k, 1), 'YData', res.lead.truePose(k, 2));
else
    set(mp.hMapLead, 'XData', nan, 'YData', nan);
end
end

function tp = initTelemetryPanel(axTel, res)
set(axTel, 'Color', [0.14 0.16 0.20], 'XColor', [0.82 0.85 0.90], 'YColor', [0.82 0.85 0.90]);
hold(axTel, 'on');
grid(axTel, 'on');
axTel.GridColor = [0.35 0.38 0.44];

yyaxis(axTel, 'left');
hSpdActual = plot(axTel, res.time(1), res.ego.speed(1), '-', 'Color', [0.25 0.72 1.0], 'LineWidth', 2.2, 'DisplayName', 'Ego Speed (m/s)');
hSpdTarget = plot(axTel, res.time(1), res.control.targetSpeed(1), '--', 'Color', [0.55 0.95 0.75], 'LineWidth', 1.4, 'DisplayName', 'Target Speed');
ylim(axTel, [0, max(14, max(res.ego.speed) + 2)]);
ylabel(axTel, 'Speed [m/s]', 'Color', [0.45 0.85 1.0]);
axTel.YAxis(1).Color = [0.45 0.85 1.0];

yyaxis(axTel, 'right');
hDistFused = plot(axTel, res.time(1), clampPlot(res.light.fusedDist(1)), '-', 'Color', [1.0 0.42 0.35], 'LineWidth', 1.8, 'DisplayName', 'Fused Light Dist');
hDistStop  = plot(axTel, res.time(1), clampPlot(res.light.trueStopLineDist(1)), '-', 'Color', [0.35 0.90 0.45], 'LineWidth', 1.6, 'DisplayName', 'Stop-Line Gap');
hDistLead  = plot(axTel, res.time(1), clampPlot(res.lead.fusedDist(1)), ':', 'Color', [1.0 0.72 0.22], 'LineWidth', 2.0, 'DisplayName', 'Lead Gap');
ylim(axTel, [-5, 85]);
ylabel(axTel, 'Distance [m]', 'Color', [1.0 0.65 0.45]);
axTel.YAxis(2).Color = [1.0 0.65 0.45];

xlim(axTel, [0, res.time(end)]);
xlabel(axTel, 'Time [s]', 'Color', [0.82 0.85 0.90]);
title(axTel, 'Closed-Loop Speed & Sensor Fusion Telemetry', 'FontSize', 10, 'FontWeight', 'bold', 'Color', [0.92 0.94 0.97]);
lgd = legend(axTel, 'Location', 'northeast', 'FontSize', 7.5);
set(lgd, 'Color', [0.12 0.14 0.18], 'TextColor', [0.92 0.94 0.97], 'EdgeColor', [0.35 0.38 0.44]);
cleanAxesUI(axTel);
hold(axTel, 'off');

tp = struct('hSpdActual', hSpdActual, 'hSpdTarget', hSpdTarget, ...
    'hDistFused', hDistFused, 'hDistStop', hDistStop, 'hDistLead', hDistLead);
end

function updateTelemetryPanel(tp, res, k)
set(tp.hSpdActual, 'XData', res.time(1:k), 'YData', res.ego.speed(1:k));
set(tp.hSpdTarget, 'XData', res.time(1:k), 'YData', res.control.targetSpeed(1:k));
set(tp.hDistFused, 'XData', res.time(1:k), 'YData', clampPlot(res.light.fusedDist(1:k)));
set(tp.hDistStop,  'XData', res.time(1:k), 'YData', clampPlot(res.light.trueStopLineDist(1:k)));
set(tp.hDistLead,  'XData', res.time(1:k), 'YData', clampPlot(res.lead.fusedDist(1:k)));
end

function sfp = initStateflowPanel(axSF, res, simCfgInfo)
set(axSF, 'Color', [0.13 0.15 0.19], 'XColor', [0.13 0.15 0.19], 'YColor', [0.13 0.15 0.19], ...
    'XTick', [], 'YTick', [], 'Box', 'on');
xlim(axSF, [0, 10]);
ylim(axSF, [0, 10]);
hold(axSF, 'on');

% Section headers
text(axSF, 0.4, 9.2, 'TrafficLightController', 'Color', [0.78 0.85 0.95], 'FontSize', 9.5, 'FontWeight', 'bold');
text(axSF, 0.4, 6.6, 'EgoNegotiationPlanner (Stateflow)', 'Color', [0.78 0.85 0.95], 'FontSize', 9.5, 'FontWeight', 'bold');

% 3 TrafficLightController states: [Green(1), Yellow(2), Red(3)]
tlLabels = {'GREEN', 'YELLOW', 'RED'};
tlX = [1.3, 4.3, 7.3];
tlBoxes = gobjects(3, 1);
tlTexts = gobjects(3, 1);
for i = 1:3
    tlBoxes(i) = rectangle(axSF, 'Position', [tlX(i)-0.95, 7.45, 1.9, 1.15], ...
        'Curvature', 0.25, 'FaceColor', [0.18 0.20 0.25], 'EdgeColor', [0.42 0.46 0.54], 'LineWidth', 1.4);
    tlTexts(i) = text(axSF, tlX(i), 8.02, tlLabels{i}, 'HorizontalAlignment', 'center', ...
        'Color', [0.85 0.88 0.92], 'FontSize', 9, 'FontWeight', 'bold');
end
plot(axSF, [2.25, 3.32], [8.02, 8.02], '-', 'Color', [0.55 0.62 0.72], 'LineWidth', 1.4);
plot(axSF, 3.26, 8.02, '>', 'Color', [0.55 0.62 0.72], 'MarkerFaceColor', [0.55 0.62 0.72], 'MarkerSize', 5);
plot(axSF, [5.25, 6.32], [8.02, 8.02], '-', 'Color', [0.55 0.62 0.72], 'LineWidth', 1.4);
plot(axSF, 6.26, 8.02, '>', 'Color', [0.55 0.62 0.72], 'MarkerFaceColor', [0.55 0.62 0.72], 'MarkerSize', 5);

% 5 EgoNegotiationPlanner states: [Cruise(1), FollowLead(2), ApproachStop(3), StoppedAtLight(4), ProceedGreen(5)]
sfLabels = {'Cruise', 'FollowLead', 'ApproachStop', 'StoppedAtLight', 'ProceedGreen'};
sfPos = [ ...
    0.45, 4.4, 2.4, 1.35; ...
    3.80, 4.4, 2.4, 1.35; ...
    7.15, 4.4, 2.4, 1.35; ...
    5.45, 2.15, 2.75, 1.35; ...
    1.75, 2.15, 2.75, 1.35 ...
];
sfBoxes = gobjects(5, 1);
sfTexts = gobjects(5, 1);
for i = 1:5
    p = sfPos(i, :);
    sfBoxes(i) = rectangle(axSF, 'Position', p, 'Curvature', 0.22, ...
        'FaceColor', [0.18 0.20 0.25], 'EdgeColor', [0.42 0.46 0.54], 'LineWidth', 1.4);
    sfTexts(i) = text(axSF, p(1) + 0.5*p(3), p(2) + 0.5*p(4), sfLabels{i}, ...
        'HorizontalAlignment', 'center', 'Color', [0.85 0.88 0.92], ...
        'FontSize', 8.5, 'FontWeight', 'bold', 'Interpreter', 'none');
end

% Transition guide lines between EgoNegotiationPlanner nodes
plot(axSF, [2.85, 3.80], [5.08, 5.08], '-', 'Color', [0.45 0.52 0.62], 'LineWidth', 1.2);
plot(axSF, [6.20, 7.15], [5.08, 5.08], '-', 'Color', [0.45 0.52 0.62], 'LineWidth', 1.2);
plot(axSF, [8.35, 7.20], [4.40, 3.50], '-', 'Color', [0.45 0.52 0.62], 'LineWidth', 1.2);
plot(axSF, [5.45, 4.50], [2.82, 2.82], '-', 'Color', [0.45 0.52 0.62], 'LineWidth', 1.2);
plot(axSF, [2.40, 1.65], [3.50, 4.40], '-', 'Color', [0.45 0.52 0.62], 'LineWidth', 1.2);

hReadout = text(axSF, 0.4, 0.95, '', 'Color', [0.92 0.95 0.99], 'FontSize', 8.5, ...
    'FontWeight', 'bold', 'BackgroundColor', [0.09 0.11 0.15], 'Margin', 5, 'Interpreter', 'none');

title(axSF, sprintf('Stateflow Negotiation Logic (%s | %s)', simCfgInfo.cameraProfile, simCfgInfo.vehicleFidelity), ...
    'FontSize', 10, 'FontWeight', 'bold', 'Color', [0.92 0.94 0.97], 'Interpreter', 'none');
cleanAxesUI(axSF);
hold(axSF, 'off');

sfp = struct('tlBoxes', tlBoxes, 'tlTexts', tlTexts, 'sfBoxes', sfBoxes, ...
    'sfTexts', sfTexts, 'hReadout', hReadout);
updateStateflowPanel(sfp, res, 1);
end

function updateStateflowPanel(sfp, res, k)
tlSt = int32(res.light.trueState(k));
for i = 1:3
    if i == tlSt
        c = stateColor(i);
        set(sfp.tlBoxes(i), 'FaceColor', 0.55 * c, 'EdgeColor', c, 'LineWidth', 2.4);
        set(sfp.tlTexts(i), 'Color', [1 1 1]);
    else
        set(sfp.tlBoxes(i), 'FaceColor', [0.18 0.20 0.25], 'EdgeColor', [0.42 0.46 0.54], 'LineWidth', 1.2);
        set(sfp.tlTexts(i), 'Color', [0.65 0.70 0.76]);
    end
end

behIdx = int32(res.control.behaviorState(k));
behCols = [ ...
    0.15 0.62 0.95; ... % 1 Cruise
    0.95 0.62 0.12; ... % 2 FollowLead
    0.92 0.30 0.20; ... % 3 ApproachStop
    0.90 0.15 0.18; ... % 4 StoppedAtLight
    0.15 0.82 0.42  ... % 5 ProceedGreen
];
for i = 1:5
    if i == behIdx
        c = behCols(i, :);
        set(sfp.sfBoxes(i), 'FaceColor', 0.48 * c, 'EdgeColor', c, 'LineWidth', 2.5);
        set(sfp.sfTexts(i), 'Color', [1 1 1]);
    else
        set(sfp.sfBoxes(i), 'FaceColor', [0.18 0.20 0.25], 'EdgeColor', [0.42 0.46 0.54], 'LineWidth', 1.2);
        set(sfp.sfTexts(i), 'Color', [0.65 0.70 0.76]);
    end
end

leadGapStr = 'none';
if res.lead.trueDetected(k) && isfinite(res.lead.fusedDist(k))
    leadGapStr = sprintf('%.1fm', res.lead.fusedDist(k));
end
set(sfp.hReadout, 'String', { ...
    sprintf('Active: %s  |  Pred Signal: %s (%.2f)  |  True Signal: %s', ...
        res.control.behaviorLabel{k}, stateName(res.light.predState(k)), res.light.confidence(k), stateName(tlSt)), ...
    sprintf('v = %.1f -> %.1f m/s  |  a_cmd = %.2f m/s^2  |  StopLine = %.1fm  |  Lead = %s', ...
        res.ego.speed(k), res.control.targetSpeed(k), res.control.accelCmd(k), res.light.trueStopLineDist(k), leadGapStr)});
end

%% ========================================================================
%  3D US CITY BLOCK SCENE BUILDER & UPDATER
% ========================================================================

function s3 = build3DCityWorld(ax, parentPanel, cfg, lights, primaryIdx, simCfgInfo)
if nargin < 6 || ~isstruct(simCfgInfo)
    simCfgInfo = struct('cameraProfile', 'default_fcw', 'vehicleFidelity', 'kinematic', 'roadFriction', 0.90);
end
hold(ax, 'on');
axis(ax, 'equal');
axis(ax, 'vis3d');
set(ax, 'Projection', 'perspective', 'Box', 'off', ...
    'XTick', [], 'YTick', [], 'ZTick', [], ...
    'XColor', 'none', 'YColor', 'none', 'ZColor', 'none');
camva(ax, 42);
cleanAxesUI(ax);

% Sky tint matching weather preset
w = cfg.weather;
if w.rainIntensity > 0
    skyCol = [0.48 0.54 0.61];
elseif w.fogDensity > 0.35
    skyCol = [0.74 0.78 0.82];
elseif w.glareIntensity > 0.35
    skyCol = [0.78 0.83 0.91];
else
    skyCol = [0.64 0.79 0.93];
end
set(ax, 'Color', skyCol);

% Extended asphalt/ground apron so chase camera never sees bottom edge gap
patch(ax, [-165 110 110 -165], [-75 -75 75 75], [-0.06 -0.06 -0.06 -0.06], [0.24 0.26 0.29], 'EdgeColor', 'none');
patch(ax, [-165 110 110 -165], [-6.2 -6.2 6.2 6.2], [-0.04 -0.04 -0.04 -0.04], [0.30 0.32 0.35], 'EdgeColor', 'none');

% Ground plane textured with sim3d_USCityBlock.jpg
if isfile(cfg.usCityMap.imagePath)
    mapImg = imread(cfg.usCityMap.imagePath);
    R = cfg.usCityMap.spatialRef;
    [Xg, Yg] = meshgrid([R.XWorldLimits(1), R.XWorldLimits(2)], ...
                        [R.YWorldLimits(1), R.YWorldLimits(2)]);
    surface(ax, Xg, Yg, zeros(2) - 0.02, mapImg, ...
        'FaceColor', 'texturemap', 'EdgeColor', 'none', 'FaceLighting', 'none');
else
    patch(ax, [-130 90 90 -130], [-60 -60 60 60], [-0.02 -0.02 -0.02 -0.02], [0.22 0.24 0.27]);
end

% Crisp 3D road markings: stop line + crosswalk stripes + lane dashes
sl = lights(primaryIdx).stopLinePos;
patch(ax, [sl(1)-0.35, sl(1)+0.35, sl(1)+0.35, sl(1)-0.35], ...
    [-3.65, -3.65, -0.15, -0.15], [0.02 0.02 0.02 0.02], [0.96 0.96 0.94], 'EdgeColor', 'none');
for yCW = -5.5:1.5:5.5
    patch(ax, [-29.8, -27.2, -27.2, -29.8], [yCW-0.45, yCW-0.45, yCW+0.45, yCW+0.45], ...
        [0.015 0.015 0.015 0.015], [0.92 0.92 0.90], 'EdgeColor', 'none');
end
for xDash = -110:8:-36
    patch(ax, [xDash, xDash+3.5, xDash+3.5, xDash], [-0.1, -0.1, 0.1, 0.1], ...
        [0.015 0.015 0.015 0.015], [0.95 0.80 0.20], 'EdgeColor', 'none');
end

% 3D City Buildings (aligned with US City Block footprints)
bldgs = getUSCityBuildings();
for i = 1:numel(bldgs)
    b = bldgs(i);
    c = b.color / 255;
    drawBox3D(ax, b.xmin, b.xmax, b.ymin, b.ymax, 0, b.height, c, [0.22 0.24 0.28]);
    % Rooftop mechanical cap + architectural accent strip
    drawBox3D(ax, b.xmin-0.3, b.xmax+0.3, b.ymin-0.3, b.ymax+0.3, b.height, b.height+0.7, 0.65*c, 'none');
    for zWin = 3.5:4.0:(b.height - 2.0)
        drawBox3D(ax, b.xmin-0.06, b.xmax+0.06, b.ymin-0.06, b.ymax+0.06, zWin, zWin+1.2, ...
            [0.32 0.42 0.54], 'none');
    end
end

% 3D Roadside Trees (Trunks + Multi-Lobe Foliage Canopies)
[sx, sy, sz] = sphere(12);
[cx, cy, cz] = cylinder(1.0, 12);
for i = 1:numel(cfg.trees)
    tr = cfg.trees(i);
    p = tr.position;
    surface(ax, p(1) + tr.trunkRadius*cx, p(2) + tr.trunkRadius*cy, ...
        p(3) + tr.trunkHeight*cz, 'FaceColor', [0.36 0.24 0.14], 'EdgeColor', 'none');
    blobs = TreeOccluder.getCanopySubSpheres(tr);
    for b = 1:size(blobs, 1)
        bc = blobs(b, 1:3);
        br = blobs(b, 4);
        leafCol = [0.16 0.46 0.18] + 0.05 * (mod(b, 3) - 1);
        surface(ax, bc(1) + br*sx, bc(2) + br*sy, bc(3) + br*sz, ...
            'FaceColor', leafCol, 'EdgeColor', 'none', ...
            'FaceAlpha', min(0.95, max(0.65, tr.opacity)));
    end
end

% 3D Traffic Light Rigs (Poles, Gantries, Housings, Glowing Bulbs)
tlHandles = cell(numel(lights), 1);
for i = 1:numel(lights)
    tlHandles{i} = build3DTrafficLight(ax, lights(i), sx, sy, sz, cx, cy, cz);
end

% 3D Vehicles (Ego Muscle Car + Lead Sedan)
egoCar = build3DCar(ax, [0.14 0.48 0.95], true);
leadCar = build3DCar(ax, [0.70 0.73 0.78], false);
set(leadCar.root, 'Visible', 'off');

% 3D LiDAR Scan Rings, Sweeping Beam & Point Cloud
lidarVis = buildLidarVisuals(ax, bldgs, cfg.trees, lights);

% Subtle 3D Weather Particles / Rain Streaks / Haze / Sun Glare
weatherVis = buildWeatherVisuals(ax, w);

% 3D Sensor Fusion Perception Rays
hLightRay = plot3(ax, [nan nan], [nan nan], [nan nan], '-', 'Color', [1 0.2 0.2], 'LineWidth', 2.4);
hLeadRay  = plot3(ax, [nan nan], [nan nan], [nan nan], '--', 'Color', [0.1 0.95 0.95], 'LineWidth', 2.0);

% Scene Lighting
light(ax, 'Position', [-40, -60, 80], 'Style', 'infinite', 'Color', [1.0 0.98 0.94]);
light(ax, 'Position', [40, 60, 50], 'Style', 'infinite', 'Color', [0.45 0.50 0.58]);
lighting(ax, 'gouraud');
material(ax, 'dull');

xlim(ax, [-160, 105]);
ylim(ax, [-65, 65]);
zlim(ax, [-0.5, 30]);
hold(ax, 'off');

% Screen-space overlay title & HUD inside panel3D so trees/vehicles never occlude them
axHud = axes('Parent', parentPanel, 'Units', 'normalized', 'Position', [0, 0, 1, 1], ...
    'Color', 'none', 'Visible', 'off', 'HitTest', 'off', 'PickableParts', 'none', ...
    'XLim', [0 1], 'YLim', [0 1]);
cleanAxesUI(axHud);
text(axHud, 0.50, 0.985, '3D US City Block Closed-Loop Simulation (Buildings, Trees, Lights, LiDAR & Weather)', ...
    'VerticalAlignment', 'top', 'HorizontalAlignment', 'center', ...
    'Color', [0.95 0.97 0.99], 'FontSize', 10, 'FontWeight', 'bold', ...
    'BackgroundColor', [0.06 0.08 0.12], 'Margin', 4, 'Interpreter', 'none');
hHud3D = text(axHud, 0.018, 0.022, '', 'VerticalAlignment', 'bottom', 'HorizontalAlignment', 'left', ...
    'Color', 'w', 'FontSize', 9.5, 'FontWeight', 'bold', 'BackgroundColor', [0.06 0.08 0.12], ...
    'Margin', 5, 'Interpreter', 'none');

s3 = struct('ax', ax, 'tlHandles', {tlHandles}, 'egoCar', egoCar, 'leadCar', leadCar, ...
    'lidarVis', lidarVis, 'weatherVis', weatherVis, 'weather', w, ...
    'simCfgInfo', simCfgInfo, ...
    'hLightRay', hLightRay, 'hLeadRay', hLeadRay, 'hHud3D', hHud3D);
end

function update3DCityWorld(s3, egoPose, leadVehicles, lights, primaryIdx, predLightState, fusedLightDist, fusedLeadDist, stepIdx, behLabel)
if nargin < 9 || isempty(stepIdx)
    stepIdx = 1;
end
if nargin < 10 || isempty(behLabel)
    behLabel = '';
end

% Update Ego car transform & brake lights
egoTform = makehgtform('translate', [egoPose.x, egoPose.y, 0], ...
    'zrotate', deg2rad(egoPose.yawDeg));
set(s3.egoCar.root, 'Matrix', egoTform);
egoBraking = (egoPose.accel < -0.4) || (egoPose.speed < 0.6);
setBrakeLightColor(s3.egoCar, egoBraking);

% Update Lead car transform & brake lights
hasLead = ~isempty(leadVehicles);
if hasLead
    lv = leadVehicles(1);
    set(s3.leadCar.root, 'Visible', 'on', 'Matrix', ...
        makehgtform('translate', [lv.position(1), lv.position(2), 0], ...
        'zrotate', deg2rad(lv.yawDeg)));
    setBrakeLightColor(s3.leadCar, lv.isBraking || lv.speed < 0.6);
else
    set(s3.leadCar.root, 'Visible', 'off');
end

% Update all 3D traffic light bulbs
for i = 1:numel(lights)
    update3DTrafficLightBulbs(s3.tlHandles{i}, lights(i).state);
end

% Update 3D LiDAR scan rings, sweep ray & 3D point cloud
updateLidarVisuals(s3.lidarVis, egoTform, egoPose, leadVehicles, s3.weather, stepIdx);

% Update 3D weather particles / haze / sun glare
updateWeatherVisuals(s3.weatherVis, egoTform, stepIdx);

% Update 3D perception ray from Ego roof LiDAR/camera to primary traffic light
cYaw = cosd(egoPose.yawDeg);
sYaw = sind(egoPose.yawDeg);
sensorOrigin = [egoPose.x + 0.6*cYaw, egoPose.y + 0.6*sYaw, 1.85];
pLightPos = lights(primaryIdx).position;
rayCol = stateColor(predLightState);
if predLightState == 0
    rayCol = [0.7 0.7 0.7];
end
set(s3.hLightRay, 'XData', [sensorOrigin(1), pLightPos(1)], ...
    'YData', [sensorOrigin(2), pLightPos(2)], ...
    'ZData', [sensorOrigin(3), pLightPos(3)], 'Color', rayCol);

if hasLead && isfinite(fusedLeadDist) && fusedLeadDist < 100
    lv = leadVehicles(1);
    set(s3.hLeadRay, 'Visible', 'on', ...
        'XData', [sensorOrigin(1), lv.position(1)], ...
        'YData', [sensorOrigin(2), lv.position(2)], ...
        'ZData', [sensorOrigin(3), 1.0]);
else
    set(s3.hLeadRay, 'Visible', 'off');
end

% Screen-space HUD label (bottom-left of 3D panel, never occluded by trees/vehicles)
leadTxt = '';
if hasLead && isfinite(fusedLeadDist) && fusedLeadDist < 100
    leadTxt = sprintf(' | Lead %.1fm', fusedLeadDist);
end
behTxt = '';
if ~isempty(behLabel)
    behTxt = sprintf(' | %s', char(behLabel));
end
hudLine1 = sprintf('EGO %.1f m/s | Light %.1fm%s%s', egoPose.speed, fusedLightDist, leadTxt, behTxt);
if ~isempty(s3.weatherVis.tag)
    hudLine1 = [hudLine1, ' | ', s3.weatherVis.tag];
end
hudLine2 = sprintf('Cam: %s | Plant: %s (mu=%.2f)', ...
    s3.simCfgInfo.cameraProfile, s3.simCfgInfo.vehicleFidelity, s3.simCfgInfo.roadFriction);
set(s3.hHud3D, 'String', {hudLine1, hudLine2});

% Smooth 3D Chase Camera behind ego vehicle
camPos = [egoPose.x - 16.5*cYaw - 2.2*sYaw, egoPose.y - 16.5*sYaw + 2.2*cYaw, 5.8];
camTgt = [egoPose.x + 26.0*cYaw, egoPose.y + 26.0*sYaw, 2.3];
campos(s3.ax, camPos);
camtarget(s3.ax, camTgt);
camup(s3.ax, [0 0 1]);
end

function lv = buildLidarVisuals(ax, bldgs, trees, lights)
ringRoot = hgtransform('Parent', ax);
th = linspace(0, 2*pi, 61);
plot3(ringRoot, 12.0 * cos(th), 12.0 * sin(th), 0.08 * ones(size(th)), ...
    '--', 'Color', [0.15 0.90 0.98], 'LineWidth', 1.2);
plot3(ringRoot, 24.0 * cos(th), 24.0 * sin(th), 0.08 * ones(size(th)), ...
    ':', 'Color', [0.20 0.80 0.95], 'LineWidth', 1.3);

% Subtle 4-quadrant range ticks on outer scan ring
for ang = [0, 90, 180, 270]
    plot3(ringRoot, [22.2*cosd(ang), 24.5*cosd(ang)], ...
        [22.2*sind(ang), 24.5*sind(ang)], [0.08, 0.08], ...
        '-', 'Color', [0.20 0.92 1.0], 'LineWidth', 1.3);
end

hSweep = plot3(ringRoot, [0.2, 24.0], [0, 0], [1.70, 0.12], '-', ...
    'Color', [0.20 1.0 0.95], 'LineWidth', 1.5);

staticPts = buildStaticLidarSamples(bldgs, trees, lights);
hCloud = scatter3(ax, nan, nan, nan, 22, [0.10 0.95 0.98], 'filled', ...
    'MarkerFaceAlpha', 0.85);

% Local point template on a lead vehicle (rear + roof + side outline)
[ry, rz] = meshgrid([-0.8, -0.3, 0.3, 0.8], [0.45, 0.85, 1.25]);
leadRear = [-2.35 * ones(numel(ry), 1), ry(:), rz(:)];
leadSide = [-1.4, -0.9, 0.65; -0.4, -0.9, 0.65; 0.6, -0.9, 0.65; ...
            -1.4,  0.9, 0.65; -0.4,  0.9, 0.65; 0.6,  0.9, 0.65; ...
             0.0,  0.0, 1.42];
leadTemplate = [leadRear; leadSide];

lv = struct('ringRoot', ringRoot, 'hSweep', hSweep, 'hCloud', hCloud, ...
    'staticPts', staticPts, 'leadTemplate', leadTemplate);
end

function updateLidarVisuals(lv, egoTform, egoPose, leadVehicles, weather, stepIdx)
set(lv.ringRoot, 'Matrix', egoTform);
angDeg = mod((stepIdx - 1) * 37, 360);
set(lv.hSweep, 'XData', [0.2, 24.0 * cosd(angDeg)], ...
    'YData', [0, 24.0 * sind(angDeg)], 'ZData', [1.70, 0.12]);

maxRange = 55.0 * (1.0 - 0.35 * weather.fogDensity);
pts = lv.staticPts;
dx = pts(:, 1) - egoPose.x;
dy = pts(:, 2) - egoPose.y;
d2 = dx.^2 + dy.^2;
mask = d2 <= maxRange^2;
visPts = pts(mask, :);
visD2 = d2(mask);

isLeadPt = false(size(visPts, 1), 1);
if ~isempty(leadVehicles)
    lveh = leadVehicles(1);
    cL = cosd(lveh.yawDeg);
    sL = sind(lveh.yawDeg);
    tpl = lv.leadTemplate;
    lPts = [lveh.position(1) + tpl(:,1)*cL - tpl(:,2)*sL, ...
            lveh.position(2) + tpl(:,1)*sL + tpl(:,2)*cL, ...
            tpl(:, 3)];
    ld2 = (lPts(:,1) - egoPose.x).^2 + (lPts(:,2) - egoPose.y).^2;
    keepL = ld2 <= (maxRange + 15)^2;
    visPts = [visPts; lPts(keepL, :)];
    visD2 = [visD2; ld2(keepL)];
    isLeadPt = [isLeadPt; true(sum(keepL), 1)];
end

if isempty(visPts)
    set(lv.hCloud, 'XData', nan, 'YData', nan, 'ZData', nan, 'CData', [0.10 0.95 0.98]);
    return;
end

cols = repmat([0.10, 0.92, 0.98], size(visPts, 1), 1);
highMask = visPts(:, 3) > 3.2;
cols(highMask, :) = repmat([0.25, 1.00, 0.65], sum(highMask), 1);
closeMask = (visD2 < 16.0^2) | isLeadPt;
cols(closeMask, :) = repmat([1.00, 0.72, 0.18], sum(closeMask), 1);

set(lv.hCloud, 'XData', visPts(:, 1), 'YData', visPts(:, 2), ...
    'ZData', visPts(:, 3), 'CData', cols);
end

function pts = buildStaticLidarSamples(bldgs, trees, lights)
chunks = cell(3 + numel(trees) + numel(lights), 1);
idx = 0;

% Building facade return points facing the avenue
bPts = zeros(0, 3);
for i = 1:numel(bldgs)
    b = bldgs(i);
    xs = (b.xmin:5.0:b.xmax)';
    zs = [1.4, 3.2, 5.2];
    if abs(b.ymin) < abs(b.ymax)
        yFace = b.ymin;
    else
        yFace = b.ymax;
    end
    [gx, gz] = meshgrid(xs, zs);
    bPts = [bPts; gx(:), yFace * ones(numel(gx), 1), gz(:)]; %#ok<AGROW>
end
idx = idx + 1;
chunks{idx} = bPts;

% Road curb points
cx = (-104:4.5:48)';
curbPts = [cx, -5.8 * ones(numel(cx), 1), 0.14 * ones(numel(cx), 1); ...
           cx,  5.8 * ones(numel(cx), 1), 0.14 * ones(numel(cx), 1)];
idx = idx + 1;
chunks{idx} = curbPts;

% Tree trunks & foliage canopy sample points
for i = 1:numel(trees)
    tr = trees(i);
    p = tr.position;
    zt = (0.5:0.7:tr.trunkHeight)';
    tPts = [p(1) * ones(numel(zt), 1), p(2) * ones(numel(zt), 1), zt];
    blobs = TreeOccluder.getCanopySubSpheres(tr);
    cPts = zeros(size(blobs, 1) * 4, 3);
    dirs = [1 0 0; -1 0 0; 0 1 0; 0 -1 0];
    row = 0;
    for b = 1:size(blobs, 1)
        bc = blobs(b, 1:3);
        br = blobs(b, 4);
        for d = 1:4
            row = row + 1;
            cPts(row, :) = bc + br * dirs(d, :);
        end
    end
    idx = idx + 1;
    chunks{idx} = [tPts; cPts];
end

% Traffic light poles & housings
for i = 1:numel(lights)
    tl = lights(i);
    pb = tl.poleBasePos;
    zp = (0.6:0.9:tl.position(3))';
    pPts = [pb(1) * ones(numel(zp), 1), pb(2) * ones(numel(zp), 1), zp];
    [fwd, lft, up] = TrafficLightRig.getAxes(tl.yawDeg);
    [gw, gh] = meshgrid([-0.2, 0.2], [-0.35, 0.0, 0.35]);
    hPts = tl.position - 0.5 * tl.housingSize(1) * fwd + gw(:) * lft + gh(:) * up;
    idx = idx + 1;
    chunks{idx} = [pPts; hPts];
end

pts = vertcat(chunks{1:idx});
end

function wv = buildWeatherVisuals(ax, w)
root = hgtransform('Parent', ax);
wv = struct('root', root, 'mode', 'clear', 'tag', '', ...
    'hRain', [], 'rainX', [], 'rainY', [], 'rainZ0', []);

if w.rainIntensity > 0.1
    wv.mode = 'rain';
    wv.tag = sprintf('RAIN %.2f', w.rainIntensity);
    nDrops = 75;
    rs = RandStream('mt19937ar', 'Seed', 901);
    wv.rainX = -8.0 + 46.0 * rand(rs, 1, nDrops);
    wv.rainY = -13.0 + 26.0 * rand(rs, 1, nDrops);
    wv.rainZ0 = 0.5 + 12.0 * rand(rs, 1, nDrops);
    [rx, ry, rz] = packRainSegments(wv.rainX, wv.rainY, wv.rainZ0);
    wv.hRain = plot3(root, rx, ry, rz, '-', 'Color', [0.74 0.85 0.96], 'LineWidth', 1.0);
elseif w.fogDensity > 0.35
    wv.mode = 'fog';
    wv.tag = sprintf('FOG %.2f', w.fogDensity);
    fogAlpha1 = min(0.18, 0.24 * w.fogDensity);
    fogAlpha2 = min(0.24, 0.32 * w.fogDensity);
    patch(root, [22 22 22 22], [-22 22 22 -22], [0 0 13 13], [0.80 0.84 0.88], ...
        'FaceAlpha', fogAlpha1, 'EdgeColor', 'none');
    patch(root, [38 38 38 38], [-28 28 28 -28], [0 0 15 15], [0.82 0.86 0.90], ...
        'FaceAlpha', fogAlpha2, 'EdgeColor', 'none');
elseif w.glareIntensity > 0.35
    wv.mode = 'glare';
    wv.tag = sprintf('SUN GLARE %.2f', w.glareIntensity);
    scatter3(root, 64.0, -3.5, 9.2, 420, [1.0 0.94 0.72], 'filled', 'MarkerFaceAlpha', 0.45);
    scatter3(root, 64.0, -3.5, 9.2, 160, [1.0 0.98 0.88], 'filled', 'MarkerFaceAlpha', 0.80);
    patch(root, [6.0 64.0 64.0], [-1.0 -10.0 3.0], [2.2 10.5 8.0], [1.0 0.92 0.65], ...
        'FaceAlpha', 0.11, 'EdgeColor', 'none');
end
end

function updateWeatherVisuals(wv, egoTform, stepIdx)
set(wv.root, 'Matrix', egoTform);
if strcmp(wv.mode, 'rain') && ~isempty(wv.hRain) && isvalid(wv.hRain)
    zNow = mod(wv.rainZ0 - (stepIdx - 1) * 1.15, 12.0) + 0.4;
    [rx, ry, rz] = packRainSegments(wv.rainX, wv.rainY, zNow);
    set(wv.hRain, 'XData', rx, 'YData', ry, 'ZData', rz);
end
end

function [rx, ry, rz] = packRainSegments(x0, y0, z0)
n = numel(x0);
rx = nan(3, n);
ry = nan(3, n);
rz = nan(3, n);
rx(1, :) = x0;
rx(2, :) = x0 - 0.35;
ry(1, :) = y0;
ry(2, :) = y0 - 0.08;
rz(1, :) = z0;
rz(2, :) = z0 - 1.55;
rx = rx(:)';
ry = ry(:)';
rz = rz(:)';
end

function tlH = build3DTrafficLight(ax, tl, sx, sy, sz, cx, cy, cz)
pb = tl.poleBasePos;
pos = tl.position;
poleCol = [0.22 0.24 0.27];

if strcmp(tl.mountType, 'pole_vertical')
    zTop = pos(3) - 0.5*tl.housingSize(3);
    surface(ax, pb(1) + tl.poleRadius*cx, pb(2) + tl.poleRadius*cy, zTop*cz, ...
        'FaceColor', poleCol, 'EdgeColor', 'none');
else
    armZ = pos(3) + 0.5*tl.housingSize(3) + 0.35;
    surface(ax, pb(1) + tl.poleRadius*cx, pb(2) + tl.poleRadius*cy, (armZ + 0.15)*cz, ...
        'FaceColor', poleCol, 'EdgeColor', 'none');
    plot3(ax, [pb(1), pos(1)], [pb(2), pos(2)], [armZ, armZ], '-', 'Color', poleCol, 'LineWidth', 5);
    plot3(ax, [pos(1), pos(1)], [pos(2), pos(2)], [pos(3)+0.5*tl.housingSize(3), armZ], ...
        '-', 'Color', poleCol, 'LineWidth', 3);
end

% Oriented housing box
[fwd, left, up] = TrafficLightRig.getAxes(tl.yawDeg);
hs = tl.housingSize;
localCorners = [ ...
    -0.5*hs(1), -0.5*hs(2), -0.5*hs(3); ...
     0.5*hs(1), -0.5*hs(2), -0.5*hs(3); ...
     0.5*hs(1),  0.5*hs(2), -0.5*hs(3); ...
    -0.5*hs(1),  0.5*hs(2), -0.5*hs(3); ...
    -0.5*hs(1), -0.5*hs(2),  0.5*hs(3); ...
     0.5*hs(1), -0.5*hs(2),  0.5*hs(3); ...
     0.5*hs(1),  0.5*hs(2),  0.5*hs(3); ...
    -0.5*hs(1),  0.5*hs(2),  0.5*hs(3)];
V = repmat(pos, 8, 1) + localCorners(:,1)*fwd + localCorners(:,2)*left + localCorners(:,3)*up;
F = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
patch('Parent', ax, 'Vertices', V, 'Faces', F, 'FaceColor', [0.10 0.11 0.13], 'EdgeColor', [0.04 0.04 0.05]);

% 3 glowing 3D bulb spheres [Red; Yellow; Green]
centers = TrafficLightRig.getBulbWorldCenters(tl);
rB = tl.bulbRadius * 1.15;
bulbs = gobjects(3, 1);
for b = 1:3
    bulbs(b) = surface(ax, centers(b,1) + rB*sx, centers(b,2) + rB*sy, centers(b,3) + rB*sz, ...
        'FaceColor', [0.2 0.2 0.2], 'EdgeColor', 'none', 'FaceLighting', 'none');
end
update3DTrafficLightBulbs(struct('bulbs', bulbs), tl.state);
tlH = struct('bulbs', bulbs);
end

function update3DTrafficLightBulbs(tlH, st)
% st: 1=Green (bulb 3), 2=Yellow (bulb 2), 3=Red (bulb 1)
litCols = [1.00 0.12 0.12; 1.00 0.82 0.05; 0.10 1.00 0.28];
dimCols = [0.22 0.06 0.06; 0.22 0.18 0.05; 0.06 0.22 0.08];
activeIdx = 1;
if st == 2, activeIdx = 2;
elseif st == 1, activeIdx = 3;
end
for b = 1:3
    if b == activeIdx
        set(tlH.bulbs(b), 'FaceColor', litCols(b, :));
    else
        set(tlH.bulbs(b), 'FaceColor', dimCols(b, :));
    end
end
end

function car = build3DCar(ax, bodyCol, isEgo)
root = hgtransform('Parent', ax);

% Lower chassis (-2.35..2.35 in X, -0.9..0.9 in Y, 0.22..0.88 in Z)
drawBox3D(root, -2.35, 2.35, -0.90, 0.90, 0.24, 0.86, bodyCol, [0.12 0.14 0.18]);
% Upper cabin (-1.15..0.85 in X, -0.78..0.78 in Y, 0.86..1.42 in Z)
drawBox3D(root, -1.15, 0.85, -0.78, 0.78, 0.86, 1.42, 0.88*bodyCol, [0.12 0.14 0.18]);
% Front & rear windshields
drawBox3D(root, 0.78, 0.92, -0.70, 0.70, 0.90, 1.36, [0.14 0.22 0.30], 'none');
drawBox3D(root, -1.20, -1.10, -0.70, 0.70, 0.90, 1.36, [0.14 0.22 0.30], 'none');

% 4 Wheels
[wx, wy, wz] = cylinder(0.34, 14);
wheelPos = [-1.42, -0.88; -1.42, 0.88; 1.42, -0.88; 1.42, 0.88];
for w = 1:4
    surface(root, wheelPos(w,1) + wx, wheelPos(w,2) + (wz - 0.5)*0.24, 0.34 + wy, ...
        'FaceColor', [0.09 0.09 0.11], 'EdgeColor', 'none');
end

% Headlights
drawBox3D(root, 2.32, 2.38, -0.75, -0.45, 0.52, 0.68, [1.0 0.96 0.72], 'none');
drawBox3D(root, 2.32, 2.38,  0.45,  0.75, 0.52, 0.68, [1.0 0.96 0.72], 'none');

% Taillights / Brake lights
tlL = drawBox3D(root, -2.38, -2.32, -0.76, -0.44, 0.54, 0.70, [0.55 0.06 0.06], 'none');
tlR = drawBox3D(root, -2.38, -2.32,  0.44,  0.76, 0.54, 0.70, [0.55 0.06 0.06], 'none');

% Roof LiDAR sensor + forward camera pod on Ego vehicle
if isEgo
    [lx, ly, lz] = cylinder(0.16, 14);
    surface(root, 0.2 + lx, ly, 1.42 + 0.36*lz, 'FaceColor', [0.16 0.18 0.22], 'EdgeColor', 'none');
    surface(root, 0.2 + 1.05*lx, 1.05*ly, 1.66 + 0.08*lz, 'FaceColor', [0.10 0.85 0.95], ...
        'EdgeColor', 'none', 'FaceLighting', 'none');
end

car = struct('root', root, 'brakeLights', [tlL, tlR]);
end

function setBrakeLightColor(car, isBraking)
if isBraking
    c = [1.00 0.12 0.10];
else
    c = [0.45 0.05 0.05];
end
set(car.brakeLights, 'FaceColor', c);
end

function bldgs = getUSCityBuildings()
specs = [ ...
    -97, -69,  12,  40, 18, 128, 132, 138; ...
    -61, -34,  12,  40, 22, 112, 118, 126; ...
     -9,  20,  12,  40, 16, 134, 128, 120; ...
    -97, -69, -35, -12, 17, 122, 126, 132; ...
    -61, -34, -35, -12, 24, 108, 114, 122; ...
     -8,  22, -45, -12, 19, 140, 135, 130; ...
     26,  60,  12,  42, 20, 116, 122, 130; ...
     26,  60, -45, -12, 21, 124, 120, 118 ...
];
n = size(specs, 1);
bldgs = repmat(struct('xmin',0,'xmax',0,'ymin',0,'ymax',0,'height',0,'color',[120 120 120]), n, 1);
for i = 1:n
    bldgs(i).xmin = specs(i,1);
    bldgs(i).xmax = specs(i,2);
    bldgs(i).ymin = specs(i,3);
    bldgs(i).ymax = specs(i,4);
    bldgs(i).height = specs(i,5);
    bldgs(i).color = specs(i,6:8);
end
end

function h = drawBox3D(parent, x0, x1, y0, y1, z0, z1, faceCol, edgeCol)
V = [x0 y0 z0; x1 y0 z0; x1 y1 z0; x0 y1 z0; ...
     x0 y0 z1; x1 y0 z1; x1 y1 z1; x0 y1 z1];
F = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
h = patch('Parent', parent, 'Vertices', V, 'Faces', F, ...
    'FaceColor', faceCol, 'EdgeColor', edgeCol);
end

%% ========================================================================
%  SHARED HELPERS
% ========================================================================

function val = getOpt(s, field, defaultVal)
if isstruct(s) && isfield(s, field) && ~isempty(s.(field))
    val = s.(field);
else
    val = defaultVal;
end
end

function idx = findPrimaryLight(lights)
idx = 1;
if isfield(lights, 'isPrimaryForEgo')
    f = find(arrayfun(@(l) logical(l.isPrimaryForEgo), lights), 1, 'first');
    if ~isempty(f), idx = f; end
end
end

function lights = setLightsAtState(lights, primaryState)
for i = 1:numel(lights)
    if isfield(lights(i), 'isPrimaryForEgo') && lights(i).isPrimaryForEgo
        lights(i).state = double(primaryState);
    elseif abs(lights(i).yawDeg) > 45
        if primaryState == 3
            lights(i).state = 1;
        else
            lights(i).state = 3;
        end
    else
        lights(i).state = double(primaryState);
    end
end
end

function pose = buildEgoPoseAtStep(res, k)
pose = struct('x', res.ego.x(k), 'y', res.ego.y(k), 'z', res.ego.z(k), ...
    'yawDeg', res.ego.yawDeg(k), 'speed', res.ego.speed(k), 'accel', res.ego.accel(k));
end

function leads = buildLeadAtStep(res, k)
if res.lead.trueDetected(k)
    p = res.lead.truePose(k, :);
    leads = struct('actorID', 2, 'position', [p(1), p(2), 0], ...
        'yawDeg', p(3), 'speed', res.lead.trueSpeed(k), ...
        'isBraking', res.lead.trueSpeed(k) < 2.0);
else
    leads = struct([]);
end
end

function y = clampPlot(v)
y = double(v);
y(~isfinite(y) | y > 120) = nan;
end

function c = stateColor(st)
switch int32(st)
    case 1, c = [0.10 0.78 0.25];
    case 2, c = [0.95 0.72 0.05];
    case 3, c = [0.92 0.16 0.16];
    otherwise, c = [0.55 0.55 0.58];
end
end

function s = stateName(st)
switch int32(st)
    case 1, s = 'GREEN';
    case 2, s = 'YELLOW';
    case 3, s = 'RED';
    otherwise, s = 'UNKNOWN';
end
end

function str = buildBannerTitle(presetName, t, tlState, behLabel, spd, simCfgInfo)
if nargin < 6 || ~isstruct(simCfgInfo)
    simCfgInfo = struct('cameraProfile', 'default_fcw', 'vehicleFidelity', 'kinematic', 'roadFriction', 0.90);
end
str = sprintf('TLN 3D Demo [%s | Cam: %s | Plant: %s (mu=%.2f)]  |  t = %.2fs  |  Signal: %s  |  Stateflow: %s  |  Speed: %.1f m/s', ...
    strrep(char(presetName), '_', ' '), simCfgInfo.cameraProfile, simCfgInfo.vehicleFidelity, ...
    simCfgInfo.roadFriction, t, stateName(tlState), char(behLabel), spd);
end

function updateSplashProgress(dashFig, hProgTxt, hProgFill, k, nSteps, elapsed)
if ~isvalid(dashFig) || ~isvalid(hProgTxt) || ~isvalid(hProgFill)
    return;
end
frac = max(0.01, min(1.0, double(k) / max(1.0, double(nSteps))));
pct = 100.0 * frac;
etaStr = '';
if k >= 5 && k < nSteps && elapsed > 0.2
    etaSec = elapsed * (nSteps - k) / k;
    etaStr = sprintf(' | ETA: ~%.0fs', etaSec);
end
set(hProgFill, 'Position', [0.22, 0.37, 0.56 * frac, 0.045]);
set(hProgTxt, 'String', sprintf('Simulating step %d/%d (%.0f%%) | Elapsed: %.1fs%s', ...
    k, nSteps, pct, elapsed, etaStr));
drawnow limitrate;
end

function res = tryLoadCachedResult(projectRoot, presetName, maxDuration, cameraProfile, vehicleFidelity, roadFrictionOpt)
res = [];
if ~strcmp(cameraProfile, 'default_fcw') || ~strcmp(vehicleFidelity, 'kinematic') || ~isempty(roadFrictionOpt)
    return;
end
matPath = fullfile(projectRoot, 'results', 'benchmark_results.mat');
if ~isfile(matPath)
    return;
end
try
    data = load(matPath, 'scenarioResults');
    if ~isfield(data, 'scenarioResults') || ~iscell(data.scenarioResults)
        return;
    end
    targetPreset = char(presetName);
    matched = [];
    for i = 1:numel(data.scenarioResults)
        cand = data.scenarioResults{i};
        if isstruct(cand) && isfield(cand, 'presetName') && strcmpi(char(cand.presetName), targetPreset)
            matched = cand;
            break;
        end
    end
    if isempty(matched) || ~isfield(matched, 'time') || ~isfield(matched, 'ego') || ...
            ~isfield(matched, 'light') || ~isfield(matched, 'lead') || ~isfield(matched, 'control')
        return;
    end

    origSteps = matched.numSteps;
    if ~isfield(matched, 'config') || ~isstruct(matched.config)
        matched.config = struct('cameraProfile', 'default_fcw', ...
            'vehicleFidelity', 'kinematic', 'roadFriction', 0.90);
    end

    if isfield(matched, 'dt') && matched.dt > 0
        dt = matched.dt;
    elseif numel(matched.time) >= 2
        dt = matched.time(2) - matched.time(1);
    else
        dt = 0.05;
    end

    if isfinite(maxDuration) && maxDuration > 0 && maxDuration < matched.time(end)
        nKeep = min(origSteps, max(1, floor(maxDuration / dt + 1e-9) + 1));
        matched = sliceCachedResult(matched, nKeep, origSteps);
    end
    res = matched;
catch ME
    warning('runDemo:CacheLoadFailed', 'Falling back to live simulation (%s).', ME.message);
    res = [];
end
end

function res = sliceCachedResult(res, nKeep, origSteps)
res.numSteps = nKeep;
res.time = res.time(1:nKeep);
subStructs = {'ego', 'light', 'lead', 'control', 'safety', 'timeSeries'};
for s = 1:numel(subStructs)
    sn = subStructs{s};
    if isfield(res, sn) && isstruct(res.(sn))
        fns = fieldnames(res.(sn));
        for f = 1:numel(fns)
            val = res.(sn).(fns{f});
            if size(val, 1) == origSteps
                if ismatrix(val)
                    res.(sn).(fns{f}) = val(1:nKeep, :);
                end
            elseif numel(val) == origSteps && isvector(val)
                res.(sn).(fns{f}) = val(1:nKeep);
            end
        end
    end
end
end

function vis = normalizeVisibleOpt(val)
if islogical(val)
    if val
        vis = 'on';
    else
        vis = 'off';
    end
else
    s = lower(strtrim(char(string(val))));
    if ismember(s, {'off', '0', 'false', 'no'})
        vis = 'off';
    else
        vis = 'on';
    end
end
end

function mp4Path = transcodeAviToMp4(aviPath)
mp4Path = '';
if ispc
    [ffStatus, ~] = system('where ffmpeg >NUL 2>&1');
else
    [ffStatus, ~] = system('command -v ffmpeg >/dev/null 2>&1');
end
if ffStatus ~= 0
    warning('runDemo:MissingFFmpeg', 'ffmpeg not found on PATH; skipping MP4 transcode for %s.', aviPath);
    return;
end
[vDir, vBase, ~] = fileparts(aviPath);
outMp4 = fullfile(vDir, [vBase, '.mp4']);
cmd = sprintf('ffmpeg -y -loglevel error -i "%s" -c:v libx264 -pix_fmt yuv420p -vf "scale=trunc(iw/2)*2:trunc(ih/2)*2" -crf 18 "%s"', ...
    aviPath, outMp4);
[status, cmdOut] = system(cmd);
if status == 0 && isfile(outMp4)
    mp4Path = outMp4;
    fprintf('Transcoded MP4 video -> %s\n', mp4Path);
else
    warning('runDemo:FFmpegFailed', 'MP4 transcode failed (exit %d): %s', status, strtrim(cmdOut));
end
end

function cleanAxesUI(ax)
try
    disableDefaultInteractivity(ax);
catch
end
try
    if isprop(ax, 'Toolbar') && ~isempty(ax.Toolbar)
        ax.Toolbar.Visible = 'off';
    end
catch
end
end

function closeVideoSafe(vw)
try
    if ~isempty(vw)
        close(vw);
    end
catch
end
end
