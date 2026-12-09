function comp = runAdvancedComparison(options)
%RUNADVANCEDCOMPARISON Compare custom camera sensor profiles and vehicle dynamics fidelities.
%   comp = runAdvancedComparison(options) evaluates:
%     (a) Camera sensor profiles: 'default_fcw', 'ar0233_automotive',
%         'wide_fov_urban', and 'long_range_tele' (standalone optical &
%         synthetic detection metrics, plus closed-loop on cameraPreset when
%         Automated Driving Toolbox is available).
%     (b) Vehicle dynamics fidelities: 'kinematic', 'lagged_aero',
%         'dynamic_bicycle' dry (mu=0.90), and 'dynamic_bicycle' wet
%         (mu=0.62) via a fast EgoVehiclePlant braking/cornering/coast-down
%         benchmark, plus closed-loop on dynamicsPreset when Automated Driving
%         Toolbox is available.
%
%   Saves:
%     results/fig4_advanced_comparison.png
%     results/advanced_comparison.json
%
%   Optional options fields:
%     cameraPreset    - 'weather_fog' (default) or 'baseline'
%     dynamicsPreset  - 'lead_vehicle_red' (default) or 'baseline'
%     maxDuration     - Max closed-loop duration in seconds (default 14.0)
%     resultsDir      - Output directory (default <projectRoot>/results)
%     saveArtifacts   - true (default) to save PNG and JSON
%     runClosedLoop   - Override auto-detection of Automated_Driving_Toolbox

if nargin < 1 || isempty(options)
    options = struct();
end

projectRoot = resolveProjectRoot();
ensureProjectPaths(projectRoot);

resultsDir = char(string(getOpt(options, 'resultsDir', fullfile(projectRoot, 'results'))));
saveArtifacts = logical(getOpt(options, 'saveArtifacts', true));
hasDesktopUI = logical(desktop('-inuse'));
savePlot = logical(getOpt(options, 'savePlot', saveArtifacts && hasDesktopUI));
cameraPreset = char(string(getOpt(options, 'cameraPreset', 'weather_fog')));
dynamicsPreset = char(string(getOpt(options, 'dynamicsPreset', 'lead_vehicle_red')));
maxDuration = double(getOpt(options, 'maxDuration', 14.0));

hasDrivingToolbox = logical(license('test', 'Automated_Driving_Toolbox')) && ...
    (exist('drivingScenario', 'file') == 2);
runClosedLoop = logical(getOpt(options, 'runClosedLoop', hasDrivingToolbox));

cameraProfiles = {'default_fcw', 'ar0233_automotive', 'wide_fov_urban', 'long_range_tele'};
cameraLabels = {'Default FCW', 'AR0233 HDR', 'Wide FOV Urban', 'Long-Range Tele'};

% -------------------------------------------------------------------------
% (a) Camera Sensor Profile Comparison (Optical Geometry + Synthetic/Closed-Loop)
% -------------------------------------------------------------------------
numCams = numel(cameraProfiles);
camGeo = repmat(emptyCamGeoRow(), numCams, 1);
camClosed = repmat(emptyCamClosedRow(), numCams, 1);

for i = 1:numCams
    prof = cameraProfiles{i};
    camInfo = createCustomCameraSensor(prof);
    intr = camInfo.sensor.Intrinsics;
    fx = double(intr.FocalLength(1));
    fy = double(intr.FocalLength(2));
    imgSz = double(intr.ImageSize);

    row = emptyCamGeoRow();
    row.profileName = prof;
    row.label = cameraLabels{i};
    row.description = char(string(camInfo.description));
    row.focalLengthPx = [fx, fy];
    row.principalPointPx = double(intr.PrincipalPoint(:)');
    row.imageSizePx = imgSz(:)';
    row.hfovDeg = double(camInfo.hfovDeg);
    row.vfovDeg = double(camInfo.vfovDeg);
    row.radialDistortion = double(camInfo.radialDistortion(:)');
    row.sensorNoiseStd = double(camInfo.sensorNoiseStd);
    row.vignetteStrength = double(camInfo.vignetteStrength);
    row.usesToolboxObject = logical(camInfo.usesToolboxObject);
    row.tlHeightPx40m = fy * 1.05 / 40.0;
    row.tlHeightPx75m = fy * 1.05 / 75.0;
    row.tlWidthPx40m = fx * 0.42 / 40.0;
    row.fovWidthAt40m = 2.0 * 40.0 * tand(0.5 * row.hfovDeg);

    % Headless synthetic render + detection probe at 50 m approach distance
    probe = runSyntheticCameraProbe(camInfo, cameraPreset);
    row.probeSuccess = probe.success;
    row.probePredState = probe.predState;
    row.probeConfidence = probe.confidence;
    row.probeBboxHeightPx = probe.bboxHeightPx;
    camGeo(i) = row;

    if runClosedLoop
        fprintf('[Camera Comparison] Closed-loop (%s) with profile %s...\n', cameraPreset, prof);
        resC = runClosedLoopScenario(cameraPreset, struct( ...
            'cameraProfile', prof, 'saveFrames', false, 'maxDuration', maxDuration));
        cRow = emptyCamClosedRow();
        cRow.profileName = prof;
        cRow.label = cameraLabels{i};
        cRow.ran = true;
        cRow.classificationAccuracyPct = resC.metrics.classificationAccuracyPct;
        cRow.knownOnlyAccuracyPct = resC.metrics.knownOnlyAccuracyPct;
        cRow.lightDetectionRatePct = resC.metrics.lightDetectionRatePct;
        cRow.lightDistRMSE_m = resC.metrics.lightDistRMSE_m;
        cRow.falseGreenOnRedCount = resC.metrics.falseGreenOnRedCount;
        cRow.stopLineError_m = resC.metrics.stopLineError_m;
        cRow.collisionCount = resC.metrics.collisionCount;
        cRow.meanConfidence = mean(resC.light.confidence(isfinite(resC.light.confidence)));
        camClosed(i) = cRow;
    else
        cRow = emptyCamClosedRow();
        cRow.profileName = prof;
        cRow.label = cameraLabels{i};
        camClosed(i) = cRow;
    end
end

% -------------------------------------------------------------------------
% (b) Vehicle Dynamics Fidelity Comparison (Pure Plant + Optional Closed-Loop)
% -------------------------------------------------------------------------
dynSpecs = { ...
    'kinematic',           'kinematic',       0.90, 'Kinematic'; ...
    'lagged_aero',         'lagged_aero',     0.90, 'Lagged + Aero'; ...
    'dynamic_bicycle_dry', 'dynamic_bicycle', 0.90, 'Dynamic Dry (mu=0.90)'; ...
    'dynamic_bicycle_wet', 'dynamic_bicycle', 0.62, 'Dynamic Wet (mu=0.62)'};

numDyn = size(dynSpecs, 1);
dynPlant = repmat(emptyDynPlantRow(), numDyn, 1);
dynClosed = repmat(emptyDynClosedRow(), numDyn, 1);
brakeTraces = cell(numDyn, 1);
cornerTraces = cell(numDyn, 1);

for i = 1:numDyn
    caseId = dynSpecs{i, 1};
    fidName = dynSpecs{i, 2};
    muVal = dynSpecs{i, 3};
    lbl = dynSpecs{i, 4};

    [pRow, bTrace, cTrace] = runPurePlantBenchmark(caseId, fidName, muVal, lbl);
    dynPlant(i) = pRow;
    brakeTraces{i} = bTrace;
    cornerTraces{i} = cTrace;

    if runClosedLoop
        fprintf('[Dynamics Comparison] Closed-loop (%s) with %s (mu=%.2f)...\n', ...
            dynamicsPreset, fidName, muVal);
        resD = runClosedLoopScenario(dynamicsPreset, struct( ...
            'vehicleFidelity', fidName, 'roadFriction', muVal, ...
            'saveFrames', false, 'maxDuration', maxDuration));
        dRow = emptyDynClosedRow();
        dRow.caseId = caseId;
        dRow.fidelity = fidName;
        dRow.roadFriction = muVal;
        dRow.label = lbl;
        dRow.ran = true;
        dRow.stopLineMargin_m = resD.metrics.stopLineMargin_m;
        dRow.stopLineError_m = resD.metrics.stopLineError_m;
        dRow.minBumperGap_m = resD.metrics.minBumperGap_m;
        dRow.collisionCount = resD.metrics.collisionCount;
        dRow.redLightViolations = resD.metrics.redLightViolations;
        dRow.peakDecel_mps2 = min(resD.ego.accel);
        dRow.maxSlipAngleDeg = max(abs(resD.ego.slipAngleDeg));
        dynClosed(i) = dRow;
    else
        dRow = emptyDynClosedRow();
        dRow.caseId = caseId;
        dRow.fidelity = fidName;
        dRow.roadFriction = muVal;
        dRow.label = lbl;
        dynClosed(i) = dRow;
    end
end

if runClosedLoop
    modeStr = 'full_closed_loop';
else
    modeStr = 'headless_plant_and_optics';
end

fig4Path = fullfile(resultsDir, 'fig4_advanced_comparison.png');
jsonPath = fullfile(resultsDir, 'advanced_comparison.json');

comp = struct();
comp.timestamp = char(datetime('now', 'Format', 'yyyy-MM-dd''T''HH:mm:ss'));
comp.mode = modeStr;
comp.hasDrivingToolbox = hasDrivingToolbox;
comp.ranClosedLoop = runClosedLoop;
comp.cameraPreset = cameraPreset;
comp.dynamicsPreset = dynamicsPreset;
comp.cameraGeometry = camGeo;
comp.cameraClosedLoop = camClosed;
comp.dynamicsPlantBenchmark = dynPlant;
comp.dynamicsClosedLoop = dynClosed;
comp.artifacts = struct('fig4Path', fig4Path, 'jsonPath', jsonPath, ...
    'fig4Saved', false, 'jsonSaved', false);

if saveArtifacts
    if ~isfolder(resultsDir)
        mkdir(resultsDir);
    end
    if savePlot
        generateComparisonFigure(comp, brakeTraces, cornerTraces, fig4Path);
        comp.artifacts.fig4Saved = isfile(fig4Path);
    else
        fprintf('[Info] Headless -batch session detected (desktop(''-inuse'') == 0); skipping PNG export. Run runAdvancedComparison in MATLAB Browser to save %s.\n', fig4Path);
    end

    jsonPayload = sanitizeForJSON(comp);
    jsonText = jsonencode(jsonPayload, 'PrettyPrint', true);
    fid = fopen(jsonPath, 'w');
    if fid < 0
        error('runAdvancedComparison:WriteError', 'Could not open %s for writing.', jsonPath);
    end
    fwrite(fid, jsonText, 'char');
    fclose(fid);
    comp.artifacts.jsonSaved = isfile(jsonPath);
    fprintf('Saved advanced comparison artifacts:\n  JSON: %s (saved=%d)\n  PNG:  %s (saved=%d)\n', ...
        jsonPath, comp.artifacts.jsonSaved, fig4Path, comp.artifacts.fig4Saved);
end
end

%% ---- Standalone Benchmarks ----

function probe = runSyntheticCameraProbe(camInfo, cameraPreset)
probe = struct('success', false, 'predState', int32(0), 'confidence', 0.0, 'bboxHeightPx', 0.0);
try
    egoPose = struct('x', -72.0, 'y', -1.75, 'z', 0.0, 'yawDeg', 0.0, 'speed', 12.0, 'accel', 0.0);
    lights = TrafficLightRig.buildIntersection('baseline', 3);
    trees = TreeOccluder.createPreset('none');
    if strcmpi(cameraPreset, 'weather_fog')
        weather = WeatherModel.create('fog');
    elseif strcmpi(cameraPreset, 'weather_rain')
        weather = WeatherModel.create('rain');
    elseif strcmpi(cameraPreset, 'weather_glare')
        weather = WeatherModel.create('glare');
    else
        weather = WeatherModel.create('clear');
    end
    camCfg = struct('cameraSensor', camInfo.sensor, 'cameraProfileMeta', camInfo, ...
        'renderFisheye', false, 'drawBuildings', true, 'frameSeed', 101);
    [img, ~, ~] = SyntheticCameraRenderer.renderCameraFrame(egoPose, lights, [], trees, weather, camCfg);
    det = detectTrafficLightState(img, [], struct('weather', weather, 'cameraSensor', camInfo.sensor));
    probe.success = true;
    probe.predState = int32(det.state);
    probe.confidence = double(det.confidence);
    if isfield(det, 'bbox') && numel(det.bbox) == 4 && all(isfinite(det.bbox))
        probe.bboxHeightPx = double(det.bbox(4));
    end
catch
    % Keep graceful fallback if optional toolbox dependencies are unavailable
end
end

function [row, brakeTrace, cornerTrace] = runPurePlantBenchmark(caseId, fidName, muVal, lbl)
dt = 0.05;
plantCfg = struct('fidelity', fidName, 'roadFriction', muVal);

% 1) Emergency braking from 22 m/s at -6.0 m/s^2
nBrake = round(6.0 / dt);
poseB = struct('x', 0.0, 'y', 0.0, 'z', 0.0, 'yawDeg', 0.0, 'speed', 22.0, 'accel', 0.0, ...
    'vy', 0.0, 'yawRateRad', 0.0, 'fidelity', fidName);
bTime = zeros(nBrake + 1, 1);
bDist = zeros(nBrake + 1, 1);
bSpeed = zeros(nBrake + 1, 1);
bAccel = zeros(nBrake + 1, 1);
bFrontLoad = zeros(nBrake + 1, 1);
bRearLoad = zeros(nBrake + 1, 1);
bSpeed(1) = poseB.speed;
bFrontLoad(1) = 1650.0 * 9.81 * (1.48 / 2.8);
bRearLoad(1) = 1650.0 * 9.81 * (1.32 / 2.8);
stopTime = NaN;

for k = 1:nBrake
    poseB = EgoVehiclePlant.stepEgoVehiclePlant(poseB, -6.0, 0.0, dt, plantCfg);
    bTime(k + 1) = k * dt;
    bDist(k + 1) = poseB.x;
    bSpeed(k + 1) = poseB.speed;
    bAccel(k + 1) = poseB.accel;
    bFrontLoad(k + 1) = poseB.frontLoadN;
    bRearLoad(k + 1) = poseB.rearLoadN;
    if isnan(stopTime) && poseB.speed <= 0.05
        stopTime = k * dt;
    end
end
if isnan(stopTime)
    stopTime = bTime(end);
end

brakeTrace = struct('time', bTime, 'dist', bDist, 'speed', bSpeed, ...
    'accel', bAccel, 'frontLoadN', bFrontLoad, 'rearLoadN', bRearLoad);

% 2) Steady cornering at 18 m/s with 3.5 deg steer for 3.0 s
nCorn = round(3.0 / dt);
poseC = struct('x', 0.0, 'y', 0.0, 'z', 0.0, 'yawDeg', 0.0, 'speed', 18.0, 'accel', 0.0, ...
    'vy', 0.0, 'yawRateRad', 0.0, 'fidelity', fidName);
cTime = zeros(nCorn + 1, 1);
cX = zeros(nCorn + 1, 1);
cY = zeros(nCorn + 1, 1);
cVy = zeros(nCorn + 1, 1);
cYawRate = zeros(nCorn + 1, 1);
cSlipDeg = zeros(nCorn + 1, 1);
steerRad = deg2rad(3.5);

for k = 1:nCorn
    poseC = EgoVehiclePlant.stepEgoVehiclePlant(poseC, 0.0, steerRad, dt, plantCfg);
    cTime(k + 1) = k * dt;
    cX(k + 1) = poseC.x;
    cY(k + 1) = poseC.y;
    cVy(k + 1) = poseC.vy;
    cYawRate(k + 1) = poseC.yawRateRad;
    cSlipDeg(k + 1) = poseC.slipAngleDeg;
end

cornerTrace = struct('time', cTime, 'x', cX, 'y', cY, 'vy', cVy, ...
    'yawRateRad', cYawRate, 'slipAngleDeg', cSlipDeg);

% 3) Coast-down from 25 m/s with 0 accel command for 5.0 s
nCoast = round(5.0 / dt);
poseD = struct('x', 0.0, 'y', 0.0, 'z', 0.0, 'yawDeg', 0.0, 'speed', 25.0, 'accel', 0.0, ...
    'vy', 0.0, 'yawRateRad', 0.0, 'fidelity', fidName);
for k = 1:nCoast
    poseD = EgoVehiclePlant.stepEgoVehiclePlant(poseD, 0.0, 0.0, dt, plantCfg);
end

row = emptyDynPlantRow();
row.caseId = caseId;
row.fidelity = fidName;
row.roadFriction = muVal;
row.label = lbl;
row.brakingStopDist_m = poseB.x;
row.brakingStopTime_s = stopTime;
row.brakingPeakDecel_mps2 = min(bAccel);
row.brakingMaxFrontLoad_N = max(bFrontLoad);
row.brakingMinRearLoad_N = min(bRearLoad);
row.cornerFinalVy_mps = poseC.vy;
row.cornerPeakYawRate_rps = max(abs(cYawRate));
row.cornerPeakSlipAngle_deg = max(abs(cSlipDeg));
row.cornerLateralShift_m = poseC.y;
row.coastFinalSpeed_mps = poseD.speed;
row.coastSpeedDrop_mps = 25.0 - poseD.speed;
end

%% ---- Plotting ----

function generateComparisonFigure(comp, brakeTraces, cornerTraces, outPath)
f = figure('Visible', 'off', 'Color', 'w', 'Position', [50, 50, 1600, 950]);
cleanupObj = onCleanup(@() closeSafe(f));

tl = tiledlayout(f, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, sprintf('TLN Advanced Subsystem Comparison (%s)', strrep(comp.mode, '_', ' ')), ...
    'FontSize', 15, 'FontWeight', 'bold', 'Color', [0.10 0.12 0.16]);

camGeo = comp.cameraGeometry;
camClosed = comp.cameraClosedLoop;
dynPlant = comp.dynamicsPlantBenchmark;
hasCLCam = all([camClosed.ran]);

camLabels = {camGeo.label};
camShort = {'Default FCW', 'AR0233 HDR', 'Wide Urban', 'Long Tele'};
camCols = [0.18 0.48 0.85; 0.15 0.68 0.45; 0.90 0.55 0.15; 0.58 0.30 0.78];

% Panel 1: Camera HFOV vs Traffic Light Apparent Size @ 40m
ax1 = nexttile(tl, 1);
hold(ax1, 'on');
yyaxis(ax1, 'left');
b1 = bar(ax1, 1:numel(camGeo), [camGeo.hfovDeg], 0.45, 'FaceColor', 'flat');
b1.CData = camCols;
ylabel(ax1, 'Horizontal FOV [deg]');
ylim(ax1, [0, max([camGeo.hfovDeg]) * 1.18]);

yyaxis(ax1, 'right');
plot(ax1, 1:numel(camGeo), [camGeo.tlHeightPx40m], '-o', 'Color', [0.85 0.22 0.22], ...
    'LineWidth', 2.2, 'MarkerSize', 7, 'MarkerFaceColor', [0.85 0.22 0.22]);
ylabel(ax1, 'TL Housing Height @ 40 m [px]');
ylim(ax1, [0, max([camGeo.tlHeightPx40m]) * 1.25]);
set(ax1, 'XTick', 1:numel(camGeo), 'XTickLabel', camShort, 'FontSize', 9.5);
grid(ax1, 'on');
title(ax1, 'Camera Profiles: Field of View vs Far-Range Pixel Resolution', 'FontWeight', 'bold');
legend(ax1, {'HFOV [deg]', 'TL Pixel Height @ 40m'}, 'Location', 'north');
hold(ax1, 'off');

% Panel 2: Camera Closed-Loop Accuracy/RMSE OR Synthetic Probe & Sensor Noise
ax2 = nexttile(tl, 2);
hold(ax2, 'on');
if hasCLCam
    yyaxis(ax2, 'left');
    bar(ax2, 1:numel(camClosed), [camClosed.classificationAccuracyPct], 0.45, ...
        'FaceColor', [0.16 0.62 0.45]);
    ylabel(ax2, 'Closed-Loop Classification Accuracy [%]');
    ylim(ax2, [0, 108]);
    yyaxis(ax2, 'right');
    plot(ax2, 1:numel(camClosed), [camClosed.lightDistRMSE_m], '-s', ...
        'Color', [0.88 0.35 0.12], 'LineWidth', 2.2, 'MarkerSize', 7, ...
        'MarkerFaceColor', [0.88 0.35 0.12]);
    ylabel(ax2, 'Light Distance RMSE [m]');
    title(ax2, sprintf('Camera Closed-Loop Performance (%s)', strrep(comp.cameraPreset, '_', ' ')), ...
        'FontWeight', 'bold');
else
    yyaxis(ax2, 'left');
    bar(ax2, 1:numel(camGeo), [camGeo.tlHeightPx75m], 0.45, 'FaceColor', [0.22 0.52 0.80]);
    ylabel(ax2, 'TL Housing Height @ 75 m [px]');
    ylim(ax2, [0, max([camGeo.tlHeightPx75m]) * 1.25]);
    yyaxis(ax2, 'right');
    plot(ax2, 1:numel(camGeo), [camGeo.sensorNoiseStd] * 255.0, '-d', ...
        'Color', [0.85 0.32 0.15], 'LineWidth', 2.2, 'MarkerSize', 7, ...
        'MarkerFaceColor', [0.85 0.32 0.15]);
    ylabel(ax2, 'Readout Noise Std [DN / 255]');
    ylim(ax2, [0, max([camGeo.sensorNoiseStd] * 255.0) * 1.35 + 0.5]);
    title(ax2, 'Camera Profiles: 75 m Reach vs Readout Noise (Headless Optics)', 'FontWeight', 'bold');
end
set(ax2, 'XTick', 1:numel(camLabels), 'XTickLabel', camShort, 'FontSize', 9.5);
grid(ax2, 'on');
hold(ax2, 'off');

% Panel 3: Emergency Braking Speed vs Distance
ax3 = nexttile(tl, 3);
hold(ax3, 'on');
dynCols = [0.20 0.25 0.30; 0.16 0.55 0.88; 0.12 0.68 0.40; 0.88 0.25 0.22];
dynStyles = {'--', '-.', '-', '-'};
lgd3 = cell(1, numel(dynPlant));
for i = 1:numel(dynPlant)
    bt = brakeTraces{i};
    plot(ax3, bt.dist, bt.speed, dynStyles{i}, 'Color', dynCols(i, :), 'LineWidth', 2.2);
    lgd3{i} = sprintf('%s (%.2f m)', dynPlant(i).label, dynPlant(i).brakingStopDist_m);
end
grid(ax3, 'on');
xlabel(ax3, 'Braking Distance [m]');
ylabel(ax3, 'Vehicle Speed [m/s]');
title(ax3, 'Vehicle Dynamics: Emergency Braking from 22 m/s (-6.0 m/s^2)', 'FontWeight', 'bold');
legend(ax3, lgd3, 'Location', 'southwest', 'FontSize', 8.5);
hold(ax3, 'off');

% Panel 4: Cornering Slip Angle vs Time (+ Axle Load / Closed-Loop Summary)
ax4 = nexttile(tl, 4);
hold(ax4, 'on');
lgd4 = cell(1, numel(dynPlant));
for i = 1:numel(dynPlant)
    ct = cornerTraces{i};
    plot(ax4, ct.time, abs(ct.slipAngleDeg), dynStyles{i}, 'Color', dynCols(i, :), 'LineWidth', 2.2);
    lgd4{i} = sprintf('%s (peak |beta|=%.2f deg)', dynPlant(i).label, dynPlant(i).cornerPeakSlipAngle_deg);
end
grid(ax4, 'on');
xlabel(ax4, 'Time [s]');
ylabel(ax4, 'Body Slip Angle |beta| [deg]');
title(ax4, 'Vehicle Dynamics: 18 m/s Cornering Sideslip (3.5 deg Steer)', 'FontWeight', 'bold');
legend(ax4, lgd4, 'Location', 'southeast', 'FontSize', 8.5);
hold(ax4, 'off');

exportgraphics(f, outPath, 'Resolution', 200);
end

%% ---- Helpers ----

function root = resolveProjectRoot()
thisDir = fileparts(mfilename('fullpath'));
root = fileparts(fileparts(thisDir));
end

function ensureProjectPaths(projectRoot)
srcDir = fullfile(projectRoot, 'src');
if isfolder(srcDir)
    addpath(genpath(srcDir));
end
modelsDir = fullfile(projectRoot, 'models');
if isfolder(modelsDir)
    addpath(modelsDir);
end
end

function val = getOpt(s, field, defaultVal)
if isstruct(s) && isfield(s, field) && ~isempty(s.(field))
    val = s.(field);
else
    val = defaultVal;
end
end

function row = emptyCamGeoRow()
row = struct( ...
    'profileName', '', ...
    'label', '', ...
    'description', '', ...
    'focalLengthPx', [0, 0], ...
    'principalPointPx', [0, 0], ...
    'imageSizePx', [0, 0], ...
    'hfovDeg', 0, ...
    'vfovDeg', 0, ...
    'radialDistortion', [0, 0], ...
    'sensorNoiseStd', 0, ...
    'vignetteStrength', 0, ...
    'usesToolboxObject', false, ...
    'tlHeightPx40m', 0, ...
    'tlHeightPx75m', 0, ...
    'tlWidthPx40m', 0, ...
    'fovWidthAt40m', 0, ...
    'probeSuccess', false, ...
    'probePredState', int32(0), ...
    'probeConfidence', 0, ...
    'probeBboxHeightPx', 0);
end

function row = emptyCamClosedRow()
row = struct( ...
    'profileName', '', ...
    'label', '', ...
    'ran', false, ...
    'classificationAccuracyPct', nan, ...
    'knownOnlyAccuracyPct', nan, ...
    'lightDetectionRatePct', nan, ...
    'lightDistRMSE_m', nan, ...
    'falseGreenOnRedCount', nan, ...
    'stopLineError_m', nan, ...
    'collisionCount', nan, ...
    'meanConfidence', nan);
end

function row = emptyDynPlantRow()
row = struct( ...
    'caseId', '', ...
    'fidelity', '', ...
    'roadFriction', 0.90, ...
    'label', '', ...
    'brakingStopDist_m', 0, ...
    'brakingStopTime_s', 0, ...
    'brakingPeakDecel_mps2', 0, ...
    'brakingMaxFrontLoad_N', 0, ...
    'brakingMinRearLoad_N', 0, ...
    'cornerFinalVy_mps', 0, ...
    'cornerPeakYawRate_rps', 0, ...
    'cornerPeakSlipAngle_deg', 0, ...
    'cornerLateralShift_m', 0, ...
    'coastFinalSpeed_mps', 0, ...
    'coastSpeedDrop_mps', 0);
end

function row = emptyDynClosedRow()
row = struct( ...
    'caseId', '', ...
    'fidelity', '', ...
    'roadFriction', 0.90, ...
    'label', '', ...
    'ran', false, ...
    'stopLineMargin_m', nan, ...
    'stopLineError_m', nan, ...
    'minBumperGap_m', nan, ...
    'collisionCount', nan, ...
    'redLightViolations', nan, ...
    'peakDecel_mps2', nan, ...
    'maxSlipAngleDeg', nan);
end

function out = sanitizeForJSON(in)
if isstruct(in)
    if numel(in) > 1
        out = arrayfun(@sanitizeForJSON, in);
        return;
    end
    out = struct();
    fns = fieldnames(in);
    for i = 1:numel(fns)
        fn = fns{i};
        out.(fn) = sanitizeForJSON(in.(fn));
    end
elseif iscell(in)
    out = cellfun(@sanitizeForJSON, in, 'UniformOutput', false);
elseif isnumeric(in)
    out = double(in);
    out(~isfinite(out)) = -1;
elseif islogical(in)
    out = in;
else
    out = in;
end
end

function closeSafe(f)
try
    if ~isempty(f) && isvalid(f)
        close(f);
    end
catch
end
end
