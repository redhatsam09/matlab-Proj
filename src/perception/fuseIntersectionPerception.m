function fused = fuseIntersectionPerception(tlDet, visionDets, radarDets, ptCloud, egoPose, cameraSensor, trackerState)
%FUSEINTERSECTIONPERCEPTION Fuse camera, radar, and LiDAR for intersection awareness.
%   fused = fuseIntersectionPerception(tlDet, visionDets, radarDets, ptCloud,
%   egoPose, cameraSensor, trackerState) performs:
%   1) Multi-sensor vehicle tracking (visionDets + radarDets) via
%      multiObjectTracker with constant-velocity Kalman/EKF filtering to
%      estimate surrounding vehicle tracks and select the nearest in-lane
%      lead vehicle ahead of ego.
%   2) Camera-LiDAR 3D traffic light localization by projecting tlDet.bbox
%      (or fisheye ray) through cameraSensor into elevated ptCloud points
%      (z > 2.2 m) segmented via pcsegdist, with a graceful pinhole
%      angular/height fallback flagged with lower confidence when LiDAR
%      clusters are sparse or occluded.

if nargin < 1 || isempty(tlDet)
    tlDet = struct('state', int32(0), 'stateLabel', 'Unknown', 'confidence', 0, 'bbox', []);
end
if nargin < 2, visionDets = {}; end
if nargin < 3, radarDets = {}; end
if nargin < 4, ptCloud = []; end
if nargin < 5 || isempty(egoPose)
    egoPose = struct('x', 0, 'y', 0, 'z', 0, 'yawDeg', 0, 'speed', 0);
end
if nargin < 6 || isempty(cameraSensor)
    cameraSensor = loadDefaultMonoCamera();
elseif ischar(cameraSensor) || isstring(cameraSensor)
    cInfo = createCustomCameraSensor(char(cameraSensor));
    cameraSensor = cInfo.sensor;
end
if nargin < 7
    trackerState = [];
end

ego = normalizeEgoPose(egoPose);
st = normalizeTrackerState(trackerState);

%% 1. Fuse visionDets + radarDets via multiObjectTracker
[leadDetFlag, leadDist, leadSpeed, leadPoseWorld, trackedObjects, st] = ...
    trackSurroundingVehicles(visionDets, radarDets, ego, st);

%% 2. Fuse tlDet + cameraSensor + ptCloud for 3D Traffic Light & Stop-Line Range
[lightDist, lightPosWorld, stopLineDist, rangeSource, rangeConf, st] = ...
    localizeTrafficLight3D(tlDet, ptCloud, ego, cameraSensor, st);

fused = struct( ...
    'nearestLightDist', lightDist, ...
    'nearestLightPosWorld', lightPosWorld, ...
    'estimatedStopLineDist', stopLineDist, ...
    'leadVehicleDetected', logical(leadDetFlag), ...
    'leadVehicleDist', leadDist, ...
    'leadVehicleSpeed', leadSpeed, ...
    'leadVehiclePoseWorld', leadPoseWorld, ...
    'trackedObjects', trackedObjects, ...
    'nextTrackerState', st, ...
    'lightRangeSource', rangeSource, ...
    'lightRangeConfidence', rangeConf);
end

%% ---- Part 1: Multi-Object Vehicle Tracking (Vision + Radar) ----

function [leadDetected, leadDist, leadSpeed, leadPoseWorld, trackedOut, st] = ...
    trackSurroundingVehicles(visionDets, radarDets, ego, st)

leadDetected = false;
leadDist = inf;
leadSpeed = 0.0;
leadPoseWorld = [nan, nan, nan];
trackedOut = emptyTrackedObjects();

allDets = collectObjectDetections(visionDets, radarDets);
dtStep = 0.05;
detTime = resolveDetectionTime(allDets, st.lastTime, dtStep);

if ~isempty(allDets)
    st.hasSeenDetection = true;
end

confirmedTracks = objectTrack.empty(0, 1);
if st.hasSeenDetection
    try
        [confirmedTracks, tentativeTracks, ~] = st.tracker(allDets, detTime);
        st.lastTime = detTime;
    catch
        % Re-initialize tracker cleanly if timestamp or detection schema shifted
        st.tracker = createConfiguredTracker();
        if ~isempty(allDets)
            [confirmedTracks, tentativeTracks, ~] = st.tracker(allDets, detTime);
        else
            tentativeTracks = objectTrack.empty(0, 1);
        end
        st.lastTime = detTime;
    end
else
    st.lastTime = detTime;
    tentativeTracks = objectTrack.empty(0, 1);
end

% Use confirmed tracks primarily; include mature tentative tracks (Age >= 2) if none confirmed yet
activeTracks = confirmedTracks;
if isempty(activeTracks) && ~isempty(tentativeTracks)
    ages = arrayfun(@(t) t.Age, tentativeTracks);
    activeTracks = tentativeTracks(ages >= 2);
end

if isempty(activeTracks)
    return;
end

% Convert active tracks to ego/world representation and filter valid vehicle tracks
yawRad = deg2rad(ego.yawDeg);
cY = cos(yawRad);
sY = sin(yawRad);
egoVx = ego.speed * cY;
egoVy = ego.speed * sY;

% Default drivingScenario passenger vehicle overhangs (Length=4.7m, RearOverhang=1.0m)
egoFrontOverhang = 3.70;
leadRearOverhang = 1.00;

bestLongX = inf;
trackedList = emptyTrackedObjects();

for i = 1:numel(activeTracks)
    trk = activeTracks(i);
    sv = double(trk.State(:));
    % Standard 3D CV state: [x; vx; y; vy; z; vz]
    if numel(sv) >= 6
        xEgo = sv(1); vxRel = sv(2);
        yEgo = sv(3); vyRel = sv(4);
        zEgo = sv(5);
    elseif numel(sv) >= 4
        xEgo = sv(1); vxRel = sv(2);
        yEgo = sv(3); vyRel = sv(4);
        zEgo = 0.0;
    else
        continue;
    end

    % Filter unrealistic heights (e.g. overhead gantry radar returns)
    if zEgo > 2.5 || zEgo < -1.0
        continue;
    end

    % Transform relative velocity to world frame (prefer direct Doppler/vision rel vel if consistent)
    [hasMeasVel, vxMeasRel, vyMeasRel] = matchDetectionVelocity(allDets, xEgo, yEgo);
    if hasMeasVel
        vxRelUse = vxMeasRel;
        vyRelUse = vyMeasRel;
    else
        vxRelUse = vxRel;
        vyRelUse = vyRel;
    end
    vxWorld = egoVx + (vxRelUse * cY - vyRelUse * sY);
    vyWorld = egoVy + (vxRelUse * sY + vyRelUse * cY);
    spdWorld = hypot(vxWorld, vyWorld);

    % Sensor measurements hit the rear bumper of lead vehicle (~1.0m behind actor reference origin)
    refXEgo = xEgo + leadRearOverhang;
    refYEgo = yEgo;

    xWorld = ego.x + (refXEgo * cY - refYEgo * sY);
    yWorld = ego.y + (refXEgo * sY + refYEgo * cY);

    if spdWorld > 1.0
        objYawDeg = atan2d(vyWorld, vxWorld);
    else
        objYawDeg = ego.yawDeg;
    end

    bumperGap = max(0.0, xEgo - egoFrontOverhang);

    entry = struct( ...
        'TrackID', int32(trk.TrackID), ...
        'ObjectClassID', int32(trk.ObjectClassID), ...
        'IsConfirmed', logical(trk.IsConfirmed), ...
        'Age', int32(trk.Age), ...
        'PositionEgo', [xEgo, yEgo, zEgo], ...
        'VelocityRelEgo', [vxRelUse, vyRelUse], ...
        'PositionWorld', [xWorld, yWorld, objYawDeg], ...
        'SpeedWorld', spdWorld, ...
        'BumperGap', bumperGap);
    trackedList(end+1) = entry; %#ok<AGROW>

    % Select nearest in-lane lead vehicle ahead of ego
    % Note: lane width ~3.6m; |yEgo| <= 2.2m captures ego lane reliably
    if xEgo > 1.5 && xEgo < 115.0 && abs(yEgo) <= 2.2
        if xEgo < bestLongX
            bestLongX = xEgo;
            leadDetected = true;
            leadDist = bumperGap;
            leadSpeed = spdWorld;
            leadPoseWorld = [xWorld, yWorld, objYawDeg];
        end
    end
end

trackedOut = trackedList;
end

function tracker = createConfiguredTracker()
tracker = multiObjectTracker( ...
    'FilterInitializationFcn', @initLeadVehicleFilter, ...
    'AssignmentThreshold', [35, 120], ...
    'ConfirmationThreshold', [2, 3], ...
    'DeletionThreshold', [6, 6], ...
    'MaxNumTracks', 30);
end

function filter = initLeadVehicleFilter(detection)
%INITLEADVEHICLEFILTER Initialize 3D constant-velocity Kalman filter via initcvkf.
meas = detection.Measurement;
mp = detection.MeasurementParameters;
if iscell(mp) && ~isempty(mp)
    mp0 = mp{1};
elseif isstruct(mp) && ~isempty(mp)
    mp0 = mp(1);
else
    mp0 = struct();
end

if numel(meas) <= 3 && ...
        (~isfield(mp0, 'OriginPosition') || all(mp0.OriginPosition(:) == 0)) && ...
        (~isfield(mp0, 'Frame') || strcmpi(char(mp0.Frame), 'Rectangular'))
    filter = initcvkf(detection);
    if isa(filter, 'trackingKF') && isequal(size(filter.ProcessNoise), [3, 3])
        filter.ProcessNoise = diag([18.0, 12.0, 1.5]);
    end
else
    filter = initcvekf(detection);
    if isa(filter, 'trackingEKF')
        filter.ProcessNoise = diag([18.0, 12.0, 1.5]);
    end
end
end

function allDets = collectObjectDetections(visionDets, radarDets)
cV = toDetectionCell(visionDets);
cR = toDetectionCell(radarDets);
allDets = [cV; cR];
end

function c = toDetectionCell(dets)
c = {};
if isempty(dets)
    return;
end
if iscell(dets)
    for i = 1:numel(dets)
        if isa(dets{i}, 'objectDetection')
            c{end+1, 1} = normalizePosOnlyDetection(dets{i}); %#ok<AGROW>
        end
    end
elseif isa(dets, 'objectDetection')
    for i = 1:numel(dets)
        c{end+1, 1} = normalizePosOnlyDetection(dets(i)); %#ok<AGROW>
    end
end
end

function dOut = normalizePosOnlyDetection(dIn)
% Transform any 3D/6D/spherical detection to ego-Cartesian position-only for initcvkf,
% while stashing any measured relative velocity in ObjectAttributes for speed lookup.
ti = 0;
if ~isempty(dIn.ObjectAttributes)
    attr = dIn.ObjectAttributes;
    if iscell(attr) && ~isempty(attr) && isstruct(attr{1}) && isfield(attr{1}, 'TargetIndex')
        ti = double(attr{1}.TargetIndex);
    elseif isstruct(attr) && isfield(attr, 'TargetIndex')
        ti = double(attr(1).TargetIndex);
    end
end

mp = dIn.MeasurementParameters;
if iscell(mp) && ~isempty(mp)
    mp0 = mp{1};
elseif isstruct(mp) && ~isempty(mp)
    mp0 = mp(1);
else
    mp0 = struct();
end

meas = double(dIn.Measurement(:));
hasVel = false;
vxRel = 0.0;
vyRel = 0.0;

if isfield(mp0, 'Frame') && strcmpi(char(mp0.Frame), 'Spherical')
    az = deg2rad(meas(1));
    if isfield(mp0, 'HasElevation') && ~mp0.HasElevation
        el = 0;
        rngVal = meas(2);
        if numel(meas) >= 3 && isfield(mp0, 'HasVelocity') && mp0.HasVelocity
            hasVel = true;
            rr = meas(3);
            vxRel = rr * cos(az); vyRel = rr * sin(az);
        end
    else
        el = deg2rad(meas(2));
        rngVal = meas(3);
        if numel(meas) >= 4 && isfield(mp0, 'HasVelocity') && mp0.HasVelocity
            hasVel = true;
            rr = meas(4);
            vxRel = rr * cos(el) * cos(az); vyRel = rr * cos(el) * sin(az);
        end
    end
    posLocal = [rngVal * cos(el) * cos(az); rngVal * cos(el) * sin(az); rngVal * sin(el)];
    R = eye(3);
    if isfield(mp0, 'Orientation') && isequal(size(mp0.Orientation), [3, 3])
        R = double(mp0.Orientation);
    end
    orig = [0; 0; 0];
    if isfield(mp0, 'OriginPosition') && numel(mp0.OriginPosition) == 3
        orig = double(mp0.OriginPosition(:));
    end
    posEgo = R * posLocal + orig;
    posNoise = diag([0.6, 0.6, 0.4]);
else
    if numel(meas) >= 3
        posLocal = meas(1:3);
    elseif numel(meas) == 2
        posLocal = [meas(1); meas(2); 0];
    else
        posLocal = [meas(1); 0; 0];
    end
    if numel(meas) >= 6
        hasVel = true;
        vxRel = meas(4);
        vyRel = meas(5);
    end
    R = eye(3);
    if isfield(mp0, 'Orientation') && isequal(size(mp0.Orientation), [3, 3])
        R = double(mp0.Orientation);
    end
    orig = [0; 0; 0];
    if isfield(mp0, 'OriginPosition') && numel(mp0.OriginPosition) == 3
        orig = double(mp0.OriginPosition(:));
    end
    posEgo = R * posLocal + orig;
    mn = double(dIn.MeasurementNoise);
    if size(mn, 1) >= 3 && size(mn, 2) >= 3
        posNoise = R * mn(1:3, 1:3) * R';
    elseif isscalar(mn)
        posNoise = mn * eye(3);
    else
        posNoise = eye(3);
    end
end

mpClean = struct('Frame', 'Rectangular', 'OriginPosition', [0; 0; 0], ...
    'OriginVelocity', [0; 0; 0], 'Orientation', eye(3), 'HasVelocity', false);
attrClean = {struct('SensorIndex', double(dIn.SensorIndex), 'TargetIndex', ti, ...
    'HasVel', hasVel, 'VxRel', vxRel, 'VyRel', vyRel)};

dOut = objectDetection(double(dIn.Time), posEgo, ...
    'MeasurementNoise', 0.5 * (posNoise + posNoise'), ...
    'SensorIndex', dIn.SensorIndex, ...
    'ObjectClassID', dIn.ObjectClassID, ...
    'MeasurementParameters', mpClean, ...
    'ObjectAttributes', attrClean);
end

function [hasVel, vxRel, vyRel] = matchDetectionVelocity(allDets, xEgo, yEgo)
hasVel = false;
vxRel = 0.0;
vyRel = 0.0;
bestWeight = 0.0;
vxSum = 0.0;
vySum = 0.0;
for i = 1:numel(allDets)
    d = allDets{i};
    if isempty(d) || isempty(d.ObjectAttributes)
        continue;
    end
    attr = d.ObjectAttributes{1};
    if ~isfield(attr, 'HasVel') || ~attr.HasVel
        continue;
    end
    pos = double(d.Measurement(:));
    dist = hypot(pos(1) - xEgo, pos(2) - yEgo);
    if dist <= 4.5
        % Prefer Radar (SensorIndex==2) over Vision for Doppler velocity
        w = 1.0;
        if attr.SensorIndex == 2
            w = 3.0;
        end
        vxSum = vxSum + w * attr.VxRel;
        vySum = vySum + w * attr.VyRel;
        bestWeight = bestWeight + w;
    end
end
if bestWeight > 0
    hasVel = true;
    vxRel = vxSum / bestWeight;
    vyRel = vySum / bestWeight;
end
end

function t = resolveDetectionTime(allDets, lastTime, dtDefault)
t = [];
for i = 1:numel(allDets)
    if ~isempty(allDets{i}) && isprop(allDets{i}, 'Time') && isfinite(allDets{i}.Time)
        if isempty(t) || allDets{i}.Time > t
            t = double(allDets{i}.Time);
        end
    end
end
if isempty(t)
    if isempty(lastTime)
        t = dtDefault;
    else
        t = lastTime + dtDefault;
    end
elseif ~isempty(lastTime) && t <= lastTime
    t = lastTime + dtDefault;
end
end

%% ---- Part 2: Camera + LiDAR 3D Traffic Light Localization ----

function [lightDist, lightPosWorld, stopLineDist, rangeSource, rangeConf, st] = ...
    localizeTrafficLight3D(tlDet, ptCloud, ego, cameraSensor, st)

lightDist = inf;
lightPosWorld = [nan, nan, nan];
stopLineDist = inf;
rangeSource = 'none';
rangeConf = 0.0;

hasBbox = isfield(tlDet, 'bbox') && numel(tlDet.bbox) == 4 && all(isfinite(tlDet.bbox)) && all(tlDet.bbox(3:4) > 0);
hasState = isfield(tlDet, 'state') && int32(tlDet.state) > 0;

if ~hasBbox && ~hasState
    return;
end

% Extract ray direction in ego coordinates from either fisheye state or pinhole bbox
[camCenterEgo, rayDirEgo, bboxCenter, bboxWH, mountHint] = resolveLightRayEgo(tlDet, cameraSensor);
if isempty(rayDirEgo)
    return;
end

posEgo = [];
% 1. Attempt LiDAR point cloud frustum + pcsegdist Euclidean cluster localization
if ~isempty(ptCloud)
    [posLidar, lidarConf] = estimateLightFromLidar(ptCloud, camCenterEgo, rayDirEgo, bboxCenter, bboxWH, cameraSensor, st);
    if ~isempty(posLidar)
        posEgo = posLidar;
        rangeSource = 'lidar_cluster';
        rangeConf = lidarConf;
    end
end

% 2. Graceful fallback to pinhole angular elevation + apparent housing scale if LiDAR sparse/occluded
if isempty(posEgo)
    [posPinhole, pinholeConf] = estimateLightFromPinhole(camCenterEgo, rayDirEgo, bboxWH, mountHint, cameraSensor, st);
    if ~isempty(posPinhole)
        posEgo = posPinhole;
        rangeSource = 'pinhole_fallback';
        rangeConf = pinholeConf;
    end
end

if isempty(posEgo)
    return;
end

% Smooth range lightly across frames to reject isolated LiDAR outlier jumps
candDist = hypot(posEgo(1), posEgo(2));
if isfinite(st.lastLightDist) && abs(candDist - st.lastLightDist) > 12.0 && strcmp(rangeSource, 'pinhole_fallback')
    % Keep fallback bounded toward prior LiDAR measurement if jump is purely from elevation angle noise
    alpha = 0.35;
    scale = (alpha * candDist + (1 - alpha) * st.lastLightDist) / max(1e-3, candDist);
    posEgo = posEgo * scale;
    candDist = hypot(posEgo(1), posEgo(2));
end

lightDist = double(candDist);

% Transform ego-frame 3D position into world coordinates
yawRad = deg2rad(ego.yawDeg);
cY = cos(yawRad);
sY = sin(yawRad);
xw = ego.x + (posEgo(1) * cY - posEgo(2) * sY);
yw = ego.y + (posEgo(1) * sY + posEgo(2) * cY);
zw = ego.z + posEgo(3);
lightPosWorld = [xw, yw, zw];

% Estimate stop-line distance ahead of ego front bumper (~3.7m ahead of rear axle)
% In US City Block far-side intersections, signals sit ~20m past the stop line.
egoFrontOverhang = 3.70;
lightPastStop = 20.0;
stopLineDist = max(0.0, posEgo(1) - egoFrontOverhang - lightPastStop);

st.lastLightDist = lightDist;
st.lastLightPosWorld = lightPosWorld;
end

function [camCenterEgo, rayDirEgo, bboxCenter, bboxWH, mountHint] = resolveLightRayEgo(tlDet, cameraSensor)
camCenterEgo = [cameraSensor.SensorLocation(1), cameraSensor.SensorLocation(2), cameraSensor.Height];
rayDirEgo = [];
bboxCenter = [];
bboxWH = [20, 40];
mountHint = 'vertical';

if isfield(tlDet, 'allCandidates') && ~isempty(tlDet.allCandidates) && isfield(tlDet.allCandidates, 'mountGuess')
    mountHint = char(tlDet.allCandidates(1).mountGuess);
end

if isfield(tlDet, 'bbox') && numel(tlDet.bbox) == 4 && all(isfinite(tlDet.bbox))
    bb = double(tlDet.bbox(:)');
    bboxCenter = [bb(1) + 0.5*bb(3), bb(2) + 0.5*bb(4)];
    bboxWH = [bb(3), bb(4)];
    if bb(3) > 1.35 * bb(4)
        mountHint = 'horizontal';
    elseif bb(4) > 1.35 * bb(3)
        mountHint = 'vertical';
    end
end

% Prefer exact fisheye ray when detection originated in fisheye view
if isfield(tlDet, 'nextTrackState') && isstruct(tlDet.nextTrackState)
    nts = tlDet.nextTrackState;
    if isfield(nts, 'lastSource') && strcmp(nts.lastSource, 'fisheye') && ...
            isfield(nts, 'lastRayEgo') && numel(nts.lastRayEgo) == 3
        r = double(nts.lastRayEgo(:)');
        if norm(r) > 1e-6
            rayDirEgo = r / norm(r);
            return;
        end
    end
end

if ~isempty(bboxCenter)
    [~, R] = getMonoCamExtrinsics(cameraSensor);
    K = cameraSensor.Intrinsics.IntrinsicMatrix;
    rayCam = [bboxCenter(1), bboxCenter(2), 1.0] / K;
    rEgo = rayCam * R';
    if norm(rEgo) > 1e-6
        rayDirEgo = rEgo / norm(rEgo);
    end
end
end

function [posEgo, conf] = estimateLightFromLidar(ptCloud, camCenterEgo, rayDirEgo, bboxCenter, bboxWH, cameraSensor, st)
posEgo = [];
conf = 0.0;

pts = extractFinitePoints(ptCloud);
if isempty(pts)
    return;
end

% Elevated ROI filter (gantry / pole points above ground z > 2.2 m, forward of ego)
roiMask = (pts(:, 3) > 2.2) & (pts(:, 3) < 9.5) & ...
          (pts(:, 1) > 3.0) & (pts(:, 1) < 100.0) & ...
          (abs(pts(:, 2)) < 24.0);
elevPts = pts(roiMask, :);
if size(elevPts, 1) < 2
    return;
end

% Compute ray angular deviation from camera to each elevated LiDAR point
dP = elevPts - camCenterEgo;
dists = sqrt(sum(dP.^2, 2));
validD = dists > 2.0;
elevPts = elevPts(validD, :);
dP = dP(validD, :);
dists = dists(validD);
if size(elevPts, 1) < 2
    return;
end

unitVecs = dP ./ dists;
cosAng = min(1.0, max(-1.0, unitVecs * rayDirEgo(:)));
angDeg = acosd(cosAng);

% Compute pixel alignment error when pinhole bbox is known
pixErr = inf(size(elevPts, 1), 1);
if ~isempty(bboxCenter)
    uv = projectEgoPointsToImage(cameraSensor, elevPts);
    padX = max(14.0, 0.9 * bboxWH(1));
    padY = max(14.0, 0.9 * bboxWH(2));
    dx = max(0.0, abs(uv(:, 1) - bboxCenter(1)) - 0.5 * padX);
    dy = max(0.0, abs(uv(:, 2) - bboxCenter(2)) - 0.5 * padY);
    pixErr = hypot(dx, dy);
end

% Tight angular/pixel frustum separates target housing from roadside trees
tightMask = (angDeg <= 2.4) | (pixErr <= 7.0);
frustumPts = elevPts(tightMask, :);
frustumAng = angDeg(tightMask);

if size(frustumPts, 1) < 2
    wideMask = (angDeg <= 3.2) | (pixErr <= 9.0);
    frustumPts = elevPts(wideMask, :);
    frustumAng = angDeg(wideMask);
end

if isempty(frustumPts)
    return;
end

if size(frustumPts, 1) < 2
    if frustumAng(1) <= 1.8
        posEgo = frustumPts(1, :);
        conf = 0.58;
    end
    return;
end

% Euclidean clustering via Point Cloud Toolbox pcsegdist
frustumPC = pointCloud(single(frustumPts));
[labels, numClusters] = pcsegdist(frustumPC, 0.85, 'NumClusterPoints', [2, Inf]);

if numClusters == 0
    [labels, numClusters] = pcsegdist(frustumPC, 1.35, 'NumClusterPoints', [2, Inf]);
end

if numClusters == 0
    return;
end

% Score clusters to select traffic light housing over any tree canopy
bestScore = -inf;
bestClusterPts = [];
for c = 1:numClusters
    cMask = (labels == c);
    cPts = frustumPts(cMask, :);
    nPts = size(cPts, 1);
    % Focus centroid on points nearest to the optical ray (ignores horizontal gantry arm extension)
    cVecAll = cPts - camCenterEgo;
    cNormAll = max(1e-6, sqrt(sum(cVecAll.^2, 2)));
    cAngAll = acosd(min(1.0, max(-1.0, (cVecAll ./ cNormAll) * rayDirEgo(:))));
    minCAng = min(cAngAll);
    coreMask = cAngAll <= (minCAng + 1.1);
    centroid = median(cPts(coreMask, :), 1);

    cVec = centroid - camCenterEgo;
    cNorm = max(1e-6, norm(cVec));
    cAng = acosd(min(1.0, max(-1.0, dot(cVec / cNorm, rayDirEgo))));

    extent = max(cPts, [], 1) - min(cPts, [], 1);
    % Reject volumetric tree canopies (spread > 1.8m in BOTH X and Y) or poorly aligned returns
    if (extent(1) > 1.8 && extent(2) > 1.8) || cAng > 3.0
        continue;
    end

    % Prefer tight ray alignment & higher point density (traffic light housing has dense front grid)
    alignScore = exp(-cAng / 1.4);
    compactScore = max(0.45, 1.5 / max(1.5, extent(1)));
    densityScore = min(1.0, 0.25 + 0.75 * min(1.0, nPts / 12.0));

    % Mild temporal range continuity check
    tempScore = 1.0;
    if isfinite(st.lastLightDist)
        cDist = hypot(centroid(1), centroid(2));
        if abs(cDist - st.lastLightDist) > 15.0
            tempScore = 0.70;
        end
    end

    score = alignScore * compactScore * densityScore * tempScore;
    if score > bestScore
        bestScore = score;
        bestClusterPts = cPts(coreMask, :);
    end
end

if isempty(bestClusterPts)
    return;
end

posEgo = median(bestClusterPts, 1);
nFinal = size(bestClusterPts, 1);
conf = min(0.98, 0.68 + 0.30 * min(1.0, nFinal / 12.0));
end

function [posEgo, conf] = estimateLightFromPinhole(camCenterEgo, rayDirEgo, bboxWH, mountHint, cameraSensor, st)
posEgo = [];
conf = 0.40;

if rayDirEgo(1) <= 0.10
    return;
end

% Nominal traffic light center height above ground
if strcmp(mountHint, 'horizontal')
    zAssumed = 4.95;
elseif abs(rayDirEgo(2)) > 0.08
    zAssumed = 3.25; % side pole-mounted light
else
    zAssumed = 4.95;
end

dz = zAssumed - camCenterEgo(3);
rz = rayDirEgo(3);

rangeElev = [];
if rz > 0.025 && dz > 0.5
    rangeElev = min(95.0, max(5.0, dz / rz));
end

% Apparent housing angular scale estimate
K = cameraSensor.Intrinsics.IntrinsicMatrix;
fx = K(1, 1);
fy = K(2, 2);
if strcmp(mountHint, 'horizontal')
    nomSize = 1.32;
    pxSize = max(4.0, bboxWH(1));
    rangeScale = (fx * nomSize) / pxSize;
else
    nomSize = 1.32;
    pxSize = max(4.0, bboxWH(2));
    rangeScale = (fy * nomSize) / pxSize;
end
rangeScale = min(95.0, max(5.0, rangeScale));

if ~isempty(rangeElev)
    if rz >= 0.045
        rangeEst = 0.70 * rangeElev + 0.30 * rangeScale;
        conf = 0.45;
    else
        rangeEst = 0.45 * rangeElev + 0.55 * rangeScale;
        conf = 0.35;
    end
else
    rangeEst = rangeScale;
    conf = 0.30;
end

if isfinite(st.lastLightDist) && abs(rangeEst - st.lastLightDist) > 15.0
    rangeEst = 0.5 * rangeEst + 0.5 * st.lastLightDist;
end

posEgo = camCenterEgo + rangeEst * rayDirEgo;
end

%% ---- Geometry & State Helpers ----

function pts = extractFinitePoints(ptCloud)
pts = zeros(0, 3);
if isa(ptCloud, 'pointCloud')
    loc = double(ptCloud.Location);
elseif isnumeric(ptCloud)
    loc = double(ptCloud);
else
    return;
end
if isempty(loc)
    return;
end
if ndims(loc) == 3
    loc = reshape(loc, [], 3);
elseif size(loc, 2) ~= 3
    return;
end
valid = all(isfinite(loc), 2);
pts = loc(valid, :);
end

function uv = projectEgoPointsToImage(cameraSensor, ptsEgo)
if isa(cameraSensor, 'monoCamera')
    uv = vehicleToImage(cameraSensor, ptsEgo);
    return;
end
[C_ego, R] = getMonoCamExtrinsics(cameraSensor);
K = cameraSensor.Intrinsics.IntrinsicMatrix;
pCam = (ptsEgo - C_ego) * R;
z = pCam(:, 3);
uv = nan(size(ptsEgo, 1), 2);
valid = z > 0.5;
if any(valid)
    uvw = pCam(valid, :) * K;
    uv(valid, 1) = uvw(:, 1) ./ uvw(:, 3);
    uv(valid, 2) = uvw(:, 2) ./ uvw(:, 3);
end
end

function [C_ego, R] = getMonoCamExtrinsics(cam)
rotX = @(a) [1 0 0; 0 cosd(a) -sind(a); 0 sind(a) cosd(a)];
rotY = @(a) [cosd(a) 0 sind(a); 0 1 0; -sind(a) 0 cosd(a)];
rotZ = @(a) [cosd(a) -sind(a) 0; sind(a) cosd(a) 0; 0 0 1];
R = rotY(180) * rotZ(-90) * rotZ(-cam.Yaw) * rotX(90 - cam.Pitch) * rotZ(cam.Roll);
C_ego = [cam.SensorLocation(1), cam.SensorLocation(2), cam.Height];
end

function cam = loadDefaultMonoCamera()
persistent cachedCam
if isempty(cachedCam)
    p = fullfile(matlabroot, 'toolbox', 'driving', 'core', 'drivingdata', 'FCWDemoMonoCameraSensor.mat');
    if isfile(p)
        s = load(p, 'sensor');
        cachedCam = s.sensor;
    else
        intr = cameraIntrinsics([1260 1100], [360 245], [480 640]);
        cachedCam = monoCamera(intr, 1.45, 'Pitch', 1.25);
    end
end
cam = cachedCam;
end

function ego = normalizeEgoPose(p)
ego = struct('x', 0, 'y', 0, 'z', 0, 'yawDeg', 0, 'speed', 0);
if isstruct(p)
    if isfield(p, 'x'), ego.x = double(p.x); end
    if isfield(p, 'y'), ego.y = double(p.y); end
    if isfield(p, 'z'), ego.z = double(p.z); end
    if isfield(p, 'yawDeg'), ego.yawDeg = double(p.yawDeg); end
    if isfield(p, 'speed'), ego.speed = double(p.speed); end
elseif isnumeric(p) && numel(p) >= 4
    ego.x = double(p(1));
    ego.y = double(p(2));
    ego.z = double(p(3));
    ego.yawDeg = double(p(4));
    if numel(p) >= 5
        ego.speed = double(p(5));
    end
end
end

function st = normalizeTrackerState(trackerState)
if isstruct(trackerState) && isfield(trackerState, 'tracker') && isa(trackerState.tracker, 'multiObjectTracker')
    st = trackerState;
    if ~isfield(st, 'lastTime'), st.lastTime = []; end
    if ~isfield(st, 'hasSeenDetection'), st.hasSeenDetection = false; end
    if ~isfield(st, 'lastLightDist'), st.lastLightDist = inf; end
    if ~isfield(st, 'lastLightPosWorld'), st.lastLightPosWorld = [nan, nan, nan]; end
else
    st = struct( ...
        'tracker', createConfiguredTracker(), ...
        'lastTime', [], ...
        'hasSeenDetection', false, ...
        'lastLightDist', inf, ...
        'lastLightPosWorld', [nan, nan, nan]);
end
end

function arr = emptyTrackedObjects()
arr = struct('TrackID', {}, 'ObjectClassID', {}, 'IsConfirmed', {}, 'Age', {}, ...
    'PositionEgo', {}, 'VelocityRelEgo', {}, 'PositionWorld', {}, ...
    'SpeedWorld', {}, 'BumperGap', {});
end
