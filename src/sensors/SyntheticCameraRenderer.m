classdef SyntheticCameraRenderer
    %SYNTHETICCAMERARENDERER Deterministic 3D-to-2D projective US City Block camera renderer.
    %   Projects ground plane textured from sim3d_USCityBlock.jpg, 3D city buildings,
    %   lead vehicles, 3D traffic light poles/gantries/housings/bulbs, tree trunks and
    %   multi-lobe canopies (with exact 2D pixel occlusion), and atmospheric weather
    %   effects (fog, rain streaks, sun glare) into pinhole (480x640) and optional
    %   fisheye (480x640 or custom scaled) uint8 RGB images.

    methods (Static)
        function [img, fisheyeImg, gtMeta] = renderCameraFrame(egoPose, lights, leadVehicles, trees, weather, cameraCfg)
            %RENDERCAMERAFRAME Render pinhole and optional fisheye RGB frames plus gtMeta.
            if nargin < 2 || isempty(lights), lights = struct([]); end
            if nargin < 3, leadVehicles = []; end
            if nargin < 4 || isempty(trees), trees = struct([]); end
            if nargin < 5 || isempty(weather), weather = WeatherModel.create('clear'); end
            if nargin < 6 || isempty(cameraCfg), cameraCfg = struct(); end

            assets = SyntheticCameraRenderer.loadAssets(cameraCfg);
            ego = SyntheticCameraRenderer.normalizeEgoPose(egoPose);
            leads = SyntheticCameraRenderer.normalizeLeadVehicles(leadVehicles);
            weather = WeatherModel.create(weather);

            if isfield(cameraCfg, 'frameSeed') && ~isempty(cameraCfg.frameSeed)
                frameSeed = double(cameraCfg.frameSeed);
            else
                frameSeed = max(1, round(abs(ego.x * 37.0) + abs(ego.y * 13.0) + 1));
            end

            [R_cam2world, C_world, R_world2cam, t_cam] = ...
                SyntheticCameraRenderer.computeCameraExtrinsics(ego, assets.cameraSensor);

            drawBuildings = true;
            if isfield(cameraCfg, 'drawBuildings') && ~isempty(cameraCfg.drawBuildings)
                drawBuildings = logical(cameraCfg.drawBuildings);
            end
            sensorEffects = SyntheticCameraRenderer.extractSensorEffects(cameraCfg);

            [img, pinMeta] = SyntheticCameraRenderer.renderSingleView( ...
                'pinhole', assets.cameraSensor.Intrinsics, assets.cameraSensor.Intrinsics.ImageSize, ...
                R_cam2world, C_world, R_world2cam, t_cam, ego, lights, leads, trees, weather, ...
                assets, frameSeed, drawBuildings, sensorEffects);

            renderFish = (nargout >= 2);
            if isfield(cameraCfg, 'renderFisheye') && ~isempty(cameraCfg.renderFisheye)
                renderFish = logical(cameraCfg.renderFisheye);
            end

            if renderFish
                [fisheyeImg, fishMeta] = SyntheticCameraRenderer.renderSingleView( ...
                    'fisheye', assets.fisheyeScaled, assets.fisheyeScaled.ImageSize, ...
                    R_cam2world, C_world, R_world2cam, t_cam, ego, lights, leads, trees, weather, ...
                    assets, frameSeed + 991, drawBuildings, struct('sensorNoiseStd', 0.0, 'vignetteStrength', 0.0));
                fishSize = assets.fisheyeScaled.ImageSize;
            else
                fisheyeImg = zeros([assets.fisheyeScaled.ImageSize, 3], 'uint8');
                fishMeta = struct('lights', [], 'leads', []);
                fishSize = [];
            end

            gtMeta = SyntheticCameraRenderer.buildGtMeta( ...
                ego, C_world, lights, leads, pinMeta, fishMeta, ...
                assets.cameraSensor.Intrinsics.ImageSize, fishSize);
        end
    end

    methods (Static, Access = private)
        function assets = loadAssets(cameraCfg)
            persistent cachedAssets;
            if isempty(cachedAssets)
                d = fullfile(matlabroot, 'toolbox', 'driving', 'core', 'drivingdata');
                mapImg = imread(fullfile(d, 'sim3d_USCityBlock.jpg'));

                cachedAssets = struct();
                hasDriving = license('test', 'Automated_Driving_Toolbox') && ...
                    license('test', 'Video_and_Image_Blockset') && ...
                    exist('monoCamera', 'file') == 2 && ...
                    exist('fisheyeIntrinsics', 'file') == 2;
                if hasDriving
                    fcw = load(fullfile(d, 'FCWDemoMonoCameraSensor.mat'));
                    fi = load(fullfile(d, 'fisheyeCameraIntrinsics.mat'));
                    cachedAssets.cameraSensor = fcw.sensor;
                    cachedAssets.fisheyeOrig = fi.intrinsics;
                else
                    camDef = createCustomCameraSensor('default_fcw');
                    cachedAssets.cameraSensor = camDef.sensor;
                    cachedAssets.fisheyeOrig = struct( ...
                        'ImageSize', [1500, 2000], ...
                        'MappingCoefficients', [875.0802, -3.0381e-04, -4.8147e-08, 1.7094e-11], ...
                        'DistortionCenter', [1005.8, 743.0341], ...
                        'StretchMatrix', eye(2));
                end
                cachedAssets.spatialRef = [];
                if license('test', 'Image_Toolbox')
                    sr = load(fullfile(d, 'sim3d_SpatialReferences.mat'));
                    if isfield(sr, 'spatialReference') && isfield(sr.spatialReference, 'USCityBlock') && ...
                            (isobject(sr.spatialReference.USCityBlock) || isstruct(sr.spatialReference.USCityBlock))
                        cachedAssets.spatialRef = sr.spatialReference.USCityBlock;
                    end
                end
                if isempty(cachedAssets.spatialRef)
                    mapH = size(mapImg, 1);
                    mapW = size(mapImg, 2);
                    xLim = [-140, 120];
                    yLim = [-100, 100];
                    cachedAssets.spatialRef = struct( ...
                        'XWorldLimits', xLim, ...
                        'YWorldLimits', yLim, ...
                        'PixelExtentInWorldX', (xLim(2) - xLim(1)) / mapW, ...
                        'PixelExtentInWorldY', (yLim(2) - yLim(1)) / mapH, ...
                        'ImageSize', [mapH, mapW]);
                end
                cachedAssets.mapSize = [size(mapImg, 1), size(mapImg, 2)];
                cachedAssets.mapFlat = reshape(mapImg, [], 3); % Keep uint8 once in memory
                cachedAssets.buildings = SyntheticCameraRenderer.buildCityBuildings();
                cachedAssets.gridCache = containers.Map('KeyType', 'char', 'ValueType', 'any');
            end

            assets = cachedAssets;
            if isfield(cameraCfg, 'cameraSensor') && ~isempty(cameraCfg.cameraSensor)
                assets.cameraSensor = cameraCfg.cameraSensor;
            end
            if isfield(cameraCfg, 'usCityMap') && isstruct(cameraCfg.usCityMap)
                if isfield(cameraCfg.usCityMap, 'spatialRef') && ...
                        (isobject(cameraCfg.usCityMap.spatialRef) || isstruct(cameraCfg.usCityMap.spatialRef))
                    assets.spatialRef = cameraCfg.usCityMap.spatialRef;
                end
            end

            fishTargetSize = [480, 640];
            if isfield(cameraCfg, 'fisheyeSize') && ~isempty(cameraCfg.fisheyeSize)
                fishTargetSize = double(cameraCfg.fisheyeSize);
            end
            orig = assets.fisheyeOrig;
            s = fishTargetSize(1) / orig.ImageSize(1);
            a = orig.MappingCoefficients;
            scaledCoeffs = [a(1)*s, a(2)/s, a(3)/(s^2), a(4)/(s^3)];
            if license('test', 'Video_and_Image_Blockset') && exist('fisheyeIntrinsics', 'file') == 2 && isa(orig, 'fisheyeIntrinsics')
                assets.fisheyeScaled = fisheyeIntrinsics( ...
                    scaledCoeffs, fishTargetSize, orig.DistortionCenter * s, orig.StretchMatrix);
            else
                assets.fisheyeScaled = struct( ...
                    'ImageSize', fishTargetSize, ...
                    'MappingCoefficients', scaledCoeffs, ...
                    'DistortionCenter', orig.DistortionCenter * s, ...
                    'StretchMatrix', orig.StretchMatrix);
            end
        end

        function effects = extractSensorEffects(cameraCfg)
            effects = struct('sensorNoiseStd', 0.0, 'vignetteStrength', 0.0);
            if ~isstruct(cameraCfg)
                return;
            end
            meta = [];
            if isfield(cameraCfg, 'cameraProfileMeta') && isstruct(cameraCfg.cameraProfileMeta)
                meta = cameraCfg.cameraProfileMeta;
            elseif isfield(cameraCfg, 'cameraProfile') && isstruct(cameraCfg.cameraProfile)
                meta = cameraCfg.cameraProfile;
            end
            if ~isempty(meta)
                if isfield(meta, 'sensorNoiseStd') && ~isempty(meta.sensorNoiseStd)
                    effects.sensorNoiseStd = max(0.0, double(meta.sensorNoiseStd));
                end
                if isfield(meta, 'vignetteStrength') && ~isempty(meta.vignetteStrength)
                    effects.vignetteStrength = max(0.0, double(meta.vignetteStrength));
                end
            end
            if isfield(cameraCfg, 'sensorNoiseStd') && ~isempty(cameraCfg.sensorNoiseStd)
                effects.sensorNoiseStd = max(0.0, double(cameraCfg.sensorNoiseStd));
            end
            if isfield(cameraCfg, 'vignetteStrength') && ~isempty(cameraCfg.vignetteStrength)
                effects.vignetteStrength = max(0.0, double(cameraCfg.vignetteStrength));
            end
        end

        function bldgs = buildCityBuildings()
            % Footprints aligned with sim3d_USCityBlock.jpg blocks around y=0 avenue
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

        function ego = normalizeEgoPose(egoPose)
            if isstruct(egoPose)
                ego = struct( ...
                    'x', double(egoPose.x), ...
                    'y', double(egoPose.y), ...
                    'z', 0.0, ...
                    'yawDeg', double(egoPose.yawDeg));
                if isfield(egoPose, 'z') && ~isempty(egoPose.z)
                    ego.z = double(egoPose.z);
                end
            else
                v = double(egoPose);
                ego = struct('x', v(1), 'y', v(2), 'z', 0.0, 'yawDeg', 0.0);
                if numel(v) >= 3, ego.z = v(3); end
                if numel(v) >= 4, ego.yawDeg = v(4); end
            end
        end

        function leads = normalizeLeadVehicles(leadVehicles)
            leads = struct('actorID', {}, 'position', {}, 'yawDeg', {}, 'speed', {}, 'isBraking', {});
            if isempty(leadVehicles)
                return;
            end
            if isnumeric(leadVehicles)
                for i = 1:size(leadVehicles, 1)
                    leads(i) = struct('actorID', i+1, 'position', double(leadVehicles(i,1:3)), ...
                        'yawDeg', 0, 'speed', 0, 'isBraking', false);
                end
                return;
            end
            for i = 1:numel(leadVehicles)
                lv = leadVehicles(i);
                if isfield(lv, 'ActorID')
                    if lv.ActorID == 1, continue; end
                    pos = double(lv.Position);
                    yaw = double(lv.Yaw);
                    spd = norm(double(lv.Velocity(1:2)));
                    braking = spd < 2.0;
                    leads(end+1) = struct('actorID', lv.ActorID, 'position', pos, ...
                        'yawDeg', yaw, 'speed', spd, 'isBraking', braking); %#ok<AGROW>
                elseif isfield(lv, 'position')
                    yaw = 0; spd = 0; braking = false; aid = i + 1;
                    if isfield(lv, 'yawDeg'), yaw = double(lv.yawDeg); end
                    if isfield(lv, 'speed'), spd = double(lv.speed); end
                    if isfield(lv, 'isBraking'), braking = logical(lv.isBraking); end
                    if isfield(lv, 'actorID'), aid = double(lv.actorID); end
                    leads(end+1) = struct('actorID', aid, 'position', double(lv.position), ...
                        'yawDeg', yaw, 'speed', spd, 'isBraking', braking); %#ok<AGROW>
                end
            end
        end

        function [R_cam2world, C_world, R_world2cam, t_cam] = computeCameraExtrinsics(ego, sensor)
            ce = cosd(ego.yawDeg); se = sind(ego.yawDeg);
            R_ego2world = [ce, -se, 0; se, ce, 0; 0, 0, 1];
            t_ego = [ego.x; ego.y; ego.z];

            y = sensor.Yaw; p = sensor.Pitch; r = sensor.Roll;
            Rz = [cosd(y) -sind(y) 0; sind(y) cosd(y) 0; 0 0 1];
            Ry = [cosd(p) 0 sind(p); 0 1 0; -sind(p) 0 cosd(p)];
            Rx = [1 0 0; 0 cosd(r) -sind(r); 0 sind(r) cosd(r)];
            R_sen2ego = Rz * Ry * Rx;
            t_sen_in_ego = [sensor.SensorLocation(1); sensor.SensorLocation(2); sensor.Height];

            % Camera optical frame: X_cam = -Y_sen, Y_cam = -Z_sen, Z_cam = +X_sen
            R_cam2sen = [0 0 1; -1 0 0; 0 -1 0];
            R_cam2ego = R_sen2ego * R_cam2sen;

            R_cam2world = R_ego2world * R_cam2ego;
            C_world = t_ego + R_ego2world * t_sen_in_ego;
            R_world2cam = R_cam2world';
            t_cam = -R_world2cam * C_world;
        end

        function [rgbUint8, viewMeta] = renderSingleView(mode, intr, imgSize, ...
                R_cam2world, C_world, R_world2cam, t_cam, ego, lights, leads, trees, weather, ...
                assets, frameSeed, drawBuildings, sensorEffects)

            H = imgSize(1);
            W = imgSize(2);

            % 1. Render Sky & USCityBlock textured Ground Plane + Depth Map
            [canvas, depthMap] = SyntheticCameraRenderer.renderSkyAndGround( ...
                mode, intr, H, W, R_cam2world, C_world, weather, assets);

            % 2. Render US City Block 3D Buildings (far-to-near)
            if drawBuildings
                [canvas, depthMap] = SyntheticCameraRenderer.renderBuildings( ...
                    canvas, depthMap, mode, intr, H, W, R_world2cam, t_cam, C_world, ...
                    assets.buildings, weather);
            end

            % 3. Depth-sorted Foreground Objects (leads, lights, trees)
            nLights = numel(lights);
            nLeads = numel(leads);
            nTrees = numel(trees);

            objList = struct('type', {}, 'idx', {}, 'dist', {});
            for i = 1:nLeads
                d = norm(leads(i).position(1:3) - C_world');
                objList(end+1) = struct('type', 'lead', 'idx', i, 'dist', d); %#ok<AGROW>
            end
            for i = 1:nLights
                d = norm(lights(i).position(1:3) - C_world');
                objList(end+1) = struct('type', 'light', 'idx', i, 'dist', d); %#ok<AGROW>
            end
            for i = 1:nTrees
                c = TreeOccluder.getCanopyCenter(trees(i));
                d = norm(c - C_world');
                objList(end+1) = struct('type', 'tree', 'idx', i, 'dist', d); %#ok<AGROW>
            end

            if ~isempty(objList)
                [~, order] = sort([objList.dist], 'descend');
                objList = objList(order);
            end

            lightInfo = repmat(struct('inFov', false, 'bbox', [], 'litBulbCenterPx', [], ...
                'housingMask', [], 'bulbMask', [], 'occludedWeight', [], 'bulbOccludedWeight', [], ...
                'lightDist', Inf), max(nLights, 1), 1);
            leadInfo = repmat(struct('actorID', 0, 'bbox', [], 'inFov', false), max(nLeads, 1), 1);

            activeLightIndices = [];
            for k = 1:numel(objList)
                item = objList(k);
                switch item.type
                    case 'lead'
                        idx = item.idx;
                        [canvas, depthMap, occMask, lbbox, inFov] = SyntheticCameraRenderer.drawLeadVehicle( ...
                            canvas, depthMap, mode, intr, H, W, R_world2cam, t_cam, C_world, leads(idx), weather);
                        leadInfo(idx).actorID = leads(idx).actorID;
                        leadInfo(idx).bbox = lbbox;
                        leadInfo(idx).inFov = inFov;
                        if ~isempty(occMask) && ~isempty(activeLightIndices)
                            lightInfo = SyntheticCameraRenderer.accumulateOcclusion( ...
                                lightInfo, activeLightIndices, occMask, 1.0, item.dist);
                        end

                    case 'light'
                        idx = item.idx;
                        [canvas, depthMap, lMeta] = SyntheticCameraRenderer.drawTrafficLight( ...
                            canvas, depthMap, mode, intr, H, W, R_world2cam, t_cam, C_world, ...
                            lights(idx), weather);
                        lightInfo(idx) = lMeta;
                        lightInfo(idx).lightDist = item.dist;
                        if lMeta.inFov && ~isempty(lMeta.housingMask)
                            activeLightIndices(end+1) = idx; %#ok<AGROW>
                        end

                    case 'tree'
                        idx = item.idx;
                        [canvas, depthMap, treeAlphaMap] = SyntheticCameraRenderer.drawTree( ...
                            canvas, depthMap, mode, intr, H, W, R_world2cam, t_cam, C_world, ...
                            trees(idx), weather);
                        if ~isempty(activeLightIndices) && any(treeAlphaMap(:) > 0)
                            lightInfo = SyntheticCameraRenderer.accumulateOcclusionMap( ...
                                lightInfo, activeLightIndices, treeAlphaMap, item.dist);
                        end
                end
            end

            % 4. Apply Fog, Rain, Sun Glare & Sensor Noise
            canvas = SyntheticCameraRenderer.applyWeatherEffects( ...
                canvas, depthMap, mode, intr, H, W, R_world2cam, weather, frameSeed);

            if strcmp(mode, 'pinhole')
                canvas = SyntheticCameraRenderer.applyCameraSensorEffects( ...
                    canvas, intr, H, W, frameSeed, sensorEffects);
            end

            rgbUint8 = uint8(min(255, max(0, round(canvas))));
            viewMeta = struct('lights', lightInfo(1:nLights), 'leads', leadInfo(1:nLeads));
            if isempty(lights), viewMeta.lights = struct([]); end
            if isempty(leads), viewMeta.leads = struct([]); end
            % Suppress unused variable notice for ego if needed
            if false && isempty(ego), rgbUint8 = rgbUint8; end
        end

        function [canvas, depthMap] = renderSkyAndGround(mode, intr, H, W, R_cam2world, C_world, weather, assets)
            if strcmp(mode, 'pinhole')
                sigVal = intr.K(1,1) + 0.01 * intr.K(1,3);
            else
                sigVal = intr.MappingCoefficients(1) + 0.01 * intr.DistortionCenter(1);
            end
            cacheKey = sprintf('%s_%dx%d_%.2f', mode, H, W, sigVal);
            if isKey(assets.gridCache, cacheKey)
                g = assets.gridCache(cacheKey);
                vv = g.vv;
                xc = g.xc;
                yc = g.yc;
                zc = g.zc;
            else
                [uu, vv] = meshgrid(1:W, 1:H);
                if strcmp(mode, 'pinhole')
                    K = intr.K;
                    fx = K(1,1); fy = K(2,2); cx = K(1,3); cy = K(2,3); skew = K(1,2);
                    yc = (vv - cy) / fy;
                    xc = (uu - cx - skew * yc) / fx;
                    zc = ones(H, W);
                else
                    du = uu - intr.DistortionCenter(1);
                    dv = vv - intr.DistortionCenter(2);
                    invS = inv(intr.StretchMatrix);
                    pbarX = invS(1,1) * du + invS(1,2) * dv;
                    pbarY = invS(2,1) * du + invS(2,2) * dv;
                    rho = hypot(pbarX, pbarY);
                    a = intr.MappingCoefficients;
                    zc = a(1) + a(2)*(rho.^2) + a(3)*(rho.^3) + a(4)*(rho.^4);
                    xc = pbarX;
                    yc = pbarY;
                end
                rNorm = sqrt(xc.^2 + yc.^2 + zc.^2);
                xc = xc ./ rNorm;
                yc = yc ./ rNorm;
                zc = zc ./ rNorm;
                assets.gridCache(cacheKey) = struct('vv', vv, 'xc', xc, 'yc', yc, 'zc', zc);
            end

            % Transform unit rays from camera to world (so t is exact 3D distance in meters)
            dx_w = R_cam2world(1,1)*xc + R_cam2world(1,2)*yc + R_cam2world(1,3)*zc;
            dy_w = R_cam2world(2,1)*xc + R_cam2world(2,2)*yc + R_cam2world(2,3)*zc;
            dz_w = R_cam2world(3,1)*xc + R_cam2world(3,2)*yc + R_cam2world(3,3)*zc;

            % Sky gradient
            skyMix = min(1, max(0, 1 - vv / max(1, 0.58 * H)));
            skyTop = [115, 162, 214];
            skyHor = [188, 212, 232];
            if weather.rainIntensity > 0
                skyTop = [112, 122, 134];
                skyHor = [152, 160, 168];
            elseif weather.fogDensity > 0.35
                skyTop = [165, 174, 182];
                skyHor = [194, 200, 206];
            elseif weather.glareIntensity > 0.35
                skyTop = [148, 176, 208];
                skyHor = [235, 224, 198];
            end
            amb = max(0.35, min(1.15, weather.ambientScale));
            canvas = zeros(H, W, 3);
            for ch = 1:3
                canvas(:,:,ch) = amb * (skyHor(ch) * (1 - skyMix) + skyTop(ch) * skyMix);
            end
            depthMap = inf(H, W);

            % Intersect downward unit rays with z = 0 ground plane
            gMask = dz_w < -1e-3;
            t = zeros(H, W);
            t(gMask) = -C_world(3) ./ dz_w(gMask);
            validG = gMask & (t > 0.5) & (t < 240.0);

            Xw = C_world(1) + t(validG) .* dx_w(validG);
            Yw = C_world(2) + t(validG) .* dy_w(validG);
            distG = t(validG);

            % Lookup sim3d_USCityBlock.jpg using spatialRef
            R = assets.spatialRef;
            ix = round((Xw - R.XWorldLimits(1)) / R.PixelExtentInWorldX + 0.5);
            iy = round((Yw - R.YWorldLimits(1)) / R.PixelExtentInWorldY + 0.5);
            mapH = assets.mapSize(1);
            mapW = assets.mapSize(2);
            inMap = ix >= 1 & ix <= mapW & iy >= 1 & iy <= mapH;

            % Default asphalt fallback outside map bounds
            rVal = 82 * ones(size(Xw));
            gVal = 86 * ones(size(Xw));
            bVal = 92 * ones(size(Xw));
            if any(inMap)
                linIdx = iy(inMap) + (ix(inMap) - 1) * mapH;
                rVal(inMap) = double(assets.mapFlat(linIdx, 1));
                gVal(inMap) = double(assets.mapFlat(linIdx, 2));
                bVal(inMap) = double(assets.mapFlat(linIdx, 3));
            end

            % Draw crisp stop line bar at x in [-31.55, -31.0], y in [-3.65, -0.15]
            stopBar = (Xw >= -31.55) & (Xw <= -31.0) & (Yw >= -3.65) & (Yw <= -0.15);
            if any(stopBar)
                rVal(stopBar) = 235;
                gVal(stopBar) = 235;
                bVal(stopBar) = 232;
            end

            % Apply ambient scaling and wet-road darkening in rain
            roadScale = amb * (1 - 0.18 * weather.rainIntensity);
            cR = canvas(:,:,1); cG = canvas(:,:,2); cB = canvas(:,:,3);
            cR(validG) = rVal * roadScale;
            cG(validG) = gVal * roadScale;
            cB(validG) = bVal * roadScale;
            canvas(:,:,1) = cR; canvas(:,:,2) = cG; canvas(:,:,3) = cB;
            depthMap(validG) = distG;
        end

        function [canvas, depthMap] = renderBuildings(canvas, depthMap, mode, intr, H, W, ...
                R_world2cam, t_cam, C_world, bldgs, weather)
            nB = numel(bldgs);
            dists = zeros(nB, 1);
            for i = 1:nB
                cx = 0.5 * (bldgs(i).xmin + bldgs(i).xmax);
                cy = 0.5 * (bldgs(i).ymin + bldgs(i).ymax);
                dists(i) = norm([cx, cy, 0.5*bldgs(i).height] - C_world');
            end
            [~, order] = sort(dists, 'descend');
            amb = max(0.35, min(1.15, weather.ambientScale));

            for k = 1:nB
                b = bldgs(order(k));
                verts = [ ...
                    b.xmin, b.ymin, 0;
                    b.xmax, b.ymin, 0;
                    b.xmax, b.ymax, 0;
                    b.xmin, b.ymax, 0;
                    b.xmin, b.ymin, b.height;
                    b.xmax, b.ymin, b.height;
                    b.xmax, b.ymax, b.height;
                    b.xmin, b.ymax, b.height];
                faces = [1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8; 5 6 7 8];
                normals = [0 -1 0; 1 0 0; 0 1 0; -1 0 0; 0 0 1];
                shade = [0.95, 0.85, 0.90, 1.00, 1.05];

                for f = 1:5
                    fc = mean(verts(faces(f,:), :), 1);
                    if dot(normals(f,:), C_world' - fc) <= 0
                        continue;
                    end
                    poly3d = verts(faces(f,:), :);
                    [uv, zCam, valid] = SyntheticCameraRenderer.projectPoints( ...
                        poly3d, mode, intr, R_world2cam, t_cam);
                    if ~all(valid) || any(zCam <= 0.8)
                        continue;
                    end
                    col = min(230, b.color * shade(f) * amb);
                    fDist = norm(fc - C_world');
                    [canvas, depthMap] = SyntheticCameraRenderer.fillQuad( ...
                        canvas, depthMap, uv(:,1), uv(:,2), col, fDist, H, W, 1.0);
                end
            end
        end

        function [canvas, depthMap, occMask, bbox, inFov] = drawLeadVehicle( ...
                canvas, depthMap, mode, intr, H, W, R_world2cam, t_cam, C_world, lead, weather)
            L = 4.7; Wh = 1.8; Ht = 1.42;
            % drivingScenario Position is center of vehicle rear axle or geometric center
            % Vehicle center in world approx at lead.position + [1.0, 0, 0] if rear-axle,
            % standard center offset: use origin around lead.position + [0.8*cos, 0.8*sin, 0]
            cy = cosd(lead.yawDeg); sy = sind(lead.yawDeg);
            fwd = [cy, sy, 0];
            lft = [-sy, cy, 0];
            up = [0, 0, 1];
            center = lead.position(1:3) + 1.15 * fwd;

            occMask = false(H, W);
            bbox = [];
            inFov = false;

            amb = max(0.35, min(1.15, weather.ambientScale));
            bodyCol = [78, 98, 122] * amb;
            cabinCol = [48, 56, 68] * amb;

            % Lower body box: z in [0.18, 0.88]
            [uvAll, validAll] = deal([], true);
            [canvas, depthMap, m1] = SyntheticCameraRenderer.drawOrientedBox( ...
                canvas, depthMap, mode, intr, H, W, R_world2cam, t_cam, C_world, ...
                center + [0, 0, 0.53], [L, Wh, 0.70], fwd, lft, up, bodyCol);
            % Upper cabin box: z in [0.88, 1.42], shorter length
            [canvas, depthMap, m2] = SyntheticCameraRenderer.drawOrientedBox( ...
                canvas, depthMap, mode, intr, H, W, R_world2cam, t_cam, C_world, ...
                center - 0.25 * fwd + [0, 0, 1.15], [2.4, 1.56, 0.54], fwd, lft, up, cabinCol);

            occMask = m1 | m2;
            % Draw rear windshield & muted brake lights if visible
            rearCenter = center - 0.5 * L * fwd;
            if dot(-fwd, C_world' - rearCenter) > 0
                % Rear window
                winPts = [ ...
                    center - 1.42*fwd - 0.65*lft + 0.92*up;
                    center - 1.42*fwd + 0.65*lft + 0.92*up;
                    center - 1.25*fwd + 0.60*lft + 1.32*up;
                    center - 1.25*fwd - 0.60*lft + 1.32*up];
                [uvW, zW, vW] = SyntheticCameraRenderer.projectPoints(winPts, mode, intr, R_world2cam, t_cam);
                if all(vW) && all(zW > 0.5)
                    [canvas, depthMap] = SyntheticCameraRenderer.fillQuad( ...
                        canvas, depthMap, uvW(:,1), uvW(:,2), [28 34 42]*amb, norm(rearCenter-C_world'), H, W, 1.0);
                end
                % Subtle low tail lights (kept dark-red & rectangular so not confused with TL)
                if lead.isBraking
                    tlCol = [150, 30, 28];
                else
                    tlCol = [88, 22, 22];
                end
                for side = [-1, 1]
                    tlPts = [ ...
                        rearCenter - 0.02*fwd + (side*0.66 - 0.14)*lft + 0.62*up;
                        rearCenter - 0.02*fwd + (side*0.66 + 0.14)*lft + 0.62*up;
                        rearCenter - 0.02*fwd + (side*0.66 + 0.14)*lft + 0.72*up;
                        rearCenter - 0.02*fwd + (side*0.66 - 0.14)*lft + 0.72*up];
                    [uvT, zT, vT] = SyntheticCameraRenderer.projectPoints(tlPts, mode, intr, R_world2cam, t_cam);
                    if all(vT) && all(zT > 0.5)
                        [canvas, depthMap] = SyntheticCameraRenderer.fillQuad( ...
                            canvas, depthMap, uvT(:,1), uvT(:,2), tlCol, norm(rearCenter-C_world'), H, W, 1.0);
                    end
                end
            end

            if any(occMask(:))
                [rr, cc] = find(occMask);
                x1 = min(cc); x2 = max(cc); y1 = min(rr); y2 = max(rr);
                bbox = [x1, y1, x2 - x1 + 1, y2 - y1 + 1];
                inFov = true;
            end
            if ~isempty(uvAll) && ~validAll, end
        end

        function [canvas, depthMap, lMeta] = drawTrafficLight( ...
                canvas, depthMap, mode, intr, H, W, R_world2cam, t_cam, C_world, tl, weather)

            lMeta = struct('inFov', false, 'bbox', [], 'litBulbCenterPx', [], ...
                'housingMask', false(H, W), 'bulbMask', false(H, W), ...
                'occludedWeight', zeros(H, W), 'bulbOccludedWeight', zeros(H, W), ...
                'lightDist', norm(tl.position - C_world'));

            amb = max(0.35, min(1.15, weather.ambientScale));
            poleCol = [72, 76, 82] * amb;

            % 1. Draw support pole and horizontal gantry mast arm if hanging
            pb = tl.poleBasePos;
            if strcmp(tl.mountType, 'pole_vertical')
                poleTop = [pb(1), pb(2), tl.position(3)];
                [canvas, depthMap] = SyntheticCameraRenderer.drawCylinderSegment( ...
                    canvas, depthMap, mode, intr, H, W, R_world2cam, t_cam, C_world, ...
                    pb, poleTop, tl.poleRadius, poleCol);
            else
                gantryZ = tl.position(3) + 0.5 * tl.housingSize(3) + 0.25;
                poleTop = [pb(1), pb(2), gantryZ];
                [canvas, depthMap] = SyntheticCameraRenderer.drawCylinderSegment( ...
                    canvas, depthMap, mode, intr, H, W, R_world2cam, t_cam, C_world, ...
                    pb, poleTop, tl.poleRadius, poleCol);
                armEnd = [tl.position(1), tl.position(2), gantryZ];
                [canvas, depthMap] = SyntheticCameraRenderer.drawCylinderSegment( ...
                    canvas, depthMap, mode, intr, H, W, R_world2cam, t_cam, C_world, ...
                    poleTop, armEnd, 0.10, poleCol);
                % Vertical drop hanger
                [canvas, depthMap] = SyntheticCameraRenderer.drawCylinderSegment( ...
                    canvas, depthMap, mode, intr, H, W, R_world2cam, t_cam, C_world, ...
                    armEnd, [tl.position(1), tl.position(2), tl.position(3) + 0.5*tl.housingSize(3)], 0.06, poleCol);
            end

            % 2. Draw dark rectangular housing box
            [forwardDir, leftDir, upDir] = TrafficLightRig.getAxes(tl.yawDeg);
            housingDark = [20, 22, 24] * max(0.75, amb);
            [canvas, depthMap, hMask] = SyntheticCameraRenderer.drawOrientedBox( ...
                canvas, depthMap, mode, intr, H, W, R_world2cam, t_cam, C_world, ...
                tl.position, tl.housingSize, forwardDir, leftDir, upDir, housingDark);

            if ~any(hMask(:))
                return;
            end

            lMeta.inFov = true;
            lMeta.housingMask = hMask;
            [rr, cc] = find(hMask);
            x1 = min(cc); x2 = max(cc); y1 = min(rr); y2 = max(rr);
            lMeta.bbox = [x1, y1, x2 - x1 + 1, y2 - y1 + 1];

            % 3. Draw 3 bulbs on front face (-forwardDir) if camera is on front side
            faceNormal = -forwardDir;
            dirToCam = C_world' - tl.position;
            distToCam = norm(dirToCam);
            cosView = dot(faceNormal, dirToCam / max(1e-6, distToCam));

            if cosView <= 0.08
                % Viewed from behind or sharp oblique angle (>85 deg): visor hides bulbs
                return;
            end

            % Visor/louver attenuation for off-axis lights (e.g. yawDeg=35 or 90)
            visorScale = min(1.0, max(0.0, (cosView - 0.12) / 0.50));
            centers = TrafficLightRig.getBulbWorldCenters(tl);
            [uvBulbs, zBulbs, validBulbs] = SyntheticCameraRenderer.projectPoints( ...
                centers, mode, intr, R_world2cam, t_cam);

            % Estimate pixel radii for elliptical projected bulb
            if strcmp(mode, 'pinhole')
                fx = intr.K(1,1); fy = intr.K(2,2);
            else
                fx = intr.MappingCoefficients(1); fy = fx;
            end

            unlitColors = [42, 20, 20; 42, 38, 18; 18, 42, 24];
            litColors   = [255, 38, 32; 255, 212, 18; 22, 245, 95];
            % Note: TrafficLightRig state convention: 1=Green, 2=Yellow, 3=Red
            % Bulb rows in centers: row 1=Red, row 2=Yellow, row 3=Green
            litRow = 4 - round(tl.state); % 1(Green)->row 3, 2(Yellow)->row 2, 3(Red)->row 1

            for b = 1:3
                if ~validBulbs(b) || zBulbs(b) <= 0.8
                    continue;
                end
                uc = uvBulbs(b, 1);
                vc = uvBulbs(b, 2);
                if uc < -10 || uc > W + 10 || vc < -10 || vc > H + 10
                    continue;
                end
                ru = max(1.1, fx * tl.bulbRadius / zBulbs(b) * max(0.25, cosView));
                rv = max(1.1, fy * tl.bulbRadius / zBulbs(b));

                isLit = (b == litRow) && (visorScale > 0.05);
                if isLit
                    baseCol = unlitColors(b,:) * (1 - visorScale) + litColors(b,:) * visorScale;
                    [canvas, bMask] = SyntheticCameraRenderer.drawLitBulb( ...
                        canvas, uc, vc, ru, rv, baseCol, visorScale, H, W);
                    lMeta.bulbMask = lMeta.bulbMask | bMask;
                    lMeta.litBulbCenterPx = [uc, vc];
                else
                    [canvas, ~] = SyntheticCameraRenderer.drawUnlitBulb( ...
                        canvas, uc, vc, ru, rv, unlitColors(b,:) * amb, H, W);
                end
            end
        end

        function [canvas, depthMap, alphaMap] = drawTree( ...
                canvas, depthMap, mode, intr, H, W, R_world2cam, t_cam, C_world, tree, weather)
            alphaMap = zeros(H, W);
            amb = max(0.35, min(1.15, weather.ambientScale));
            trunkCol = [76, 54, 36] * amb;

            % Draw trunk cylinder
            trunkTop = tree.position + [0, 0, tree.trunkHeight];
            [canvas, depthMap, trunkMask] = SyntheticCameraRenderer.drawCylinderSegment( ...
                canvas, depthMap, mode, intr, H, W, R_world2cam, t_cam, C_world, ...
                tree.position, trunkTop, tree.trunkRadius, trunkCol);
            alphaMap(trunkMask) = 1.0;

            % Draw multi-lobe 3D canopy spheres with organic leaf texture
            blobs = TreeOccluder.getCanopySubSpheres(tree);
            dists = vecnorm(blobs(:,1:3) - C_world', 2, 2);
            [~, order] = sort(dists, 'descend');

            if strcmp(mode, 'pinhole')
                fx = intr.K(1,1); fy = intr.K(2,2);
            else
                fx = intr.MappingCoefficients(1); fy = fx;
            end

            foliageBase = [ ...
                38, 76, 33; ...
                46, 88, 38; ...
                32, 66, 28; ...
                54, 96, 42];

            for k = 1:size(blobs, 1)
                idx = order(k);
                center = blobs(idx, 1:3);
                rad = blobs(idx, 4);
                [uv, zc, valid] = SyntheticCameraRenderer.projectPoints( ...
                    center, mode, intr, R_world2cam, t_cam);
                if ~valid || zc <= 0.8
                    continue;
                end
                ru = fx * rad / zc;
                rv = fy * rad / zc;
                uc = uv(1); vc = uv(2);

                u1 = max(1, floor(uc - ru)); u2 = min(W, ceil(uc + ru));
                v1 = max(1, floor(vc - rv)); v2 = min(H, ceil(vc + rv));
                if u1 > u2 || v1 > v2
                    continue;
                end

                [ug, vg] = meshgrid(u1:u2, v1:v2);
                r2 = ((ug - uc) / max(0.5, ru)).^2 + ((vg - vc) / max(0.5, rv)).^2;
                inDisk = r2 <= 1.0;
                if ~any(inDisk(:))
                    continue;
                end

                % Deterministic organic foliage texture with leaf gaps near fringe
                leafTex = 0.5 + 0.25 * sin(0.75 * ug + 0.45 * vg + tree.seed) + ...
                                0.25 * cos(0.55 * ug - 0.85 * vg + idx * 1.7);
                edgeFade = max(0, 1 - 0.35 * r2);
                alphaSub = zeros(size(r2));
                leafMask = inDisk & ((r2 < 0.72) | (leafTex > 0.38));
                alphaSub(leafMask) = min(1.0, tree.opacity * (0.85 + 0.15 * leafTex(leafMask)) .* edgeFade(leafMask) / 0.72);
                alphaSub(r2 < 0.55 & leafMask) = tree.opacity;

                col = foliageBase(mod(idx-1, 4)+1, :) * amb;
                subC = canvas(v1:v2, u1:u2, :);
                for ch = 1:3
                    shadeMod = (0.84 + 0.28 * leafTex) * col(ch);
                    subC(:,:,ch) = subC(:,:,ch) .* (1 - alphaSub) + shadeMod .* alphaSub;
                end
                canvas(v1:v2, u1:u2, :) = subC;

                % Update depth where canopy has solid opacity
                subD = depthMap(v1:v2, u1:u2);
                solid = alphaSub > 0.45;
                subD(solid) = min(subD(solid), dists(idx));
                depthMap(v1:v2, u1:u2) = subD;

                subA = alphaMap(v1:v2, u1:u2);
                alphaMap(v1:v2, u1:u2) = 1 - (1 - subA) .* (1 - alphaSub);
            end
        end

        function lightInfo = accumulateOcclusion(lightInfo, activeIdx, occMask, alphaVal, occDist)
            for idx = activeIdx
                if occDist < lightInfo(idx).lightDist
                    m = occMask & lightInfo(idx).housingMask;
                    if any(m(:))
                        w = lightInfo(idx).occludedWeight;
                        w(m) = 1 - (1 - w(m)) * (1 - alphaVal);
                        lightInfo(idx).occludedWeight = w;
                    end
                    mb = occMask & lightInfo(idx).bulbMask;
                    if any(mb(:))
                        wb = lightInfo(idx).bulbOccludedWeight;
                        wb(mb) = 1 - (1 - wb(mb)) * (1 - alphaVal);
                        lightInfo(idx).bulbOccludedWeight = wb;
                    end
                end
            end
        end

        function lightInfo = accumulateOcclusionMap(lightInfo, activeIdx, alphaMap, occDist)
            for idx = activeIdx
                if occDist < lightInfo(idx).lightDist
                    m = (alphaMap > 0) & lightInfo(idx).housingMask;
                    if any(m(:))
                        w = lightInfo(idx).occludedWeight;
                        w(m) = 1 - (1 - w(m)) .* (1 - alphaMap(m));
                        lightInfo(idx).occludedWeight = w;
                    end
                    mb = (alphaMap > 0) & lightInfo(idx).bulbMask;
                    if any(mb(:))
                        wb = lightInfo(idx).bulbOccludedWeight;
                        wb(mb) = 1 - (1 - wb(mb)) .* (1 - alphaMap(mb));
                        lightInfo(idx).bulbOccludedWeight = wb;
                    end
                end
            end
        end

        function [canvas, depthMap, maskAll] = drawOrientedBox( ...
                canvas, depthMap, mode, intr, H, W, R_world2cam, t_cam, C_world, ...
                center, boxSize, fwd, lft, up, color)
            hd = 0.5 * boxSize(1);
            hw = 0.5 * boxSize(2);
            hh = 0.5 * boxSize(3);
            signs = [-1 -1 -1; -1 1 -1; -1 1 1; -1 -1 1; ...
                      1 -1 -1;  1 1 -1;  1 1 1;  1 -1 1];
            verts = center + signs(:,1)*(hd*fwd) + signs(:,2)*(hw*lft) + signs(:,3)*(hh*up);
            faces = [1 2 3 4; 5 8 7 6; 1 4 8 5; 2 6 7 3; 4 3 7 8; 1 5 6 2];
            normals = [-fwd; fwd; -lft; lft; up; -up];
            faceShade = [1.0, 0.85, 0.90, 0.90, 1.05, 0.80];

            maskAll = false(H, W);
            for f = 1:6
                fc = mean(verts(faces(f,:), :), 1);
                if dot(normals(f,:), C_world' - fc) <= 0
                    continue;
                end
                poly3d = verts(faces(f,:), :);
                [uv, zc, valid] = SyntheticCameraRenderer.projectPoints( ...
                    poly3d, mode, intr, R_world2cam, t_cam);
                if ~all(valid) || any(zc <= 0.5)
                    continue;
                end
                [canvas, depthMap, qm] = SyntheticCameraRenderer.fillQuad( ...
                    canvas, depthMap, uv(:,1), uv(:,2), color * faceShade(f), norm(fc - C_world'), H, W, 1.0);
                maskAll = maskAll | qm;
            end
        end

        function [canvas, depthMap, mask] = drawCylinderSegment( ...
                canvas, depthMap, mode, intr, H, W, R_world2cam, t_cam, C_world, ...
                p1, p2, rad, color)
            mask = false(H, W);
            axisVec = p2 - p1;
            L = norm(axisVec);
            if L < 1e-4, return; end
            dir = axisVec / L;
            mid = 0.5 * (p1 + p2);
            toCam = C_world' - mid;
            perp = cross(dir, toCam);
            pn = norm(perp);
            if pn < 1e-4
                perp = [0 1 0];
            else
                perp = perp / pn;
            end
            quad3d = [p1 - rad*perp; p1 + rad*perp; p2 + rad*perp; p2 - rad*perp];
            [uv, zc, valid] = SyntheticCameraRenderer.projectPoints(quad3d, mode, intr, R_world2cam, t_cam);
            if ~all(valid) || any(zc <= 0.5)
                return;
            end
            [canvas, depthMap, mask] = SyntheticCameraRenderer.fillQuad( ...
                canvas, depthMap, uv(:,1), uv(:,2), color, norm(mid - C_world'), H, W, 1.0);
        end

        function [canvas, bMask] = drawLitBulb(canvas, uc, vc, ru, rv, col, visorScale, H, W)
            bMask = false(H, W);
            haloMult = 2.1;
            u1 = max(1, floor(uc - haloMult*ru)); u2 = min(W, ceil(uc + haloMult*ru));
            v1 = max(1, floor(vc - haloMult*rv)); v2 = min(H, ceil(vc + haloMult*rv));
            if u1 > u2 || v1 > v2, return; end

            [ug, vg] = meshgrid(u1:u2, v1:v2);
            r2 = ((ug - uc) / max(0.75, ru)).^2 + ((vg - vc) / max(0.75, rv)).^2;
            core = r2 <= 1.05;
            bMask(v1:v2, u1:u2) = core;

            sub = canvas(v1:v2, u1:u2, :);
            glow = visorScale * 0.42 * exp(-1.15 * max(0, r2 - 0.85));
            glow(core) = 0;
            coreWt = zeros(size(r2));
            coreWt(core) = max(0.78, 1.05 - 0.22 * r2(core));

            for ch = 1:3
                c = sub(:,:,ch);
                c = min(255, c + glow * col(ch));
                c(core) = min(255, coreWt(core) * col(ch));
                sub(:,:,ch) = c;
            end
            canvas(v1:v2, u1:u2, :) = sub;
        end

        function [canvas, bMask] = drawUnlitBulb(canvas, uc, vc, ru, rv, col, H, W)
            bMask = false(H, W);
            u1 = max(1, floor(uc - ru)); u2 = min(W, ceil(uc + ru));
            v1 = max(1, floor(vc - rv)); v2 = min(H, ceil(vc + rv));
            if u1 > u2 || v1 > v2, return; end

            [ug, vg] = meshgrid(u1:u2, v1:v2);
            r2 = ((ug - uc) / max(0.75, ru)).^2 + ((vg - vc) / max(0.75, rv)).^2;
            core = r2 <= 1.0;
            if ~any(core(:)), return; end
            bMask(v1:v2, u1:u2) = core;

            sub = canvas(v1:v2, u1:u2, :);
            for ch = 1:3
                c = sub(:,:,ch);
                c(core) = col(ch);
                sub(:,:,ch) = c;
            end
            canvas(v1:v2, u1:u2, :) = sub;
        end

        function [canvas, depthMap, qMask] = fillQuad(canvas, depthMap, vx, vy, col, quadDist, H, W, alpha)
            qMask = false(H, W);
            u1 = max(1, floor(min(vx))); u2 = min(W, ceil(max(vx)));
            v1 = max(1, floor(min(vy))); v2 = min(H, ceil(max(vy)));
            if u1 > u2 || v1 > v2
                return;
            end
            [ug, vg] = meshgrid(u1:u2, v1:v2);
            % Half-plane winding check (supports both CW and CCW quads)
            e1 = (vx(2)-vx(1))*(vg-vy(1)) - (vy(2)-vy(1))*(ug-vx(1));
            e2 = (vx(3)-vx(2))*(vg-vy(2)) - (vy(3)-vy(2))*(ug-vx(2));
            e3 = (vx(4)-vx(3))*(vg-vy(3)) - (vy(4)-vy(3))*(ug-vx(3));
            e4 = (vx(1)-vx(4))*(vg-vy(4)) - (vy(1)-vy(4))*(ug-vx(4));
            inside = ((e1 >= -1e-6) & (e2 >= -1e-6) & (e3 >= -1e-6) & (e4 >= -1e-6)) | ...
                     ((e1 <=  1e-6) & (e2 <=  1e-6) & (e3 <=  1e-6) & (e4 <=  1e-6));
            if ~any(inside(:))
                return;
            end
            qMask(v1:v2, u1:u2) = inside;

            subC = canvas(v1:v2, u1:u2, :);
            for ch = 1:3
                c = subC(:,:,ch);
                if alpha >= 0.999
                    c(inside) = col(ch);
                else
                    c(inside) = c(inside)*(1 - alpha) + col(ch)*alpha;
                end
                subC(:,:,ch) = c;
            end
            canvas(v1:v2, u1:u2, :) = subC;
            if alpha > 0.4
                subD = depthMap(v1:v2, u1:u2);
                subD(inside) = min(subD(inside), quadDist);
                depthMap(v1:v2, u1:u2) = subD;
            end
        end

        function [uv, zCam, valid] = projectPoints(ptsWorld, mode, intr, R_world2cam, t_cam)
            n = size(ptsWorld, 1);
            pCam = (R_world2cam * ptsWorld' + t_cam)'; % Nx3
            zCam = pCam(:, 3);
            valid = zCam > 0.5;
            uv = nan(n, 2);
            if ~any(valid), return; end

            if strcmp(mode, 'pinhole')
                K = intr.K;
                xN = pCam(valid, 1) ./ zCam(valid);
                yN = pCam(valid, 2) ./ zCam(valid);
                uv(valid, 1) = K(1,1)*xN + K(1,2)*yN + K(1,3);
                uv(valid, 2) = K(2,2)*yN + K(2,3);
            else
                uvV = world2img(pCam(valid, :), rigidtform3d(eye(3), [0 0 0]), intr);
                uv(valid, :) = uvV;
            end
        end

        function canvas = applyWeatherEffects(canvas, depthMap, mode, intr, H, W, R_world2cam, weather, frameSeed)
            % 1. Beer-Lambert Fog Attenuation using per-pixel depth
            if weather.fogDensity > 0.01
                sigma = 0.025 * weather.fogDensity;
                dEff = min(depthMap, 165.0);
                fogAlpha = 1 - exp(-sigma * dEff);
                fogAlpha = min(0.92, fogAlpha);
                fogCol = [194, 200, 208];
                for ch = 1:3
                    canvas(:,:,ch) = canvas(:,:,ch) .* (1 - fogAlpha) + fogCol(ch) * fogAlpha;
                end
            end

            % 2. Rain Streaks & Overcast Contrast Reduction
            if weather.rainIntensity > 0.01
                rs = RandStream('mt19937ar', 'Seed', frameSeed);
                ri = weather.rainIntensity;
                nDrops = round(140 * ri);
                xs = randi(rs, [1, W], nDrops, 1);
                ys = randi(rs, [1, H], nDrops, 1);
                lens = randi(rs, [14, 34], nDrops, 1);
                slopes = 0.14 + 0.06 * rand(rs, nDrops, 1);
                for i = 1:nDrops
                    L = lens(i);
                    t = (0:L)';
                    uIdx = round(xs(i) + slopes(i) * t);
                    vIdx = round(ys(i) + t);
                    ok = uIdx >= 1 & uIdx <= W & vIdx >= 1 & vIdx <= H;
                    if any(ok)
                        lin = sub2ind([H, W], vIdx(ok), uIdx(ok));
                        sBoost = 28 + 30 * ri;
                        for ch = 1:3
                            c = canvas(:,:,ch);
                            c(lin) = min(255, c(lin) * 0.78 + sBoost + 45);
                            canvas(:,:,ch) = c;
                        end
                    end
                end
                % Subtle sensor noise in rain
                noise = (randn(rs, H, W, 3) * (3.5 * ri));
                canvas = canvas + noise;
            end

            % 3. Sun Glare Bloom & Lens Flare
            if weather.glareIntensity > 0.01
                gi = weather.glareIntensity;
                ca = cosd(weather.sunAltitudeDeg);
                sunDirWorld = [ca * cosd(weather.sunAzimuthDeg); ...
                               ca * sind(weather.sunAzimuthDeg); ...
                               sind(weather.sunAltitudeDeg)];
                sunCam = R_world2cam * sunDirWorld;
                if sunCam(3) > 0.1
                    sunPt = sunCam' * 100.0;
                    if strcmp(mode, 'pinhole')
                        K = intr.K;
                        uSun = K(1,1)*(sunPt(1)/sunPt(3)) + K(1,3);
                        vSun = K(2,2)*(sunPt(2)/sunPt(3)) + K(2,3);
                    else
                        uvS = world2img(sunPt, rigidtform3d(eye(3), [0 0 0]), intr);
                        uSun = uvS(1); vSun = uvS(2);
                    end
                    [ug, vg] = meshgrid(1:W, 1:H);
                    distSun = hypot((ug - uSun) / (0.28 * W), (vg - vSun) / (0.28 * H));
                    flare = gi * (0.95 * exp(-2.4 * distSun.^2) + 0.35 * exp(-0.45 * distSun));
                    % Horizontal anamorphic streak
                    streak = gi * 0.32 * exp(-abs(vg - vSun) / 6.0) .* exp(-abs(ug - uSun) / (0.35 * W));
                    glareTotal = min(1.0, flare + streak);
                    glareRGB = [255, 244, 218];
                    % Veiling glare contrast washout + additive bloom
                    veil = 0.22 * gi;
                    for ch = 1:3
                        canvas(:,:,ch) = canvas(:,:,ch) * (1 - veil) + 175 * veil;
                        canvas(:,:,ch) = min(255, canvas(:,:,ch) .* (1 - 0.55 * glareTotal) + glareRGB(ch) * glareTotal);
                    end
                end
            end
        end

        function canvas = applyCameraSensorEffects(canvas, intr, H, W, frameSeed, sensorEffects)
            if ~isstruct(sensorEffects)
                return;
            end
            vig = 0.0;
            noiseStd = 0.0;
            if isfield(sensorEffects, 'vignetteStrength') && ~isempty(sensorEffects.vignetteStrength)
                vig = double(sensorEffects.vignetteStrength);
            end
            if isfield(sensorEffects, 'sensorNoiseStd') && ~isempty(sensorEffects.sensorNoiseStd)
                noiseStd = double(sensorEffects.sensorNoiseStd);
            end
            if vig <= 0 && noiseStd <= 0
                return;
            end

            % Radial optical vignetting (cos^4-like falloff around optical center)
            if vig > 0
                cx = intr.K(1, 3);
                cy = intr.K(2, 3);
                [ug, vg] = meshgrid(1:W, 1:H);
                rMax = hypot(max(cx, W - cx), max(cy, H - cy));
                rNorm = hypot(ug - cx, vg - cy) / max(1.0, rMax);
                vigGain = max(0.35, 1.0 - min(0.85, vig) * (rNorm .^ 2));
                for ch = 1:3
                    canvas(:,:,ch) = canvas(:,:,ch) .* vigGain;
                end
            end

            % Deterministic Gaussian sensor readout noise (normalized [0,1] std -> 8-bit DN)
            if noiseStd > 0
                seedVal = mod(round(abs(frameSeed)) + 1777, 2^31 - 1);
                rs = RandStream('mt19937ar', 'Seed', max(1, seedVal));
                sigmaDN = 255.0 * noiseStd;
                canvas = canvas + randn(rs, H, W, 3) * sigmaDN;
            end
        end

        function gtMeta = buildGtMeta(ego, C_world, lights, leads, pinMeta, fishMeta, imgSize, fishSize)
            nL = numel(lights);
            lightMeta = repmat(struct( ...
                'id', 0, 'state', 0, 'mountType', '', 'isPrimaryForEgo', false, ...
                'inFov', false, 'bbox', [], 'fisheyeBbox', [], 'litBulbCenterPx', [], ...
                'occlusionFraction', 0.0, 'bulbOcclusionFraction', 0.0, ...
                'trueDistanceM', Inf, 'longitudinalDistM', Inf, 'stopLineDistM', Inf), max(nL, 1), 1);

            primaryIdx = 0;
            for i = 1:nL
                tl = lights(i);
                pm = pinMeta.lights(i);
                occFrac = 0.0;
                bulbOccFrac = 0.0;
                if pm.inFov && any(pm.housingMask(:))
                    occFrac = sum(pm.occludedWeight(pm.housingMask)) / nnz(pm.housingMask);
                end
                if pm.inFov && any(pm.bulbMask(:))
                    bulbOccFrac = sum(pm.bulbOccludedWeight(pm.bulbMask)) / nnz(pm.bulbMask);
                end
                fBbox = [];
                if ~isempty(fishMeta.lights) && numel(fishMeta.lights) >= i
                    fBbox = fishMeta.lights(i).bbox;
                end
                dTrue = norm(tl.position - C_world');
                dLong = tl.position(1) - ego.x;
                dStop = tl.stopLinePos(1) - ego.x;

                lightMeta(i).id = tl.id;
                lightMeta(i).state = tl.state;
                lightMeta(i).mountType = tl.mountType;
                lightMeta(i).isPrimaryForEgo = tl.isPrimaryForEgo;
                lightMeta(i).inFov = pm.inFov;
                lightMeta(i).bbox = pm.bbox;
                lightMeta(i).fisheyeBbox = fBbox;
                lightMeta(i).litBulbCenterPx = pm.litBulbCenterPx;
                lightMeta(i).occlusionFraction = min(1.0, max(0.0, occFrac));
                lightMeta(i).bulbOcclusionFraction = min(1.0, max(0.0, bulbOccFrac));
                lightMeta(i).trueDistanceM = dTrue;
                lightMeta(i).longitudinalDistM = dLong;
                lightMeta(i).stopLineDistM = dStop;
                if tl.isPrimaryForEgo && primaryIdx == 0
                    primaryIdx = i;
                end
            end
            if nL == 0
                lightMeta = struct([]);
            end

            nV = numel(leads);
            leadMeta = repmat(struct('actorID', 0, 'bbox', [], 'trueDistanceM', Inf), max(nV, 1), 1);
            for i = 1:nV
                leadMeta(i).actorID = leads(i).actorID;
                if ~isempty(pinMeta.leads) && numel(pinMeta.leads) >= i
                    leadMeta(i).bbox = pinMeta.leads(i).bbox;
                end
                leadMeta(i).trueDistanceM = norm(leads(i).position(1:3) - [ego.x, ego.y, ego.z]);
            end
            if nV == 0
                leadMeta = struct([]);
            end

            primBbox = [];
            primOcc = 0.0;
            primDist = Inf;
            if primaryIdx > 0
                primBbox = lightMeta(primaryIdx).bbox;
                primOcc = lightMeta(primaryIdx).occlusionFraction;
                primDist = lightMeta(primaryIdx).trueDistanceM;
            end

            gtMeta = struct( ...
                'imageSize', imgSize, ...
                'fisheyeSize', fishSize, ...
                'lights', lightMeta, ...
                'primaryLightIndex', primaryIdx, ...
                'primaryBbox', primBbox, ...
                'primaryOcclusionFraction', primOcc, ...
                'primaryTrueDistanceM', primDist, ...
                'leadVehicles', leadMeta);
        end
    end
end
