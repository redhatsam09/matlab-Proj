function cfg = createUSCityIntersectionScenario(presetName, options)
%CREATEUSCITYINTERSECTIONSCENARIO Build US City Block intersection scenario & sensor config.
%   cfg = createUSCityIntersectionScenario(presetName, options)
%
%   Supported presets:
%     'baseline', 'lead_vehicle_red', 'tree_occlusion_partial',
%     'tree_occlusion_heavy', 'hanging_horizontal', 'hanging_vertical',
%     'pole_mounted', 'multi_orientation', 'weather_rain',
%     'weather_fog', 'weather_glare'

    if nargin < 1 || isempty(presetName)
        presetName = 'baseline';
    end
    if nargin < 2 || isempty(options)
        options = struct();
    end
    presetName = lower(char(presetName));

    validPresets = { ...
        'baseline', 'lead_vehicle_red', 'tree_occlusion_partial', ...
        'tree_occlusion_heavy', 'hanging_horizontal', 'hanging_vertical', ...
        'pole_mounted', 'multi_orientation', 'weather_rain', ...
        'weather_fog', 'weather_glare'};
    if ~ismember(presetName, validPresets)
        error('createUSCityIntersectionScenario:UnknownPreset', ...
            'Unknown preset "%s".', presetName);
    end

    dt = getOpt(options, 'dt', 0.05);
    simDuration = getOpt(options, 'simDuration', 22.0);
    egoInitSpeed = getOpt(options, 'egoSpeed', 11.5);

    % Traffic light timing schedule: default Red 10s -> Green 10s -> Yellow 3s
    % For hanging_horizontal & pole_mounted, start on Green (2.5s) -> Yellow (3.0s) -> Red (7.0s)
    % so closed-loop evaluation exercises all 3 signal states including Yellow negotiation.
    defaultInitState = 3;
    defaultGreenDur = 10.0;
    defaultYellowDur = 3.0;
    defaultRedDur = 10.0;
    if ismember(presetName, {'hanging_horizontal', 'pole_mounted'})
        defaultInitState = 1;
        defaultGreenDur = 2.5;
        defaultYellowDur = 3.0;
        defaultRedDur = 7.0;
    end
    tlPhaseSchedule = struct( ...
        'greenDur', getOpt(options, 'greenDur', defaultGreenDur), ...
        'yellowDur', getOpt(options, 'yellowDur', defaultYellowDur), ...
        'redDur', getOpt(options, 'redDur', defaultRedDur), ...
        'initialState', getOpt(options, 'initialState', defaultInitState));

    % Select light rig layout, tree occlusion preset, weather, and lead vehicle
    lightMode = 'hanging_vertical';
    treeLevel = 'baseline';
    weatherName = 'clear';
    hasLeadVehicle = false;

    switch presetName
        case 'baseline'
            lightMode = 'hanging_vertical';
            treeLevel = 'baseline';
            weatherName = 'clear';
        case 'lead_vehicle_red'
            lightMode = 'hanging_vertical';
            treeLevel = 'baseline';
            weatherName = 'clear';
            hasLeadVehicle = true;
        case 'tree_occlusion_partial'
            lightMode = 'hanging_vertical';
            treeLevel = 'partial';
            weatherName = 'clear';
        case 'tree_occlusion_heavy'
            lightMode = 'hanging_vertical';
            treeLevel = 'heavy';
            weatherName = 'clear';
        case 'hanging_horizontal'
            lightMode = 'hanging_horizontal';
            treeLevel = 'baseline';
            weatherName = 'clear';
        case 'hanging_vertical'
            lightMode = 'hanging_vertical';
            treeLevel = 'baseline';
            weatherName = 'clear';
        case 'pole_mounted'
            lightMode = 'pole_mounted';
            treeLevel = 'baseline';
            weatherName = 'clear';
        case 'multi_orientation'
            lightMode = 'multi_orientation';
            treeLevel = 'baseline';
            weatherName = 'clear';
        case 'weather_rain'
            lightMode = 'hanging_vertical';
            treeLevel = 'baseline';
            weatherName = 'rain';
        case 'weather_fog'
            lightMode = 'hanging_vertical';
            treeLevel = 'baseline';
            weatherName = 'fog';
        case 'weather_glare'
            lightMode = 'hanging_vertical';
            treeLevel = 'baseline';
            weatherName = 'glare';
    end

    lights = TrafficLightRig.buildIntersection(lightMode, tlPhaseSchedule.initialState);
    trees = TreeOccluder.createPreset(treeLevel);
    weather = WeatherModel.create(weatherName);

    % Build drivingScenario aligned with sim3d_USCityBlock intersection at x=-20.6, y=0
    % Stop line for eastbound traffic (+X) sits at x = -31.2, y = -1.9.
    % Ego starts at x = -91.2 (60.0 m from stop line, 80.0 m from far gantry).
    scenario = drivingScenario('SampleTime', dt, 'StopTime', simDuration);
    road(scenario, [-140 0 0; 120 0 0], 'Lanes', lanespec([1 1], 'Width', 3.8));
    road(scenario, [-20.6 -100 0; -20.6 100 0], 'Lanes', lanespec([2 2], 'Width', 3.4));

    egoInitialPose = struct( ...
        'x', -91.2, ...
        'y', -1.9, ...
        'z', 0.0, ...
        'yawDeg', 0.0, ...
        'speed', egoInitSpeed);

    ego = vehicle(scenario, ...
        'ClassID', 1, ...
        'Position', [egoInitialPose.x, egoInitialPose.y, 0], ...
        'Yaw', egoInitialPose.yawDeg, ...
        'Velocity', [egoInitSpeed, 0, 0], ...
        'Length', 4.7, 'Width', 1.8, 'Height', 1.4, ...
        'Name', 'EgoVehicle');
    assert(ego.ActorID == 1, 'Ego vehicle must have ActorID == 1.');

    leadVehicles = struct('actorID', {}, 'position', {}, 'yawDeg', {}, 'speed', {}, 'isBraking', {});
    if hasLeadVehicle
        leadInitX = getOpt(options, 'leadInitialX', -62.0);
        leadInitSpeed = getOpt(options, 'leadSpeed', 9.0);
        if tlPhaseSchedule.initialState == 3
            leadWaitTime = max(1.0, tlPhaseSchedule.redDur - 5.2);
        else
            leadWaitTime = 0.0;
        end
        lead = vehicle(scenario, ...
            'ClassID', 1, ...
            'Position', [leadInitX, -1.9, 0], ...
            'Yaw', 0, ...
            'Length', 4.7, 'Width', 1.8, 'Height', 1.4, ...
            'Name', 'LeadVehicle');
        wps = [leadInitX, -1.9, 0; ...
               -45.0, -1.9, 0; ...
               -34.0, -1.9, 0; ...
               -11.2, -1.9, 0; ...
                45.0, -1.9, 0];
        spd = [leadInitSpeed; 7.0; 0.0; 8.5; 11.5];
        wt  = [0; 0; leadWaitTime; 0; 0];
        trajectory(lead, wps, spd, wt);

        leadVehicles = struct( ...
            'actorID', lead.ActorID, ...
            'position', [leadInitX, -1.9, 0], ...
            'yawDeg', 0, ...
            'speed', leadInitSpeed, ...
            'isBraking', false);
    end

    % Straight reference path along eastbound lane center y = -1.9
    nPath = 200;
    refPath = [linspace(egoInitialPose.x, 45.0, nPath)', -1.9 * ones(nPath, 1)];

    % Load built-in US City Block map, spatial reference, and camera calibrations
    drivingDataDir = fullfile(matlabroot, 'toolbox', 'driving', 'core', 'drivingdata');
    imgPath = fullfile(drivingDataDir, 'sim3d_USCityBlock.jpg');
    srMat = load(fullfile(drivingDataDir, 'sim3d_SpatialReferences.mat'));
    fishMat = load(fullfile(drivingDataDir, 'fisheyeCameraIntrinsics.mat'));

    usCityMap = struct( ...
        'imagePath', imgPath, ...
        'spatialRef', srMat.spatialReference.USCityBlock);

    cameraProfileName = lower(char(string(getOpt(options, 'cameraProfile', 'default_fcw'))));
    if strcmp(cameraProfileName, 'default_fcw')
        fcwMat = load(fullfile(drivingDataDir, 'FCWDemoMonoCameraSensor.mat'));
        cameraSensor = fcwMat.sensor;
        camInfo = [];
    else
        camInfo = createCustomCameraSensor(cameraProfileName, options);
        cameraSensor = camInfo.sensor;
    end

    cfg = struct( ...
        'name', presetName, ...
        'dt', dt, ...
        'simDuration', simDuration, ...
        'scenario', scenario, ...
        'egoInitialPose', egoInitialPose, ...
        'refPath', refPath, ...
        'lights', lights, ...
        'trees', trees, ...
        'weather', weather, ...
        'tlPhaseSchedule', tlPhaseSchedule, ...
        'usCityMap', usCityMap, ...
        'leadVehicles', leadVehicles, ...
        'cameraSensor', cameraSensor, ...
        'fisheyeIntrinsics', fishMat.intrinsics);

    if ~isempty(camInfo)
        cfg.cameraProfile = camInfo;
        cfg.cameraCfg = struct( ...
            'cameraSensor', camInfo.sensor, ...
            'usCityMap', usCityMap, ...
            'fisheyeIntrinsics', fishMat.intrinsics, ...
            'cameraProfileMeta', camInfo);
    end
end

function val = getOpt(opts, fieldName, defaultVal)
    if isstruct(opts) && isfield(opts, fieldName) && ~isempty(opts.(fieldName))
        val = opts.(fieldName);
    else
        val = defaultVal;
    end
end
