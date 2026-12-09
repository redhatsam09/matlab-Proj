function [img, fisheyeImg, gtMeta] = renderCameraFrame(egoPose, lights, leadVehicles, trees, weather, cameraCfg)
%RENDERCAMERAFRAME Convenience wrapper delegating to SyntheticCameraRenderer.renderCameraFrame.
    if nargin < 2, lights = []; end
    if nargin < 3, leadVehicles = []; end
    if nargin < 4, trees = []; end
    if nargin < 5, weather = []; end
    if nargin < 6, cameraCfg = []; end

    if nargout >= 2
        [img, fisheyeImg, gtMeta] = SyntheticCameraRenderer.renderCameraFrame( ...
            egoPose, lights, leadVehicles, trees, weather, cameraCfg);
    else
        img = SyntheticCameraRenderer.renderCameraFrame( ...
            egoPose, lights, leadVehicles, trees, weather, cameraCfg);
    end
end
