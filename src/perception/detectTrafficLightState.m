function tlDet = detectTrafficLightState(img, prevTrackState, options)
%DETECTTRAFFICLIGHTSTATE Detect traffic light color state and housing bbox from pixels.
%   tlDet = detectTrafficLightState(img, prevTrackState, options) detects
%   forward-facing traffic light housings and active Red/Yellow/Green bulbs
%   using purely image-pixel Computer Vision / Image Processing methods
%   (adaptive haze/glare normalization, CLAHE, HSV+LAB+opponent color
%   segmentation, morphological filtering, dark rectangular housing contrast
%   verification for horizontal and vertical mounts, forward-corridor
%   candidate scoring, optional fisheye fallback, and temporal hysteresis).
%
%   Outputs:
%     tlDet.state          - int32: 0=Unknown, 1=Green, 2=Yellow, 3=Red
%     tlDet.stateLabel     - char: 'Unknown' | 'Green' | 'Yellow' | 'Red'
%     tlDet.confidence     - double in [0, 1]
%     tlDet.bbox           - [1x4] [x, y, w, h] or []
%     tlDet.allCandidates  - struct array of detected housing/bulb candidates
%     tlDet.nextTrackState - struct for temporal persistence on next frame

if nargin < 2
    prevTrackState = [];
end
if nargin < 3 || isempty(options)
    options = struct();
end

prevState = normalizeTrackState(prevTrackState);

% Validate input image
if isempty(img) || ndims(img) < 3 || size(img, 3) < 3
    tlDet = applyTemporalFilter(int32(0), 0.0, [], emptyCandidateArray(), 'pinhole', [], prevState);
    return;
end

imgD = toDoubleRGB(img);

% 1. Primary pinhole detection pass
[rawState, rawConf, rawBbox, allCandidates, bestRay] = detectInSingleImage( ...
    imgD, prevState, options, false);
sourceCam = 'pinhole';

% 2. Optional wide/high fisheye fallback if pinhole misses or has very weak confidence
if (rawState == 0 || rawConf < 0.30) && isfield(options, 'fisheyeImg') && ~isempty(options.fisheyeImg)
    fishD = toDoubleRGB(options.fisheyeImg);
    if ~isempty(fishD) && ndims(fishD) >= 3 && size(fishD, 3) >= 3
        [fState, fConf, fBbox, fCands, ~] = detectInSingleImage( ...
            fishD, prevState, options, true);
        if fState > 0 && (rawState == 0 || fConf > rawConf + 0.08)
            rawState = fState;
            rawConf = fConf;
            sourceCam = 'fisheye';
            bestRay = computeFisheyeRayEgo(fBbox, size(fishD), options);
            rawBbox = mapFisheyeBboxToPinholeView(fBbox, size(fishD), size(imgD), bestRay, options);
            if ~isempty(fCands)
                allCandidates = fCands;
            end
        end
    end
end

% 3. Temporal persistence / hysteresis filter against flicker & brief occlusion
tlDet = applyTemporalFilter(rawState, rawConf, rawBbox, allCandidates, sourceCam, bestRay, prevState);
end

%% ---- Core Single-Image Detection Pipeline ----

function [bestState, bestConf, bestBbox, candidates, bestRay] = detectInSingleImage(imgD, prevState, options, isFisheye)
[H, W, ~] = size(imgD);
candidates = emptyCandidateArray();
bestState = int32(0);
bestConf = 0.0;
bestBbox = [];
bestRay = [];

if H < 16 || W < 16
    return;
end

% Check for completely blank / dead image
if max(imgD(:)) < 0.03
    return;
end

% Adaptive image statistics & contrast/haze normalization (upper road/sky ROI)
horizonInfo = resolveHorizonParams(options, H);
roiMaxRow = min(H, max(16, round(max(0.74 + 0.06 * double(isFisheye), horizonInfo.roiFrac) * H)));
roiImg = imgD(1:roiMaxRow, :, :);

[imgClean, imgDehazed, labEnh, isDegraded] = enhanceImageForWeather(roiImg);

% Pass A: Bulb-seeded detection on clean / mildly normalized image
candsA = findBulbSeededCandidates(roiImg, imgClean, labEnh, prevState, H, W, isFisheye, false, horizonInfo);

% Pass B: If degraded (fog/rain/glare) or Pass A found no strong candidate, run dehazed pass
candsB = emptyCandidateArray();
if isDegraded || isempty(candsA) || max([candsA.confidence]) < 0.50
    labDehazed = rgb2lab(imgDehazed);
    candsB = findBulbSeededCandidates(roiImg, imgDehazed, labDehazed, prevState, H, W, isFisheye, true, horizonInfo);
end

% Pass C: Dark-housing-seeded detection (rescues heavily occluded, fogged, or glare-veiled bulbs)
candsC = findHousingSeededCandidates(roiImg, imgDehazed, labEnh, prevState, H, W, isFisheye, horizonInfo);

allCands = mergeCandidateLists(candsA, candsB, candsC);
if isempty(allCands)
    return;
end

% Deduplicate overlapping candidates (NMS keeping highest score per housing)
candidates = suppressOverlappingCandidates(allCands);
if isempty(candidates)
    return;
end

[~, sortIdx] = sort([candidates.confidence], 'descend');
candidates = candidates(sortIdx);

best = candidates(1);
if best.confidence >= 0.28
    bestState = int32(best.state);
    bestConf = min(1.0, max(0.0, double(best.confidence)));
    bestBbox = double(best.bbox(:)');
    if ~isFisheye
        bestRay = computePinholeRayEgo(bestBbox, options);
    end
end
end

%% ---- Adaptive Weather / Haze / Glare Normalization ----

function [imgClean, imgDehazed, labEnh, isDegraded] = enhanceImageForWeather(roiImg)
R = roiImg(:, :, 1);
G = roiImg(:, :, 2);
B = roiImg(:, :, 3);

V = max(roiImg, [], 3);
minCh = min(roiImg, [], 3);

vSorted = sort(V(:));
nPix = numel(vSorted);
vP05 = vSorted(max(1, round(0.05 * nPix)));
vP95 = vSorted(max(1, round(0.95 * nPix)));
vStd = std(V(:));

minSorted = sort(minCh(:));
veilLevel = minSorted(max(1, round(0.10 * nPix)));

% Detect fog (elevated dark floor / compressed dynamic range) or dark rain / bright glare
isFog = (veilLevel > 0.16) || ((vP95 - vP05) < 0.55);
isDark = (vP95 < 0.72);
isGlare = (mean(V(:) > 0.88) > 0.12);
isDegraded = isFog || isDark || isGlare;

% Neutral-preserving luminance/veil stretch
darkFloor = 0.78 * veilLevel;
denom = max(0.22, vP95 - darkFloor);
imgDehazed = min(1.0, max(0.0, (roiImg - darkFloor) / denom));

% Mild chroma preservation boost under heavy fog so faded bulbs regain separability
if isFog
    gray = 0.299 * imgDehazed(:,:,1) + 0.587 * imgDehazed(:,:,2) + 0.114 * imgDehazed(:,:,3);
    chromaGain = 1.45;
    imgDehazed = min(1.0, max(0.0, gray + chromaGain * (imgDehazed - gray)));
end

if isDark && ~isFog
    imgClean = min(1.0, max(0.0, roiImg / max(0.35, vP95)));
else
    imgClean = roiImg;
end

% CLAHE on LAB L* channel
labEnh = rgb2lab(imgClean);
Lnorm = min(1.0, max(0.0, labEnh(:, :, 1) / 100.0));
if min(size(Lnorm)) >= 16
    clipLim = 0.015;
    if vStd < 0.14
        clipLim = 0.025;
    end
    Lclahe = adapthisteq(Lnorm, 'ClipLimit', clipLim, 'NumTiles', [8 8]);
    labEnh(:, :, 1) = Lclahe * 100.0;
end
end

%% ---- Pass A/B: Bulb-Seeded Candidate Detection + Housing Verification ----

function cands = findBulbSeededCandidates(roiOrig, roiProc, labProc, prevState, fullH, fullW, isFisheye, isDehazedPass, horizonInfo)
if nargin < 9 || isempty(horizonInfo)
    horizonInfo = resolveHorizonParams(struct(), fullH);
end
cands = emptyCandidateArray();
[roiH, roiW, ~] = size(roiProc);

hsvProc = rgb2hsv(roiProc);
Hch = hsvProc(:, :, 1);
Sch = hsvProc(:, :, 2);
Vch = hsvProc(:, :, 3);

R = roiProc(:, :, 1);
G = roiProc(:, :, 2);
B = roiProc(:, :, 3);

% Also inspect original unstretched brightness for glare/sun discrimination
Vorig = max(roiOrig, [], 3);
L_lab = labProc(:, :, 1);
a_lab = labProc(:, :, 2);
b_lab = labProc(:, :, 3);

% Color opponent ratios (invariant to global brightness scaling)
rgbSum = R + G + B + 1e-4;
oppRG = (R - G) ./ rgbSum;

% Local background reference to require bulbs stand out brightly vs immediate neighborhood
localBgV = imfilter(Vch, fspecial('average', [15 15]), 'replicate');
localContrast = Vch - localBgV;

% Color masks: Red (3), Yellow (2), Green (1)
if isDehazedPass
    sMin = 0.17;
    vMin = 0.20;
    labThresh = 10.0;
else
    sMin = 0.22;
    vMin = 0.22;
    labThresh = 13.0;
end

% Red: strong R dominance over G and B, high a*, warm hue
redMask = ((Hch <= 0.075 | Hch >= 0.89) & Sch >= sMin & Vch >= vMin & (R > G + 0.045) & (R > B + 0.06)) | ...
          ((a_lab >= labThresh) & (a_lab > 0.62 * b_lab) & (R > G + 0.04) & (Vch >= 0.18));

% Yellow: both R and G strong over B, strong +b*, hue in yellow-amber band
yellowMask = ((Hch >= 0.068 & Hch <= 0.195) & Sch >= max(0.22, sMin) & Vch >= max(0.26, vMin) & ...
              (min(R, G) > B + 0.07) & (G >= 0.48 * R) & (R >= 0.72 * G)) | ...
             ((b_lab >= labThresh + 4.0) & (a_lab >= -14) & (a_lab <= 38) & ...
              (b_lab >= 0.85 * a_lab) & (min(R, G) > B + 0.06) & (Vch >= 0.24));

% Green: includes pure green AND MUTCD cyan-teal traffic green; guard against dull tree foliage
if isDehazedPass
    greenMask = (((Hch >= 0.20 & Hch <= 0.54) & Sch >= sMin & Vch >= 0.32 & (G > R + 0.05) & (G >= B - 0.12)) | ...
                 ((a_lab <= -labThresh) & (G > R + 0.05) & (Vch >= 0.28))) & ...
                ((localContrast > 0.10) | (Vch >= 0.52 & Sch >= 0.35));
else
    greenMask = (((Hch >= 0.20 & Hch <= 0.54) & Sch >= max(0.28, sMin) & Vch >= 0.45 & (G > R + 0.06) & (G >= B - 0.12)) | ...
                 ((a_lab <= -labThresh) & (G > R + 0.06) & (Vch >= 0.42))) & ...
                ((localContrast > 0.12) | (Vch >= 0.55 & Sch >= 0.40));
end

% Remove sky/glare whitewashed regions (ultra-high V with low chroma)
glareMask = (Vorig > 0.92) & (Sch < 0.22) & (abs(a_lab) < 12) & (abs(b_lab) < 18);
redMask = redMask & ~glareMask;
yellowMask = yellowMask & ~glareMask;
greenMask = greenMask & ~glareMask;

% Also isolate high-brightness green cores so a green bulb adjacent to green foliage doesn't merge into foliage
greenCoreMask = greenMask & ((Vch >= 0.42) | (localContrast >= 0.10)) & (oppRG < -0.05);

stateCodes = [3, 2, 1];
masks = {redMask, yellowMask, greenMask};
    minArea = max(4, round((fullH * fullW) / 76800)); % 4 px at 480x640
    maxArea = max(900, round(900 * (fullH * fullW) / (480 * 640)));

for mIdx = 1:3
    stCode = stateCodes(mIdx);
    mask = masks{mIdx};
    if ~any(mask(:))
        continue;
    end

    % Clean tiny rain/noise specks, lightly bridge occluded gaps across thin branches
    maskClean = bwareaopen(mask, minArea);
    if ~any(maskClean(:))
        continue;
    end
    maskClosed = imclose(maskClean, strel('disk', 2));
    cc = bwconncomp(maskClosed, 8);
    stats = regionprops(cc, Vch, 'Area', 'BoundingBox', 'Centroid', ...
        'Perimeter', 'Solidity', 'MaxIntensity', 'MeanIntensity', 'PixelIdxList');

    % If a green blob is abnormally large (merged with tree canopy), re-segment using bright core
    if stCode == 1 && ~isempty(stats)
        hasGiant = any([stats.Area] > maxArea);
        if hasGiant && any(greenCoreMask(:))
            coreClean = bwareaopen(greenCoreMask, minArea);
            if any(coreClean(:))
                ccCore = bwconncomp(imclose(coreClean, strel('disk', 1)), 8);
                statsCore = regionprops(ccCore, Vch, 'Area', 'BoundingBox', 'Centroid', ...
                    'Perimeter', 'Solidity', 'MaxIntensity', 'MeanIntensity', 'PixelIdxList');
                stats = [stats(:); statsCore(:)];
            end
        end
    end

    for k = 1:numel(stats)
        s = stats(k);
        bb = s.BoundingBox; % [x, y, w, h]
        bw = bb(3);
        bh = bb(4);

        % Reject huge blobs (foliage/signs/walls/tree trunks) or degenerate 1px streaks (rain streaks)
        if s.Area > maxArea || max(bw, bh) > 0.15 * fullH
            continue;
        end
        if max(bw, bh) < 2.5
            continue;
        end
        aspect = min(bw, bh) / max(bw, bh);
        if aspect < 0.28 || (max(bw, bh) >= 10 && aspect < 0.45)
            continue;
        end

        % Estimate true lit bulb core diameter and measure color ONLY on bright unoccluded core
        pxIdx = s.PixelIdxList;
        vPx = Vch(pxIdx);
        coreIdx = pxIdx(vPx >= 0.72 * max(vPx));
        if isempty(coreIdx)
            coreIdx = pxIdx;
        end
        s.dCore = 2.0 * sqrt(max(1, numel(coreIdx)) / pi);
        s.vOrigPeak = max(Vorig(coreIdx));
        rMean = mean(R(coreIdx));
        gMean = mean(G(coreIdx));
        bMean = mean(B(coreIdx));
        aMean = mean(a_lab(coreIdx));
        bLabMean = mean(b_lab(coreIdx));
        sMean = mean(Sch(coreIdx));

        refinedState = refineBulbColorState(stCode, rMean, gMean, bMean, aMean, bLabMean);
        if refinedState == 0
            continue;
        end

        % Score shape, color, housing verification, and forward corridor geometry
        cand = evaluateBulbCandidate( ...
            refinedState, bb, s, sMean, roiOrig, Vorig, Vch, Sch, L_lab, ...
            roiH, roiW, fullH, fullW, prevState, isFisheye, isDehazedPass, false, horizonInfo);

        if ~isempty(cand) && cand.confidence >= 0.24
            cands(end+1) = cand; %#ok<AGROW>
        end
    end
end
end

%% ---- Pass C: Dark-Housing-Seeded Rescue (Heavy Occlusion / Dimmed Lights) ----

function cands = findHousingSeededCandidates(roiOrig, roiDehazed, labEnh, prevState, fullH, fullW, isFisheye, horizonInfo)
if nargin < 8 || isempty(horizonInfo)
    horizonInfo = resolveHorizonParams(struct(), fullH);
end
cands = emptyCandidateArray();
[roiH, roiW, ~] = size(roiDehazed);

hsvD = rgb2hsv(roiDehazed);
Vd = hsvD(:, :, 3);
Sd = hsvD(:, :, 2);
Vorig = max(roiOrig, [], 3);

% Detect locally dark rectangular housings against surrounding brighter sky/scene (normal + glare)
bgClose = imclose(Vd, strel('rectangle', [15, 15]));
darkDiff = bgClose - Vd;
darkMask = ((Vd < 0.38 & Sd < 0.48) | (darkDiff > 0.14 & Vd < 0.52)) & (Sd < 0.55);

% Clean noise & fill small lit-bulb holes inside dark housings
darkMask = bwareaopen(darkMask, max(20, round((fullH * fullW) / 14000)));
darkMask = imfill(darkMask, 'holes');
darkMask = imclose(darkMask, strel('rectangle', [3, 3]));

% Under sun glare, also extract vertical/horizontal housings separately after severing thin gantry/poles
ccBase = bwconncomp(darkMask, 8);
stats = regionprops(ccBase, 'Area', 'BoundingBox', 'Extent', 'PixelIdxList');
if mean(Vorig(:) > 0.85) > 0.08
    Yorig = 0.299 * roiOrig(:,:,1) + 0.587 * roiOrig(:,:,2) + 0.114 * roiOrig(:,:,3);
    bgCloseY = imclose(Yorig, strel('rectangle', [31, 31]));
    origSpan = max(roiOrig, [], 3) - min(roiOrig, [], 3);
    gMask = ((bgCloseY - Yorig) > 0.032) & (bgCloseY > 0.68) & ...
            (Yorig < 0.985) & (origSpan < 0.25);
    gMask = bwareaopen(gMask, 16);
    gVert = imopen(imclose(gMask, strel('rectangle', [17, 1])), strel('rectangle', [14, 5]));
    gHoriz = imopen(imclose(gMask, strel('rectangle', [1, 17])), strel('rectangle', [9, 20]));
    statsV = regionprops(bwconncomp(gVert, 8), 'Area', 'BoundingBox', 'Extent', 'PixelIdxList');
    statsH = regionprops(bwconncomp(gHoriz, 8), 'Area', 'BoundingBox', 'Extent', 'PixelIdxList');
    stats = [stats(:); statsV(:); statsH(:)];
end

imgScale = max(1.0, fullH / 480.0);
for k = 1:numel(stats)
    bb = stats(k).BoundingBox;
    hw = bb(3);
    hh = bb(4);
    if hw < 6 || hh < 6 || min(hw, hh) > 36 * imgScale || max(hw, hh) > 95 * imgScale
        continue;
    end
    aspectRatio = max(hw, hh) / max(1, min(hw, hh));
    if aspectRatio < 1.4 || aspectRatio > 6.5
        continue;
    end
    if stats(k).Extent < 0.42
        continue;
    end

    % Inspect pixels strictly inside the eroded housing component (excludes sky border)
    x1 = max(1, floor(bb(1)));
    y1 = max(1, floor(bb(2)));
    x2 = min(roiW, ceil(bb(1) + hw));
    y2 = min(roiH, ceil(bb(2) + hh));
    if x2 <= x1 + 2 || y2 <= y1 + 2
        continue;
    end

    compMask = false(roiH, roiW);
    compMask(stats(k).PixelIdxList) = true;
    subMask = imerode(compMask(y1:y2, x1:x2), strel('disk', 1));
    if nnz(subMask) < 9
        subMask = compMask(y1:y2, x1:x2);
    end

    subRGB = roiDehazed(y1:y2, x1:x2, :);
    subOrig = roiOrig(y1:y2, x1:x2, :);
    subV = max(subRGB, [], 3);
    subVorig = max(subOrig, [], 3);
    subHSV = rgb2hsv(subRGB);
    subS = subHSV(:, :, 2);
    subR = subRGB(:, :, 1);
    subG = subRGB(:, :, 2);
    subB = subRGB(:, :, 3);
    subOrigR = subOrig(:, :, 1);
    subOrigG = subOrig(:, :, 2);
    subOrigB = subOrig(:, :, 3);

    % Housing rim / body baseline RGB (using lower 60% luminance pixels inside eroded housing)
    valsVo = subVorig(subMask);
    vPct60 = prctile(valsVo, 60);
    bodyMask = subMask & (subVorig <= max(vPct60, min(valsVo) + 0.03));
    if nnz(bodyMask) < 4
        bodyMask = subMask;
    end
    hOrigR = median(subOrigR(bodyMask));
    hOrigG = median(subOrigG(bodyMask));
    hOrigB = median(subOrigB(bodyMask));
    hOrigMeanV = mean([hOrigR, hOrigG, hOrigB]);

    % Reject pure green tree canopies masquerading as dark housings (allow partially occluded black housings)
    if (hOrigG - hOrigR) > 0.075 && min(valsVo) > 0.18
        continue;
    end

    % Candidate active bulb pixels inside eroded housing: standard OR glare-veil subtracted
    housingMedianV = median(subV(subMask));
    dSubR = subOrigR - hOrigR;
    dSubG = subOrigG - hOrigG;
    dSubB = subOrigB - hOrigB;
    dMax = max(max(dSubR, dSubG), dSubB);
    dChroma = max(dSubR, dSubG) - min(min(dSubR, dSubG), dSubB);

    if hOrigMeanV > 0.42
        whiteSkyPx = (subOrigR >= 0.990) & (subOrigG >= 0.990) & (subOrigB >= 0.955) & ...
                     ((max(subOrig, [], 3) - min(subOrig, [], 3)) < 0.045);
        litScore = 0.35 * max(0, dMax) + 1.8 * max(0, dChroma);
        litScore(~subMask | whiteSkyPx) = 0;
        peakLit = max(litScore(:));
        brightMask = subMask & ~whiteSkyPx & (litScore >= max(0.035, 0.50 * peakLit));
    else
        litScore = (subV - housingMedianV) .* (0.3 + subS);
        brightMask = subMask & (subV > housingMedianV + 0.14) & (subS > 0.20) & (subV > 0.25);
    end
    if nnz(brightMask) < 3
        continue;
    end

    % Evaluate compact lit clusters inside housing (highest chroma/area first)
    brightCC = bwconncomp(imclose(brightMask, strel('disk', 1)), 8);
    bStats = regionprops(brightCC, litScore, 'Area', 'BoundingBox', 'Centroid', ...
        'Perimeter', 'Solidity', 'MaxIntensity', 'MeanIntensity', 'PixelIdxList');
    if isempty(bStats)
        continue;
    end

    [~, bOrder] = sort([bStats.MaxIntensity] .* sqrt([bStats.Area]), 'descend');
    isVertHousing = (hh > 1.25 * hw);
    for bRank = 1:min(3, numel(bOrder))
        bs = bStats(bOrder(bRank));
        if bs.Area < 3
            continue;
        end
        px = bs.PixelIdxList;
        if hOrigMeanV > 0.42
            vSubPx = litScore(px);
        else
            vSubPx = subV(px);
        end
        corePx = px(vSubPx >= 0.70 * max(vSubPx));
        if isempty(corePx)
            corePx = px;
        end

        if hOrigMeanV > 0.42
            bOrigR = mean(subOrigR(corePx));
            bOrigG = mean(subOrigG(corePx));
            bOrigB = mean(subOrigB(corePx));
            guessState = classifyColorFromDiffRGB( ...
                bOrigR - hOrigR, bOrigG - hOrigG, bOrigB - hOrigB);
            if guessState == 0 && bOrigR >= 0.97 && bOrigG >= 0.97 && bOrigB >= 0.90 && ...
                    bOrigB <= max(bOrigR, bOrigG) - 0.025
                % Trim narrow vertical mounting poles before slot position inference
                slotCentroid = bs.Centroid;
                slotBoxWH = [size(subRGB, 2), size(subRGB, 1)];
                if isVertHousing
                    rowWidths = sum(compMask(y1:y2, x1:x2), 2);
                    bodyRows = find(rowWidths >= 0.72 * max(rowWidths));
                    if numel(bodyRows) >= 8
                        yBodyTop = bodyRows(1);
                        yBodyBot = bodyRows(end);
                        slotCentroid(2) = bs.Centroid(2) - yBodyTop + 1;
                        slotBoxWH(2) = yBodyBot - yBodyTop + 1;
                    end
                end
                guessState = inferStateFromHousingSlot(slotCentroid, slotBoxWH, isVertHousing);
            end
        else
            rM = mean(subR(corePx));
            gM = mean(subG(corePx));
            bM = mean(subB(corePx));
            subLab = rgb2lab(subRGB);
            aSlice = subLab(:, :, 2);
            bSlice = subLab(:, :, 3);
            aM = mean(aSlice(corePx));
            bLabM = mean(bSlice(corePx));
            guessState = classifyColorFromRGBLab(rM, gM, bM, aM, bLabM);
        end
        if guessState == 0
            continue;
        end

        slotConsistency = checkSlotConsistency(bs.Centroid, [size(subRGB,2), size(subRGB,1)], guessState, isVertHousing);
        if slotConsistency < 0.35
            continue;
        end

        globalBulbBbox = [x1 + bs.BoundingBox(1) - 1, y1 + bs.BoundingBox(2) - 1, ...
                          bs.BoundingBox(3), bs.BoundingBox(4)];
        sShim = bs;
        sShim.Centroid = [x1 + bs.Centroid(1) - 1, y1 + bs.Centroid(2) - 1];
        sShim.MaxIntensity = max(subV(px));
        sShim.MeanIntensity = mean(subV(px));
        sShim.vOrigPeak = max(subVorig(corePx));
        sShim.dCore = 2.0 * sqrt(max(1, numel(corePx)) / pi);

        cand = evaluateBulbCandidate( ...
            guessState, globalBulbBbox, sShim, mean(subS(px)), roiOrig, Vorig, Vd, Sd, labEnh(:,:,1), ...
            roiH, roiW, fullH, fullW, prevState, isFisheye, true, true, horizonInfo);

        if ~isempty(cand)
            cand.confidence = min(1.0, cand.confidence + 0.06 * slotConsistency);
            cand.housingBbox = bb;
            if isVertHousing
                cand.mountGuess = 'vertical';
            else
                cand.mountGuess = 'horizontal';
            end
            if cand.confidence >= 0.28
                cands(end+1) = cand; %#ok<AGROW>
            end
        end
    end
end
end

%% ---- Bulb Color Classification & Candidate Scoring ----

function st = refineBulbColorState(initState, rM, gM, bM, aM, bLabM)
st = initState;
% Prevent bright yellow/amber from leaking into Red, or red-orange into Yellow
if initState == 3
    if gM > 0.56 * rM && bLabM > aM * 1.08 && min(rM, gM) > bM + 0.08
        st = 2;
    elseif rM <= gM + 0.02
        st = 0;
    end
elseif initState == 2
    if gM < 0.45 * rM && aM > bLabM * 1.15 && rM > gM + 0.12
        st = 3;
    elseif gM > rM * 1.18 && aM < -6
        st = 1;
    end
elseif initState == 1
    if rM > gM + 0.03
        st = 0;
    end
end
end

function st = classifyColorFromRGBLab(rM, gM, bM, aM, bLabM)
st = 0;
if rM > gM + 0.06 && rM > bM + 0.08 && aM > 8 && (gM < 0.56 * rM || aM >= bLabM)
    st = 3;
elseif min(rM, gM) > bM + 0.07 && gM >= 0.48 * rM && rM >= 0.72 * gM && bLabM > 12
    st = 2;
elseif gM > rM + 0.05 && gM >= bM - 0.10 && aM < -6
    st = 1;
end
end

function st = classifyColorFromDiffRGB(dR, dG, dB)
st = 0;
if dR > 0.028 && dG > 0.028 && (min(dR, dG) - dB) > 0.020 && dG >= 0.52 * dR && dR >= 0.62 * dG
    st = 2; % Yellow (both R and G elevated while B stays close to housing)
elseif dR > 0.032 && (dR - dG) > 0.015 && (dG < 0.60 * dR || (dG - dB) <= 0.010) && (dR - dB) > 0.012
    st = 3; % Red (R exceeds both G and B; handles glare gradient where G and B rise together)
elseif dG > 0.032 && (dG - dR) > 0.025 && (dB >= dR - 0.02 || dR < 0.62 * dG)
    st = 1; % Green
end
end

function st = inferStateFromHousingSlot(centroidXY, boxWH, isVert)
if isVert
    pos = centroidXY(2) / max(1, boxWH(2));
else
    pos = centroidXY(1) / max(1, boxWH(1));
end
if pos < 0.37
    st = 3; % Red (top or left)
elseif pos <= 0.63
    st = 2; % Yellow (middle)
else
    st = 1; % Green (bottom or right)
end
end

function consistency = checkSlotConsistency(centroidXY, boxWH, stateCode, isVert)
cx = centroidXY(1) / max(1, boxWH(1));
cy = centroidXY(2) / max(1, boxWH(2));
if isVert
    pos = cy; % 0=top (Red), 0.5=mid (Yellow), 1=bottom (Green)
else
    pos = cx; % 0 or 1=end (Red/Green), 0.5=mid (Yellow)
end
switch stateCode
    case 3 % Red: expected near top (or left/right end if horizontal)
        if isVert
            consistency = max(0, 1.0 - max(0, pos - 0.48) * 2.2);
        else
            consistency = max(0, 1.0 - max(0, 0.35 - abs(pos - 0.5)) * 2.5);
        end
    case 2 % Yellow: expected near middle
        consistency = max(0, 1.0 - abs(pos - 0.5) * 2.4);
    case 1 % Green: expected near bottom (or left/right end if horizontal)
        if isVert
            consistency = max(0, 1.0 - max(0, 0.52 - pos) * 2.2);
        else
            consistency = max(0, 1.0 - max(0, 0.35 - abs(pos - 0.5)) * 2.5);
        end
    otherwise
        consistency = 0;
end
end

function cand = evaluateBulbCandidate(stateCode, bb, regStats, sMean, roiOrig, Vorig, Vch, Sch, L_lab, ...
    roiH, roiW, fullH, fullW, prevState, isFisheye, isDehazedPass, isFromHousing, horizonInfo)
if nargin < 17 || isempty(isFromHousing)
    isFromHousing = false;
end
if nargin < 18 || isempty(horizonInfo)
    horizonInfo = resolveHorizonParams(struct(), fullH);
end
cand = [];
bx = bb(1); by = bb(2); bw = bb(3); bh = bb(4);
cx = regStats.Centroid(1);
cy = regStats.Centroid(2);

% Horizon & off-axis geometry pre-check (rejects road arrows, grass borders & glare streaks)
corridorCenterX = 0.555 * fullW;
corridorScaleX = 0.22 * fullW;
if isFisheye
    corridorCenterX = 0.50 * fullW;
    corridorScaleX = 0.14 * fullW;
    vHoriz = horizonInfo.vHorizFish;
else
    vHoriz = horizonInfo.vHorizPin;
end
if ~isFisheye && cy > vHoriz - 5.0
    return;
end
normX = (cx - corridorCenterX) / corridorScaleX;
lateralScore = exp(-(normX^2));

% 1. Shape & Foreshortening Score (filters perpendicular/edge-on housings & streaks)
aspect = min(bw, bh) / max(1e-3, max(bw, bh));
perim = max(1, regStats.Perimeter);
circularity = min(1.2, (4 * pi * regStats.Area) / (perim^2));
solidity = 1.0;
if isfield(regStats, 'Solidity') && ~isempty(regStats.Solidity)
    solidity = regStats.Solidity;
end
shapeScore = 0.45 * min(1.0, aspect / 0.72) + ...
             0.35 * min(1.0, circularity / 0.75) + ...
             0.20 * min(1.0, solidity / 0.85);
if aspect < 0.30 && regStats.Area < 25
    shapeScore = shapeScore * 0.5;
end

% Reject extreme off-axis / edge-on perpendicular cross-street housings
if ~isFisheye && (lateralScore < 0.12 || (lateralScore < 0.30 && shapeScore < 0.55))
    return;
end

% 2. Color & Luminance Emissiveness Score
vPeak = regStats.MaxIntensity;
vMean = regStats.MeanIntensity;
vOrigPeak = vPeak;
if isfield(regStats, 'vOrigPeak') && ~isempty(regStats.vOrigPeak)
    vOrigPeak = regStats.vOrigPeak;
end
colorScore = 0.45 * min(1.0, sMean / 0.65) + ...
             0.35 * min(1.0, vPeak / 0.85) + ...
             0.20 * min(1.0, vMean / 0.65);

% 3. Dark Rectangular Housing Contrast Verification (Vertical + Horizontal, multi-scale)
dBase = max(3.5, min(32.0, max(bw, bh)));
if isfield(regStats, 'dCore') && ~isempty(regStats.dCore)
    dCoreVal = max(3.5, min(32.0, regStats.dCore));
else
    dCoreVal = dBase;
end
dScales = unique([dCoreVal, 0.72 * dBase, dBase, 1.25 * dBase]);
dScales = dScales(dScales >= 3.5 & dScales <= 34.0);

housingScore = 0.0;
housingBbox = bb;
mountGuess = 'vertical';
bestHMedOrig = [0.2, 0.2, 0.2];
for dIdx = 1:numel(dScales)
    [hs, hb, hm, hMedRGB] = verifyDarkHousingAroundBulb( ...
        stateCode, cx, cy, dScales(dIdx), roiOrig, Vorig, Vch, Sch, L_lab, roiH, roiW);
    if hs > housingScore
        housingScore = hs;
        housingBbox = hb;
        mountGuess = hm;
        bestHMedOrig = hMedRGB;
    end
end

% Glare/fog housing-rim color correction: when high-brightness veil shifts raw hues, verify diff-RGB
if mean(bestHMedOrig) > 0.48
    bx1 = max(1, round(cx - 0.30*dCoreVal)); bx2 = min(roiW, round(cx + 0.30*dCoreVal));
    by1 = max(1, round(cy - 0.30*dCoreVal)); by2 = min(roiH, round(cy + 0.30*dCoreVal));
    bPatch = roiOrig(by1:by2, bx1:bx2, :);
    pR = bPatch(:,:,1); pG = bPatch(:,:,2); pB = bPatch(:,:,3);
    pWhiteSun = (pR >= 0.990) & (pG >= 0.990) & (pB >= 0.955) & ...
                ((max(bPatch, [], 3) - min(bPatch, [], 3)) < 0.045);
    pdR = pR - bestHMedOrig(1);
    pdG = pG - bestHMedOrig(2);
    pdB = pB - bestHMedOrig(3);
    pChroma = max(pdR, pdG) - min(min(pdR, pdG), pdB);
    pChroma(pWhiteSun) = -1;
    validP = ~pWhiteSun;
    if any(validP(:))
        pkCh = max(pChroma(:));
        topPx = validP & (pChroma >= max(0.015, 0.72 * pkCh));
        if ~any(topPx(:))
            topPx = validP;
        end
        dR = mean(pdR(topPx));
        dG = mean(pdG(topPx));
        dB = mean(pdB(topPx));
        bRpk = mean(pR(topPx));
        bGpk = mean(pG(topPx));
        bBpk = mean(pB(topPx));
    else
        dR = 0; dG = 0; dB = 0;
        bRpk = 1.0; bGpk = 1.0; bBpk = 1.0;
    end
    % Under white-clipping glare, trust Pass C housing-slot detection rather than distorted diff-RGB
    if bRpk >= 0.97 && bGpk >= 0.97 && bBpk >= 0.91
        if ~isFromHousing
            return;
        end
    elseif ~isFromHousing
        corrState = classifyColorFromDiffRGB(dR, dG, dB);
        if corrState > 0 && corrState ~= stateCode
            stateCode = corrState;
            housingScore = 0.0;
            for dIdx = 1:numel(dScales)
                [hs, hb, hm, ~] = verifyDarkHousingAroundBulb( ...
                    stateCode, cx, cy, dScales(dIdx), roiOrig, Vorig, Vch, Sch, L_lab, roiH, roiW);
                if hs > housingScore
                    housingScore = hs;
                    housingBbox = hb;
                    mountGuess = hm;
                end
            end
        end
    end
    dChromaVal = max(0, max([dR, dG]) - min([dR, dG, dB]));
    colorScore = max(colorScore, min(1.0, 0.45 + 4.5 * dChromaVal));
    if isFromHousing && bRpk >= 0.97 && bGpk >= 0.97 && bBpk >= 0.90 && bBpk <= max(bRpk, bGpk) - 0.025
        colorScore = max(colorScore, 0.85);
    end
    % Under intense sun glare (housing V > 0.65), reject unverified bulb-fringe Green lacking strong dG
    if ~isFromHousing && mean(bestHMedOrig) > 0.65 && stateCode == 1 && (dG - dR) < 0.04
        return;
    end
end

% Reject bright unframed glare / random foliage without dark housing evidence
if housingScore < 0.26
    return;
end
% Strong anti-foliage guard for Green: reject dull green tree specks
if stateCode == 1 && (housingScore < 0.40 || (vOrigPeak < 0.42 && housingScore < 0.52))
    return;
end
% Fisheye wide-angle guard: enforce upper sky corridor, compact bulb, and strong housing
if isFisheye && (cy > horizonInfo.fishMaxCyRatio * fullH || aspect < 0.42 || lateralScore < 0.52 || ...
        housingScore < 0.48 || vPeak < 0.55 || regStats.Area < 12)
    return;
end

    % 4. Forward Corridor & Elevation Geometry Score
    if cy <= vHoriz + 2.0
        elevScore = 1.0;
        belowHorizPenalty = 1.0;
    elseif cy <= vHoriz + 12.0
        elevScore = 0.35;
        belowHorizPenalty = 0.55;
    else
        elevScore = 0.05;
        belowHorizPenalty = 0.22;
    end

    % Prefer closer/clearer bulbs over tiny distant background dots
    sizeScore = min(1.0, max(0.25, sqrt(regStats.Area) / 9.0));

    geomScore = 0.68 * lateralScore + 0.24 * elevScore + 0.08 * sizeScore;

    % 5. Temporal Proximity Bonus
    tempBonus = 0.0;
    if prevState.state > 0 && ~isempty(prevState.bbox) && numel(prevState.bbox) == 4
        prevCx = prevState.bbox(1) + 0.5 * prevState.bbox(3);
        prevCy = prevState.bbox(2) + 0.5 * prevState.bbox(4);
        distPx = hypot(cx - prevCx, cy - prevCy);
        if distPx < 0.15 * max(fullW, fullH)
            tempBonus = 0.07 * exp(-distPx / 45.0);
        end
    end

    conf = (0.36 * housingScore + 0.24 * colorScore + 0.18 * shapeScore + 0.22 * geomScore + tempBonus) * belowHorizPenalty;
if isDehazedPass
    conf = conf * 0.96; % tiny tie-breaker preferring clean original detection when equal
end
conf = min(1.0, max(0.0, conf));

% Return full housing bbox (clamped to image) so downstream projection targets the whole head
finalBbox = clampBbox(housingBbox, fullW, fullH);
if isempty(finalBbox)
    finalBbox = clampBbox(bb, fullW, fullH);
end

cand = struct( ...
    'state', int32(stateCode), ...
    'stateLabel', stateToLabel(stateCode), ...
    'confidence', conf, ...
    'bbox', finalBbox, ...
    'bulbBbox', double(bb(:)'), ...
    'housingBbox', finalBbox, ...
    'mountGuess', mountGuess, ...
    'source', ternaryStr(isFisheye, 'fisheye', 'pinhole'), ...
    'scoreBreakdown', struct('housing', housingScore, 'color', colorScore, ...
                             'shape', shapeScore, 'geom', geomScore));
end

function [bestHScore, bestHBox, bestMount, bestHMedRGB] = verifyDarkHousingAroundBulb( ...
    stateCode, cx, cy, d, roiOrig, Vorig, Vch, Sch, L_lab, roiH, roiW)

% Generate plausible 3-bulb housing bounding boxes containing (cx, cy) at the stateCode slot
% Matches standard 3-bulb housings (width ~1.65*d, length ~4.45*d, bulb step ~1.30*d)
hwV = 1.65 * d; hhV = 4.45 * d;
hwH = 4.45 * d; hhH = 1.65 * d;
stepD = 1.30 * d;

hyps = {};
switch stateCode
    case 3 % Red: Top in vertical; Left or Right in horizontal
        hyps{end+1} = {[cx - 0.5*hwV, cy - 0.85*d, hwV, hhV], 'vertical', [0, +stepD; 0, +2*stepD]};
        hyps{end+1} = {[cx - 0.85*d,  cy - 0.5*hhH, hwH, hhH], 'horizontal', [+stepD, 0; +2*stepD, 0]};
        hyps{end+1} = {[cx - hwH + 0.85*d, cy - 0.5*hhH, hwH, hhH], 'horizontal', [-stepD, 0; -2*stepD, 0]};
    case 2 % Yellow: Middle in vertical and horizontal
        hyps{end+1} = {[cx - 0.5*hwV, cy - 0.5*hhV, hwV, hhV], 'vertical', [0, -stepD; 0, +stepD]};
        hyps{end+1} = {[cx - 0.5*hwH, cy - 0.5*hhH, hwH, hhH], 'horizontal', [-stepD, 0; +stepD, 0]};
    case 1 % Green: Bottom in vertical; Right or Left in horizontal
        hyps{end+1} = {[cx - 0.5*hwV, cy - hhV + 0.85*d, hwV, hhV], 'vertical', [0, -2*stepD; 0, -stepD]};
        hyps{end+1} = {[cx - hwH + 0.85*d, cy - 0.5*hhH, hwH, hhH], 'horizontal', [-2*stepD, 0; -stepD, 0]};
        hyps{end+1} = {[cx - 0.85*d, cy - 0.5*hhH, hwH, hhH], 'horizontal', [+2*stepD, 0; +stepD, 0]};
end

bestHScore = 0.0;
bestHBox = [cx - 0.8*d, cy - 0.8*d, 1.6*d, 1.6*d];
bestMount = 'vertical';
bestHMedRGB = [0.2, 0.2, 0.2];

% Active bulb patch brightness & saturation
bx1 = max(1, round(cx - 0.40*d)); bx2 = min(roiW, round(cx + 0.40*d));
by1 = max(1, round(cy - 0.40*d)); by2 = min(roiH, round(cy + 0.40*d));
bulbV = max(max(Vch(by1:by2, bx1:bx2)));
bulbVorig = max(max(Vorig(by1:by2, bx1:bx2)));
bulbL = max(max(L_lab(by1:by2, bx1:bx2)));

for hIdx = 1:numel(hyps)
    box = hyps{hIdx}{1};
    mType = hyps{hIdx}{2};
    unlitOffsets = hyps{hIdx}{3};

    x1 = max(1, round(box(1))); y1 = max(1, round(box(2)));
    x2 = min(roiW, round(box(1) + box(3))); y2 = min(roiH, round(box(2) + box(4)));
    if x2 - x1 < 4 || y2 - y1 < 4
        continue;
    end

    % Sample unlit bulb slots (track active color channel under intense glare)
    unlitVals = [];
    unlitValsOrig = [];
    unlitActOrig = [];
    unlitSats = [];
    for uIdx = 1:2
        ux = cx + unlitOffsets(uIdx, 1);
        uy = cy + unlitOffsets(uIdx, 2);
        ux1 = max(1, round(ux - 0.35*d)); ux2 = min(roiW, round(ux + 0.35*d));
        uy1 = max(1, round(uy - 0.35*d)); uy2 = min(roiH, round(uy + 0.35*d));
        if ux2 >= ux1 && uy2 >= uy1
            patchV = Vch(uy1:uy2, ux1:ux2);
            patchVo = Vorig(uy1:uy2, ux1:ux2);
            patchS = Sch(uy1:uy2, ux1:ux2);
            if stateCode == 1
                patchAct = roiOrig(uy1:uy2, ux1:ux2, 2);
            elseif stateCode == 3
                patchAct = roiOrig(uy1:uy2, ux1:ux2, 1);
            else
                patchAct = 0.5 * (roiOrig(uy1:uy2, ux1:ux2, 1) + roiOrig(uy1:uy2, ux1:ux2, 2));
            end
            unlitVals(end+1) = median(patchV(:)); %#ok<AGROW>
            unlitValsOrig(end+1) = median(patchVo(:)); %#ok<AGROW>
            unlitActOrig(end+1) = median(patchAct(:)); %#ok<AGROW>
            unlitSats(end+1) = median(patchS(:)); %#ok<AGROW>
        end
    end
    if isempty(unlitVals)
        continue;
    end

    % Sample housing box excluding active bulb disk
    subV = Vch(y1:y2, x1:x2);
    subVorig = Vorig(y1:y2, x1:x2);
    subS = Sch(y1:y2, x1:x2);
    subL = L_lab(y1:y2, x1:x2);
    subOrigR = roiOrig(y1:y2, x1:x2, 1);
    subOrigG = roiOrig(y1:y2, x1:x2, 2);
    subOrigB = roiOrig(y1:y2, x1:x2, 3);
    [Xgrid, Ygrid] = meshgrid(x1:x2, y1:y2);
    nonBulbMask = ((Xgrid - cx).^2 + (Ygrid - cy).^2) > (0.55 * d)^2;
    if nnz(nonBulbMask) < 6
        continue;
    end

    hMedV = median(subV(nonBulbMask));
    hMedVorig = median(subVorig(nonBulbMask));
    hMedS = median(subS(nonBulbMask));
    hMedL = median(subL(nonBulbMask));
    hMedR = median(subOrigR(nonBulbMask));
    hMedG = median(subOrigG(nonBulbMask));
    hMedB = median(subOrigB(nonBulbMask));

    % Active bulb channel contrast & shadowed lower-body percentile when sun disc sits on part of housing
    if stateCode == 1
        bulbActOrig = max(max(roiOrig(by1:by2, bx1:bx2, 2)));
        hBodyActOrig = prctile(subOrigG(nonBulbMask), 35);
    elseif stateCode == 3
        bulbActOrig = max(max(roiOrig(by1:by2, bx1:bx2, 1)));
        hBodyActOrig = prctile(subOrigR(nonBulbMask), 35);
    else
        bulbActOrig = max(max(0.5 * (roiOrig(by1:by2, bx1:bx2, 1) + roiOrig(by1:by2, bx1:bx2, 2))));
        hBodyActOrig = prctile(0.5 * (subOrigR(nonBulbMask) + subOrigG(nonBulbMask)), 35);
    end
    hBodyVorig = hMedVorig;
    if hMedVorig > 0.65
        hBodyVorig = prctile(subVorig(nonBulbMask), 35);
    end

    % Sample outer background ring (1*d margin outside housing box) + 4-sided edge contrast
    ox1 = max(1, round(x1 - 0.9*d)); ox2 = min(roiW, round(x2 + 0.9*d));
    oy1 = max(1, round(y1 - 0.9*d)); oy2 = min(roiH, round(y2 + 0.9*d));
    outerPatchV = Vch(oy1:oy2, ox1:ox2);
    outerPatchVo = Vorig(oy1:oy2, ox1:ox2);
    [OX, OY] = meshgrid(ox1:ox2, oy1:oy2);
    ringMask = (OX < x1) | (OX > x2) | (OY < y1) | (OY > y2);
    if nnz(ringMask) >= 8
        outerBgV = median(outerPatchV(ringMask));
        outerBgVo = median(outerPatchVo(ringMask));
    else
        outerBgV = 0.5;
        outerBgVo = 0.5;
    end

    edgeDiffs = [0, 0, 0, 0];
    edgeDiffsOrig = [0, 0, 0, 0];
    mL = (OX < x1) & (OY >= y1) & (OY <= y2);
    mR = (OX > x2) & (OY >= y1) & (OY <= y2);
    mT = (OY < y1) & (OX >= x1) & (OX <= x2);
    mB = (OY > y2) & (OX >= x1) & (OX <= x2);
    if any(mL(:)), edgeDiffs(1) = median(outerPatchV(mL)) - hMedV; edgeDiffsOrig(1) = median(outerPatchVo(mL)) - hBodyVorig; end
    if any(mR(:)), edgeDiffs(2) = median(outerPatchV(mR)) - hMedV; edgeDiffsOrig(2) = median(outerPatchVo(mR)) - hBodyVorig; end
    if any(mT(:)), edgeDiffs(3) = median(outerPatchV(mT)) - hMedV; edgeDiffsOrig(3) = median(outerPatchVo(mT)) - hBodyVorig; end
    if any(mB(:)), edgeDiffs(4) = median(outerPatchV(mB)) - hMedV; edgeDiffsOrig(4) = median(outerPatchVo(mB)) - hBodyVorig; end

    effEdgeDiffs = max(edgeDiffs, edgeDiffsOrig);
    isolatedFactor = 0.40 + 0.60 * mean(effEdgeDiffs > 0.04);

    % Require opposite-side isolation (Left+Right OR Top+Bottom) in bright glare so building step-edges fail
    hasOppositeIsolation = (effEdgeDiffs(1) > 0.025 && effEdgeDiffs(2) > 0.025) || ...
                           (effEdgeDiffs(3) > 0.025 && effEdgeDiffs(4) > 0.025);
    if hMedVorig > 0.50 && ~hasOppositeIsolation
        isolatedFactor = isolatedFactor * 0.25;
    end

    % Adaptive dynamic-range normalization when sun glare compresses housing-to-bulb contrast
    headroom = max(0.045, 0.995 - hBodyVorig);
    veilScale = max(0.045, min(0.34 * (1.0 - 0.72 * max(0.0, hMedVorig - 0.35)), 0.85 * headroom));
    if hMedVorig > 0.65
        dBulbH = max([bulbV - hMedV, bulbVorig - hBodyVorig, bulbActOrig - hBodyActOrig]);
    else
        dBulbH = max(bulbV - hMedV, bulbVorig - hMedVorig);
    end
    if hMedVorig > 0.65 && max(unlitValsOrig) >= 0.985
        % Sun disc overlaps one unlit slot: compare against cleaner remaining slot
        dBulbU = max([bulbV - mean(unlitVals), bulbVorig - min(unlitValsOrig), bulbActOrig - min(unlitActOrig)]);
    elseif hMedVorig > 0.65
        dBulbU = max([bulbV - mean(unlitVals), bulbVorig - mean(unlitValsOrig), bulbActOrig - mean(unlitActOrig)]);
    else
        dBulbU = max(bulbV - mean(unlitVals), bulbVorig - mean(unlitValsOrig));
    end

    bulbVsHousing = max(0, min(1.0, dBulbH / veilScale));
    bulbVsUnlit = max(0, min(1.0, dBulbU / veilScale));
    darkAbs = max(0, min(1.0, (0.52 - min(hMedV, hMedVorig)) / 0.34));
    darkRelBg = max(0, min(1.0, (max(outerBgV - hMedV, outerBgVo - hBodyVorig) + 0.08) / max(0.10, 0.35 * (1.0 - 0.55 * max(0.0, hMedVorig - 0.35)))));
    neutrality = max(0, min(1.0, (0.58 - hMedS) / 0.40));
    labContrast = max(0, min(1.0, (bulbL - hMedL) / max(8.0, 30.0 * (1.0 - 0.65 * max(0.0, hMedVorig - 0.35)))));

    % Penalize if "unlit" slots are just as bright and saturated (e.g. solid green leaves)
    if mean(unlitVals) > bulbV - 0.08 && mean(unlitSats) > 0.28
        bulbVsUnlit = bulbVsUnlit * 0.20;
    end
    % Penalize pure green foliage or high-saturation non-housing bodies (preserve partially occluded dark housing)
    if (hMedG - hMedR) > 0.075 && min(subVorig(nonBulbMask)) > 0.18
        isolatedFactor = isolatedFactor * 0.20;
    elseif (hMedG - hMedR) > 0.045 && min(subVorig(nonBulbMask)) > 0.22
        isolatedFactor = isolatedFactor * 0.45;
    elseif hMedS > 0.40
        isolatedFactor = isolatedFactor * 0.45;
    end

    score = (0.28 * bulbVsHousing + 0.26 * bulbVsUnlit + ...
             0.20 * max(darkAbs, darkRelBg) + 0.14 * neutrality + 0.12 * labContrast) * isolatedFactor;

    if score > bestHScore
        bestHScore = score;
        bestHBox = box;
        bestMount = mType;
        bestHMedRGB = [hMedR, hMedG, hMedB];
    end
end
end

%% ---- Candidate Merging & NMS ----

function merged = mergeCandidateLists(cA, cB, cC)
merged = emptyCandidateArray();
lists = {cA, cB, cC};
for i = 1:numel(lists)
    L = lists{i};
    if ~isempty(L)
        if isempty(merged)
            merged = L;
        else
            merged = [merged, L]; %#ok<AGROW>
        end
    end
end
end

function out = suppressOverlappingCandidates(cands)
if isempty(cands)
    out = cands;
    return;
end
[~, order] = sort([cands.confidence], 'descend');
cands = cands(order);
keep = true(1, numel(cands));

for i = 1:numel(cands)
    if ~keep(i)
        continue;
    end
    b1 = cands(i).bbox;
    for j = i+1:numel(cands)
        if ~keep(j)
            continue;
        end
        b2 = cands(j).bbox;
        if bboxIoU(b1, b2) > 0.28
            keep(j) = false;
        end
    end
end
out = cands(keep);
end

function iou = bboxIoU(a, b)
ax1 = a(1); ay1 = a(2); ax2 = a(1) + a(3); ay2 = a(2) + a(4);
bx1 = b(1); by1 = b(2); bx2 = b(1) + b(3); by2 = b(2) + b(4);
ix1 = max(ax1, bx1); iy1 = max(ay1, by1);
ix2 = min(ax2, bx2); iy2 = min(ay2, by2);
iw = max(0, ix2 - ix1); ih = max(0, iy2 - iy1);
inter = iw * ih;
unionArea = max(1e-6, a(3)*a(4) + b(3)*b(4) - inter);
iou = inter / unionArea;
end

%% ---- Temporal Persistence / Hysteresis Filter ----

function tlDet = applyTemporalFilter(rawState, rawConf, rawBbox, allCandidates, sourceCam, bestRay, prev)
rawState = int32(rawState);

if ~prev.initialized
    % First call (no history): accept strong/valid raw detection immediately
    finalState = rawState;
    finalConf = rawConf;
    finalBbox = rawBbox;
    missedFrames = 0;
    candState = rawState;
    candStreak = double(rawState > 0);
    if rawState == 0
        missedFrames = 1;
    end
else
    if rawState == 0
        % Detection dropped on this frame: hold previous state briefly against flicker/occlusion
        missedFrames = prev.missedFrames + 1;
        candState = int32(0);
        candStreak = 0;
        maxHoldFrames = 6;
        if prev.state > 0 && missedFrames <= maxHoldFrames
            finalState = prev.state;
            finalConf = max(0.20, prev.confidence * (0.86 ^ missedFrames));
            finalBbox = prev.bbox;
            if isempty(bestRay)
                bestRay = prev.lastRayEgo;
            end
            if isempty(sourceCam) || strcmp(sourceCam, 'pinhole')
                sourceCam = prev.lastSource;
            end
        else
            finalState = int32(0);
            finalConf = 0.0;
            finalBbox = [];
        end
    elseif rawState == prev.state
        % Consistent confirmation
        finalState = rawState;
        finalConf = min(1.0, 0.45 * prev.confidence + 0.55 * rawConf + 0.05);
        finalBbox = smoothBbox(prev.bbox, rawBbox, 0.65);
        missedFrames = 0;
        candState = rawState;
        candStreak = prev.candStreak + 1;
    else
        % Raw state differs from held state
        missedFrames = 0;
        if rawState == prev.candState
            candState = rawState;
            candStreak = prev.candStreak + 1;
        else
            candState = rawState;
            candStreak = 1;
        end

        % Determine required confirmation frames for state switch
        % Safety guard: prevent single-frame false Green while holding Red!
        if prev.state == 0
            reqStreak = 1;
        elseif prev.state == 3 && rawState == 1
            % Red -> Green: require 2 consecutive strong detections (or 3 moderate)
            reqStreak = 2 + double(rawConf < 0.62);
        elseif prev.state == 3 && rawState == 2
            % Red -> Yellow is rare in standard cycles; require 3 frames
            reqStreak = 3;
        elseif rawConf >= 0.72
            reqStreak = 2;
        else
            reqStreak = 2;
        end

        if candStreak >= reqStreak
            finalState = rawState;
            finalConf = rawConf;
            finalBbox = rawBbox;
        else
            % Hold previous state until transition confirms
            finalState = prev.state;
            finalConf = max(0.25, prev.confidence * 0.90);
            finalBbox = prev.bbox;
            if isempty(bestRay)
                bestRay = prev.lastRayEgo;
            end
        end
    end
end

nextTrackState = struct( ...
    'initialized', true, ...
    'state', int32(finalState), ...
    'confidence', double(finalConf), ...
    'bbox', finalBbox, ...
    'missedFrames', missedFrames, ...
    'candState', int32(candState), ...
    'candStreak', candStreak, ...
    'lastSource', sourceCam, ...
    'lastRayEgo', bestRay);

tlDet = struct( ...
    'state', int32(finalState), ...
    'stateLabel', stateToLabel(finalState), ...
    'confidence', double(finalConf), ...
    'bbox', finalBbox, ...
    'allCandidates', allCandidates, ...
    'nextTrackState', nextTrackState);
end

function st = normalizeTrackState(prevTrackState)
st = struct('initialized', false, 'state', int32(0), 'confidence', 0.0, ...
    'bbox', [], 'missedFrames', 0, 'candState', int32(0), 'candStreak', 0, ...
    'lastSource', 'pinhole', 'lastRayEgo', []);
if isstruct(prevTrackState) && isfield(prevTrackState, 'initialized') && prevTrackState.initialized
    fields = fieldnames(st);
    for i = 1:numel(fields)
        f = fields{i};
        if isfield(prevTrackState, f)
            st.(f) = prevTrackState.(f);
        end
    end
end
end

function out = smoothBbox(prevBox, newBox, alpha)
if isempty(prevBox) || numel(prevBox) ~= 4
    out = newBox;
elseif isempty(newBox) || numel(newBox) ~= 4
    out = prevBox;
else
    distCenter = hypot((newBox(1)+0.5*newBox(3)) - (prevBox(1)+0.5*prevBox(3)), ...
                       (newBox(2)+0.5*newBox(4)) - (prevBox(2)+0.5*prevBox(4)));
    if distCenter > 60
        out = newBox;
    else
        out = alpha * newBox + (1 - alpha) * prevBox;
    end
end
end

%% ---- Camera Ray Helpers (Pinhole & Fisheye) ----

function rayEgo = computePinholeRayEgo(bbox, options)
rayEgo = [];
if isempty(bbox) || numel(bbox) < 4
    return;
end
cam = resolveMonoCam(options);
if isempty(cam)
    return;
end
u = bbox(1) + 0.5 * bbox(3);
v = bbox(2) + 0.5 * bbox(4);
[~, R] = getMonoCamExtrinsics(cam);
K = cam.Intrinsics.IntrinsicMatrix;
rayCam = [u, v, 1] / K;
rayEgo = rayCam * R';
rayEgo = rayEgo / max(1e-9, norm(rayEgo));
end

function rayEgo = computeFisheyeRayEgo(fishBbox, fishSize, options)
rayEgo = [];
if isempty(fishBbox) || numel(fishBbox) < 4
    return;
end
fi = resolveFisheyeIntrinsics(options);
cam = resolveMonoCam(options);
if isempty(fi) || isempty(cam)
    return;
end
uF = fishBbox(1) + 0.5 * fishBbox(3);
vF = fishBbox(2) + 0.5 * fishBbox(4);

scaleX = fi.ImageSize(2) / max(1, fishSize(2));
scaleY = fi.ImageSize(1) / max(1, fishSize(1));
ptScaled = [uF * scaleX, vF * scaleY];

try
    [ptUndist, virtIntrinsics] = undistortFisheyePoints(ptScaled, fi);
    Kvirt = virtIntrinsics.IntrinsicMatrix;
    rayCam = [ptUndist(1), ptUndist(2), 1] / Kvirt;
    [~, R] = getMonoCamExtrinsics(cam);
    rayEgo = rayCam * R';
    rayEgo = rayEgo / max(1e-9, norm(rayEgo));
catch
    rayEgo = [];
end
end

function bboxOut = mapFisheyeBboxToPinholeView(fishBbox, fishSize, pinholeSize, rayEgo, options)
H = pinholeSize(1);
W = pinholeSize(2);
cam = resolveMonoCam(options);
if ~isempty(rayEgo) && ~isempty(cam) && rayEgo(1) > 0.05
    [~, R] = getMonoCamExtrinsics(cam);
    K = cam.Intrinsics.IntrinsicMatrix;
    uvw = (rayEgo * R) * K;
    if uvw(3) > 1e-4
        uc = uvw(1) / uvw(3);
        vc = uvw(2) / uvw(3);
        wEst = max(10, min(60, fishBbox(3) * (W / max(1, fishSize(2))) * 1.6));
        hEst = max(14, min(90, fishBbox(4) * (H / max(1, fishSize(1))) * 1.6));
        x = min(max(1, uc - 0.5*wEst), max(1, W - wEst));
        y = min(max(1, vc - 0.5*hEst), max(1, H - hEst));
        bboxOut = [x, y, wEst, hEst];
        return;
    end
end
% Fallback proportional mapping
sx = W / max(1, fishSize(2));
sy = H / max(1, fishSize(1));
bboxOut = clampBbox([fishBbox(1)*sx, fishBbox(2)*sy, max(8, fishBbox(3)*sx), max(8, fishBbox(4)*sy)], W, H);
end

function cam = resolveMonoCam(options)
persistent cachedMono
if isstruct(options) && isfield(options, 'cameraSensor') && ~isempty(options.cameraSensor)
    cs = options.cameraSensor;
    if isa(cs, 'monoCamera') || (isstruct(cs) && isfield(cs, 'Intrinsics'))
        cam = cs;
        return;
    end
end
if isstruct(options) && isfield(options, 'cameraProfile') && ~isempty(options.cameraProfile)
    try
        cInfo = createCustomCameraSensor(char(string(options.cameraProfile)));
        cam = cInfo.sensor;
        return;
    catch
    end
end
if isempty(cachedMono)
    p = fullfile(matlabroot, 'toolbox', 'driving', 'core', 'drivingdata', 'FCWDemoMonoCameraSensor.mat');
    if isfile(p)
        s = load(p, 'sensor');
        cachedMono = s.sensor;
    end
end
cam = cachedMono;
end

function info = resolveHorizonParams(options, fullH)
info = struct( ...
    'vHorizPin', 0.465 * fullH, ...
    'vHorizFish', 0.46 * fullH, ...
    'fishMaxCyRatio', 0.46, ...
    'roiFrac', 0.74);

cam = [];
if isstruct(options) && isfield(options, 'cameraSensor') && ~isempty(options.cameraSensor)
    cs = options.cameraSensor;
    if isa(cs, 'monoCamera') || (isstruct(cs) && isfield(cs, 'Intrinsics'))
        cam = cs;
    end
elseif isstruct(options) && isfield(options, 'cameraProfile') && ~isempty(options.cameraProfile)
    try
        cInfo = createCustomCameraSensor(char(string(options.cameraProfile)));
        cam = cInfo.sensor;
    catch
    end
end

if ~isempty(cam)
    try
        [~, R] = getMonoCamExtrinsics(cam);
        K = cam.Intrinsics.IntrinsicMatrix;
        uvwH = ([1, 0, 0] * R) * K;
        if uvwH(3) > 1e-4
            vCam = uvwH(2) / uvwH(3);
            % Scale if fullH differs from sensor ImageSize(1)
            if isfield(cam.Intrinsics, 'ImageSize') || isprop(cam.Intrinsics, 'ImageSize')
                camH = double(cam.Intrinsics.ImageSize(1));
                if camH > 0
                    vCam = vCam * (fullH / camH);
                end
            end
            info.vHorizPin = min(0.85 * fullH, max(0.35 * fullH, vCam));
            info.roiFrac = min(0.90, max(0.74, (info.vHorizPin / fullH) + 0.14));
        end
        if (isfield(cam, 'Pitch') || isprop(cam, 'Pitch')) && double(cam.Pitch) < 0
            upDeg = -double(cam.Pitch);
            info.fishMaxCyRatio = min(0.62, 0.46 + 0.03 * upDeg);
            info.vHorizFish = info.fishMaxCyRatio * fullH;
        end
    catch
    end
elseif isstruct(options) && isfield(options, 'horizonRow') && ~isempty(options.horizonRow) && isfinite(options.horizonRow)
    info.vHorizPin = min(0.85 * fullH, max(0.35 * fullH, double(options.horizonRow)));
    info.roiFrac = min(0.90, max(0.74, (info.vHorizPin / fullH) + 0.14));
end
end

function fi = resolveFisheyeIntrinsics(options)
persistent cachedFish
if isstruct(options) && isfield(options, 'fisheyeIntrinsics') && isa(options.fisheyeIntrinsics, 'fisheyeIntrinsics')
    fi = options.fisheyeIntrinsics;
    return;
end
if isempty(cachedFish)
    p = fullfile(matlabroot, 'toolbox', 'driving', 'core', 'drivingdata', 'fisheyeCameraIntrinsics.mat');
    if isfile(p)
        s = load(p, 'intrinsics');
        cachedFish = s.intrinsics;
    end
end
fi = cachedFish;
end

function [C_ego, R] = getMonoCamExtrinsics(cam)
rotX = @(a) [1 0 0; 0 cosd(a) -sind(a); 0 sind(a) cosd(a)];
rotY = @(a) [cosd(a) 0 sind(a); 0 1 0; -sind(a) 0 cosd(a)];
rotZ = @(a) [cosd(a) -sind(a) 0; sind(a) cosd(a) 0; 0 0 1];
R = rotY(180) * rotZ(-90) * rotZ(-cam.Yaw) * rotX(90 - cam.Pitch) * rotZ(cam.Roll);
C_ego = [cam.SensorLocation(1), cam.SensorLocation(2), cam.Height];
end

%% ---- Utility Helpers ----

function imgD = toDoubleRGB(img)
if isa(img, 'uint8')
    imgD = double(img) / 255.0;
elseif isa(img, 'uint16')
    imgD = double(img) / 65535.0;
else
    imgD = double(img);
    if max(imgD(:)) > 2.0
        imgD = imgD / 255.0;
    end
    imgD = min(1.0, max(0.0, imgD));
end
end

function box = clampBbox(bb, W, H)
if isempty(bb) || numel(bb) < 4
    box = [];
    return;
end
x1 = max(1, bb(1));
y1 = max(1, bb(2));
x2 = min(W, bb(1) + bb(3));
y2 = min(H, bb(2) + bb(4));
w = x2 - x1;
h = y2 - y1;
if w <= 1 || h <= 1
    box = [];
else
    box = [x1, y1, w, h];
end
end

function arr = emptyCandidateArray()
arr = struct('state', {}, 'stateLabel', {}, 'confidence', {}, 'bbox', {}, ...
    'bulbBbox', {}, 'housingBbox', {}, 'mountGuess', {}, 'source', {}, 'scoreBreakdown', {});
end

function lbl = stateToLabel(st)
switch int32(st)
    case 1, lbl = 'Green';
    case 2, lbl = 'Yellow';
    case 3, lbl = 'Red';
    otherwise, lbl = 'Unknown';
end
end

function out = ternaryStr(cond, a, b)
if cond
    out = a;
else
    out = b;
end
end
