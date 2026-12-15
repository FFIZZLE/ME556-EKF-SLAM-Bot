function [dets, masks] = detectBalls(rgb, cfg)
%DETECTBALLS  Find colored balls in an image; return diameter, range and bearing.
%
%   cfg = ballConfig();
%   [dets, masks] = detectBalls(img, cfg);
%
%   img   - RGB image (uint8 or double), e.g. snapshot(cam)
%   dets  - struct array, one entry per accepted ball:
%       .color        color name from cfg.colors (= landmark ID)
%       .colorIdx     index into cfg.colors
%       .u, .v        ball center in the image (px)
%       .diameterPx   apparent diameter (px)
%       .diameterSrc  'area' (clean blob) or 'circlefit' (occluded/clipped)
%       .range_mm     horizontal distance robot center -> ball center
%       .bearing_rad  angle from robot heading to ball, +left (CCW), -right
%       .height_mm    ball center height relative to the lens (sanity check)
%       .solidity     area / convex area (1 = perfect disk)
%       .areaRatio    blob area / area of the circle fitted to its outline
%       .occluded     true if solidity < cfg.minSolidity or areaRatio <
%                     cfg.minAreaRatio (crescent, bitten or merged blob)
%       .clipped      true if the blob touches the image edge
%       .bbox         [x y w h]
%   masks - logical H x W x nColors, the cleaned binary mask for each color
%
%   Pipeline: RGB -> HSV -> threshold per color -> open/close/fill ->
%   connected blobs -> diameter (area-equivalent, or circle fit to the convex
%   hull when partly hidden) -> pinhole range and bearing in the robot frame.
%
%   Needs the Image Processing Toolbox.

if nargin < 2, cfg = ballConfig(); end
if ~isfloat(rgb), rgb = im2double(rgb); end

hsv = rgb2hsv(rgb);
H = hsv(:,:,1);  S = hsv(:,:,2);  V = hsv(:,:,3);
[nr, nc] = size(H);

se = strel('disk', cfg.morphRadius, 0);
nCol = numel(cfg.colors);
masks = false(nr, nc, nCol);
dets = emptyDet();

for c = 1:nCol
    col = cfg.colors(c);

    % ---- 1. binary mask for this color ----
    if col.hueLo <= col.hueHi
        hueMask = H >= col.hueLo & H <= col.hueHi;
    else                                   % range wraps through red
        hueMask = H >= col.hueLo | H <= col.hueHi;
    end
    m = hueMask & S >= col.satMin & V >= col.valMin;
    m = imopen(m, se);                     % remove speckle
    m = imclose(m, se);                    % close small gaps (highlights)
    m = imfill(m, 'holes');                % fill specular highlight holes
    m = bwareaopen(m, cfg.minAreaPx);
    masks(:,:,c) = m;

    % ---- 2. blobs ----
    L = bwlabel(m);
    if max(L(:)) == 0, continue; end
    st = regionprops(L, {'Area','Centroid','BoundingBox','EquivDiameter', ...
                         'Solidity','PixelList'});

    colDets = emptyDet();
    for k = 1:numel(st)
        b = st(k);
        bb = b.BoundingBox;
        clipped = bb(1) < 1.5 || bb(2) < 1.5 || ...
                  bb(1) + bb(3) > nc - 0.5 || bb(2) + bb(4) > nr - 0.5;
        % Circle fit to the convex-hull points: for a crescent or an
        % edge-clipped ball they still lie on the full ball's outline.
        [uvFit, dFit, ok] = hullCircleFit(b.PixelList);
        if ~ok, continue; end

        % Occluded if the blob is not convex, OR if it has less area than
        % the circle its outline implies (a bite taken out of the ball).
        areaRatio = b.Area / (pi/4 * dFit^2);
        % (Pixel rounding lowers the ratio of small clean blobs, hence the 1.5/d.)
        occluded = b.Solidity < cfg.minSolidity || ...
                   areaRatio < cfg.minAreaRatio - 1.5 / dFit;
        if occluded && ~cfg.keepOccluded, continue; end

        % ---- 3. diameter and center ----
        if ~occluded && ~clipped
            d  = b.EquivDiameter;          % area-based: least noisy
            uv = b.Centroid;
            src = 'area';
        else
            d  = dFit;
            uv = uvFit;
            src = 'circlefit';
        end

        % ---- 4. range and bearing ----
        [rng, brg, hgt] = pixelToRangeBearing(uv(1), uv(2), d, cfg);

        dd.color       = col.name;
        dd.colorIdx    = c;
        dd.u           = uv(1);
        dd.v           = uv(2);
        dd.diameterPx  = d;
        dd.diameterSrc = src;
        dd.range_mm    = rng;
        dd.bearing_rad = brg;
        dd.height_mm   = hgt;
        dd.solidity    = b.Solidity;
        dd.areaRatio   = areaRatio;
        dd.occluded    = occluded;
        dd.clipped     = clipped;
        dd.bbox        = bb;
        colDets(end+1) = dd; %#ok<AGROW>
    end

    if cfg.onePerColor && numel(colDets) > 1
        % prefer clean blobs, then the biggest (nearest / least likely noise)
        score = [colDets.diameterPx] + 1e4 * ~([colDets.occluded] | [colDets.clipped]);
        [~, best] = max(score);
        colDets = colDets(best);
    end
    dets = [dets, colDets]; %#ok<AGROW>
end
end

% ======================================================================
function [rng, brg, hgt] = pixelToRangeBearing(u, v, d, cfg)
% Pinhole model. Camera frame: x right, y down, z forward (camera assumed
% level, looking straight ahead).
ray = [(u - cfg.cx) / cfg.f_px, (v - cfg.cy) / cfg.f_px, 1];
cosTheta = 1 / norm(ray);                  % angle off the optical axis

% Off-axis a sphere images as an ellipse stretched radially by 1/cos(theta);
% the area-equivalent diameter is stretched by ~1/sqrt(cos(theta)).
dAxis = d * sqrt(cosTheta);
depth = cfg.rangeA / dAxis + cfg.rangeB;   % distance along the optical axis
dist  = depth / cosTheta;                  % distance along the ray

P = dist * ray / norm(ray);                % ball center in camera frame (mm)
fwd  =  P(3) + cfg.camOffset_mm(1);        % robot frame: x forward
left = -P(1) + cfg.camOffset_mm(2);        %              y left
rng = hypot(fwd, left);
brg = atan2(left, fwd);
hgt = -P(2);
end

% ======================================================================
function [uv, d, ok] = hullCircleFit(pix)
% Least-squares (Kasa) circle fit to the convex hull of a blob's pixels.
ok = false; uv = [NaN NaN]; d = NaN;
if size(pix, 1) < 10, return; end
x = double(pix(:,1));  y = double(pix(:,2));
try
    h = convhull(x, y);
catch
    return;                                % degenerate (e.g. a line)
end
h = h(1:end-1);                            % last index repeats the first
if numel(h) < 5, return; end
x = x(h);  y = y(h);
A = [x, y, ones(size(x))];
p = A \ -(x.^2 + y.^2);
xc = -p(1)/2;  yc = -p(2)/2;
r2 = xc^2 + yc^2 - p(3);
if r2 <= 0, return; end
uv = [xc, yc];
d  = 2*sqrt(r2) + 1;                       % +1: hull runs through pixel centers
ok = true;
end

% ======================================================================
function d = emptyDet()
d = struct('color', {}, 'colorIdx', {}, 'u', {}, 'v', {}, 'diameterPx', {}, ...
           'diameterSrc', {}, 'range_mm', {}, 'bearing_rad', {}, ...
           'height_mm', {}, 'solidity', {}, 'areaRatio', {}, 'occluded', {}, 'clipped', {}, ...
           'bbox', {});
end
