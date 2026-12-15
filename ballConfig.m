function cfg = ballConfig()
%BALLCONFIG  Settings for detectBalls: landmark colors, ball size, camera model.
%
%   cfg = ballConfig();

% Below is the matrix to identify the colors, this function will be called
% every time a new binary mask is applied, cycling through the values until
% it falls in one of the predetermined ranges.
cfg.colors = struct( ...
    'name',   {'red',  'yellow', 'green', 'purple', 'blue',  'pink', 'orange'}, ...
    'hueLo',  {0.012,   0.128,     0.203,    0.678,  0.5410,   0.796,     0.058}, ...
    'hueHi',  {0.069,   0.18,     0.472,    0.797,  0.653,   0.052,       0.132}, ...
    'satMin', {0.46,    0.37,     0.31,      0.27,  0.28,   0.25,         0.44}, ...
    'valMin', {0.48,    0.49,     0.34,      0.24,  0.34,   0.43,         0.43});

cfg.ballDiameter_mm = 54;     % real ball diameter: MEASURE YOURS

% ---------------- camera (Logitech C270 @ 640x480) ----------------
cfg.imageSize = [480 640];    % [rows cols]
% Rough default from the C270's ~55 deg diagonal FOV. Replace with the value
% from calibrateBallRange.m or MATLAB's Camera Calibrator for better bearings.
cfg.f_px = 768;               % focal length in pixels
cfg.cx   = cfg.imageSize(2)/2 + 0.5;   % principal point (pixel coords)
cfg.cy   = cfg.imageSize(1)/2 + 0.5;

% Range model:  depth_mm = a / d_px + b   (d_px = apparent diameter on the
% optical axis)
cfg.rangeA = cfg.f_px * cfg.ballDiameter_mm;
cfg.rangeB = 0;

% Camera lens position relative to the robot's center (between the wheels),
% in the robot frame: x forward, y left. Measured in mm.
cfg.camOffset_mm = [112 0];

% Dont touch this, its the methodology to determine if the balls are
% "round" enough to be considered valid
% ---------------- blob filtering ----------------
cfg.morphRadius = 3;          % px, opening/closing to clean the mask
cfg.minAreaPx   = 150;        % ignore blobs smaller than this (~14 px dia.)
cfg.minSolidity = 0.90;       % below this a blob is "occluded" (crescent / merged)
cfg.minAreaRatio = 0.96;      % blob area / fitted-circle area; below = part hidden
                              % (threshold is relaxed by 1.5/diameter_px for small blobs)
cfg.keepOccluded = false;     % false = drop crescents, keep only clean balls
cfg.onePerColor  = true;      % keep only the largest valid blob of each color

if exist('ballCalibration.mat', 'file') % loads the calibration curve file
    c = load('ballCalibration.mat');
    cfg.rangeA = c.rangeA;
    cfg.rangeB = c.rangeB;
    cfg.f_px   = c.f_px;
    if isfield(c, 'colors'), cfg.colors = c.colors; end
end
end
