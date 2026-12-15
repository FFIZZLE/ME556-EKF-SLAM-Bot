function P = slamParams()
%SLAMPARAMS  Settings for EKF-SLAM navigation. Units: mm, rad, s.
% The most imporant aspect of the function is just the PI controller and
% the goal waypoints, everything else is vibe code pointless, especially
% since we are relying more on the arduino PI rather than this one.
%   World frame = the robot's pose when the run starts:
%   origin at the robot center, x straight ahead, y to the left.

P.mmPerCount = pi*70 / (12*3952/33);   % ~0.153 mm per encoder count
P.track_mm   = 141;

cfg = ballConfig(); % imports the snapshot
P.landmarkNames = {cfg.colors.name};   % landmark ID = color index
N = numel(P.landmarkNames);
% If you have measured where a ball is (world frame, mm), enter it here and
% the filter treats it as a known map point. Leave NaN for true SLAM.
P.knownLandmarks     = nan(N, 2);
P.knownLandmarkSigma = 20;             % mm, how well you measured them

% Odometry: std of each wheel's travel = K * |travel| + MIN (while moving)
P.odomNoiseK   = 0.05;
P.odomNoiseMin = 0.3;                  % mm per step
% Camera: range std = max(MIN, FRAC * range); bearing std fixed
P.rangeSigmaFrac = 0.04;
P.rangeSigmaMin  = 15;                 % mm
P.bearingSigma   = deg2rad(1.5);
P.gateChi2       = 9.21;               % reject measurements beyond 99% (2 dof)

P.doInitialScan = true;                % sweep left/right first to map the balls
P.scanAngle     = deg2rad(60);         % sweep this far each side of the start heading
P.scanRate      = 0.5;                 % rad/s during the scan (slow = no blur)
P.waypoints = [ 237    -31;              % goal coord, keep in mind the negative Y values
                457 -123;
                  647 -268;
                  792 -457;
                  883 -678;
                  914    -914];

%Waypoint to waypoint - if this causes problems lower the values so that
%the arduino PI can take over
P.vMax  = 120;                         % mm/s
P.vMin  = 40;                          % mm/s, keeps creeping toward the goal
P.wMax  = 0.8;                         % rad/s (fast turns blur the camera)
P.kRho  = 0.8;                         % 1/s,  v = kRho * distance
P.kAlpha = 1.5;                        % 1/s,  w = kAlpha * heading error
P.turnInPlaceAngle = deg2rad(35);      % rotate on the spot above this error
P.goalTol = 40;                        % mm, waypoint reached

% ---------------- run ----------------
P.port         = 'COM3';               % Uno serial port
P.maxRunTime_s = 240;
P.plotEvery    = 5;                    % redraw the live map every N loops
end