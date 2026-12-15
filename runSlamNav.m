%% runSlamNavigation.m  -  The full robot: camera + EKF-SLAM + Romi drive
% Each loop (~10-20 Hz):
%   1. read wheel encoders from the Uno     -> ekfSlamPredict
%   2. grab a C270 frame, detectBalls       -> ekfSlamUpdate per ball
%   3. navController on the EKF pose        -> robot.setVelocity(v, w)

P   = slamParams();
cfg = ballConfig();
if ~exist('cam', 'var'), cam = openC270(); end
if ~exist('robot', 'var') || ~isvalid(robot), robot = RomiRobot(P.port); end

% This doesn't work, you still have to manually clear it from the workspace
robot.resetOdometry();
robot.clearLog();
t0 = tic;
while isempty(robot.Latest) && toc(t0) < 2
    robot.update(); pause(0.02);
end
if isempty(robot.Latest), error('No telemetry from the Uno.'); end
encPrev = robot.Latest(2:3);            % [encL encR] cumulative counts

S   = ekfSlamInit(P);
nav = [];

fig = figure('Name', 'EKF-SLAM - close this window to stop');
ax  = axes('Parent', fig);
tStart = tic;

try
    while ishandle(fig) && toc(tStart) < P.maxRunTime_s
        % ---- 1. odometry -> predict ----
        robot.update();
        enc = robot.Latest(2:3);
        dLR = (enc - encPrev) * P.mmPerCount;
        encPrev = enc;
        S = ekfSlamPredict(S, dLR(1), dLR(2), P);

        % ---- 2. camera -> update ----
        img  = snapshot(cam);
        dets = detectBalls(img, cfg);
        z = zeros(numel(dets), 3);
        for k = 1:numel(dets)
            z(k,:) = [dets(k).colorIdx, dets(k).range_mm, dets(k).bearing_rad];
            S = ekfSlamUpdate(S, z(k,2), z(k,3), z(k,1), P);
        end

        % ---- 3. control ----
        [v, w, nav] = navController(nav, S.mu(1:3).', P);
        robot.setVelocity(v, w);
        if nav.justReached
            fprintf('%5.1f s  reached waypoint %d  (EKF pose %.0f, %.0f mm)\n', ...
                    toc(tStart), nav.justReached, S.mu(1), S.mu(2));
        end

        % ---- log ----
        n = n + 1;
        L.t(n) = toc(tStart);  L.dLR(n,:) = dLR;  L.mu(n,:) = S.mu(1:3).';
        L.cmd(n,:) = [v w];    L.z{n} = z;

        if strcmp(nav.phase, 'done'), break; end

        % ---- live map (not every loop: plotting is slow) ----
        if mod(n, P.plotEvery) == 0
            drawSlamState(ax, S, P, L.mu(1:n, 1:2));
            title(ax, sprintf('%s  wp %d/%d   %.1f Hz', nav.phase, ...
                  min(nav.wp, size(P.waypoints,1)), size(P.waypoints,1), n / toc(tStart)));
            drawnow limitrate
        end
    end
catch ME
    robot.stop();
    rethrow(ME);
end
robot.stop();