%% demo_arc.m  -  Scripted-path validation run: quarter-circle arc to the right
% Starts at the origin facing +x and drives a smooth arc that ends 3 ft
% forward and 3 ft to the right, i.e. at (914.4, -914.4) mm.
%
% Geometry: the only circle tangent to the start heading that passes through
% (d, -d) has radius R = d, centered at (0, -d). So the path is a quarter
% circle of radius 3 ft, turning right, and the robot ends facing right
% (heading -90 deg).
%

clear robot %itll keep the old heading so clear it every time
PORT = "COM3";

FT       = 304.8;            % mm per foot
FORWARD  = 3 * FT;           % target: 3 ft forward ...
RIGHT    = 3 * FT;           %         3 ft to the right
V_MM_S   = 150;              % cruise speed along the arc
DT       = 0.02;             % loop period (keeps the Uno watchdog fed)

R      = RIGHT;                      % arc radius (= FORWARD = RIGHT here)
center = [0, -R];                    % circle center, to the robot's right
goal   = [FORWARD, -RIGHT];          % = center + [R 0]

robot = RomiRobot(PORT);
robot.resetOdometry();
robot.clearLog();
pause(0.2); robot.update();

try
    driveArc(robot, center, R, V_MM_S, DT);
catch ME
    robot.stop();          % stop on any error (Ctrl+C is covered by the Uno's 0.5 s watchdog)
    rethrow(ME);
end
robot.stop();
pause(0.3); robot.update();

p = robot.Pose;

fname = "arc_" + string(datetime("now", "Format", "yyyyMMdd_HHmmss")) + ".mat"; % saved for the implementation stage of EKF SLAM as postion data
robot.saveLog(fname);

T = robot.getLog();
a = linspace(pi/2, 0, 100);
figure; hold on
plot(center(1) + R*cos(a), center(2) + R*sin(a), "k--");   % ideal arc
plot(T.x, T.y, "b-", "LineWidth", 1.5);                     % odometry path
plot(0, 0, "go", goal(1), goal(2), "rx", "MarkerSize", 10, "LineWidth", 2);
axis equal; grid on; hold off
xlabel("x, forward (mm)"); ylabel("y, left (mm)");
legend("ideal arc", "odometry", "start", "target", "Location", "best");
title("Quarter-circle arc: 3 ft forward, 3 ft right")

%% ---------------- local functions ----------------
function driveArc(robot, center, R, v, dt)
% Follow a clockwise (right-turning) circular arc from the top of the circle
% (angle +90 deg about the center) to its right side (angle 0).
    K_RADIAL  = 0.004;     % rad/s per mm of distance off the circle
    K_HEADING = 1.5;       % rad/s per rad of heading error
    V_MIN     = 40;        % mm/s creep speed near the end
    END_TOL   = 0.002;     % rad of arc left when we call it done (~2 mm)

    robot.update();
    while true
        robot.update();
        p = robot.Pose;
        dx = p(1) - center(1);
        dy = p(2) - center(2);
        phi = atan2(dy, dx);                 % where we are on the circle
        remaining = phi * R;                 % arc length left (mm)
        if phi <= END_TOL, break; end

        radialErr  = hypot(dx, dy) - R;      % + = outside the circle
        headingDes = phi - pi/2;             % tangent for clockwise travel
        headingErr = angdiff_(headingDes, p(3));

        vCmd = min(v, max(V_MIN, 2.0 * remaining));          % slow down near the end
        wCmd = -vCmd / R ...                                  % feedforward: follow the curve
               - K_RADIAL * radialErr ...                     % outside -> turn harder right
               + K_HEADING * headingErr;                      % line up with the tangent
        robot.setVelocity(vCmd, wCmd);
        pause(dt);
    end
    for i = 1:15                             % ~0.3 s of zero commands to settle
        robot.setVelocity(0, 0);
        robot.update();
        pause(dt);
    end
end

function d = angdiff_(a, b)
    % a - b wrapped to [-pi, pi]  (no toolbox needed)
    d = atan2(sin(a - b), cos(a - b));
end
