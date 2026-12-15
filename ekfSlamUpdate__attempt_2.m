function [S, accepted, nis] = ekfSlamUpdate__attempt_2(S, range, bearing, id, P)
%EKFSLAMUPDATE  EKF update with one range-bearing measurement of landmark id.
%   Takes the input from DetectBalls ran through ballConfig, this then
%   updates the landmarks used for the EKFSLAM script and updates the cross
%   covariance between landmarks. This happens before the predict stage and
%   the webcam snapshot.
%
%   range/bearing are from the robot center, bearing +left of heading
%   (exactly what detectBalls returns). id = color index = landmark index
%   First sighting: the landmark is initialized from this measurement


accepted = false;  nis = NaN;
j = 3 + 2*id - 1;                      % index of landmark x (y is j+1)
sr = max(P.rangeSigmaMin, P.rangeSigmaFrac * range);
R  = diag([sr^2, P.bearingSigma^2]);

% ---------------- first sighting: initialize ----------------
if ~S.seen(id)
    a = S.mu(3) + bearing;
    S.mu(j)   = S.mu(1) + range * cos(a);
    S.mu(j+1) = S.mu(2) + range * sin(a);
    Gr = [1 0 -range*sin(a);           % d(landmark)/d(pose)
          0 1  range*cos(a)];
    Gz = [cos(a), -range*sin(a);       % d(landmark)/d(range, bearing)
          sin(a),  range*cos(a)];
    Sll = Gr * S.Sigma(1:3, 1:3) * Gr.' + Gz * R * Gz.';
    Slx = Gr * S.Sigma(1:3, :);        % cross-covariance with everything
    S.Sigma(j:j+1, :) = Slx;
    S.Sigma(:, j:j+1) = Slx.';
    S.Sigma(j:j+1, j:j+1) = Sll;
    S.seen(id) = true;
    accepted = true;
    return;
end

% ---------------- regular update ----------------
idx = [1 2 3 j j+1];
dx = S.mu(j) - S.mu(1);
dy = S.mu(j+1) - S.mu(2);
q  = dx^2 + dy^2;
rq = sqrt(q);
zhat = [rq; wrapPi(atan2(dy, dx) - S.mu(3))];

Hs = [-dx/rq, -dy/rq,  0,  dx/rq,  dy/rq;
       dy/q,  -dx/q,  -1, -dy/q,   dx/q ];

PHt  = S.Sigma(:, idx) * Hs.';         % n x 2
Sinn = Hs * PHt(idx, :) + R;           % innovation covariance
nu   = [range - zhat(1); wrapPi(bearing - zhat(2))];
nis  = nu.' * (Sinn \ nu);
if nis > P.gateChi2
    return;                            % outlier: ignore
end

K = PHt / Sinn;
S.mu    = S.mu + K * nu;
S.mu(3) = wrapPi(S.mu(3));
S.Sigma = S.Sigma - K * Sinn * K.';
S.Sigma = 0.5 * (S.Sigma + S.Sigma.');  % keep it symmetric
accepted = true;
end
