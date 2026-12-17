function traj = buildTrajectory()
%BUILDTRAJECTORY Quintic joint trajectory for the pick-and-place cycle.
%
%   traj = BUILDTRAJECTORY() works out the joint angles at every waypoint
%   (home, above A, A, A, above A, above B, B, B, above B, home) with ik.m,
%   converts them to SIMSCAPE joint angles (dh2sim.m), then fits one
%   quintic per joint per move, zero speed and acceleration at both ends.
%   The pauses at A and B are moves from a point to itself (constant).
%
%   Because the coefficients are fitted to Simscape angles, the trajectory
%   block outputs angles the controllers and the model use directly.
%
%   traj.tBounds  1x10, time at each waypoint (s), starts at 0
%   traj.coeffs   3x9x6, coeffs(j,k,:) = [a0..a5] for joint j, segment k
%                 (Simscape angles)
%   traj.qWay     3x10 waypoint angles, Simscape convention (rad)
%   traj.qWayDH   3x10 the same waypoints in DH angles (for checking)
%
%   Waypoints and move times come from params.m (station.*, seg.T).

params

lift  = station.lift;
above = @(p) p + [0 0 lift];

waypointsXYZ = {
    station.home
    above(station.A)
    station.A
    station.A        % pause at A
    above(station.A)
    above(station.B)
    station.B
    station.B        % pause at B
    above(station.B)
    station.home
};

nSeg = numel(waypointsXYZ) - 1;
if nSeg ~= numel(seg.T)
    error('buildTrajectory:segCount', 'waypoint count does not match seg.T');
end

% IK at every waypoint, each seeded from the last so the arm stays on one
% branch. First guess: facing the first point, shoulder raised, elbow
% bent UP (negative elbow in this DH convention).
qGuess = [atan2(station.home(2), station.home(1)); pi/4; -pi/2];
qWayDH = zeros(3, nSeg+1);
for i = 1:numel(waypointsXYZ)
    qWayDH(:,i) = ik(waypointsXYZ{i}, qGuess, geom, q_limits_readme_deg);
    qGuess = qWayDH(:,i);
end

qWay = dh2sim(qWayDH, geom);   % Simscape joint angles

% The model starts every run at q_home: the trajectory must start there too
if norm(qWay(:,1) - q_home) > deg2rad(0.05)
    warning('buildTrajectory:home', ...
        'first waypoint (%s deg) differs from q_home (%s deg)', ...
        mat2str(rad2deg(qWay(:,1))', 4), mat2str(rad2deg(q_home)', 4));
end

coeffs = zeros(3, nSeg, 6);
for k = 1:nSeg
    for j = 1:3
        coeffs(j,k,:) = quinticCoeffs(qWay(j,k), qWay(j,k+1), seg.T(k));
    end
end

traj.tBounds = [0, cumsum(seg.T)];
traj.coeffs  = coeffs;
traj.qWay    = qWay;
traj.qWayDH  = qWayDH;

end

function a = quinticCoeffs(q0, qf, T)
% Quintic with zero speed and zero acceleration at both ends.
a = zeros(1,6);
a(1) = q0;                      % a0
a(4) =  10*(qf-q0)/T^3;         % a3
a(5) = -15*(qf-q0)/T^4;         % a4
a(6) =   6*(qf-q0)/T^5;         % a5
end
