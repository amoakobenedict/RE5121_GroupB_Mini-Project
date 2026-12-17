function traj = buildTrajectory()
%BUILDTRAJECTORY Quintic joint trajectory for the pick-and-place cycle.
%
%   traj = BUILDTRAJECTORY() works out the joint angle at every waypoint
%   (home, above A, A, above A, above B, B, above B, home) with ik.m,
%   then fits one quintic polynomial per joint per move, zero speed and
%   zero acceleration at both ends of every move. The two pauses (at A
%   and at B) are just "moves" from a point to itself, which the same
%   quintic formula handles fine - it comes out constant.
%
%   traj.tBounds   1x10, cumulative time at each waypoint (s), starts at 0
%   traj.coeffs    3x9x6, coeffs(j,k,:) = [a0..a5] for joint j, segment k
%
%   Pass traj to evalTrajectory(traj, t) to get the desired angle, speed
%   and acceleration at any time t.
%
%   Waypoint positions and segment times come from params.m (station.*,
%   seg.T), agreed by the team on Day 1.

params

lift = station.lift;
above = @(p) p + [0 0 lift];

waypointsXYZ = {
    station.home
    above(station.A)
    station.A
    station.A        % pause at A: same point, held for seg.T(3)
    above(station.A)
    above(station.B)
    station.B
    station.B        % pause at B: same point, held for seg.T(7)
    above(station.B)
    station.home
};

nSeg = numel(waypointsXYZ) - 1;
if nSeg ~= numel(seg.T)
    error('buildTrajectory:segCount', 'waypoint count does not match seg.T');
end

% IK at every waypoint, each one seeded from the last so the arm stays
% on the same branch (elbow up/down, same waist turn) all the way round.
% The very first guess needs to be in fk.m/ik.m's own convention, not
% q_cad (that is Simscape's own joint reading at the CAD pose, a
% different and not yet calibrated zero - see the Day 1 notebook entry).
% A simple "facing the first point, elbow bent up" guess is enough to
% steer ik.m away from the reach-over-the-top branch for Home.
qGuess = [atan2(station.home(2), station.home(1)); -pi/4; pi/2];
qWay = zeros(3, nSeg+1);
for i = 1:numel(waypointsXYZ)
    qWay(:,i) = ik(waypointsXYZ{i}, qGuess);
    qGuess = qWay(:,i);
end

coeffs = zeros(3, nSeg, 6);
for k = 1:nSeg
    for j = 1:3
        coeffs(j,k,:) = quinticCoeffs(qWay(j,k), qWay(j,k+1), seg.T(k));
    end
end

traj.tBounds = [0, cumsum(seg.T)];
traj.coeffs  = coeffs;
traj.qWay    = qWay;   % handy for plotting/debugging

end

function a = quinticCoeffs(q0, qf, T)
% Quintic with zero speed and zero acceleration at both ends.
a = zeros(1,6);
a(1) = q0;                      % a0
a(2) = 0;                       % a1
a(3) = 0;                       % a2
a(4) =  10*(qf-q0)/T^3;         % a3
a(5) = -15*(qf-q0)/T^4;         % a4
a(6) =   6*(qf-q0)/T^5;         % a5
end
