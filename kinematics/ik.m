function [q, sols] = ik(p, qCurrent)
%IK Inverse kinematics of the waist-shoulder-elbow arm, matching fk.m.
%
%   q = IK(p, qCurrent) finds a joint angle q = [waist; shoulder; elbow]
%   (radians) that puts the tip at p = [x y z] (m, world frame). Of all
%   the valid solutions, it returns the one inside the joint limits that
%   is closest to qCurrent (so the arm does not suddenly jump to a wild
%   pose between waypoints).
%
%   [q, sols] = IK(p, qCurrent) also returns every valid solution found
%   (a struct array with field .q), in case a caller wants to choose
%   differently.
%
%   This is the algebraic inverse of fk.m's DH chain, so it shares the
%   same first-pass assumptions about q's sign and zero angle (see the
%   note at the top of fk.m). It has NOT been checked against the real
%   Simscape joint angles yet, only against fk.m itself (see
%   tests/test_ik.m): ik(p) then fk(q) must return p to within 1e-6 m.
%
%   Method: waist angle from atan2(y,x), with a second "reach over the
%   top" solution at waist+pi; shoulder and elbow from the standard
%   two-link planar solution, using the two-link reach and height
%   measured from the shoulder axis. Returns every combination (up to
%   4: 2 waist solutions x elbow-up/elbow-down) that is reachable and
%   inside the joint limits.

params

p = p(:);
x = p(1); y = p(2); z = p(3);

% The two waist choices: point straight at the target, or point the
% opposite way and let the two-link arm reach "backwards" through
% where the shoulder sits (the "reach over the top" solution).
waist1 = atan2(y, x);
waist2 = wrapToPi(waist1 + pi);

rawReach = hypot(x, y);
h = z - geom.d1;   % height of the target above the shoulder axis

candidates = [waist1, rawReach - geom.a1;
              waist2, -(rawReach + geom.a1)];

sols = struct('q', {});
for i = 1:size(candidates, 1)
    waist = candidates(i, 1);
    r     = candidates(i, 2);

    D = (r^2 + h^2 - geom.L1^2 - geom.L2^2) / (2*geom.L1*geom.L2);
    if abs(D) > 1
        continue   % target out of reach for this waist choice
    end

    for elbowSign = [1 -1]
        elbow   = elbowSign * acos(D);
        shoulder = atan2(h, r) - atan2(geom.L2*sin(elbow), geom.L1 + geom.L2*cos(elbow));

        qCand = [waist; shoulder; elbow];
        sols(end+1).q = qCand; %#ok<AGROW>
        sols(end).inLimits = inLimits(qCand);
    end
end

if isempty(sols)
    error('ik:unreachable', 'target is out of reach for both waist choices');
end

% prefer solutions inside the joint limits; if none qualify, fall back
% to the geometrically valid ones anyway and say so. q_limits_readme_deg
% is a placeholder (see inLimits below), so a near-miss here usually
% means the placeholder needs updating, not that the point is wrong.
inLim = [sols.inLimits];
if any(inLim)
    sols = sols(inLim);
else
    warning('ik:limits', 'no candidate fits q_limits_readme_deg, using the closest valid one anyway');
end

% pick the solution closest to qCurrent (plain angle difference; good
% enough since the arm never needs to wrap more than a few degrees
% between one waypoint and the next)
qCurrent = qCurrent(:);
dists = arrayfun(@(s) norm(wrapToPi(s.q - qCurrent)), sols);
[~, iBest] = min(dists);
q = sols(iBest).q;

end

function ok = inLimits(q)
% TODO: q_limits_readme_deg is in the source repo's own zero
% convention, which has not been lined up with our DH zero yet (see
% fk.m). Using it here is a first-pass safety check only - revisit
% once fk.m is checked against the Simscape Transform Sensor.
params
lims = deg2rad(q_limits_readme_deg);
ok = all(q >= lims(:,1) & q <= lims(:,2));
end
