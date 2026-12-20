function [q, sols] = ik(p, qCurrent, geom, qLimDeg)
%IK Inverse kinematics of the waist-shoulder-elbow arm, matching fk.m.
%
%   q = IK(p, qCurrent, geom, qLimDeg) finds DH joint angles
%   q = [waist; shoulder; elbow] (rad) that put the tip at p = [x y z]
%   (m, world frame). Of all valid solutions it returns the one inside the
%   joint limits that is closest to qCurrent, so the arm stays on the same
%   branch between waypoints.
%
%   q is in DH angles (same as fk.m). Use dh2sim(q, geom) to get the angles
%   Simscape and the controllers use.
%
%   geom    : from params.m (optional; pass it in when calling in a loop)
%   qLimDeg : 3x2 joint limits in DH angles, deg (optional; defaults to
%             q_limits_readme_deg, which is still a placeholder)
%
%   [q, sols] = IK(...) also returns every valid solution (struct array,
%   fields .q and .inLimits).
%
%   Method: waist angle from atan2(y,x), plus a second "reach over the top"
%   solution at waist+pi; shoulder and elbow from the two-link planar
%   solution in the vertical plane, measured from the shoulder axis. Up to
%   4 solutions (2 waist choices x elbow-up/elbow-down). In this DH
%   convention, elbow-up with the arm reaching forward has a NEGATIVE elbow
%   angle.

if nargin < 4
    [geomDefault, limDefault] = loadDefaults();
    if nargin < 3, geom = geomDefault; end
    qLimDeg = limDefault;
end

p = p(:);
x = p(1); y = p(2); z = p(3);

waist1 = atan2(y, x);
waist2 = wrapToPi(waist1 + pi);

rawReach = hypot(x, y);
h = z - geom.d1;   % height of the target above the shoulder axis

% horizontal distance from the shoulder axis to the target, along the
% arm's own x direction, for each waist choice (geom.a1 is signed)
candidates = [waist1,   rawReach - geom.a1;
              waist2, -(rawReach + geom.a1)];

lims = deg2rad(qLimDeg);
sols = struct('q', {}, 'inLimits', {});
for i = 1:size(candidates, 1)
    waist = candidates(i, 1);
    r     = candidates(i, 2);

    D = (r^2 + h^2 - geom.L1^2 - geom.L2^2) / (2*geom.L1*geom.L2);
    if abs(D) > 1
        continue   % out of reach for this waist choice
    end

    for elbowSign = [1 -1]
        elbow    = elbowSign * acos(D);
        shoulder = atan2(h, r) - atan2(geom.L2*sin(elbow), geom.L1 + geom.L2*cos(elbow));
        qCand    = [waist; shoulder; elbow];
        sols(end+1).q = qCand;                                       %#ok<AGROW>
        sols(end).inLimits = all(qCand >= lims(:,1) & qCand <= lims(:,2));
    end
end

if isempty(sols)
    error('ik:unreachable', 'target is out of reach for both waist choices');
end

% prefer solutions inside the joint limits (limits are still a placeholder)
inLim = [sols.inLimits];
if any(inLim)
    sols = sols(inLim);
else
    warning('ik:limits', 'no solution fits the joint limits, using the closest valid one anyway');
end

qCurrent = qCurrent(:);
dists = arrayfun(@(s) norm(wrapToPi(s.q - qCurrent)), sols);
[~, iBest] = min(dists);
q = sols(iBest).q;

end

function [g, lim] = loadDefaults()
% Load geom and the placeholder joint limits from params.m
params
g   = geom;
lim = q_limits_readme_deg;
end
