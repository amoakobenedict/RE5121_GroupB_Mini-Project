function [q, qd, qdd] = evalTrajectory(coeffs, tBounds, t)
%EVALTRAJECTORY Desired joint angle, speed and acceleration at time t.
%
%   [q, qd, qdd] = EVALTRAJECTORY(coeffs, tBounds, t)
%   coeffs  : 3x9x6, from buildTrajectory().traj.coeffs
%   tBounds : 1x10,  from buildTrajectory().traj.tBounds
%   t       : current time (s). Clamped to [tBounds(1), tBounds(end)],
%             so the arm just holds at home before t=0 and after the
%             cycle ends instead of running off the end of the table.
%
%   q, qd, qdd are 3x1 (one row per joint: waist, shoulder, elbow).
%
%   Plain arrays in, plain arrays out, on purpose - this is meant to
%   drop straight into a Simulink MATLAB Function block (coeffs and
%   tBounds as block parameters, t as the clock input), no structs
%   crossing the block boundary.

nSeg = size(coeffs, 2);

tClamped = min(max(t, tBounds(1)), tBounds(end));

% which segment are we in? last segment wins at the very end (tBounds
% has nSeg+1 entries, nSeg segments)
k = nSeg;
for i = 1:nSeg
    if tClamped <= tBounds(i+1)
        k = i;
        break
    end
end

tLocal = tClamped - tBounds(k);

q   = zeros(3,1);
qd  = zeros(3,1);
qdd = zeros(3,1);

for j = 1:3
    a = squeeze(coeffs(j,k,:));
    q(j)   =    a(1) +    a(2)*tLocal +    a(3)*tLocal^2 +    a(4)*tLocal^3 +   a(5)*tLocal^4 + a(6)*tLocal^5;
    qd(j)  =    a(2) +  2*a(3)*tLocal +  3*a(4)*tLocal^2 +  4*a(5)*tLocal^3 + 5*a(6)*tLocal^4;
    qdd(j) =  2*a(3) +  6*a(4)*tLocal + 12*a(5)*tLocal^2 + 20*a(6)*tLocal^3;
end

end
