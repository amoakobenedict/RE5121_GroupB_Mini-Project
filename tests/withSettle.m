function traj2 = withSettle(traj, tSettle)
%WITHSETTLE Add a hold at the first waypoint before the trajectory starts.
%
%   traj2 = WITHSETTLE(traj, tSettle) puts a tSettle-second hold at the
%   start, so the PID's integral term can take up gravity before the arm
%   moves. Tests measure errors only after tSettle.
%   The result has one more segment (10 instead of 9).
q0 = traj.coeffs(:, 1, 1);                  % first waypoint (a0 of segment 1)
hold = zeros(3, 1, 6);  hold(:, 1, 1) = q0;  % constant: a0 = q0, rest 0
traj2 = traj;
traj2.coeffs  = cat(2, hold, traj.coeffs);
traj2.tBounds = [0, tSettle + traj.tBounds];
traj2.tSettle = tSettle;
end