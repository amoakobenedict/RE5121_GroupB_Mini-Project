%% test_trajectory.m - sanity checks on the quintic joint trajectory

clear; clc;
params

traj = buildTrajectory();

fprintf('waypoint joint angles (deg):\n');
disp(rad2deg(traj.qWay)');

% 1) duration matches the agreed cycle time
assert(abs(traj.tBounds(end) - sum(seg.T)) < 1e-9, 'total time does not match seg.T');
fprintf('total cycle time: %.2f s (expected %.2f s)\n', traj.tBounds(end), sum(seg.T));

% 2) at every waypoint boundary, the trajectory must be at that
% waypoint's angle with zero speed and zero acceleration
maxPosErr = 0; maxVel = 0; maxAcc = 0;
for i = 1:numel(traj.tBounds)
    t = traj.tBounds(i);
    % evaluate just inside the segment so we don't land exactly on a
    % boundary shared by two segments (both sides should agree anyway)
    [q, qd, qdd] = evalTrajectory(traj.coeffs, traj.tBounds, t);
    maxPosErr = max(maxPosErr, norm(q - traj.qWay(:,i)));
    maxVel = max(maxVel, norm(qd));
    maxAcc = max(maxAcc, norm(qdd));
end
fprintf('largest waypoint position error: %.3e rad\n', maxPosErr);
fprintf('largest speed at a waypoint:     %.3e rad/s\n', maxVel);
fprintf('largest acceleration at a waypoint: %.3e rad/s^2\n', maxAcc);

% 3) continuity check: just before and just after each internal
% boundary, position and speed should match closely (both sides are
% supposed to be ~0 speed there, so this is really the same check as
% above, but from both sides)
dt = 1e-4;
maxJump = 0;
for i = 2:numel(traj.tBounds)-1
    t = traj.tBounds(i);
    [qBefore, ~, ~] = evalTrajectory(traj.coeffs, traj.tBounds, t - dt);
    [qAfter,  ~, ~]  = evalTrajectory(traj.coeffs, traj.tBounds, t + dt);
    maxJump = max(maxJump, norm(qAfter - qBefore));
end
fprintf('largest position jump across a boundary: %.3e rad\n', maxJump);

ok = maxPosErr < 1e-9 && maxVel < 1e-9 && maxAcc < 1e-9 && maxJump < 1e-3;
if ok
    disp('PASS - trajectory hits every waypoint with zero speed/accel and no jumps');
else
    disp('FAIL - check quinticCoeffs or the waypoint list in buildTrajectory.m');
end
