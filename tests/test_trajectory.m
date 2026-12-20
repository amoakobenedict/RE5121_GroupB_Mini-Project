%% test_trajectory.m - sanity checks on the quintic joint trajectory
%
% The trajectory is in SIMSCAPE joint angles (what the controllers use).

% clear; clc;
params

traj = buildTrajectory();

fprintf('waypoint joint angles, Simscape convention (deg):\n');
disp(rad2deg(traj.qWay)');

% 0) it starts where the model starts every run
startErr = norm(traj.qWay(:,1) - q_home);
fprintf('start vs q_home: %.3f deg\n', rad2deg(startErr));

% 1) duration matches the agreed cycle time
assert(abs(traj.tBounds(end) - sum(seg.T)) < 1e-9, 'total time does not match seg.T');
fprintf('total cycle time: %.2f s (expected %.2f s)\n', traj.tBounds(end), sum(seg.T));

% 2) at every waypoint: right angle, zero speed, zero acceleration
maxPosErr = 0; maxVel = 0; maxAcc = 0;
for i = 1:numel(traj.tBounds)
    t = traj.tBounds(i);
    [q, qd, qdd] = evalTrajectory(traj.coeffs, traj.tBounds, t);
    maxPosErr = max(maxPosErr, norm(q - traj.qWay(:,i)));
    maxVel = max(maxVel, norm(qd));
    maxAcc = max(maxAcc, norm(qdd));
end
fprintf('largest waypoint position error:    %.3e rad\n', maxPosErr);
fprintf('largest speed at a waypoint:        %.3e rad/s\n', maxVel);
fprintf('largest acceleration at a waypoint: %.3e rad/s^2\n', maxAcc);

% 3) no jumps across the internal boundaries
dt = 1e-4;
maxJump = 0;
for i = 2:numel(traj.tBounds)-1
    t = traj.tBounds(i);
    qBefore = evalTrajectory(traj.coeffs, traj.tBounds, t - dt);
    qAfter  = evalTrajectory(traj.coeffs, traj.tBounds, t + dt);
    maxJump = max(maxJump, norm(qAfter - qBefore));
end
fprintf('largest position jump across a boundary: %.3e rad\n', maxJump);

% 4) the tip really passes through the stations (via fk.m)
pA = fk(sim2dh(traj.qWay(:,3), geom), geom).p;
pB = fk(sim2dh(traj.qWay(:,7), geom), geom).p;
stationErr = max(norm(pA - station.A(:)), norm(pB - station.B(:)));
fprintf('tip error at stations A and B: %.3e m\n', stationErr);

ok = startErr < deg2rad(0.05) && maxPosErr < 1e-9 && maxVel < 1e-9 && ...
     maxAcc < 1e-9 && maxJump < 1e-3 && stationErr < 1e-6;
if ok
    disp('PASS - starts at home, hits every waypoint with zero speed/accel, no jumps');
else
    disp('FAIL - check buildTrajectory.m, the waypoint list or the conversion in params.m');
end
