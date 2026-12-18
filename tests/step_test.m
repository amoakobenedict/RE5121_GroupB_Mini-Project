%% step_test.m - PID tuning: a 10 deg step on one joint, others held still
%
% Settings: PID, perfect sensors, no friction, nominal payload.
% The arm first holds at home for tSettle seconds so the integral term
% takes up gravity; the step starts after that, and everything is measured
% from the settled values just before the step.
% The "step" is a very fast smooth move (stepTime s), so the derivative
% term does not see an infinite jump.

setup_sim
% ---- options ----------------------------------------------------------
j        = 2;        % joint to step: 1 waist, 2 shoulder, 3 elbow
stepDeg  = 10;       % deg
stepTime = 0.1;      % s, duration of the fast move
tSettle  = 2.0;      % s, hold before the step
tauLimitOverride = [10; 15; 5];        % e.g. [10; 15; 5] for the anti-windup test; [] = normal
% -----------------------------------------------------------------------
if ~isempty(tauLimitOverride), tauMax.active = tauLimitOverride(:); end

ctrl.mode   = 1;                 % PID
sensor.mode = 1;                 % perfect sensors
fric_Fc = zeros(3,1); fric_b = zeros(3,1);   % no friction while tuning

% 9-segment "trajectory" (same size as the real one): hold, step, hold
names = {'waist', 'shoulder', 'elbow'};
q0 = q_home;  q1 = q_home;  q1(j) = q1(j) + deg2rad(stepDeg);
T  = [tSettle stepTime 1.0-stepTime 0.5 0.5 0.5 0.5 0.5 0.5];
Q  = [q0 q0 q1 q1 q1 q1 q1 q1 q1 q1];
traj.tBounds = [0 cumsum(T)];
traj.coeffs  = zeros(3, 9, 6);
for k = 1:9
    for i = 1:3
        d = Q(i,k+1) - Q(i,k);
        traj.coeffs(i,k,:) = [Q(i,k) 0 0 10*d/T(k)^3 -15*d/T(k)^4 6*d/T(k)^5];
    end
end

out = sim('robot_arm', 'StopTime', num2str(traj.tBounds(end)));

[t,  q]   = getSig(out, 'q');
[tt, tau] = getSig(out, 'tau_lim');
qDeg = rad2deg(q);

% settled values just before the step (last 0.2 s of the hold)
pre  = t >= tSettle - 0.2 & t < tSettle;
base = mean(qDeg(pre, :), 1);
sagBeforeStep = rad2deg(q0).' - base;        % what gravity left after the hold

% response of the stepped joint, measured from its settled value
aft = t >= tSettle;
ta  = t(aft) - tSettle;
ya  = qDeg(aft, j) - base(j);
target = rad2deg(q1(j)) - base(j);           % step size seen from the settled point

overshoot = max(0, max(ya) - target) / abs(target) * 100;
t10 = ta(find(ya >= 0.1*target, 1));
t90 = ta(find(ya >= 0.9*target, 1));
outside = find(abs(ya - target) > 0.02*abs(target), 1, 'last');
if isempty(outside), tSettleStep = 0; else, tSettleStep = ta(min(outside+1, numel(ta))); end
tail = t >= t(end) - 0.5;
finalErr = mean(qDeg(tail, j)) - rad2deg(q1(j));

others = setdiff(1:3, j);
dist = max(abs(qDeg(aft, others) - base(others)), [], 1);   % coupling, after the step only

atLimit = abs(tau) >= 0.99 * tauMax.active(:).';
dt = [diff(tt); 0];
timeAtLimit = sum(dt .* atLimit, 1);

fprintf('\n%s step of %g deg (wn = %g rad/s, limit %s N*m)\n', names{j}, stepDeg, ctrl.wn, mat2str(tauMax.active', 3));
fprintf('  sag left before the step %s deg\n', mat2str(sagBeforeStep, 3));
fprintf('  overshoot        %6.2f %%\n', overshoot);
fprintf('  rise time 10-90  %6.3f s\n', t90 - t10);
fprintf('  settling (2%%)    %6.3f s\n', tSettleStep);
fprintf('  final error      %6.3f deg\n', finalErr);
fprintf('  other joints moved by at most %.3f / %.3f deg (%s, %s), after the step\n', dist, names{others});
fprintf('  peak torque      %s N*m\n', mat2str(max(abs(tau), [], 1), 3));
fprintf('  time at limit    %s s\n', mat2str(timeAtLimit, 3));

figure('Name', sprintf('Step test: %s', names{j}));
subplot(2,1,1); plot(t - tSettle, qDeg(:,j) - base(j), ...
                     [0 stepTime t(end)-tSettle], [0 target target], '--'); grid on
xlim([-0.2, t(end) - tSettle]);
ylabel('angle change (deg)'); legend('actual', 'target', 'Location', 'southeast');
title(sprintf('%s: %g deg step', names{j}, stepDeg));
subplot(2,1,2); plot(tt - tSettle, tau); grid on; xlim([-0.2, t(end) - tSettle]);
ylabel('torque (N*m)'); xlabel('time after step start (s)'); legend(names);