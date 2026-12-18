%% cycle_test.m - one full pick-and-place cycle, with tracking numbers
%
% Runs the real trajectory and reports joint and gripper (tip) errors,
% measured after a 2 s hold at home (so start-up sag is not counted).
% Set the options below; runCampaign.m will later loop over them.

setup_sim
ctrl.mode   = 1;        % 1 = PID, 2 = computed-torque
sensor.mode = 1;        % 1 = perfect, 2 = encoder
m_payload   = 1.0;      % kg, actual payload (0, 0.5 or 1.0)
tSettle     = 2.0;      % s, hold at home before the cycle (integral takes up gravity)
[fric_Fc, fric_b] = frictionLevel('high');   % 'none', 'low' or 'high'

traj = withSettle(traj, tSettle);
out = sim('robot_arm', 'StopTime', num2str(traj.tBounds(end)));

[tq, qd] = getSig(out, 'qd');
[t,  q]  = getSig(out, 'q');
[tp, tip] = getSig(out, 'tip');
[tt, tau] = getSig(out, 'tau_lim');

% put everything on the time base of q, and keep only the cycle itself
qd  = interp1(tq, qd,  t, 'linear', 'extrap');
tip = interp1(tp, tip, t, 'linear', 'extrap');
keep = t >= tSettle;
t = t(keep);  q = q(keep,:);  qd = qd(keep,:);  tip = tip(keep,:);
keepT = tt >= tSettle;  tt = tt(keepT);  tau = tau(keepT,:);

% joint errors (deg)
eq = rad2deg(qd - q);

% where the tip SHOULD be: forward kinematics of the desired angles
tipDes = zeros(numel(t), 3);
for k = 1:numel(t)
    tipDes(k,:) = fk(sim2dh(qd(k,:).', geom), geom).p.';
end
etip = vecnorm(tip - tipDes, 2, 2) * 1000;     % mm

% final position error at the end of each pause (A: waypoint 4, B: waypoint 8;
% +1 because of the settle segment added at the start)
tA = traj.tBounds(5);  tB = traj.tBounds(9);
eA = interp1(t, etip, tA);  eB = interp1(t, etip, tB);

atLimit = abs(tau) >= 0.99 * tauMax.active(:).';
timeAtLimit = sum([diff(tt); 0] .* atLimit, 1);

fprintf('\ncycle: mode %d, sensors %d, payload %.1f kg, friction Fc = %s\n', ...
        ctrl.mode, sensor.mode, m_payload, mat2str(fric_Fc', 3));
fprintf('  joint RMS error   %s deg\n', mat2str(rms(eq), 3));
fprintf('  joint max error   %s deg\n', mat2str(max(abs(eq)), 3));
fprintf('  tip RMS error     %.2f mm\n', rms(etip));
fprintf('  tip max error     %.2f mm\n', max(etip));
fprintf('  tip error at A, B %.2f, %.2f mm (end of pauses)\n', eA, eB);
fprintf('  peak torque       %s N*m\n', mat2str(max(abs(tau), [], 1), 3));
fprintf('  time at limit     %s s\n', mat2str(timeAtLimit, 3));

figure('Name', 'Cycle test');
subplot(3,1,1); plot(t - tSettle, eq); grid on; ylabel('joint error (deg)');
legend('waist', 'shoulder', 'elbow'); title('Pick-and-place cycle');
subplot(3,1,2); plot(t - tSettle, etip); grid on; ylabel('tip error (mm)');
subplot(3,1,3); plot(tt - tSettle, tau); grid on; ylabel('torque (N*m)'); xlabel('time in cycle (s)');