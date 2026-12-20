%% test_friction_simscape.m - "Check friction" (Day 3 morning)
%
% Spins the WAIST joint at a constant speed in the real robot_arm.slx
% model (shoulder and elbow held at home) and checks the logged friction
% torque against frictionTorque.m for that speed.
%
% Why the waist: it carries no gravity load at any angle (rotating the
% whole arm about its own vertical axis doesn't change the arm's height),
% and M(1,1) doesn't depend on q1 either, so at a genuinely constant
% speed (qdd = 0) the only torque left in the waist's equation is
% friction - nothing to subtract out by hand.
%
% How the constant speed is set up: the model reads its trajectory from
% the base workspace struct `traj` (Constant blocks "traj.coeffs" /
% "traj.tBounds"), one quintic per joint per segment. A quintic with only
% a0 and a1 set (rest zero) is just a straight ramp: q(t) = a0 + a1*t, a
% constant speed a1 forever, which is exactly what's wanted here. No
% change to evalTrajectory.m or the model needed, just a hand-built traj.

clear; clc;
setup_sim
ctrl.mode   = 1;      % PID: its integral removes any steady torque offset
sensor.mode = 1;       % perfect sensors, to measure the speed cleanly

[fric_Fc, fric_b] = frictionLevel('high');   % clearest signal of the three levels

wSpeed = 0.5;          % rad/s, constant waist speed (within the cycle's own top speed, 1.47 rad/s)
Ttest  = 3.0;          % s, long enough for the PID to settle onto the ramp
tWin   = [2.0 3.0];    % s, measurement window (after the start-up transient)

coeffs = zeros(3,1,6);
coeffs(1,1,:) = [q_home(1); wSpeed; 0; 0; 0; 0];   % waist: constant speed ramp
coeffs(2,1,:) = [q_home(2); 0;      0; 0; 0; 0];   % shoulder: held at home
coeffs(3,1,:) = [q_home(3); 0;      0; 0; 0; 0];   % elbow: held at home
traj.coeffs  = coeffs;
traj.tBounds = [0 Ttest];

out = sim('robot_arm', 'StopTime', num2str(Ttest));

[tQ, q]    = getSig(out, 'q');
[tF, tauF] = getSig(out, 'tau_f');

keepQ = tQ >= tWin(1) & tQ <= tWin(2);
p     = polyfit(tQ(keepQ), q(keepQ,1), 1);
wMeas = p(1);                                       % actual waist speed, measurement window

keepF    = tF >= tWin(1) & tF <= tWin(2);
tauFMeas = mean(tauF(keepF,1));

tauExpected = frictionTorque([wMeas;0;0], fric_b, fric_Fc, fric_vs);
expWaist    = tauExpected(1);

relErr = abs(tauFMeas - expWaist) / abs(expWaist);

fprintf('waist speed set    : %.4f rad/s\n', wSpeed);
fprintf('waist speed, meas. : %.4f rad/s (from the logged q over t = %g-%g s)\n', wMeas, tWin);
fprintf('friction torque, measured  : %.4f N*m\n', tauFMeas);
fprintf('friction torque, expected  : %.4f N*m (frictionTorque.m at the measured speed)\n', expWaist);
fprintf('relative error             : %.2f %%\n', 100*relErr);

if relErr < 0.05
    disp('PASS - friction torque in Simscape is within 5% of the set value');
else
    disp('FAIL - check the Friction block wiring / sign, or widen the measurement window');
end
