%% test_friction_block.m - check friction_block.slx against frictionTorque.m
%
% kinematics/friction_block.slx wraps frictionTorque.m: one input
% (qd_meas, 3x1), one output (tau_friction, 3x1). It reads b, Fc and vs
% itself from the base workspace (frictionB, frictionFc, frictionVs),
% so set those before simulating - same idea as the trajectory block.
%
% tests/friction_harness.slx drives it with a made-up speed signal
% (tests/test_friction.m's numbers are made up too, Charifa's peak
% torques have not arrived yet) and tests/test_friction_block.m checks
% every logged sample against frictionTorque.m directly.

clear; clc;

frictionB  = [0.05; 0.08; 0.03];   % made up, see test_friction.m
frictionFc = [0.20; 0.30; 0.15];
frictionVs = 0.01;

load_system(fullfile(pwd, 'kinematics', 'friction_block.slx'));
load_system(fullfile(pwd, 'tests', 'friction_harness.slx'));

simOut = sim('friction_harness', 'StopTime', '5');

tLog   = simOut.yout{1}.Values.Time;
tauLog = squeeze(simOut.yout{1}.Values.Data);   % 3 x nSamples
qdLog  = squeeze(simOut.yout{2}.Values.Data);

worstErr = 0;
for i = 1:numel(tLog)
    tauExp = frictionTorque(qdLog(:,i), frictionB, frictionFc, frictionVs);
    worstErr = max(worstErr, norm(tauLog(:,i) - tauExp));
end

close_system('friction_harness', 0);
close_system('friction_block', 0);

fprintf('checked %d samples\n', numel(tLog));
fprintf('worst block-vs-function difference: %.3e\n', worstErr);
if worstErr < 1e-9
    disp('PASS - friction_block.slx matches frictionTorque.m');
else
    disp('FAIL - block and function disagree, check the block wiring');
end
