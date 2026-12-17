%% test_trajectory_block.m - check trajectory_block.slx against evalTrajectory.m
%
% kinematics/trajectory_block.slx is the Simulink version of the same
% quintic trajectory, for Benedict to drop into the control loop:
% inputs coeffs, tBounds, t; outputs q_des, qd_des, qdd_des. Feed coeffs
% and tBounds once from the workspace (buildTrajectory(), run at the
% start of the simulation), and t from the control loop's clock.
%
% tests/traj_harness.slx is just a small rig for this test: Clock ->
% t, two Constant blocks (named to match the workspace variables) ->
% coeffs and tBounds, trajectory_block wired in as a referenced model,
% three outputs logged. It runs the real block over the whole 11 s
% cycle and checks every logged sample against evalTrajectory.m.

clear; clc;
params
traj = buildTrajectory();

trajCoeffs  = traj.coeffs;    %#ok<NASGU> - read by the Constant blocks in the harness
trajTBounds = traj.tBounds;   %#ok<NASGU>

load_system(fullfile(pwd, 'kinematics', 'trajectory_block.slx'));
load_system(fullfile(pwd, 'tests', 'traj_harness.slx'));

simOut = sim('traj_harness', 'StopTime', num2str(traj.tBounds(end)));

tLog   = simOut.yout{1}.Values.Time;
qLog   = squeeze(simOut.yout{1}.Values.Data);    % 3 x nSamples
qdLog  = squeeze(simOut.yout{2}.Values.Data);
qddLog = squeeze(simOut.yout{3}.Values.Data);

worstErr = 0;
for i = 1:numel(tLog)
    [qExp, qdExp, qddExp] = evalTrajectory(traj.coeffs, traj.tBounds, tLog(i));
    e = norm(qLog(:,i)-qExp) + norm(qdLog(:,i)-qdExp) + norm(qddLog(:,i)-qddExp);
    worstErr = max(worstErr, e);
end

close_system('traj_harness', 0);
close_system('trajectory_block', 0);

fprintf('checked %d samples over the %g s cycle\n', numel(tLog), traj.tBounds(end));
fprintf('worst block-vs-function difference: %.3e\n', worstErr);
if worstErr < 1e-9
    disp('PASS - trajectory_block.slx matches evalTrajectory.m over the full cycle');
else
    disp('FAIL - block and function disagree, check the block wiring');
end
