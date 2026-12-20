function runAll(what)
%RUNALL  Rebuild every check, table and figure of the project from a clean clone.
%
%   runAll           all tests, then the three test campaigns (about 20 min)
%   runAll('tests')  the tests only (a few minutes)
%
%   Each step runs in the base workspace, as it would from the Command Window.
%   The output of every step is saved to results/runAll_log.txt, and a
%   summary (PASS / FAIL / done / ERROR per step) is printed at the end.
%   The campaigns overwrite the result files in results/.

if nargin < 1, what = 'all'; end
here = fileparts(mfilename('fullpath'));
evalin('base', 'startup');

tests = { ...
    'test_fk',               'Forward kinematics against the Simscape model (100 poses)'
    'test_ik',               'Inverse kinematics round trip, station angles'
    'test_trajectory',       'Quintic trajectory: waypoints, zero speed, no jumps'
    'test_trajectory_block', 'Trajectory Simulink block against evalTrajectory.m'
    'test_friction',         'Friction model: shape and Coulomb limit'
    'test_friction_block',   'Friction Simulink block against frictionTorque.m'
    'test_encoder',          'Encoder model: quantisation and speed estimate'
    'test_encoder_block',    'Encoder Simulink block and its on/off switch'
    'test_linkParamsDH',     'Link mass data moved into DH frames'
    'test_rne',              'Newton-Euler: hand check, gravity, mass matrix'
    'lagrangeCheck',         'Newton-Euler against Lagrange'
    'simscapeDynamicsCheck', 'Newton-Euler against Simscape; torque limits'};

campaigns = { ...
    'campaignSensorMode = 1; campaignLimit = ''normal''; runCampaign', 'Campaign: perfect sensors, normal limit (main result)'
    'campaignSensorMode = 2; campaignLimit = ''normal''; runCampaign', 'Campaign: encoder, normal limit'
    'campaignSensorMode = 1; campaignLimit = ''tight'';  runCampaign', 'Campaign: perfect sensors, tight limit'};

steps = tests;
if ~strcmpi(what, 'tests'), steps = [tests; campaigns]; end

logFile = fullfile(here, 'results', 'runAll_log.txt');
fid = fopen(logFile, 'w');
fprintf(fid, 'runAll, %s, MATLAB %s\n', datestr(now), version('-release'));
verdict = strings(size(steps, 1), 1);
secs = zeros(size(steps, 1), 1);

for k = 1:size(steps, 1)
    fprintf('[%2d/%d] %s ... ', k, size(steps, 1), steps{k, 2});
    t0 = tic;
    try
        txt = evalc('evalin(''base'', steps{k, 1})');
        if contains(txt, 'FAIL'),     verdict(k) = "FAIL";
        elseif contains(txt, 'PASS'), verdict(k) = "PASS";
        else,                         verdict(k) = "done";
        end
    catch err
        txt = err.message;
        verdict(k) = "ERROR";
    end
    secs(k) = toc(t0);
    close all
    fprintf('%s (%.0f s)\n', verdict(k), secs(k));
    fprintf(fid, '\n===== %s: %s =====\n%s\n', steps{k, 2}, verdict(k), txt);
end
fclose(fid);
evalin('base', 'setup_sim');      % leave the workspace at the normal values

fprintf('\nSummary\n');
for k = 1:size(steps, 1)
    fprintf('  %-6s %s\n', verdict(k), steps{k, 2});
end
fprintf('Full output: %s\n', logFile);
fprintf('Total time: %.1f min\n', sum(secs) / 60);
end
