%% test_fk.m - check fk.m against the Simscape Transform Sensor
%
% Day 1 check: fk(q) should match the real model at random joint poses,
% largest position error below 0.1 mm (task breakdown, "Check forward
% kinematics").
%
% Needs Simscape Multibody installed to open model/robot_arm.slx. This
% machine does not have it (checked with matlab.addons.installedAddons,
% 15 Dec), so this script has not been run yet. Run it once Simscape
% Multibody is available and record the result in the notebook.
%
% Method: simscape.multibody.KinematicsSolver reads the joint angles
% straight off the model and solves for the tip frame, no simulation
% needed, so this is a pure kinematics check.

clear; clc;
params   % joint limits etc.

mdl = 'robot_arm';
load_system(mdl);

ks = simscape.multibody.KinematicsSolver(mdl);

% Adjust these two paths if your port names differ - run
%   get_param([mdl '/World'], 'PortConnectivity')
% and check the Transform Sensor's B/F connections in the model to see
% the exact names Simscape gave the frames.
base     = [mdl '/World'];
follower = [mdl '/Link2_1_RIGID/Tip'];
addFrameVariables(ks, 'Tip', 'Translation', base, follower);

outputIDs = ["Tip.Translation.x"; "Tip.Translation.y"; "Tip.Translation.z"];
addOutputVariables(ks, outputIDs);

% Joint position variable IDs - list them to confirm the names, they
% should read like Waist.Rz.q, Shoulder.Rz.q, Elbow.Rz.q
jointPositionVariables(ks)

targetIDs = ["Waist.Rz.q"; "Shoulder.Rz.q"; "Elbow.Rz.q"];
addTargetVariables(ks, targetIDs);

%% 100 random poses inside the joint limits
rng(1);   % same random poses every run, for reproducible results
qLimits = deg2rad(q_limits_readme_deg);   % TODO: swap for the agreed DH limits once fixed
n = 100;
q_rand = qLimits(:,1)' + rand(n,3) .* (qLimits(:,2)' - qLimits(:,1)');

errs = zeros(n,1);
for k = 1:n
    q = q_rand(k,:);

    [outVec, status] = solve(ks, q);
    if status ~= 1
        warning('pose %d did not solve, skipping', k);
        continue
    end
    p_sim = outVec(:);

    pose = fk(q);
    errs(k) = norm(pose.p - p_sim);
end

fprintf('largest position error: %.6f mm\n', 1000*max(errs));
fprintf('mean position error:    %.6f mm\n', 1000*mean(errs));

if max(errs) < 0.1e-3
    disp('PASS - fk.m matches Simscape to within 0.1 mm');
else
    disp('FAIL - fk.m does not match Simscape yet. Check the sign of');
    disp('q(2)/q(3) and the shoulder/elbow zero offset in fk.m first.');
end
