%% test_fk.m - check fk.m against the actual Simscape model
%
% Puts the model's joints at 100 random angles (no simulation needed:
% KinematicsSolver just places the parts) and compares the tip position
% Simscape reports with fk.m. Target: largest error below 0.1 mm.
%
% The joint angles given to Simscape are Simscape angles; fk.m works in DH
% angles, so they go through sim2dh.m first. The test also tries the other
% waist sign, to tell you if the waist joint's wiring was swapped.
%
% Needs Simscape Multibody (run on Benedict's machine).

clear; clc;
setup_sim   % params + traj: KinematicsSolver loads the whole model, Trajectory block included

mdl = 'robot_arm';
load_system(mdl);
ks = simscape.multibody.KinematicsSolver(mdl);

%% Tip position: World frame -> the tip Rigid Transform inside Link2
% The blocks are found by name wherever they sit (e.g. inside the Arm
% subsystem). The tip block is the Rigid Transform added inside
% Link2_1_RIGID; if you renamed it, change tipName below.
tipName = 'Rigid Transform';
worldBlk = find_system(mdl, 'LookUnderMasks', 'all', 'Name', 'World');
tipBlk   = find_system(mdl, 'LookUnderMasks', 'all', 'Name', tipName);
tipBlk   = tipBlk(contains(tipBlk, 'Link2'));   % the one inside Link2
assert(numel(worldBlk) == 1, 'expected one block named World, found %d', numel(worldBlk));
assert(numel(tipBlk)   == 1, 'expected one ''%s'' inside Link2, found %d', tipName, numel(tipBlk));
base     = [worldBlk{1} '/W'];   % World Frame block, port W
follower = [tipBlk{1}   '/F'];   % tip Rigid Transform, port F
fprintf('base frame:     %s\nfollower frame: %s\n', base, follower);
addFrameVariables(ks, 'Tip', 'Translation', base, follower);
addOutputVariables(ks, ["Tip.Translation.x"; "Tip.Translation.y"; "Tip.Translation.z"]);

%% Joint angle variables: find them by block name, renamed or not
jp = jointPositionVariables(ks);
disp(jp)
blockNames = cellfun(@(s) s(find(s == '/', 1, 'last')+1:end), cellstr(jp.BlockPath), ...
                     'UniformOutput', false);
jointNames = {{'Waist', 'Revolute2'}, {'Shoulder', 'Revolute1'}, {'Elbow', 'Revolute'}};
targetIDs = strings(3,1);
targetUnits = strings(3,1);
for j = 1:3
    k = find(ismember(blockNames, jointNames{j}), 1);
    assert(~isempty(k), 'joint %d not found - check the block names in the table above', j);
    targetIDs(j)   = jp.ID(k);
    targetUnits(j) = jp.Unit(k);
end
addTargetVariables(ks, targetIDs);

% Units the solver expects / returns (usually deg and m)
outUnits = outputVariables(ks).Unit;
lengthScale = ones(3,1);
lengthScale(strcmp(outUnits, "mm")) = 1e-3;
lengthScale(strcmp(outUnits, "cm")) = 1e-2;

%% 100 random poses
rng(1);
n = 100;
q_sim_all = -pi + 2*pi*rand(3, n);   % Simscape angles, rad

geomFlip = geom;
geomFlip.dhSign(1) = -geom.dhSign(1);   % the other waist wiring

err = nan(n,1);
errFlip = nan(n,1);
for k = 1:n
    q_sim = q_sim_all(:,k);

    target = q_sim;
    degRows = strcmp(targetUnits, "deg");
    target(degRows) = rad2deg(q_sim(degRows));

    [outVec, status] = solve(ks, target);
    if status ~= 1
        warning('pose %d did not solve, skipping', k);
        continue
    end
    p_sim = outVec(:) .* lengthScale;

    err(k)     = norm(fk(sim2dh(q_sim, geom),     geom).p     - p_sim);
    errFlip(k) = norm(fk(sim2dh(q_sim, geomFlip), geomFlip).p - p_sim);
end

fprintf('largest position error:  %.4f mm\n', 1000*max(err));
fprintf('mean position error:     %.4f mm\n', 1000*mean(err, 'omitnan'));

if max(err) < 0.1e-3
    disp('PASS - fk.m matches Simscape to within 0.1 mm');
elseif max(errFlip) < 0.1e-3
    disp('The waist joint wiring is swapped relative to the original import.');
    fprintf('Set geom.dhSign(1) = %+d in params.m and run again.\n', geomFlip.dhSign(1));
else
    disp('FAIL - fk.m does not match Simscape. Check, in this order:');
    disp(' 1) the Transform after World: rotation +X 90 deg, offset [0 0 0]');
    disp(' 2) the tip Rigid Transform in Link2: offset [0 0 -250] mm, no rotation');
    disp(' 3) geom.a1 = -0.01266 and geom.dhSign/dhOffset in params.m');
end