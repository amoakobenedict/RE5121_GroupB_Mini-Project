%% test_jacobian.m - Jacobian check, singularity check, statics (Day 3 afternoon)
%
% A) jacobian.m vs finite differences on fk.m (DH angles) - checks the
%    Jacobian formula itself.
% B) same check but on SIMSCAPE angles (q_sim), through sim2dh - checks
%    the dhSign correction (J w.r.t. q_dh is not J w.r.t. q_sim; since
%    q_dh = dhSign.*q_sim + dhOffset, J_sim = J_dh*diag(dhSign)).
% C) det(J) along the planned pick-and-place cycle, plus the two physical
%    margins the task doc names: elbow straight (q3 near 0/180 deg) and
%    gripper above the waist axis (tip's xy-reach near 0).
% D) statics: holding torque = J_sim' * F for the payload alone at Home,
%    Above A and Station A, cross-checked against rne's G(q) (the
%    difference between two payloads is pure Jacobian-transpose statics,
%    no friction or inertia involved) - this is also the number to set
%    against Charifa's holding-torque table in the notebook. F = [0;0;m*g]
%    here (not the downward weight vector): G(q) = dP/dq with P = m*g*p_z,
%    so the holding torque is +J'*[0;0;m*g].

clear; clc;
setup_sim

%% A) Jacobian vs finite differences, DH angles
rng(1);
nPoses = 30;
h = 1e-6;
worstA = 0;
for i = 1:nPoses
    q = (rand(3,1)*2 - 1) * pi;
    J = jacobian(q, geom);
    Jfd = zeros(3,3);
    for k = 1:3
        dq = zeros(3,1); dq(k) = h;
        pPlus  = fk(q + dq, geom).p;
        pMinus = fk(q - dq, geom).p;
        Jfd(:,k) = (pPlus - pMinus) / (2*h);
    end
    worstA = max(worstA, max(abs(J(:) - Jfd(:))));
end
fprintf('A) jacobian.m vs finite-difference fk.m, DH angles: worst error %.3e\n', worstA);

%% B) Jacobian vs finite differences, SIMSCAPE angles (checks the dhSign fix)
worstB = 0;
for i = 1:nPoses
    qSim = (rand(3,1)*2 - 1) * pi;
    qDH  = sim2dh(qSim, geom);
    Jsim = jacobian(qDH, geom) * diag(geom.dhSign);
    Jfd  = zeros(3,3);
    for k = 1:3
        dq = zeros(3,1); dq(k) = h;
        pPlus  = fk(sim2dh(qSim + dq, geom), geom).p;
        pMinus = fk(sim2dh(qSim - dq, geom), geom).p;
        Jfd(:,k) = (pPlus - pMinus) / (2*h);
    end
    worstB = max(worstB, max(abs(Jsim(:) - Jfd(:))));
end
fprintf('B) J_sim (= J_dh*diag(dhSign)) vs finite-difference, Simscape angles: worst error %.3e\n', worstB);

okAB = worstA < 1e-6 && worstB < 1e-6;
fprintf('A+B overall: %s\n', passFail(okAB));

%% C) Singularities along the planned cycle
dt = 1e-2;
tC = (traj.tBounds(1):dt:traj.tBounds(end))';
detJ        = zeros(numel(tC),1);
elbowMarg   = zeros(numel(tC),1);   % deg from straight (q3 = 0 or +-180)
reachMarg   = zeros(numel(tC),1);   % m, tip's horizontal distance from the waist axis
for k = 1:numel(tC)
    qSim = evalTrajectory(traj.coeffs, traj.tBounds, tC(k));
    qDH  = sim2dh(qSim, geom);
    Jsim = jacobian(qDH, geom) * diag(geom.dhSign);
    detJ(k) = det(Jsim);
    elbowDeg = mod(rad2deg(qDH(3)), 180);
    elbowMarg(k) = min(elbowDeg, 180 - elbowDeg);
    p = fk(qDH, geom).p;
    reachMarg(k) = hypot(p(1), p(2));
end
[minDetJ, iDet]   = min(abs(detJ));
[minElbow, iElb]  = min(elbowMarg);
[minReach, iReach] = min(reachMarg);

fprintf('\nC) Singularity margins over the 11 s cycle:\n');
fprintf('   smallest |det(J)|      %.4e  m^3, at t = %.2f s\n', minDetJ, tC(iDet));
fprintf('   closest to elbow-straight (q3 near 0/180 deg): %.2f deg margin, at t = %.2f s\n', minElbow, tC(iElb));
fprintf('   closest to waist axis (tip xy-reach): %.1f mm margin, at t = %.2f s\n', 1000*minReach, tC(iReach));

okSing = minElbow > 5 && minReach > 0.02;   % well clear of either singularity
fprintf('   stays clear of both singular configurations: %s\n', passFail(okSing));

%% D) Statics: tau = J_sim' * F, Home / Above A / Station A, cross-checked with rne
poses = struct('name', {'Home', 'Above A', 'Station A'}, 'col', {1, 2, 3});
payloads = [0 0.5 1.0];

fprintf('\nD) Holding torque, payload only (tau = J''*F) vs rne''s G(q) (N*m)\n');
fprintf('%-10s %-8s %8s %8s %8s %8s\n', 'Pose', 'Joint', 'rne 0kg', 'rne .5kg', 'rne 1kg', 'J''F 1kg');
jointNames = {'Waist','Shoulder','Elbow'};
worstD = 0;
for i = 1:numel(poses)
    qSim = traj.qWay(:, poses(i).col);
    qDH  = sim2dh(qSim, geom);
    Jsim = jacobian(qDH, geom) * diag(geom.dhSign);

    Gtot = zeros(3, numel(payloads));
    for p = 1:numel(payloads)
        Gtot(:,p) = rne(qSim, zeros(3,1), zeros(3,1), payloads(p), rob);
    end

    % G(q) = -J'*F_weight (F_weight = [0;0;-mg]), since G = dP/dq and
    % P = m*g*p_z; so the holding torque is +J'*[0;0;m*g], not -mg.
    tauJF = Jsim' * [0; 0; payloads(end)*g];   % payload-only torque, 1.0 kg, all 3 joints
    for j = 1:3
        dG = Gtot(j,end) - Gtot(j,1);           % rne's own 0 -> 1.0 kg increment
        worstD = max(worstD, abs(tauJF(j) - dG));
        fprintf('%-10s %-8s %8.3f %8.3f %8.3f %8.3f\n', poses(i).name, jointNames{j}, Gtot(j,1), Gtot(j,2), Gtot(j,3), tauJF(j));
    end
end
fprintf('\n   worst |J''F - rne increment| over all poses/joints: %.3e N*m\n', worstD);
okD = worstD < 1e-4;
fprintf('   Jacobian-transpose statics agrees with rne: %s\n', passFail(okD));

fprintf('\nOVERALL: %s\n', passFail(okAB && okSing && okD));

function s = passFail(ok)
if ok, s = 'PASS'; else, s = 'FAIL'; end
end
