%% test_linkParamsDH.m  -  checks dynamics/linkParamsDH.m (Charifa, step 1)
%
% Run from anywhere: it adds the repository folders to the path itself.
% Needs only MATLAB (no Simscape). Prints PASS or FAIL for each check.

clear; clc;
repo = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(repo, 'params'), fullfile(repo, 'dynamics'), fullfile(repo, 'model'));

m_payload = 0.5;        % params.m keeps this value
params                  % loads link(1..3) in CAD frames

tol = 1e-6;
pass = true;

%% 1. Without payload: compare with values worked out independently
dh0 = linkParamsDH(link, 0);
ref.r  = {[-0.008345072; -0.077275932; 0], ...
          [-0.221357615; -0.015169756; 0], ...
          [-0.234333023;  0.000143086; 0]};
ref.Ic = {[ 0.011419465 -0.000584445 0;   -0.000584445 0.006706270 0;   0 0 0.009789208], ...
          [ 0.006583735  0.003755841 0;    0.003755841 0.040914490 0;   0 0 0.041973079], ...
          [ 0.002610964 -0.000030985 0;   -0.000030985 0.025390824 0;   0 0 0.025511520]};
for i = 1:3
    eR = max(abs(dh0(i).r  - ref.r{i}));
    eI = max(abs(dh0(i).Ic - ref.Ic{i}), [], 'all');
    ok = eR < tol && eI < tol;
    pass = pass && ok;
    fprintf('Link %d  CoM error %.1e m, inertia error %.1e kg*m^2  -> %s\n', ...
            i, eR, eI, passFail(ok));
end

%% 2. Each inertia must be symmetric and positive definite
for i = 1:3
    I  = dh0(i).Ic;
    ok = max(abs(I - I'), [], 'all') < 1e-12 && all(eig(I) > 0);
    pass = pass && ok;
    fprintf('Link %d  inertia symmetric and positive definite -> %s\n', i, passFail(ok));
end

%% 3. Moving frames must not change the mass or the size of the inertia
for i = 1:3
    ok = abs(dh0(i).m - link(i).mass) < 1e-12 && ...
         abs(trace(dh0(i).Ic) - trace(link(i).I)) < 1e-12;
    pass = pass && ok;
    fprintf('Link %d  mass and inertia trace unchanged -> %s\n', i, passFail(ok));
end

%% 4. Payload: total mass and first moment of mass must add up
for mp = [0.5 1.0]
    dh = linkParamsDH(link, mp);
    mOk = abs(dh(3).m - (dh0(3).m + mp)) < 1e-12;
    sOk = max(abs(dh(3).m * dh(3).r - dh0(3).m * dh0(3).r)) < 1e-12;   % payload sits at r = 0
    ok  = mOk && sOk && all(eig(dh(3).Ic) > 0);
    pass = pass && ok;
    fprintf('Payload %.1f kg  link 3 mass %.4f kg, CoM x3 = %.4f m -> %s\n', ...
            mp, dh(3).m, dh(3).r(1), passFail(ok));
end

fprintf('\nOVERALL: %s\n', passFail(pass));

function s = passFail(ok)
if ok, s = 'PASS'; else, s = 'FAIL'; end
end
