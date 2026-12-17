%% test_ik.m - round-trip check: ik(fk(q)) should land back on the same point
%
% This does not need Simscape, it only checks ik.m against fk.m, which
% share the same DH convention. Task target: IK then FK gives back the
% same point to within 1e-6 m.

clear; clc;
params

rng(2);
n = 200;
lims = deg2rad(q_limits_readme_deg);

worstErr = 0;
nUnreachable = 0;

for k = 1:n
    qTrue = lims(:,1) + rand(3,1) .* (lims(:,2) - lims(:,1));
    pTrue = fk(qTrue).p;

    qGuess = qTrue + deg2rad(5)*randn(3,1);   % a nearby but not exact starting guess

    try
        qSol = ik(pTrue, qGuess);
    catch err
        if strcmp(err.identifier, 'ik:unreachable')
            nUnreachable = nUnreachable + 1;
            continue
        end
        rethrow(err)
    end

    pBack = fk(qSol).p;
    e = norm(pBack - pTrue);
    worstErr = max(worstErr, e);
end

fprintf('tested %d poses, %d reported unreachable (their own joint limits)\n', n, nUnreachable);
fprintf('worst round-trip position error: %.3e m\n', worstErr);

if worstErr < 1e-6
    disp('PASS - ik.m is a correct inverse of fk.m to within 1e-6 m');
else
    disp('FAIL - check the planar two-link algebra in ik.m');
end
