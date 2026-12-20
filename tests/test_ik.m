%% test_ik.m - round trip: ik(fk(q)) should land back on the same point
%
% Checks ik.m against fk.m (same DH convention). No Simscape needed.
% Target: IK then FK returns the same point to within 1e-6 m.
% Also checks the agreed stations land on the expected Simscape angles.

clear; clc;
params

rng(2);
n = 200;
lims = deg2rad(q_limits_readme_deg);

worstErr = 0;
nUnreachable = 0;
for k = 1:n
    qTrue = lims(:,1) + rand(3,1) .* (lims(:,2) - lims(:,1));
    pTrue = fk(qTrue, geom).p;
    qGuess = qTrue + deg2rad(5)*randn(3,1);
    try
        qSol = ik(pTrue, qGuess, geom, q_limits_readme_deg);
    catch err
        if strcmp(err.identifier, 'ik:unreachable')
            nUnreachable = nUnreachable + 1;
            continue
        end
        rethrow(err)
    end
    worstErr = max(worstErr, norm(fk(qSol, geom).p - pTrue));
end
fprintf('tested %d poses, %d unreachable\n', n, nUnreachable);
fprintf('worst round-trip position error: %.3e m\n', worstErr);

%% The agreed stations, against the Simscape angles in the notebook
% (17 Dec table, L2 = 0.36 m). Home is taken from q_home in params.m, so the
% check follows whichever home option params.m uses.
expected_deg = [rad2deg(q_home(:))';    % home (option B: 0 -121.45 62.17)
                 45   -63.28  44.62;    % station A
                -45   -63.28  44.62];   % station B
points = {station.home, station.A, station.B};
qGuess = [0; pi/4; -pi/2];
worstStation = 0;
for i = 1:3
    q_dh  = ik(points{i}, qGuess, geom, q_limits_readme_deg);
    q_sim = dh2sim(q_dh, geom);
    dd = rad2deg(q_sim)' - expected_deg(i,:);
    d  = max(abs(mod(dd + 180, 360) - 180));   % difference, wrapped to +-180 deg
    fprintf('station %d: Simscape angles %s deg (expected %s)\n', i, ...
            mat2str(rad2deg(q_sim)', 5), mat2str(expected_deg(i,:)));
    worstStation = max(worstStation, d);
end

if worstErr < 1e-6 && worstStation < 0.05
    disp('PASS - ik.m inverts fk.m, and the stations match the agreed joint angles');
else
    disp('FAIL - check the two-link algebra in ik.m or the conversion in params.m');
end