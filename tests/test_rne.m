%% test_rne.m  -  checks dynamics/rne.m (Charifa, step 2)
%
% Needs only MATLAB (no Simscape). Prints PASS or FAIL for each check.
% Run test_linkParamsDH.m first: rne.m relies on linkParamsDH.m.

clear; clc;
repo = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(repo, 'params'), fullfile(repo, 'dynamics'), fullfile(repo, 'model'));
clear robotModel                 % reload params.m in case it changed
rob  = robotModel();
pass = true;

%% 1. Hand check: arm stretched out horizontally, no payload, at rest
% theta = [pi 0 0] in DH terms. Gravity torque must equal weight x lever arm:
%   elbow:    m3*g*(L2 + r3x)
%   shoulder: m2*g*(L1 + r2x) + m3*g*(L1 + L2 + r3x)
qStr = ([pi; 0; 0] - rob.qOffset) ./ rob.qSign;      % Simscape angles of that pose
tau  = rne(qStr, zeros(3,1), zeros(3,1), 0, rob);
dh   = linkParamsDH(rob.link, 0);
g    = rob.g;
tauElbow    = dh(3).m*g*(rob.a(3) + dh(3).r(1));
tauShoulder = dh(2).m*g*(rob.a(2) + dh(2).r(1)) + dh(3).m*g*(rob.a(2) + rob.a(3) + dh(3).r(1));
ok = abs(tau(1)) < 1e-9 && abs(tau(2) - tauShoulder) < 1e-9 && abs(tau(3) - tauElbow) < 1e-9;
pass = pass && ok;
fprintf('Stretched arm: rne [%.4f %.4f %.4f] N*m, by hand [0 %.4f %.4f] -> %s\n', ...
        tau, tauShoulder, tauElbow, passFail(ok));

%% 2. Reference values (independent implementation, checked against Lagrange)
q   = [0.3; -1.2; 0.8];  qd = [0.5; -0.4; 1.0];  qdd = [1.0; 2.0; -1.0];
ref = [0.176578284  -9.216668126  -1.005262437;     % 0 kg
       0.207290417 -11.131260575  -1.611246714;     % 0.5 kg
       0.238002551 -13.045853025  -2.217230991];    % 1.0 kg
mps = [0 0.5 1.0];
for k = 1:3
    tau = rne(q, qd, qdd, mps(k), rob);
    err = max(abs(tau - ref(k,:)'));
    ok  = err < 1e-5;
    pass = pass && ok;
    fprintf('Reference case, payload %.1f kg: largest difference %.1e N*m -> %s\n', ...
            mps(k), err, passFail(ok));
end

%% 3. Gravity: G(q) from rne must equal the slope of the potential energy
% Potential energy V = sum m_i*g*z_i, with z_i the CoM heights from the DH chain.
worstG = 0;
for trial = 1:20
    q = (rand(3,1)*2 - 1)*pi;
    G = rne(q, zeros(3,1), zeros(3,1), 1.0, rob);
    h = 1e-6;  dV = zeros(3,1);
    for k = 1:3
        e = zeros(3,1);  e(k) = h;
        dV(k) = (potentialEnergy(q + e, rob, 1.0) - potentialEnergy(q - e, rob, 1.0)) / (2*h);
    end
    worstG = max(worstG, max(abs(G - dV)));
end
ok = worstG < 1e-6;
pass = pass && ok;
fprintf('G(q) vs slope of potential energy, 20 poses: worst %.1e N*m -> %s\n', worstG, passFail(ok));

%% 4. Mass matrix from rne: symmetric and positive definite at random poses
worstAsym = 0;  minEig = inf;
for trial = 1:50
    q = (rand(3,1)*2 - 1)*pi;
    M = massMatrix(q, rob, 1.0);
    worstAsym = max(worstAsym, max(abs(M - M'), [], 'all'));
    minEig    = min(minEig, min(eig((M + M')/2)));
end
ok = worstAsym < 1e-9 && minEig > 0;
pass = pass && ok;
fprintf('M(q): worst asymmetry %.1e, smallest eigenvalue %.4f kg*m^2 -> %s\n', ...
        worstAsym, minEig, passFail(ok));

%% 5. Speed: one call should take well under 1 ms (controller runs at 1 kHz)
tic;  for k = 1:1000, rne(q, qd, qdd, 0.5, rob); end;  t = toc/1000;
fprintf('Time per rne call: %.3f ms (for information)\n', 1000*t);

fprintf('\nOVERALL: %s\n', passFail(pass));

%% ---- local functions ------------------------------------------------------
function M = massMatrix(q, rob, mp)
% Column k of M = rne with unit acceleration on joint k, minus gravity
G = rne(q, zeros(3,1), zeros(3,1), mp, rob);
M = zeros(3);
for k = 1:3
    e = zeros(3,1);  e(k) = 1;
    M(:,k) = rne(q, zeros(3,1), e, mp, rob) - G;
end
end

function V = potentialEnergy(q, rob, mp)
% V = sum of m*g*height of each CoM, using the DH chain (world z is up)
dh = linkParamsDH(rob.link, mp);
th = rob.qSign .* q + rob.qOffset;
T  = eye(4);  V = 0;
for i = 1:3
    ct = cos(th(i));  st = sin(th(i));
    ca = cos(rob.alpha(i));  sa = sin(rob.alpha(i));
    A  = [ct -st*ca  st*sa rob.a(i)*ct;
          st  ct*ca -ct*sa rob.a(i)*st;
          0   sa     ca    rob.d(i);
          0   0      0     1];
    T  = T * A;
    p  = T * [dh(i).r; 1];
    V  = V + dh(i).m * rob.g * p(3);
end
end

function s = passFail(ok)
if ok, s = 'PASS'; else, s = 'FAIL'; end
end
