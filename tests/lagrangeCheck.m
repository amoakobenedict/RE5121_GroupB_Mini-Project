%% lagrangeCheck.m  -  Lagrange cross-check of the Newton-Euler dynamics (Charifa, steps 4 and 5)
%
% The Lagrange method builds the equations of motion from energies:
%   kinetic energy    K = 1/2 qd' M(q) qd,  M(q) = sum_i ( m_i Jv_i' Jv_i + Jw_i' R_i Ic_i R_i' Jw_i )
%   potential energy  V = sum_i m_i g z_i
%   tau = d/dt(dK/dqd) - dK/dq + dV/dq = M qdd + Mdot qd - 1/2 [qd' dM/dq_k qd]_k + dV/dq
% Here M(q) and V(q) are computed from the DH chain only (no Newton-Euler),
% and the derivatives are taken numerically. The results are compared with
% rne.m / dynamicsTerms.m. Needs only MATLAB (no Symbolic Math, no Simscape).
%
% Checks
%   A. M(q) Lagrange vs M(q) Newton-Euler, 50 random poses
%   B. G(q) Lagrange vs G(q) Newton-Euler, same poses
%   C. full torque, 20 random poses, speeds and accelerations
%   D. M(q) symmetric and positive definite (step 5)

clear; clc;
repo = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(repo, 'params'), fullfile(repo, 'dynamics'), fullfile(repo, 'model'));
clear robotModel
rob  = robotModel();
mp   = 1.0;                % heaviest payload: the hardest case
rng(1);                    % same random poses every run
pass = true;

%% A and B: mass matrix and gravity at 50 random poses
errM = 0;  errG = 0;  maxM = 0;  maxG = 0;
for trial = 1:50
    q = (rand(3,1)*2 - 1)*pi;
    [M_ne, ~, G_ne] = dynamicsTerms(q, zeros(3,1), mp, rob);
    M_L = massMatrixLagrange(q, rob, mp);
    G_L = gradientV(q, rob, mp);
    errM = max(errM, max(abs(M_ne - M_L), [], 'all'));
    errG = max(errG, max(abs(G_ne - G_L)));
    maxM = max(maxM, max(abs(M_L), [], 'all'));
    maxG = max(maxG, max(abs(G_L)));
end
okM = errM < 1e-6 * max(1, maxM);
okG = errG < 1e-6 * max(1, maxG);
pass = pass && okM && okG;
fprintf('A. M(q): largest difference %.1e kg*m^2 (largest entry %.3f) -> %s\n', errM, maxM, passFail(okM));
fprintf('B. G(q): largest difference %.1e N*m   (largest entry %.3f) -> %s\n', errG, maxG, passFail(okG));

%% C: full torque at random states
errT = 0;
for trial = 1:20
    q   = (rand(3,1)*2 - 1)*pi;
    qd  = (rand(3,1)*2 - 1)*2;
    qdd = (rand(3,1)*2 - 1)*5;
    tau_ne = rne(q, qd, qdd, mp, rob);
    tau_L  = torqueLagrange(q, qd, qdd, rob, mp);
    errT   = max(errT, max(abs(tau_ne - tau_L)));
end
okT = errT < 1e-6;          % exact Jacobians: only dM/dq is numerical (~1e-9 N*m expected)
pass = pass && okT;
fprintf('C. Full torque, 20 random states: largest difference %.1e N*m -> %s\n', errT, passFail(okT));

%% D: M(q) symmetric and positive definite (Newton-Euler version)
minEig = inf;  asym = 0;
for trial = 1:200
    q = (rand(3,1)*2 - 1)*pi;
    [M, ~, ~] = dynamicsTerms(q, zeros(3,1), mp, rob);
    Mraw = zeros(3);
    G = rne(q, zeros(3,1), zeros(3,1), mp, rob);
    for k = 1:3
        e = zeros(3,1);  e(k) = 1;
        Mraw(:,k) = rne(q, zeros(3,1), e, mp, rob) - G;
    end
    asym   = max(asym, max(abs(Mraw - Mraw'), [], 'all'));
    minEig = min(minEig, min(eig(M)));
end
okD = asym < 1e-9 && minEig > 0;
pass = pass && okD;
fprintf('D. M(q), 200 poses: worst asymmetry %.1e, smallest eigenvalue %.4f kg*m^2 -> %s\n', ...
        asym, minEig, passFail(okD));

fprintf('\nOVERALL: %s\n', passFail(pass));

%% ---- local functions: Lagrange from energies only --------------------------
function [Rk, pc, zAxes, oAxes] = chain(q, rob, mp)
% Orientation Rk(:,:,i) and CoM position pc(:,i) of each link in the world,
% joint axes zAxes(:,i) = z_{i-1} and joint origins oAxes(:,i) = o_{i-1}
% (world), from the DH table.
dh = linkParamsDH(rob.link, mp);
th = rob.qSign .* q + rob.qOffset;
T  = eye(4);
Rk = zeros(3,3,3);  pc = zeros(3,3);  zAxes = zeros(3,3);  oAxes = zeros(3,3);
for i = 1:3
    zAxes(:,i) = T(1:3,3);
    oAxes(:,i) = T(1:3,4);
    ct = cos(th(i));  st = sin(th(i));
    ca = cos(rob.alpha(i));  sa = sin(rob.alpha(i));
    A  = [ct -st*ca  st*sa rob.a(i)*ct;
          st  ct*ca -ct*sa rob.a(i)*st;
          0   sa     ca    rob.d(i);
          0   0      0     1];
    T  = T * A;
    Rk(:,:,i) = T(1:3,1:3);
    pc(:,i)   = T(1:3,1:3) * dh(i).r + T(1:3,4);
end
end

function M = massMatrixLagrange(q, rob, mp)
dh = linkParamsDH(rob.link, mp);
[Rk, pc, zAxes, oAxes] = chain(q, rob, mp);
M = zeros(3);
for i = 1:3
    % Geometric Jacobians of link i (exact, no numerical derivative):
    %   Jv(:,k) = s_k * z_{k-1} x (p_ci - o_{k-1}),  Jw(:,k) = s_k * z_{k-1},  k <= i
    % (an earlier version differentiated Jv numerically; nested inside dM/dq
    %  that added about 1e-3 N*m of rounding noise to check C)
    Jv = zeros(3);  Jw = zeros(3);
    for k = 1:i
        Jv(:,k) = rob.qSign(k) * cross(zAxes(:,k), pc(:,i) - oAxes(:,k));
        Jw(:,k) = rob.qSign(k) * zAxes(:,k);
    end
    Iw = Rk(:,:,i) * dh(i).Ic * Rk(:,:,i)';      % inertia in world axes
    M  = M + dh(i).m * (Jv' * Jv) + Jw' * Iw * Jw;
end
end

function V = potentialEnergy(q, rob, mp)
dh = linkParamsDH(rob.link, mp);
[~, pc] = chain(q, rob, mp);
V = 0;
for i = 1:3
    V = V + dh(i).m * rob.g * pc(3,i);
end
end

function G = gradientV(q, rob, mp)
h = 1e-6;  G = zeros(3,1);
for k = 1:3
    e = zeros(3,1);  e(k) = h;
    G(k) = (potentialEnergy(q + e, rob, mp) - potentialEnergy(q - e, rob, mp)) / (2*h);
end
end

function tau = torqueLagrange(q, qd, qdd, rob, mp)
h  = 1e-5;
M  = massMatrixLagrange(q, rob, mp);
dM = zeros(3,3,3);              % dM/dq_k
for k = 1:3
    e = zeros(3,1);  e(k) = h;
    dM(:,:,k) = (massMatrixLagrange(q + e, rob, mp) - massMatrixLagrange(q - e, rob, mp)) / (2*h);
end
Mdot = dM(:,:,1)*qd(1) + dM(:,:,2)*qd(2) + dM(:,:,3)*qd(3);
dKdq = zeros(3,1);
for k = 1:3
    dKdq(k) = 0.5 * qd' * dM(:,:,k) * qd;
end
tau = M*qdd + Mdot*qd - dKdq + gradientV(q, rob, mp);
end

function s = passFail(ok)
if ok, s = 'PASS'; else, s = 'FAIL'; end
end
