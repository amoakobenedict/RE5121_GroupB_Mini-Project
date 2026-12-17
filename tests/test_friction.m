%% test_friction.m - sanity checks on frictionTorque.m
%
% params.friction.Fc and .b are still empty (Charifa's peak torques
% have not arrived yet - Day 3 morning hand-off). Using made-up but
% sensible numbers here just to check the formula, not the real levels.

clear; clc;

b  = [0.05; 0.08; 0.03];     % N*m*s/rad, made up for this test only
Fc = [0.20; 0.30; 0.15];     % N*m, made up for this test only
vs = 0.01;                   % rad/s, same smoothing speed as params.m

% 1) zero speed -> zero friction torque (tanh(0) = 0)
tau0 = frictionTorque([0;0;0], b, Fc, vs);
fprintf('torque at zero speed: [%.3e %.3e %.3e]\n', tau0);
assert(all(abs(tau0) < 1e-12), 'should be exactly zero at zero speed');

% 2) odd symmetry: friction at -qd is the exact negative of friction at +qd
qd = [0.3; -1.2; 4.0];
tauPos = frictionTorque(qd, b, Fc, vs);
tauNeg = frictionTorque(-qd, b, Fc, vs);
symErr = max(abs(tauPos + tauNeg));
fprintf('largest symmetry error: %.3e\n', symErr);

% 3) well past the smoothing speed, the Coulomb part should sit close
% to +-Fc and the rest should be the viscous part
qdFast = [2; -2; 2];   % rad/s, >> vs = 0.01, so tanh is saturated
tauFast = frictionTorque(qdFast, b, Fc, vs);
coulombPart = tauFast - b.*qdFast;
fprintf('Coulomb part at high speed (should be near +-Fc):\n');
disp([coulombPart, Fc.*sign(qdFast)]);
coulombErr = max(abs(abs(coulombPart) - Fc));

ok = all(abs(tau0) < 1e-12) && symErr < 1e-12 && coulombErr < 1e-6;
if ok
    disp('PASS - frictionTorque.m behaves as expected');
else
    disp('FAIL - check the formula in frictionTorque.m');
end
