%% test_encoder.m - sanity checks on encoderStep.m
%
% Drives encoderStep.m with a known, smooth joint motion (same shape on
% all three joints, different amplitude/frequency) sampled at 1 kHz,
% and checks:
%   1) the quantized angle never strays more than half a count from
%      the true angle
%   2) once the speed filter has settled, the estimated speed tracks
%      the true speed reasonably well

clear; clc;
resetEncoder();

countsPerTurn = 4096;
Ts = 1e-3;
tauFilt = 0.01;   % 10 ms - fast next to the 0.5 Hz test motion, slow next to 1 kHz noise

resolution = 2*pi/countsPerTurn;

A = [0.5; 0.3; 0.8];          % rad, amplitude per joint
w = [2*pi*0.5; 2*pi*0.7; 2*pi*0.3];  % rad/s, different rate per joint

T = 3;
tVec = 0:Ts:T;
n = numel(tVec);

qTrueLog = zeros(3,n);
qEncLog  = zeros(3,n);
qdEncLog = zeros(3,n);
qdTrueLog = zeros(3,n);

for k = 1:n
    t = tVec(k);
    qTrue = A .* sin(w*t);
    qdTrue = A .* w .* cos(w*t);

    [qEnc, qdEnc] = encoderStep(qTrue, countsPerTurn, Ts, tauFilt);

    qTrueLog(:,k) = qTrue;
    qdTrueLog(:,k) = qdTrue;
    qEncLog(:,k) = qEnc;
    qdEncLog(:,k) = qdEnc;
end

% 1) quantization error bound
quantErr = max(abs(qEncLog - qTrueLog), [], 2);
fprintf('largest quantization error per joint (rad): %.3e %.3e %.3e\n', quantErr);
fprintf('half a count (rad): %.3e\n', resolution/2);
assert(all(quantErr <= resolution/2 + 1e-12), 'quantization error exceeds half a count');

% 2) speed tracking, after the filter has settled (skip the first 0.2 s)
skip = round(0.2/Ts);
speedErr = qdEncLog(:,skip:end) - qdTrueLog(:,skip:end);
rmsSpeedErr = sqrt(mean(speedErr.^2, 2));
peakSpeed = max(abs(qdTrueLog), [], 2);
fprintf('RMS speed error per joint (rad/s): %.4f %.4f %.4f\n', rmsSpeedErr);
fprintf('as a %% of peak speed: %.2f%% %.2f%% %.2f%%\n', 100*rmsSpeedErr./peakSpeed);

ok = all(quantErr <= resolution/2 + 1e-12) && all(rmsSpeedErr./peakSpeed < 0.05);
if ok
    disp('PASS - encoderStep.m quantizes within half a count and tracks speed within 5%');
else
    disp('FAIL - check the quantizer or the filter time constant in encoderStep.m');
end
