%% test_encoder_block.m - check encoder_block.slx against encoderStep.m
%
% kinematics/encoder_block.slx: inputs qTrue, qdTrue (3x1 each, the
% plant's own perfect sensors); outputs q_sensed, qd_sensed. encoderOn
% (from the workspace) picks realistic (quantized + filtered) sensing
% when 1, or perfect pass-through when 0 - set it however a test needs.
%
% tests/encoder_harness.slx drives it with the same test motion as
% tests/test_encoder.m, on a fixed-step 1 ms solver (the encoder's
% filtered differencing assumes a fixed sample time between calls).

clear; clc;

encoderCounts  = 4096;
encoderTs      = 1e-3;
encoderTauFilt = 0.01;

load_system(fullfile(pwd, 'kinematics', 'encoder_block.slx'));
load_system(fullfile(pwd, 'tests', 'encoder_harness.slx'));

%% realistic sensing: should match encoderStep.m called the same way
encoderOn = 1;
resetEncoder();
simOut = sim('encoder_harness', 'StopTime', '3');

qSensed  = squeeze(simOut.yout{1}.Values.Data);
qdSensed = squeeze(simOut.yout{2}.Values.Data);
qTrueLog = squeeze(simOut.yout{3}.Values.Data);

resetEncoder();
worstErr = 0;
for i = 1:size(qTrueLog, 2)
    [qExp, qdExp] = encoderStep(qTrueLog(:,i), encoderCounts, encoderTs, encoderTauFilt);
    worstErr = max(worstErr, norm(qSensed(:,i)-qExp) + norm(qdSensed(:,i)-qdExp));
end
fprintf('encoderOn=1: worst difference from encoderStep.m: %.3e\n', worstErr);

%% perfect sensing: output should just be the true signal, unchanged
encoderOn = 0;
simOut2 = sim('encoder_harness', 'StopTime', '3');
qSensed2  = squeeze(simOut2.yout{1}.Values.Data);
qTrueLog2 = squeeze(simOut2.yout{3}.Values.Data);
passThroughErr = max(max(abs(qSensed2 - qTrueLog2)));
fprintf('encoderOn=0: worst difference from the true signal: %.3e\n', passThroughErr);

close_system('encoder_harness', 0);
close_system('encoder_block', 0);

ok = worstErr < 1e-9 && passThroughErr < 1e-12;
if ok
    disp('PASS - encoder_block.slx matches encoderStep.m, and the on/off switch works');
else
    disp('FAIL - check the switch wiring or the MATLAB Function block in encoder_block.slx');
end
