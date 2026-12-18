%% simscapeDynamicsCheck.m  -  Charifa, steps 3, 6 and 8
%
%   Step 3: peak torque of each joint over the pick-and-place cycle (1.0 kg)
%   Step 6: rne torques vs Simscape, no friction, each payload
%           (target: RMS difference below 2% of the peak torque)
%   Step 8: motor torque limits: normal = 120% of peak, tight = 80% of peak
%
% HOW IT WORKS (no manual change to the model)
%   The group's model (robot_arm.slx, or the R2023a copy robot_arm_23a.slx) is a closed loop: trajectory -> PID ->
%   torque limit -> (minus friction) -> Arm. The Arm block is forward dynamics:
%   Simscape receives a torque and works out how the arm moves.
%   This script switches on signal logging (in memory only) for
%       the torque going INTO the Arm block, and the joint angle q and speed dq
%   coming OUT of it, runs one cycle per payload, then closes the model
%   WITHOUT saving. The group's file is never modified.
%   For a correct model, the logged torque must equal
%       rne(q, dq, qdd)   with qdd = derivative of the logged dq.
%   To avoid noise, both sides are averaged over a short window (2*hD):
%       qdd_avg = (dq(t+hD) - dq(t-hD)) / (2 hD),  tau_avg = mean of tau over the window.
%
%   Steps 3 and 8 use rne along the PLANNED trajectory (what the motors must
%   deliver to follow the cycle), so they do not depend on the PID tuning.
%
% BEFORE RUNNING
%   Current folder = the repo's tests folder, main branch (model in model/,
%   setup_sim.m at the top). Set mdl below. Set useSimscape = false for rne only.

clear; clc;
repo = fileparts(fileparts(mfilename('fullpath')));
addpath(repo, fullfile(repo, 'params'), fullfile(repo, 'dynamics'), fullfile(repo, 'model'), ...
        fullfile(repo, 'kinematics'), fullfile(repo, 'control'), fullfile(repo, 'tests'));
if isempty(which('wrapToPi'))          % ik.m uses it (Mapping Toolbox)
    addpath(fullfile(repo, 'tests', 'compat'));
end
clear robotModel
rob = robotModel();

% Which model file: Benedict (R2024b) uses 'robot_arm'; Charifa (R2023a) uses
% the exported copy 'robot_arm_23a'. Change this one line on your machine.
mdl         = 'robot_arm';
useSimscape = true;             % false: rne only (no Simscape needed)
payloads    = [0 0.5 1.0];      % kg
dt          = 1e-3;             % s, comparison grid
hD          = 2e-3;             % s, half-width of the averaging window

if useSimscape
    load_system(mdl);                % closed again at the end WITHOUT saving
    ph    = get_param([mdl '/Arm'], 'PortHandles');
    srcTau = get_param(get_param(ph.Inport(1), 'Line'), 'SrcPortHandle');
    set_param(srcTau,        'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', 'DataLoggingName', 'chk_tau');
    set_param(ph.Outport(1), 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', 'DataLoggingName', 'chk_q');
    set_param(ph.Outport(2), 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', 'DataLoggingName', 'chk_dq');
    set_param(mdl, 'SignalLogging', 'on', 'SignalLoggingName', 'logsout', ...
                   'ReturnWorkspaceOutputs', 'on', 'RelTol', '1e-6', 'AbsTol', '1e-7');
end

res = struct();
for p = 1:numel(payloads)
    %% 1. Workspace for this payload (params.m + trajectory, Simscape angles)
    m_payload = payloads(p);
    setup_sim;                                  % params + traj = buildTrajectory()
    % the comparison needs the plain arm: no friction, PID, perfect sensors
    fric_Fc = zeros(3,1);  fric_b = zeros(3,1);
    ctrl.mode = 1;  sensor.mode = 1;
    tEnd = traj.tBounds(end);

    % planned trajectory and rne along it (steps 3 and 8)
    tP = (0:dt:tEnd)';   nP = numel(tP);
    qP = zeros(nP,3);  qdP = zeros(nP,3);  qddP = zeros(nP,3);  tauPlan = zeros(nP,3);
    for k = 1:nP
        [a, b, c] = evalTrajectory(traj.coeffs, traj.tBounds, tP(k));
        qP(k,:) = a';  qdP(k,:) = b';  qddP(k,:) = c';
        tauPlan(k,:) = rne(a, b, c, payloads(p), rob)';
    end

    res(p).payload   = payloads(p);
    res(p).tP        = tP;
    res(p).tauPlan   = tauPlan;
    res(p).peakPlan  = max(abs(tauPlan));
    res(p).rmsPlan   = sqrt(mean(tauPlan.^2));
    res(p).topSpeed  = max(abs(qdP));

    fprintf('\nPayload %.1f kg\n', payloads(p));
    fprintf('  planned cycle, rne : peak [%7.3f %7.3f %7.3f] N*m, RMS [%6.3f %6.3f %6.3f] N*m\n', ...
            res(p).peakPlan, res(p).rmsPlan);

    %% 2. Simscape run and comparison (step 6)
    if useSimscape
        set_param(mdl, 'StopTime', num2str(tEnd));
        out  = sim(mdl);
        [tT, tau] = readLog(out.logsout, 'chk_tau');
        [tQ, q]   = readLog(out.logsout, 'chk_q');
        [tV, dq]  = readLog(out.logsout, 'chk_dq');

        % grid at the middle of each 1 ms control interval, away from the ends
        tg = (hD + dt/2 : dt : tEnd - hD)';
        I  = cumtrapz(tT, tau);                         % integral of tau
        [tTu, iu] = unique(tT, 'last');
        tauAvg = (interp1(tTu, I(iu,:), tg + hD) - interp1(tTu, I(iu,:), tg - hD)) / (2*hD);
        [tVu, iv] = unique(tV, 'last');   dqU = dq(iv,:);
        [tQu, iq] = unique(tQ, 'last');   qU  = q(iq,:);
        qddAvg = (interp1(tVu, dqU, tg + hD) - interp1(tVu, dqU, tg - hD)) / (2*hD);
        qg     = interp1(tQu, qU,  tg);
        dqg    = interp1(tVu, dqU, tg);

        tauRne = zeros(numel(tg), 3);
        for k = 1:numel(tg)
            tauRne(k,:) = rne(qg(k,:)', dqg(k,:)', qddAvg(k,:)', payloads(p), rob)';
        end

        diffRMS = sqrt(mean((tauAvg - tauRne).^2));
        peakSim = max(abs(tauAvg));
        pct     = 100 * diffRMS ./ peakSim;
        qDes    = zeros(numel(tg),3);
        for k = 1:numel(tg)
            qDes(k,:) = evalTrajectory(traj.coeffs, traj.tBounds, tg(k))';
        end
        trackMax = rad2deg(max(abs(qg - qDes)));

        res(p).tg = tg;  res(p).tauSim = tauAvg;  res(p).tauRneSim = tauRne;
        res(p).diffRMS = diffRMS;  res(p).peakSim = peakSim;  res(p).pct = pct;
        res(p).trackMaxDeg = trackMax;

        fprintf('  Simscape run       : peak [%7.3f %7.3f %7.3f] N*m (PID loop, includes its corrections)\n', peakSim);
        fprintf('  RMS |Simscape-rne| : [%7.4f %7.4f %7.4f] N*m = [%.3f %.3f %.3f] %% of peak -> %s\n', ...
                diffRMS, pct, passFail(all(pct < 2)));
        fprintf('  (PID tracking, for info: max error [%.2f %.2f %.2f] deg)\n', trackMax);
    end
end

if useSimscape
    close_system(mdl, 0);            % 0 = discard the logging changes, file untouched
end

%% 3. Peak torques for Arnold and torque limits for Benedict (1.0 kg, planned cycle)
r1        = res(end);
peak      = r1.peakPlan;
rmsT      = r1.rmsPlan;
topSpeed  = r1.topSpeed;
limNormal = ceil(1.2 * peak * 10) / 10;         % 120% of peak, rounded up to 0.1 N*m
limTight  = floor(0.8 * peak * 10) / 10;        % 80% of peak: the controllers WILL hit it

jointNames = {'Waist', 'Shoulder', 'Elbow'};
fprintf('\n=== Motor sizing, 1.0 kg payload (rne along the planned cycle) ===\n');
fprintf('Joint      Peak (N*m)  RMS (N*m)  Top speed (rad/s)  Normal limit  Tight limit\n');
for j = 1:3
    fprintf('%-9s  %9.3f  %9.3f  %17.3f  %12.1f  %11.1f\n', jointNames{j}, peak(j), rmsT(j), topSpeed(j), limNormal(j), limTight(j));
end
fprintf('\nPaste into params.m, section 7:\n');
fprintf('tauMax.normal = [%.1f; %.1f; %.1f];   %% N*m, 120%% of peak (1.0 kg)\n', limNormal);
fprintf('tauMax.tight  = [%.1f; %.1f; %.1f];   %% N*m, 80%% of peak: for the saturation test\n', limTight);
if useSimscape
    fprintf('\nOVERALL (step 6, all payloads below 2%%): %s\n', passFail(all([res.pct] < 2)));
end

%% 4. Save results and the comparison figure
resultsDir = fullfile(repo, 'results');
if ~exist(resultsDir, 'dir'), mkdir(resultsDir); end
save(fullfile(resultsDir, 'charifa_dynamics_check.mat'), 'res', 'peak', 'rmsT', 'topSpeed', ...
     'limNormal', 'limTight');

fig = figure('Name', 'rne vs Simscape, 1.0 kg', 'Position', [100 100 900 700]);
for j = 1:3
    subplot(3,1,j);
    if useSimscape
        plot(r1.tg, r1.tauSim(:,j), 'LineWidth', 1.5); hold on;
        plot(r1.tg, r1.tauRneSim(:,j), '--', 'LineWidth', 1.2);
    else
        plot(r1.tP, r1.tauPlan(:,j), 'LineWidth', 1.5);
    end
    ylabel(sprintf('%s (N\\cdotm)', jointNames{j})); grid on;
    if j == 1
        title('Joint torque over one cycle, 1.0 kg payload, no friction');
        if useSimscape, legend('Simscape (torque into the arm)', 'Newton-Euler (rne)', 'Location', 'best'); end
    end
end
xlabel('Time (s)');
saveas(fig, fullfile(resultsDir, 'charifa_torque_comparison.png'));
fprintf('Saved results/charifa_dynamics_check.mat and results/charifa_torque_comparison.png\n');

%% ---- local functions ------------------------------------------------------
function [t, x] = readLog(logsout, name)
ts = logsout.get(name).Values;
t  = ts.Time(:);
x  = squeeze(ts.Data);
if size(x,1) ~= numel(t), x = x'; end
end

function s = passFail(ok)
if ok, s = 'PASS'; else, s = 'FAIL'; end
end
