%% runCampaign.m - the full test campaign
%
% 2 controllers (PID, computed-torque) x 3 payloads (0, 0.5, 1.0 kg)
% x 3 friction levels (none, low, high) = 18 runs of the pick-and-place cycle.
% The controllers always assume 0.5 kg and no friction.
%
% Before running:
%   - simscapeDynamicsCheck has been run (frictionLevel needs its results)
%   - tauMax.normal is filled in params.m section 7
%
% Output (in results/):
%   campaign.mat         table T + every run's time series (runs)
%   campaign.csv         table T, for the report
%   campaign_tipRMS.png  tip RMS error, PID vs CTC, per payload and friction
%   campaign_station.png tip error at A/B at the end of the pauses
%   campaign_time.png    tip error over the cycle, best and worst cases
%
% Takes a few minutes. Run setup_sim afterwards to get back to normal values.

setup_sim
sensor.mode = 1;          % 1 = perfect sensors (main campaign); 2 = repeat with the encoder
tSettle     = 2.0;        % s, hold at home before the cycle
traj        = withSettle(traj, tSettle);

ctrlModes = [1 2];        ctrlNames = {'PID', 'CTC'};
payloads  = [0 0.5 1.0];
fricNames = {'none', 'low', 'high'};

resDir = fullfile(fileparts(which('frictionLevel')), '..', 'results');
if ~exist(resDir, 'dir'), mkdir(resDir); end

nRun = numel(ctrlModes) * numel(payloads) * numel(fricNames);
fprintf('\nCampaign: %d runs, sensor mode %d, torque limits %s N*m\n', ...
        nRun, sensor.mode, mat2str(tauMax.active(:).', 3));
if exist('m_payload_model', 'var')
    fprintf('Controller model payload: %.1f kg\n', m_payload_model);
end

% ---- run everything --------------------------------------------------
Controller  = strings(nRun, 1);   Payload_kg = zeros(nRun, 1);
Friction    = strings(nRun, 1);
TipRMS_mm   = nan(nRun, 1);       TipMax_mm  = nan(nRun, 1);
TipA_mm     = nan(nRun, 1);       TipB_mm    = nan(nRun, 1);
JointRMS_deg = nan(nRun, 3);      PeakTau_Nm = nan(nRun, 3);
TimeAtLimit_s = nan(nRun, 3);
runs = cell(nRun, 1);

iRun = 0;  tStart = tic;
for iFric = 1:numel(fricNames)
    [fric_Fc, fric_b] = frictionLevel(fricNames{iFric});
    for iPay = 1:numel(payloads)
        m_payload = payloads(iPay);
        for iCtrl = 1:numel(ctrlModes)
            ctrl.mode = ctrlModes(iCtrl);
            iRun = iRun + 1;
            Controller(iRun) = ctrlNames{iCtrl};
            Payload_kg(iRun) = m_payload;
            Friction(iRun)   = fricNames{iFric};
            fprintf('run %2d/%d  %-3s  %.1f kg  %-4s friction ... ', ...
                    iRun, nRun, ctrlNames{iCtrl}, m_payload, fricNames{iFric});
            try
                out = sim('robot_arm', 'StopTime', num2str(traj.tBounds(end)));
                R = cycleMetrics(out, traj, geom, tauMax.active);
                TipRMS_mm(iRun)       = R.tipRMS;
                TipMax_mm(iRun)       = R.tipMax;
                TipA_mm(iRun)         = R.tipA;
                TipB_mm(iRun)         = R.tipB;
                JointRMS_deg(iRun,:)  = R.jointRMS;
                PeakTau_Nm(iRun,:)    = R.peakTau;
                TimeAtLimit_s(iRun,:) = R.timeAtLimit;
                runs{iRun} = R;
                fprintf('tip RMS %5.2f mm, at A/B %4.2f/%4.2f mm\n', R.tipRMS, R.tipA, R.tipB);
            catch err
                fprintf('FAILED: %s\n', err.message);
            end
        end
    end
end
fprintf('Done in %.1f min.\n', toc(tStart) / 60);

T = table(Controller, Payload_kg, Friction, TipRMS_mm, TipMax_mm, TipA_mm, TipB_mm, ...
          JointRMS_deg, PeakTau_Nm, TimeAtLimit_s);
disp(T(:, 1:7));

save(fullfile(resDir, 'campaign.mat'), 'T', 'runs', 'sensor', 'tSettle');
writetable(T, fullfile(resDir, 'campaign.csv'));

% ---- figures ------------------------------------------------------------
colPID = [0.12 0.47 0.71];   colCTC = [0.85 0.37 0.01];
payLabels = {'0 kg', '0.5 kg (model)', '1.0 kg'};

% pick a value for one controller / payload / friction
getV = @(col, c, m, f) col(T.Controller == c & T.Payload_kg == m & T.Friction == f);

% 1 and 2: bar charts, one panel per friction level
barSpecs = {TipRMS_mm, 'Tip RMS error over the cycle (mm)', 'campaign_tipRMS.png'; ...
            (TipA_mm + TipB_mm) / 2, 'Tip error at A/B, end of pause (mm)', 'campaign_station.png'};
for s = 1:size(barSpecs, 1)
    vals = barSpecs{s, 1};
    fig = figure('Name', barSpecs{s, 2}, 'Position', [100 100 1100 360]);
    tl = tiledlayout(fig, 1, numel(fricNames), 'TileSpacing', 'compact');
    ax = gobjects(1, numel(fricNames));
    for iFric = 1:numel(fricNames)
        ax(iFric) = nexttile(tl);
        Y = zeros(numel(payloads), 2);
        for iPay = 1:numel(payloads)
            Y(iPay, 1) = getV(vals, "PID", payloads(iPay), fricNames{iFric});
            Y(iPay, 2) = getV(vals, "CTC", payloads(iPay), fricNames{iFric});
        end
        b = bar(1:numel(payloads), Y, 'grouped');
        b(1).FaceColor = colPID;  b(2).FaceColor = colCTC;
        xticks(1:numel(payloads));  xticklabels(payLabels);
        title([fricNames{iFric} ' friction']);  grid on;
        if iFric == 1, ylabel(barSpecs{s, 2}); legend('PID', 'CTC', 'Location', 'northwest'); end
    end
    linkaxes(ax, 'y');
    exportgraphics(fig, fullfile(resDir, barSpecs{s, 3}), 'Resolution', 200);
end

% 3: tip error over the cycle, best case (0.5 kg, no friction) vs worst (1.0 kg, high)
cases = {0.5, 'none', 'Model correct: 0.5 kg, no friction'; ...
         1.0, 'high', 'Model wrong: 1.0 kg, high friction'};
fig = figure('Name', 'Tip error over the cycle', 'Position', [100 100 900 560]);
tl = tiledlayout(fig, 2, 1, 'TileSpacing', 'compact');
for s = 1:size(cases, 1)
    nexttile(tl);  hold on;
    for c = ["PID", "CTC"]
        idx = find(T.Controller == c & T.Payload_kg == cases{s, 1} & T.Friction == cases{s, 2});
        if ~isempty(runs{idx})
            col = colPID;  if c == "CTC", col = colCTC; end
            plot(runs{idx}.t, runs{idx}.etip, 'Color', col, 'LineWidth', 1.2);
        end
    end
    hold off;  grid on;  title(cases{s, 3});  ylabel('tip error (mm)');
    legend('PID', 'CTC', 'Location', 'northeast');
end
xlabel('time in cycle (s)');
exportgraphics(fig, fullfile(resDir, 'campaign_time.png'), 'Resolution', 200);

fprintf('Saved table and figures to %s\n', resDir);
