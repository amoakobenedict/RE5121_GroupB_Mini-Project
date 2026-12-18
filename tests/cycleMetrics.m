function R = cycleMetrics(out, traj, geom, tauLim)
%CYCLEMETRICS  Tracking numbers for one pick-and-place cycle.
%
%   R = CYCLEMETRICS(out, traj, geom, tauLim)
%   out    : result of sim('robot_arm')
%   traj   : trajectory made with withSettle (has traj.tSettle)
%   geom   : arm geometry from params.m
%   tauLim : 3x1 torque limits (tauMax.active)
%
%   Same calculations as cycle_test.m, returned as a struct so
%   runCampaign.m can collect them. Errors are measured only after the
%   settle hold at home.

tSettle = traj.tSettle;

[tq, qd]  = getSig(out, 'qd');
[t,  q]   = getSig(out, 'q');
[tp, tip] = getSig(out, 'tip');
[tt, tau] = getSig(out, 'tau_lim');

% everything on the time base of q, cycle only
qd  = interp1(tq, qd,  t, 'linear', 'extrap');
tip = interp1(tp, tip, t, 'linear', 'extrap');
keep  = t  >= tSettle;
t = t(keep);  q = q(keep,:);  qd = qd(keep,:);  tip = tip(keep,:);
keepT = tt >= tSettle;
tt = tt(keepT);  tau = tau(keepT,:);

% joint errors (deg)
eq = rad2deg(qd - q);

% where the tip should be: forward kinematics of the desired angles
tipDes = zeros(numel(t), 3);
for k = 1:numel(t)
    tipDes(k,:) = fk(sim2dh(qd(k,:).', geom), geom).p.';
end
etip = vecnorm(tip - tipDes, 2, 2) * 1000;      % mm

% error at the end of the pauses at A and B (+1 for the settle segment)
tA = traj.tBounds(5);  tB = traj.tBounds(9);

atLimit = abs(tau) >= 0.99 * tauLim(:).';

R.t           = t - tSettle;          % time in cycle (s)
R.etip        = etip;                 % tip error over time (mm)
R.eq          = eq;                   % joint errors over time (deg)
R.tipRMS      = rms(etip);
R.tipMax      = max(etip);
R.tipA        = interp1(t, etip, tA);
R.tipB        = interp1(t, etip, tB);
R.jointRMS    = rms(eq);
R.jointMax    = max(abs(eq));
R.peakTau     = max(abs(tau), [], 1);
R.timeAtLimit = sum([diff(tt); 0] .* atLimit, 1);
end
