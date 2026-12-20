function [Fc, b] = frictionLevel(level, friction)
%FRICTIONLEVEL  Joint friction values for the test campaign.
%
%   [Fc, b] = FRICTIONLEVEL(level)            uses the friction struct from params.m
%   [Fc, b] = FRICTIONLEVEL(level, friction)  same, with the struct passed in
%   level = 'none' | 'low' | 'high'
%   Fc : 3x1 Coulomb torque per joint (N*m)
%   b  : 3x1 viscous coefficient per joint (N*m*s/rad)
%
%   Fc = friction.share.(level) x each joint's peak torque over the 1.0 kg
%   cycle (Charifa's results/charifa_dynamics_check.mat). The shares are
%   recorded in params.m. Peak torque is used rather than holding torque
%   because the waist carries no gravity load. b is chosen so the viscous
%   torque at the joint's top speed equals Fc.
%
%   Use:  [fric_Fc, fric_b] = frictionLevel('high');

if nargin < 2
    try
        friction = evalin('base', 'friction');
    catch
        error('frictionLevel:noParams', 'Run setup_sim first (friction struct not found).');
    end
end
if ~isfield(friction, 'share') || ~isfield(friction.share, lower(level))
    error('frictionLevel:level', ...
          'level must be none, low or high, with friction.share.%s set in params.m', lower(level));
end
share = friction.share.(lower(level));

if share == 0
    Fc = zeros(3,1);  b = zeros(3,1);
    return
end

here = fileparts(mfilename('fullpath'));
S = load(fullfile(here, '..', 'results', 'charifa_dynamics_check.mat'), 'peak', 'topSpeed');

Fc = share * S.peak(:);
b  = Fc ./ max(S.topSpeed(:), 1e-3);
end