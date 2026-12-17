function [t, Y] = getSig(out, name)
%GETSIG Time and values of a logged 3-channel signal, as t (Nx1) and Y (Nx3).
%   [t, Y] = GETSIG(out, 'q')   out = sim('robot_arm')
v = out.logsout.get(name).Values;
t = v.Time(:);
Y = squeeze(v.Data);
if size(Y, 1) ~= numel(t)      % stored as 3xN: turn into Nx3
    Y = Y.';
end
end