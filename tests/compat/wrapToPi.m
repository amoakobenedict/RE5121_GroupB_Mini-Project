function a = wrapToPi(a)
%WRAPTOPI  Wrap angles to [-pi, pi]. Stand-in used only when the Mapping
%   Toolbox version is not installed (simscapeDynamicsCheck adds this folder
%   to the path only in that case).
a = mod(a + pi, 2*pi) - pi;
end
