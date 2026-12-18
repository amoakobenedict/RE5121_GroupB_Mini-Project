function rob = robotModel()
%ROBOTMODEL  Constant data that rne.m needs, loaded from params.m once.
%
%   rob = ROBOTMODEL() returns a struct:
%     rob.a, rob.alpha, rob.d   3x1 DH parameters (m, rad, m), Arnold's table
%     rob.qSign, rob.qOffset    3x1, DH angle theta = qSign.*q + qOffset,
%                               where q is the Simscape joint angle
%     rob.link                  1x3 link data in CAD frames (from params.m)
%     rob.g                     gravity (m/s^2)
%
%   The result is kept in memory (persistent), so params.m runs only on the
%   first call. After changing params.m, run:  clear robotModel

persistent cache
if isempty(cache)
    params      % loads geom, link and g into this function's workspace

    % abs(): the team's params.m stores a1 SIGNED (-0.01266, team DH with
    % theta1 = -q1). This file uses the equivalent frame choice with
    % a1 = +0.01266 and theta1 = pi - q1. Both give the same tip position
    % for every q (checked to 4 micrometres), so torques are identical.
    cache.a     = [abs(geom.a1); geom.L1; geom.L2];
    cache.alpha = [pi/2; 0; 0];
    cache.d     = [geom.d1; 0; 0];

    % Simscape angle -> DH angle (worked out from the joint frames in
    % robot_arm_DataFile.m, see the notebook entry for step 1):
    %   theta1 = pi - q1,  theta2 = q2 - 138.890 deg,  theta3 = q3 + 48.890 deg
    % Assumes the waist joint lines were NOT swapped; if they were,
    % use qSign(1) = +1 (theta1 = q1 + pi).
    beta          = atan2(0.238743878209023, 0.208345891171728);   % 48.890 deg
    cache.qSign   = [-1; 1; 1];
    cache.qOffset = [pi; -(pi/2 + beta); beta];

    % numbers only (no names), so rob can be a Simulink block parameter
    cache.link = struct('mass', {link.mass}, 'com', {link.com}, 'I', {link.I});
    cache.g    = g;
end
rob = cache;
end
