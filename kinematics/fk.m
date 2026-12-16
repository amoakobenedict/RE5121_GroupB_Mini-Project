function pose = fk(q)
%FK Forward kinematics of the waist-shoulder-elbow arm.
%
%   pose = FK(q), with q = [waist; shoulder; elbow] in radians (Simscape's
%   joint order), returns a struct:
%     pose.T    4x4 homogeneous transform, world frame -> gripper (tip)
%     pose.p    3x1 gripper position (m)
%     pose.R    3x3 rotation matrix, world frame -> gripper
%     pose.eul  1x3 ZYX Euler angles (rad), from rotm2eul(R,'ZYX')
%     pose.quat 1x4 quaternion [w x y z], from rotm2quat(R)
%
%   DH table used (classic/standard DH, frame 0 = world: floor, directly
%   below the waist axis, z up, matching the team convention):
%
%     i | a_i         | alpha_i | d_i         | theta_i
%     --|-------------|---------|-------------|----------------
%     1 | geom.a1     | +pi/2   | geom.d1     | q(1)  (waist)
%     2 | geom.L1     | 0       | 0           | q(2)  (shoulder)
%     3 | geom.L2     | 0       | 0           | q(3)  (elbow)
%
%   theta_i = 0 for every joint puts the arm fully stretched out flat,
%   in the plane picked by the waist angle. geom.a1 and geom.d1 are the
%   small horizontal and vertical offset between the waist axis and the
%   shoulder axis (see params.m, section 3).
%
%   This is a first pass at the signs and the shoulder/elbow zero angle.
%   Simscape's own joint zero depends on how the CAD was assembled and
%   is not guaranteed to match the theta=0 pose above. tests/test_fk.m
%   checks fk(q) against the model's Transform Sensor. If the check
%   fails, look for a sign flip or a constant offset on q(2) or q(3)
%   first - the link lengths and the a1/d1 offset come straight from
%   the CAD data file and should not need changing.

params   % brings geom into this workspace (params.m lives in ../params)

q = q(:);   % accept a row or a column, work with a column

A1 = dhLink(q(1), geom.d1, geom.a1, pi/2);
A2 = dhLink(q(2), 0,       geom.L1, 0);
A3 = dhLink(q(3), 0,       geom.L2, 0);

T = A1 * A2 * A3;

pose.T    = T;
pose.p    = T(1:3, 4);
pose.R    = T(1:3, 1:3);
pose.eul  = rotm2eul(pose.R, 'ZYX');
pose.quat = rotm2quat(pose.R);

end

function A = dhLink(theta, d, a, alpha)
% One classic-DH link transform: Rz(theta) * Tz(d) * Tx(a) * Rx(alpha).
A = [cos(theta) -sin(theta)*cos(alpha)  sin(theta)*sin(alpha) a*cos(theta);
     sin(theta)  cos(theta)*cos(alpha) -cos(theta)*sin(alpha) a*sin(theta);
     0           sin(alpha)             cos(alpha)            d;
     0           0                      0                      1];
end
