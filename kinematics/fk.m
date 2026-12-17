function pose = fk(q, geom)
%FK Forward kinematics of the waist-shoulder-elbow arm.
%
%   pose = FK(q, geom)
%   q    : 3x1 DH joint angles (rad), [waist; shoulder; elbow].
%          These are NOT Simscape's joint angles. For angles read from the
%          model or the controllers, call fk(sim2dh(q_sim, geom), geom).
%   geom : from params.m. Optional, but pass it in loops (loading params.m
%          on every call is slow) and in Simulink MATLAB Function blocks
%          (they cannot run scripts).
%
%   Returns a struct:
%     pose.T    4x4 homogeneous transform, world frame -> gripper (tip)
%     pose.p    3x1 gripper position (m)
%     pose.R    3x3 rotation matrix, world frame -> gripper
%     pose.eul  1x3 ZYX Euler angles (rad)          (Robotics System Toolbox)
%     pose.quat 1x4 quaternion [w x y z]            (Robotics System Toolbox)
%
%   DH table (classic DH). Frame 0 = world: on the floor, directly below
%   the waist axis, z up.
%
%     i | a_i      | alpha_i | d_i     | theta_i
%     --|----------|---------|---------|----------------
%     1 | geom.a1  | +pi/2   | geom.d1 | q(1)  (waist)
%     2 | geom.L1  | 0       | 0       | q(2)  (shoulder)
%     3 | geom.L2  | 0       | 0       | q(3)  (elbow)
%
%   geom.a1 is NEGATIVE (-0.01266 m): the shoulder axis sits behind the
%   waist axis relative to where the arm reaches.
%   theta = 0 for every joint puts the arm fully stretched out flat.
%   Positive shoulder angle lifts the arm; elbow-up poses have a negative
%   elbow angle (home is [0; 67.08; -107.88] deg).
%
%   Checked against the CAD joint frames (the same frames Simscape uses):
%   tip positions agree to 0.004 mm. tests/test_fk.m repeats the check on
%   the actual Simscape model.

if nargin < 2
    params   % loads geom (slow; prefer passing geom in)
end

q = q(:);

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
