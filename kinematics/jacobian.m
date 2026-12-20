function J = jacobian(q, geom)
%JACOBIAN 3x3 geometric Jacobian (tip linear velocity), matching fk.m.
%
%   J = JACOBIAN(q, geom)
%   q    : 3x1 DH joint angles (rad), same convention as fk.m / ik.m.
%   geom : from params.m (optional; pass it in loops).
%
%   v_tip = J*qd. Column i = z_(i-1) x (p_tip - o_(i-1)), all three joints
%   revolute, frame 0 = world. Walks the same DH chain as fk.m so it can
%   never disagree with it.

if nargin < 2
    params
end

q = q(:);

A1 = dhLink(q(1), geom.d1, geom.a1, pi/2);
A2 = dhLink(q(2), 0,       geom.L1, 0);
A3 = dhLink(q(3), 0,       geom.L2, 0);

T1 = A1;
T2 = A1*A2;
T3 = A1*A2*A3;

o0 = [0;0;0];      z0 = [0;0;1];
o1 = T1(1:3,4);    z1 = T1(1:3,3);
o2 = T2(1:3,4);    z2 = T2(1:3,3);
pTip = T3(1:3,4);

J = [cross(z0, pTip - o0), cross(z1, pTip - o1), cross(z2, pTip - o2)];

end

function A = dhLink(theta, d, a, alpha)
% One classic-DH link transform: Rz(theta) * Tz(d) * Tx(a) * Rx(alpha).
% Same formula as fk.m's local function - keep the two in step.
A = [cos(theta) -sin(theta)*cos(alpha)  sin(theta)*sin(alpha) a*cos(theta);
     sin(theta)  cos(theta)*cos(alpha) -cos(theta)*sin(alpha) a*sin(theta);
     0           sin(alpha)             cos(alpha)            d;
     0           0                      0                      1];
end
