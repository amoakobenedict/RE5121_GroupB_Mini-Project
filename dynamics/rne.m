function tau = rne(q, qd, qdd, m_payload, rob)
%RNE  Joint torques of the 3-DOF arm by the recursive Newton-Euler method.
%
%   tau = RNE(q, qd, qdd, m_payload)
%   tau = RNE(q, qd, qdd, m_payload, rob)
%
%   Inputs (Simscape joint convention, joint order [waist; shoulder; elbow])
%     q          3x1 joint angles (rad)
%     qd         3x1 joint speeds (rad/s)
%     qdd        3x1 joint accelerations (rad/s^2)
%     m_payload  payload mass at the gripper point (kg)
%     rob        optional, the struct from robotModel() (pass it to save time)
%
%   Output
%     tau        3x1 joint torques (N*m) the motors must give, in the same
%                sign convention as the Simscape joint torque inputs.
%                No friction is included (on purpose: the controller does
%                not know about it).
%
%   Uses:  tau = M(q) qdd + C(q,qd) qd + G(q)  without ever forming M, C, G:
%     rne(q, 0, 0, m)        gives G(q)
%     rne(q, qd, 0, m) - G   gives C(q,qd) qd
%     rne(q, 0, e_k, m) - G  gives column k of M(q)
%   (dynamicsTerms.m does exactly this.)
%
%   The calculation itself is in rneCore.m, which has no file access, so it
%   can also run inside a Simulink MATLAB Function block.

if nargin < 5
    rob = robotModel();
end
tau = rneCore(q, qd, qdd, m_payload, rob);
end
