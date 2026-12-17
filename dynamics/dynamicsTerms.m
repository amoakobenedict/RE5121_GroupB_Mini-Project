function [M, Cqd, G] = dynamicsTerms(q, qd, m_payload, rob)
%DYNAMICSTERMS  M(q), C(q,qd)*qd and G(q) of the arm, for the computed-torque controller.
%
%   [M, Cqd, G] = DYNAMICSTERMS(q, qd, m_payload, rob)
%
%   Inputs (Simscape joint convention, order [waist; shoulder; elbow])
%     q, qd      3x1 joint angles (rad) and speeds (rad/s)
%     m_payload  payload the controller ASSUMES (kg): use m_payload_model = 0.5
%     rob        struct from robotModel()
%   Outputs
%     M    3x3 mass matrix (kg*m^2)
%     Cqd  3x1 Coriolis and centrifugal torques C(q,qd)*qd (N*m)
%     G    3x1 gravity torques (N*m)
%   so that  tau = M*qdd + Cqd + G.
%
%   Built from five calls to rneCore (Newton-Euler), so it always agrees
%   with rne.m:
%     G        = rne(q, 0, 0)
%     Cqd      = rne(q, qd, 0) - G
%     M(:,k)   = rne(q, 0, e_k) - G      (e_k: unit acceleration on joint k)
%
%   Simulink use (MATLAB Function block, controller at 1 kHz):
%     1. In the base workspace, once:  rob = robotModel();
%     2. Block code:
%          function [M, Cqd, G] = dyn(q, qd)
%          [M, Cqd, G] = dynamicsTerms(q, qd, 0.5, rob);
%     3. In the block's Symbols pane (or Edit Data), set rob's scope to
%        "Parameter". No symbolic maths runs during the simulation.

z = zeros(3, 1);
G   = rneCore(q, z, z, m_payload, rob);
Cqd = rneCore(q, qd, z, m_payload, rob) - G;
M   = zeros(3, 3);
for k = 1:3
    e = z;  e(k) = 1;
    M(:, k) = rneCore(q, z, e, m_payload, rob) - G;
end
M = (M + M') / 2;     % remove round-off asymmetry (M is symmetric in theory)
end
