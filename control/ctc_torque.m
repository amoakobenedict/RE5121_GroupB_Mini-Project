function tau = ctc_torque(qd, dqd, ddqd, q, dq, Kp, Kv, m_model)
%CTC_TORQUE  Computed-torque control law.
%
%   tau = CTC_TORQUE(qd, dqd, ddqd, q, dq, Kp, Kv, m_model)
%   qd, dqd, ddqd : desired angle, speed, acceleration (3x1, Simscape angles)
%   q, dq         : measured angle and speed (3x1)
%   Kp, Kv        : gains per joint (3x1); Kp = wn^2, Kv = 2*wn (critically damped)
%   m_model       : payload the controller ASSUMES (kg), m_payload_model = 0.5
%
%   tau = M(q)*(ddqd + Kv.*de + Kp.*e) + C(q,dq)*dq + G(q)
%
%   The bracket is the acceleration we WANT the arm to have. Inverse
%   dynamics of that acceleration is exactly the formula above, so the
%   whole law is one call to Charifa's Newton-Euler function:
%       tau = rne(q, dq, v, m_model)
%   No friction in the model, on purpose: the controller does not know it.

e  = qd(:)  - q(:);                       % position error, rad
de = dqd(:) - dq(:);                      % speed error, rad/s
v  = ddqd(:) + Kv(:).*de + Kp(:).*e;      % wanted acceleration, rad/s^2

tau = rne(q(:), dq(:), v, m_model);       % uses robotModel (kept in memory)
end
