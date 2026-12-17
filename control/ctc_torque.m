function tau = ctc_torque(qd, dqd, ddqd, q, dq, Kp, Kv, m_model)
%CTC_TORQUE  Computed-torque control law.
%   tau = M(q)*(ddqd + Kv.*de + Kp.*e) + C(q,dq)*dq + G(q)
%   The bracket is the acceleration we WANT the arm to have. Feeding it into
%   inverse dynamics gives exactly the formula above, so once Charifa's
%   rne.m exists the whole law is one call:  tau = rne(q, dq, v, m_model)
e  = qd(:)  - q(:);       % position error, rad
de = dqd(:) - dq(:);      % speed error, rad/s
v  = ddqd(:) + Kv(:).*de + Kp(:).*e;   % wanted acceleration, rad/s^2

% --- placeholder until Charifa's dynamics block is ready (end of Day 2) ---
tau = zeros(3,1);
% --- replace the line above with: ---
% tau = rne(q(:), dq(:), v, m_model);
end