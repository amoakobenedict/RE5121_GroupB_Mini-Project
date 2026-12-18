function tau = pid_ctrl(qd, dqd, q, dq, Kp, Ki, Kd, tauMax, Ts)
%PID_CTRL Independent-joint PID with clamping anti-windup.
%
%   tau = PID_CTRL(qd, dqd, q, dq, Kp, Ki, Kd, tauMax, Ts)
%   qd, dqd : desired angle (rad) and speed (rad/s), 3x1
%   q, dq   : measured angle and speed (rad, rad/s), 3x1 - from the Sensors
%             block, so with the encoder on, dq is the encoder's filtered speed
%   Kp, Ki, Kd : gains per joint, 3x1
%   tauMax  : torque limit per joint (N*m), 3x1
%   Ts      : sample time (s); call this once every Ts
%
%   tau = Kp.*e + Ki.*integral(e) + Kd.*(dqd - dq), limited to +-tauMax.
%   The damping term uses the measured SPEED, not a difference of the
%   (possibly rounded) angle, so encoder steps do not cause torque spikes.
%
%   Anti-windup (clamping): the integral stops growing while the torque is
%   at its limit AND the error would push it further into the limit.

persistent I
if isempty(I)
    I = zeros(3,1);
end

e  = qd(:)  - q(:);
de = dqd(:) - dq(:);

u   = Kp(:).*e + Ki(:).*I + Kd(:).*de;          % torque before the limit
tau = min(max(u, -tauMax(:)), tauMax(:));        % torque after the limit

saturated = (u ~= tau);
pushingIn = sign(e) == sign(u);
I = I + Ts * e .* ~(saturated & pushingIn);      % clamp the integral

end