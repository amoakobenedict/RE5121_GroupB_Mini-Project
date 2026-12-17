function tauF = frictionTorque(qd, b, Fc, vs)
%FRICTIONTORQUE Joint friction torque: viscous + smoothed Coulomb.
%
%   tauF = FRICTIONTORQUE(qd, b, Fc, vs)
%   qd : 3x1 joint speed (rad/s)
%   b  : 3x1 viscous coefficient per joint (N*m*s/rad)
%   Fc : 3x1 Coulomb torque per joint (N*m)
%   vs : smoothing speed for the tanh (rad/s), params.friction.vs
%
%   tauF = b.*qd + Fc.*tanh(qd/vs)
%
%   The tanh term stands in for sign(qd) so the torque does not jump at
%   zero speed - without it the solver has to deal with a step function
%   right where the arm spends a lot of time (every start/stop). vs
%   just sets how wide that smoothed step is; qd well past +-vs gives
%   close to +-Fc, same as plain Coulomb friction would.
%
%   SIGN: tauF is the RESISTING torque (same sign as the speed). In the
%   control loop it is SUBTRACTED: the Sum block before the Arm has signs
%   "+-" (tau_lim - tauF). Adding it would push the joints along.
%
%   This torque acts at the joint, after the motor torque limit -
%   friction is part of the arm, not something the motor has to fight
%   through its own saturation.

tauF = b(:).*qd(:) + Fc(:).*tanh(qd(:)/vs);

end
