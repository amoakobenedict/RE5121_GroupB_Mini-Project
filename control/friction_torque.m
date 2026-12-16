function tau_f = friction_torque(dq, b, Fc, vs)
%FRICTION_TORQUE  Joint friction torque (opposes motion).
%   dq : joint speeds (3x1, rad/s)
%   b  : viscous coefficient per joint (3x1, N*m*s/rad)
%   Fc : Coulomb torque per joint (3x1, N*m)
%   vs : smoothing speed for tanh (rad/s)
%   tau_f is ADDED to the motor torque, so it carries a minus sign.
%   Arnold owns the friction values; this file only defines the formula.
tau_f = -(b(:).*dq(:) + Fc(:).*tanh(dq(:)/vs));
end