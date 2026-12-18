function tau = rneCore(q, qd, qdd, m_payload, rob)
%RNECORE  Recursive Newton-Euler for the 3-DOF arm (the calculation behind rne.m).
%
%   tau = RNECORE(q, qd, qdd, m_payload, rob)
%   Same inputs and output as rne.m, but rob (from robotModel) is required.
%   No file access and no cell arrays, so it works in a Simulink MATLAB
%   Function block (pass rob as a block parameter).
%
%   Method (lecture notes, Unit 4; classic DH, frame i fixed to link i):
%     Outward pass, i = 1..3: angular velocity w, angular acceleration wd and
%       linear acceleration vd of each frame, then of each centre of mass.
%       Gravity is included by giving the base an upward acceleration g.
%     Inward pass, i = 3..1: force f and moment n that link i-1 exerts on
%       link i; the joint torque is n projected on the joint axis.

q = q(:);  qd = qd(:);  qdd = qdd(:);

% Simscape joint variables -> DH joint variables
th   = rob.qSign .* q + rob.qOffset;
thd  = rob.qSign .* qd;
thdd = rob.qSign .* qdd;

dh = linkParamsDH(rob.link, m_payload);   % m, r (CoM) and Ic in DH frames
z0 = [0; 0; 1];
n  = 3;

% R(:,:,i): rotation from frame i-1 to frame i
% ps(:,i):  origin i seen from origin i-1, written in frame i
R  = zeros(3, 3, n);
ps = zeros(3, n);
for i = 1:n
    ct = cos(th(i));  st = sin(th(i));
    ca = cos(rob.alpha(i));  sa = sin(rob.alpha(i));
    R(:,:,i) = [ct, -st*ca,  st*sa;
                st,  ct*ca, -ct*sa;
                0,   sa,     ca   ];
    ps(:, i) = [rob.a(i); rob.d(i)*sa; rob.d(i)*ca];
end

% ---- Outward pass: velocities and accelerations ---------------------------
w  = zeros(3, 1);              % base does not rotate
wd = zeros(3, 1);
vd = [0; 0; rob.g];            % gravity as an upward base acceleration
F  = zeros(3, n);              % net force on each link (at its CoM)
N  = zeros(3, n);              % net moment on each link (about its CoM)
for i = 1:n
    Rt   = R(:,:,i)';
    wd   = Rt * (wd + z0*thdd(i) + cross(w, z0*thd(i)));
    w    = Rt * (w + z0*thd(i));
    vd   = cross(wd, ps(:,i)) + cross(w, cross(w, ps(:,i))) + Rt*vd;
    r    = dh(i).r;
    vcd  = cross(wd, r) + cross(w, cross(w, r)) + vd;       % CoM acceleration
    F(:, i) = dh(i).m * vcd;                                  % Newton
    N(:, i) = dh(i).Ic * wd + cross(w, dh(i).Ic * w);         % Euler
end

% ---- Inward pass: forces, moments and joint torques -----------------------
f   = zeros(3, 1);             % nothing acts on the tip
nm  = zeros(3, 1);
tau = zeros(n, 1);
for i = n:-1:1
    if i == n
        Rn = eye(3);
    else
        Rn = R(:,:,i+1);       % frame i+1 -> frame i
    end
    fn  = Rn * f;              % force from link i+1, in frame i
    nm  = Rn * nm + cross(ps(:,i), fn) + cross(ps(:,i) + dh(i).r, F(:,i)) + N(:,i);
    f   = fn + F(:, i);
    tau(i) = nm' * (R(:,:,i)' * z0);             % moment about joint i axis
end

% DH torque -> Simscape joint torque (same power: tau_q*qd = tau_theta*thd)
tau = rob.qSign .* tau;
end
