function dh = linkParamsDH(link, m_payload)
%LINKPARAMSDH  Mass properties of the three moving links in Arnold's DH frames.
%
%   dh = LINKPARAMSDH(link, m_payload)
%
%   Inputs
%     link       1x3 struct from params.m (fields mass, com, I), in CAD frames:
%                link(1) = base_joint (waist), link(2) = Link1 (upper arm),
%                link(3) = Link2 (forearm)
%     m_payload  payload mass (kg), a point mass at the gripper point (tip)
%
%   Output: 1x3 struct, one entry per DH frame i = 1, 2, 3 (frame i moves with link i)
%     dh(i).m    mass (kg)
%     dh(i).r    3x1 centre of mass in DH frame i (m)
%     dh(i).Ic   3x3 inertia about the centre of mass, along DH frame i axes (kg*m^2)
%   The payload is added to link 3, so dh(3) is forearm + payload together.
%
%   DH table (classic DH, Arnold's fk.m):
%     i | a_i | alpha_i | d_i | theta_i
%     1 | a1  | +pi/2   | d1  | theta1  (waist)
%     2 | L1  | 0       | 0   | theta2  (shoulder)
%     3 | L2  | 0       | 0   | theta3  (elbow)
%
%   How the CAD frames sit in the DH frames (worked out from the joint frames
%   in robot_arm_DataFile.m; the same numbers give a1, d1, L1 and L2 exactly):
%     DH frame 1 on base_joint: origin on the shoulder axis, at CAD point
%                [-12.66 316.51 0] mm; x1 = -x_cad, y1 = +y_cad (up), z1 = -z_cad
%     DH frame 2 on Link1:      origin on the elbow axis, at CAD point
%                [0 238.74 208.35] mm; z2 = +x_cad (shoulder and elbow axes),
%                x2 points from the shoulder axis to the elbow axis
%     DH frame 3 on Link2:      origin at the tip, CAD point [0 0 -360] mm;
%                x3 = -z_cad, y3 = -y_cad, z3 = -x_cad
%
%   Moving a body's data from frame A (CAD) to frame B (DH), where R holds
%   B's axes written in A and O is B's origin written in A:
%     r_B  = R' * (r_A - O)        (a point)
%     I_B  = R' * I_A * R          (an inertia about the centre of mass)

% ---- DH frame origins and axes, written in each link's CAD frame ----------
% (plain arrays, not cells, so the function also works in a Simulink
%  MATLAB Function block)
O = zeros(3, 3);        % O(:,i): origin of DH frame i
R = zeros(3, 3, 3);     % R(:,:,i): axes of DH frame i (columns)

% Frame 1 (base_joint)
O(:,1)   = [-0.012662797421534; 0.316511799728192; 0];
R(:,:,1) = [-1 0  0;
             0 1  0;
             0 0 -1];

% Frame 2 (Link1): elbow joint position in Link1, from smiData B[Link1-1:-:Link2-1]
e        = [0; 0.238743878209023; 0.208345891171728];   % m
x2       = e / norm(e);                                   % shoulder axis -> elbow axis
z2       = [1; 0; 0];                                     % shoulder/elbow axis direction
O(:,2)   = e;
R(:,:,2) = [x2, cross(z2, x2), z2];

% Frame 3 (Link2): tip point (Benedict's Rigid Transform [0 0 -360] mm)
O(:,3)   = [0; 0; -0.360];
R(:,:,3) = [ 0  0 -1;
             0 -1  0;
            -1  0  0];

% ---- Move each link's centre of mass and inertia into its DH frame --------
dh = repmat(struct('m', 0, 'r', zeros(3,1), 'Ic', zeros(3)), 1, 3);
for i = 1:3
    Ri       = R(:,:,i);
    dh(i).m  = link(i).mass;
    dh(i).r  = Ri' * (link(i).com(:) - O(:,i));
    dh(i).Ic = Ri' * link(i).I * Ri;
end

% ---- Add the payload to link 3 (point mass at the origin of frame 3) ------
if m_payload > 0
    m3   = dh(3).m;
    r3   = dh(3).r;
    mTot = m3 + m_payload;
    rTot = (m3 * r3 + m_payload * zeros(3,1)) / mTot;    % new centre of mass
    % parallel-axis theorem: shift both inertias to the new centre of mass
    dA = r3 - rTot;               % forearm CoM relative to the new CoM
    dB = zeros(3,1) - rTot;       % payload relative to the new CoM
    I  = dh(3).Ic + m3 * ((dA' * dA) * eye(3) - dA * dA') ...
                  + m_payload * ((dB' * dB) * eye(3) - dB * dB');
    dh(3).m  = mTot;
    dh(3).r  = rTot;
    dh(3).Ic = I;
end
end
