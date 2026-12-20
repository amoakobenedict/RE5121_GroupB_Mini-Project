%% params.m  -  RE5121 Group B: shared parameters for the 3-DOF arm
%
% One place for every number the team uses. Run it before simulating
% (the model's InitFcn callback calls it), and load it in every script.
%
% Units: SI throughout (m, kg, kg*m^2, rad, s).
% Joint order everywhere: q = [waist; shoulder; elbow]
% World frame: origin on the floor directly below the waist axis, z up.
%   This relies on the Transform block after World being set to
%   rotation +X 90 deg and translation [0 0 0].
%
% Source of the numbers: robot_arm_DataFile.m, exported from SolidWorks
% with the CAD (repo: abdelhalimbmd1-cpu/3dof-robot-arm-ctc, MIT licence).
% Geometry in section 3 was worked out from the joint frames in that file.

%% 1. Load the CAD data (creates smiData, which the Simscape blocks also use)
thisFolder = fileparts(mfilename('fullpath'));
run(fullfile(thisFolder, '..', 'model', 'robot_arm_DataFile.m'));

%% 2. General settings
g          = 9.80665;          % gravity, m/s^2
gravityVec = [0 0 -g];         % set the same value in the Mechanism Configuration block
Ts         = 1e-3;             % controller sample time, s (1 kHz)

%% 3. Geometry (m)
% Derived from the joint frames in the data file and checked at several poses.
% Arnold: confirm these against the Transform Sensor before building the DH table.
geom.h_waistJoint  = 0.15000;  % waist joint frame height above the floor
geom.d1            = 0.32151;  % shoulder axis height above the floor
geom.a1 = -0.01266;   % m, SIGNED: the shoulder axis sits 12.7 mm BEHIND the
                      % waist axis, on the opposite side from where the arm reaches
geom.L1            = 0.31687;  % shoulder axis to elbow axis
geom.L2            = 0.36000;  % elbow axis to tip frame (gripper point) 0.250 -> 0.360
geom.tipOffset     = [0 0 -0.360];  % tip frame in Link2's own CAD frame (the Rigid Transform I added -0.250 -> -0.360)
% The tip and both link centres of mass lie in the vertical plane through the
% waist axis, so the arm has no sideways offset.

% Conversion between Simscape joint angles (what the model and the controllers
% use) and Arnold's DH angles (what fk.m / ik.m use):
%     q_dh  = geom.dhSign .* q_sim + geom.dhOffset      (sim2dh.m)
%     q_sim = geom.dhSign .* (q_dh - geom.dhOffset)     (dh2sim.m)
% Found by matching the DH chain to the CAD joint frames: agrees to 0.004 mm.
% If the waist joint's B/F lines were swapped in the model, set dhSign(1) = +1
% (test_fk.m tells you which one is right).
geom.dhSign   = [-1; -1; -1];
geom.dhOffset = deg2rad([0; -41.1104; -48.8895]);

%% 4. Mass properties of the moving links
% Taken straight from smiData so they always match the Simscape model.
% com : centre of mass in the link's own CAD frame (m)
% I   : inertia about the centre of mass, axes parallel to the CAD frame (kg*m^2)
% Simscape stores products of inertia as [Iyz Izx Ixy]; the tensor is
%   [Ixx Ixy Izx; Ixy Iyy Iyz; Izx Iyz Izz].
% Charifa: these are in CAD frames. Move them into the DH frames for the dynamics.
partIndex = struct('waist', 1, 'shoulder', 2, 'elbow', 4);   % smiData.Solid index of each moving link
names     = {'waist', 'shoulder', 'elbow'};
partNames = {'base_joint', 'Link1', 'Link2'};
for k = 1:3
    s   = smiData.Solid(partIndex.(names{k}));
    MoI = s.MoI * 1e-6;        % kg*mm^2 -> kg*m^2
    PoI = s.PoI * 1e-6;        % [Iyz Izx Ixy] 
    link(k).name = partNames{k};           %#ok<SAGROW>
    link(k).mass = s.mass;                  % kg
    link(k).com  = s.CoM * 1e-3;            % mm -> m
    link(k).I    = [MoI(1) PoI(3) PoI(2);
                    PoI(3) MoI(2) PoI(1);
                    PoI(2) PoI(1) MoI(3)];
end
clear k s MoI PoI names partNames partIndex   % tidy up loop variables
% For reference (from the data file): base_joint 1.638 kg, Link1 3.256 kg,
% Link2 2.275 kg. The fixed base (3.888 kg) never moves, so it is left out.

%% 5. Payload
% Point mass at the tip frame. The test script sets m_payload before each run;
% if nothing has set it, use the nominal value.
if ~exist('m_payload', 'var')
    m_payload = 0.5;           % kg, actual payload in the simulation (0, 0.5 or 1.0)
end
m_payload_model = 0.5;         % kg, payload the computed-torque controller ASSUMES (never changes)

%% 6. Joints
% Joint angles of the CAD pose, as Simscape reads them (deg -> rad).
% This is where the arm starts if no other starting angles are set.
q_cad = deg2rad([smiData.RevoluteJoint(3).Rz.Pos;    % waist
                 smiData.RevoluteJoint(2).Rz.Pos;    % shoulder
                 smiData.RevoluteJoint(1).Rz.Pos]);  % elbow
% Note: if a joint's B and F connections were swapped in the model, its
% angle has the opposite sign to the value above.

% Joint ranges listed in the source repository's README (deg).
% TO CONFIRM: these use the README's own zero angles, which may differ from
% Simscape's zero and from our DH zero. Arnold converts them once the DH
% convention is fixed.
q_limits_readme_deg = [-180 180;    % waist
                        -90  90;    % shoulder
                       -120 120];   % elbow

%% 7. Values other members fill in (leave empty until agreed)
% Arnold - friction (section 'Friction levels' in the task doc)
friction.level = 'none';       % 'none' | 'low' | 'high'
friction.Fc    = [];           % Coulomb torque per joint, N*m (3x1 per level)
friction.b     = [];           % viscous coefficient per joint, N*m*s/rad
friction.vs    = 0.01;         % smoothing speed for tanh, rad/s

% Friction levels for the test campaign (agreed 18 Dec 2026; Benedict, for Arnold).
% Coulomb Fc = share x each joint's peak torque on the 1.0 kg cycle
% (Charifa's results/charifa_dynamics_check.mat). Viscous b is set so that
% b x top speed = Fc. frictionLevel.m reads these shares.
friction.share.none = 0;       % no friction
friction.share.low  = 0.05;    % 5% of peak: Fc = [0.045 0.74 0.27] N*m
friction.share.high = 0.15;    % 15% of peak: Fc = [0.134 2.23 0.817] N*m

% Charifa - motor torque limits
tauMax.normal = [1.1; 17.9; 6.6];   % N*m, 120% of peak (1.0 kg payload, planned cycle)
tauMax.tight  = [0.7; 11.8; 4.3];   % N*m, 80% of peak: for the saturation test

% Stations (agreed on Day 1), positions in the world frame, m
station.home = [0.35 0 0.45];
station.A    = [0.28 -0.28 0.10];
station.B    = [0.28 0.28 0.10];
station.lift = 0.10;   % approach height above A and B, m
seg.T = [2.0 1.0 0.5 1.0 2.0 1.0 0.5 1.0 2.0];   % s, in the order specified

%% 8. Control loop settings  (REPLACES the whole of section 8 in params.m)
% MATLAB Function blocks can only take plain numbers/arrays as parameters,
% so the values those blocks use are plain variables, not structures.

% Starting pose = home (Simscape joint angles, rad). Must match the first
% trajectory waypoint: use the value for the home option you chose.
q_home = deg2rad([0; -121.45; 62.17]);     % option B, home [0.35 0 0.45]
% q_home = deg2rad([0; -130.05; 71.60]);   % option A, home [0.30 0 0.45]

% Which controller and which sensors the loop uses
ctrl.mode   = 1;               % 1 = PID, 2 = computed-torque
sensor.mode = 1;               % 1 = perfect sensors, 2 = encoder model

% --- Independent-joint PID (Unit 5 method) ---
% J = diagonal of the mass matrix M(q) at a middle pose ("above A",
% payload 0.5 kg), worked out from the CAD mass data. Each joint is then
% treated as J*q'' = torque and given the response of a 2nd-order system.
ctrl.J    = [0.32; 0.41; 0.13];          % kg*m^2, effective inertia per joint
ctrl.wn   = 30;                          % rad/s, natural frequency (same for computed-torque); tuned 17 Dec
ctrl.zeta = 1;                           % damping ratio (critically damped: no overshoot)
ctrl.Kp = ctrl.J * ctrl.wn^2;            % N*m/rad   -> [288; 369; 117]
ctrl.Kd = 2*ctrl.zeta*ctrl.wn * ctrl.J;  % N*m*s/rad -> [19.2; 24.6; 7.8]
ctrl.Ki = ctrl.J * ctrl.wn^3 / 10;       % N*m/(rad*s) -> [864; 1107; 351]
% Ki: small enough to keep the loop stable (limit is 2*J*wn^3, 20x larger),
% big enough to remove the gravity sag in well under a second.
ctrl.N  = 100;                           % rad/s, derivative filter (only used by the Simulink PID block)

% Plain copies for the pid_ctrl MATLAB Function block (blocks cannot take structures)
pidKp = ctrl.Kp;  pidKi = ctrl.Ki;  pidKd = ctrl.Kd;

% Computed-torque gains (same wn, critically damped)
KpCT = ctrl.wn^2 * ones(3,1);            % used by the CTC MATLAB Function block
KvCT = 2*ctrl.wn * ones(3,1);

% Torque limit placeholder until Charifa sets the real ones
if isempty(tauMax.normal), tauMax.normal = [50; 50; 50]; end   % N*m
tauMax.active = tauMax.normal;           % the limit the model uses this run

% Friction placeholder until Arnold sets the levels: no friction
if isempty(friction.Fc), friction.Fc = zeros(3,1); end
if isempty(friction.b),  friction.b  = zeros(3,1); end
fric_Fc = friction.Fc(:);                % used by the Friction MATLAB Function block
fric_b  = friction.b(:);
fric_vs = friction.vs;

%% 9. A new section for the encoder (used by Arnold's encoder block):
encoderCounts  = 4096;    % counts per turn
encoderTs      = Ts;      % s, encoder sample time = controller sample time (1 kHz)
encoderTauFilt = 0.01;    % s, speed filter time constant
encoderOn      = 1;       % keep at 1: the Sensors switch (sensor.mode) picks perfect vs encoder
