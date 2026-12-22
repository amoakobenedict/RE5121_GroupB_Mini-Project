%% PID versus Computed-Torque Control of a 3-DOF Arm under Payload and Friction Mismatch
% *RE5121 Foundations of Robotics: Mini-Project Report, Group B*
%
% Benedict Amoako, Arnold Kimkpe, Charifa Bance
%
% Lecturer: Dr. Amin A. M. Fadlalla, Academic City University
%
% December 2026
%

evalc('setup_sim');                          % params, trajectory, dynamics model (output hidden)
resDir = fullfile(fileparts(which('runCampaign')), 'results');
P  = load(fullfile(resDir, 'campaign_perfect_normal.mat'));   % main campaign
E  = load(fullfile(resDir, 'campaign_encoder_normal.mat'));   % encoder campaign
Tt = load(fullfile(resDir, 'campaign_perfect_tight.mat'));    % tight torque limit
D  = load(fullfile(resDir, 'charifa_dynamics_check.mat'));    % dynamics check, torque limits
colPID = [0.12 0.47 0.71];  colCTC = [0.85 0.37 0.01];

%% Summary
% A simulated three-joint arm (waist, shoulder, elbow) carries a payload
% from station A to station B and back to home in an 11 s cycle. Two
% controllers follow the same path at the same response speed
% ($\omega_n = 30$ rad/s): independent-joint PID, and computed-torque
% control (CTC) built on a Newton-Euler model of the arm. CTC's model always
% assumes a 0.5 kg payload and no joint friction; the simulated arm carries
% 0, 0.5 or 1.0 kg and has no, low or high friction, giving 18 test runs.
%
% *Main result.* When its model matches the arm, CTC tracks the path about
% 50 times more accurately than PID (0.02 mm against 0.81 mm RMS tip error).
% As soon as the payload or the friction differs from what it assumes, CTC
% is 2 to 5 times *less* accurate than PID, because it has no integral term
% to make up the torque its model leaves out. The size of each error was
% predicted from the dynamics model before it was compared with the
% simulation, and the predictions match.

%% 1. Introduction and aim
% Computed-torque control cancels the arm's nonlinear dynamics with a model
% of the arm, so in theory every joint behaves like a simple, fixed linear
% system whatever the pose or speed. Independent-joint PID ignores the
% coupling between joints and treats each one as a fixed inertia. The
% textbook trade-off is that CTC is more precise but depends on its model
% being right.
%
% *Aim:* to measure that trade-off on a realistic arm: how much more
% accurate CTC is when its model is right, and how much of the advantage is
% lost when the payload changes and the joints have friction the controller
% does not know about.
%
% *Objectives:*
%
% * build a Simscape Multibody model of a 3-DOF arm from CAD, with joint friction, a payload and an encoder model;
% * derive and verify its kinematics, trajectory and dynamics;
% * design PID and CTC to the same response speed;
% * compare them over 2 controllers x 3 payloads x 3 friction levels, with perfect and realistic sensors and with normal and tight motor limits;
% * explain every loss of accuracy.

%% 2. System architecture
% The arm is the waist-shoulder-elbow arm of the open-source repository
% abdelhalimbmd1-cpu/3dof-robot-arm-ctc (MIT licence). Only its CAD and
% data files were used; the model was rebuilt with |smimport| and all code
% was written by the group. Masses and inertias come from the CAD data
% file. A gripper frame 0.360 m from the elbow axis carries the payload as a
% point mass.
%
% The closed loop (Figure 1) runs:
%
% $$\mbox{Trajectory} \rightarrow \mbox{Controller (1 kHz)} \rightarrow \mbox{torque limit} \rightarrow -\,\mbox{friction} \rightarrow \mbox{Simscape arm} \rightarrow \mbox{sensors} \rightarrow \mbox{Controller}$$
%
% * *Controller:* an atomic subsystem sampled at 1 kHz holds both controllers; |ctrl.mode| selects PID (1) or CTC (2).
% * *Torque limit:* a Saturation block at |tauMax.active| (motor limits).
% * *Friction:* computed from the true joint speed and subtracted after the motor limit, because friction belongs to the arm, not the motor.
% * *Sensors:* |sensor.mode| selects perfect sensing (1) or a 4096-count encoder model (2).
% * *Solver:* variable-step |daessc| (stiff), maximum step 1 ms.
% * *Parameters:* every number is in one file, |params/params.m|, and |setup_sim| must be run before each simulation.

try
    open_system('robot_arm');
    modelPng = fullfile(resDir, 'model_top.png');
    print('-srobot_arm', '-dpng', '-r150', modelPng);
    figure('Position', [100 100 1000 420]);
    image(imread(modelPng));  axis image off
catch
    disp('[Model picture not available: insert a screenshot of robot_arm.slx here]');
end

%%
% *Figure 1.* Top level of the Simulink model |robot_arm.slx|.
%
% The task is a pick-and-place cycle through these points (world frame,
% floor below the waist axis, z up):

stations = table(["Home"; "Station A"; "Station B"], ...
    [station.home(1); station.A(1); station.B(1)], ...
    [station.home(2); station.A(2); station.B(2)], ...
    [station.home(3); station.A(3); station.B(3)], ...
    round(rad2deg([traj.qWay(:,1)'; traj.qWay(:,3)'; traj.qWay(:,7)']), 2), ...
    'VariableNames', {'Point', 'x_m', 'y_m', 'z_m', 'JointAngles_deg'});
tableFig(stations, 40);

%%
% Each move is a quintic polynomial per joint (zero speed and acceleration at
% both ends): home to above A 2 s, down 1 s, pause 0.5 s, up 1 s, above A
% to above B 2 s, down 1 s, pause 0.5 s, up 1 s, back home 2 s. Above A and
% B are 0.10 m higher than the stations.

%% 3. Frames, kinematics and trajectory
% Everything built on top of this section - the trajectory, the Jacobian,
% the holding-torque check - stands or falls on getting the frames right
% first, so this is where the project starts.
%
% *DH frames.* Classic Denavit-Hartenberg, frame 0 on the floor directly
% under the waist axis, z up. Frame 1's z-axis is twisted 90 degrees off
% the waist axis, so the shoulder and elbow axes come out horizontal and
% parallel to each other, which matches how the arm actually moves: the
% waist turns the whole arm, and the shoulder and elbow swing it up and
% down in that plane. The numbers come straight from the CAD joint
% frames: $a_1 = -0.01266$ m - the shoulder axis sits 12.7 mm *behind* the
% waist axis, not in front of it, and getting that sign wrong sends the
% inverse kinematics looking for solutions on the wrong side of the arm -
% $\alpha_1 = 90^\circ$, $d_1 = 0.32151$ m, $L_1 = 0.31687$ m and $L_2 =
% 0.360$ m.
%
% *DH angles are not the same as Simscape's own joint angles.* The two
% differ by a fixed sign and offset per joint, $q_{dh} = s \circ q_{sim} +
% q_0$ with $s = [-1, -1, -1]$ and $q_0 = [0, -41.11, -48.89]^\circ$
% (|sim2dh.m|, |dh2sim.m|). This came to light when the first version of
% |fk.m| and the CAD model put the tip up to 0.98 m apart for the same
% set of angles - a large, constant-looking error that pointed at a
% convention mismatch rather than a maths mistake. Matching the DH chain
% to the CAD joint frames at 60 random poses confirmed it, with the two
% agreeing to 0.004 mm once converted. Every signal inside the control
% loop uses Simscape angles; the DH convention exists only underneath the
% kinematics and the Jacobian.
%
% *Forward kinematics* (|fk.m|) walks the DH chain to the tip position,
% rotation matrix, Euler angles and a quaternion, taking |geom| as an
% input so there is one source of truth for the geometry. Checked against
% the real model's own |simscape.multibody.KinematicsSolver| at 100
% random poses: largest error 0.004 mm (|test_fk|), which is rounding in
% the link lengths rather than anything wrong with the kinematics itself.
%
% *Inverse kinematics* (|ik.m|) takes the waist angle from
% |atan2(y,x)|, with a second "reach over the top" branch at waist + pi,
% and gets the shoulder and elbow from the standard two-link planar
% solution (the law of cosines on the reach and height measured from the
% shoulder axis). It works out every reachable, in-limits combination and
% keeps whichever one is closest to the current pose, so the arm does not
% flip between elbow-up and elbow-down from one waypoint to the next. IK
% followed by FK returns the same point to within 4e-16 m over 200 random
% poses (|test_ik|).
%
% *Trajectory* (|buildTrajectory.m|) runs |ik.m| at every waypoint, each
% one seeded from the last so the same elbow-up branch is kept all the
% way round the cycle, and fits one quintic polynomial per joint per move
% (zero speed and acceleration at both ends); |evalTrajectory.m| then
% gives the desired angle, speed and acceleration at any time. Every
% waypoint is hit exactly, speed and acceleration are zero at every one of
% them, and there is no position jump across a segment boundary
% (|test_trajectory|); in the full simulation with PID the tip passes
% within 0.15 mm of A and B.

dhTable = table((1:3)', [geom.a1; geom.L1; geom.L2], [90; 0; 0], [geom.d1; 0; 0], ...
    ["q1 (waist)"; "q2 (shoulder)"; "q3 (elbow)"], ...
    'VariableNames', {'Link', 'a_m', 'alpha_deg', 'd_m', 'theta'});
tableFig(dhTable, 40);

%% 4. Joint friction and encoder models
% Both of these sit between the controller and the arm: friction acts on
% every joint whether or not the controller knows about it, and the
% encoder is what a real controller actually gets to see, instead of the
% perfect angle Simscape reports everywhere else in this project.
%
% Each joint's friction torque is a viscous part plus a smoothed Coulomb part:
%
% $$\tau_f = b\,\dot{q} + F_c \tanh\!\left(\dot{q}/v_s\right), \qquad v_s = 0.01\ \mbox{rad/s}$$
%
% The tanh replaces the jump at zero speed, which keeps the solver stable.
% Coulomb levels are a share of each joint's peak torque on the 1.0 kg cycle
% (low 5 percent, high 15 percent); peak rather than holding torque is used
% because the waist carries no gravity load. $b$ is set so the viscous part
% equals $F_c$ at the joint's top speed, so at full speed "high" friction is
% about 30 percent of peak torque.
%
% The block version (|friction_block.slx|) is a thin wrapper around
% |frictionTorque.m| - one input, the measured joint speed, one output,
% the resisting torque - so the standalone tests and the copy inside
% |robot_arm.slx| can never disagree with each other. In the loop it is
% added in after the motor's torque limit, not before: friction belongs to
% the arm, not something the motor's saturation should be allowed to hide.

[FcLow, bLow]   = frictionLevel('low',  friction);
[FcHigh, bHigh] = frictionLevel('high', friction);
frictionLevels = table(["Waist"; "Shoulder"; "Elbow"], round(FcLow, 3), round(bLow, 3), ...
    round(FcHigh, 3), round(bHigh, 3), ...
    'VariableNames', {'Joint', 'Fc_low_Nm', 'b_low_Nms', 'Fc_high_Nm', 'b_high_Nms'});
tableFig(frictionLevels, 40);

%%
% The encoder rounds each angle to 4096 counts per turn (0.088 degrees),
% samples at 1 kHz and estimates speed with a backward difference run
% through a 10 ms low-pass filter, rather than a plain difference, which
% would turn every half-count quantisation step into a speed spike. One
% count moves the gripper by up to about 1 mm - this is the floor on how
% close either controller can get to a station once the payload and
% friction errors are otherwise dealt with. |test_friction|, |test_encoder|
% and the block tests confirm both models match their own formulas
% exactly.
%
% *Check against the real model.* A formula only matters if the Simulink
% block built from it behaves the same way inside the actual arm. The
% friction block is the easier of the two to isolate: spin the waist
% joint alone at a constant 0.5 rad/s, with the shoulder and elbow held at
% home. The waist carries no gravity load at any angle, so at a genuinely
% constant speed the only torque left in its equation of motion is
% friction, with nothing to subtract out by hand to get the comparison
% number. Driving |robot_arm.slx| this way and comparing the logged
% friction torque against |frictionTorque.m| at the measured steady speed
% gave 0.1797 N m against an expected 0.1797 N m - 0.00 percent error,
% comfortably inside the 5 percent the task asked for (|test_friction_simscape|).

%% 5. Dynamics and the check against Simscape
% Computed-torque control needs, at every millisecond, the torque each joint
% must produce for a given position, speed and acceleration. This is the
% inverse dynamics of the arm.
%
% *Link data in DH frames.* The CAD data file gives each link's mass
% (base joint 1.638 kg, link 1 3.256 kg, link 2 2.275 kg), centre of mass
% and inertia, each in its own CAD frame. |linkParamsDH.m| moves them into
% the DH frames of Section 3: the centre of mass is rotated and shifted, and
% the inertia is rotated as $I_{DH} = R\,I_{CAD}\,R^T$. The payload is added
% to link 3 as a point mass at the gripper, 0.360 m from the elbow axis,
% with the parallel-axis theorem.
%
% *Recursive Newton-Euler* (|rne.m|, Unit 4 of the lectures). The torques
% are computed in two passes along the chain:
%
% * *Outward pass, base to gripper:* the angular velocity and acceleration of each link, then the linear acceleration of each frame and centre of mass. Gravity is included by giving the base an upward acceleration $g = 9.80665$ m/s^2, so no separate gravity term is needed.
% * *Inward pass, gripper to base:* Newton ($F = m\,a_c$) and Euler ($N = I\dot{\omega} + \omega \times I\omega$) for each link, then the force and moment it passes to the link below. Each joint torque is the moment about that joint's axis.
%
% |rne| takes Simscape joint angles and returns Simscape joint torques, so
% the control loop needs no angle conversion. Friction is left out on
% purpose: the computed-torque controller must not know about it. One call
% takes about 0.09 ms, well inside the 1 ms control period. The same model
% gives the three terms of the equation of motion (|dynamicsTerms.m|):
%
% $$\tau = M(q)\ddot{q} + C(q,\dot{q})\dot{q} + G(q)$$
%
% with $G(q) = \mathrm{rne}(q,0,0)$, $C(q,\dot q)\dot q = \mathrm{rne}(q,\dot q,0) - G(q)$
% and column $k$ of $M(q)$ equal to $\mathrm{rne}(q,0,e_k) - G(q)$.
%
% *How the model was checked.* Four independent checks, from simple to complete:
%
% * *Hand check* (|test_rne|): arm stretched horizontally at rest, 1.0 kg payload. Newton-Euler gives 12.923 N m at the shoulder and 2.804 N m at the elbow, exactly weight times lever arm worked out by hand.
% * *Lagrange cross-check* (|lagrangeCheck|): $M(q)$ is rebuilt from the kinetic energy and $G(q)$ from the potential energy, using only the DH chain. Largest differences: $M$ 5.7e-15 kg m^2, $G$ 6.5e-9 N m, full torque at 20 random states 6.1e-9 N m. A first version failed (1.5e-3 N m) because it differentiated a numerical Jacobian twice; the exact geometric Jacobian fixed it.
% * *Physical sanity checks:* $M(q)$ is symmetric and positive definite at 200 random poses (smallest eigenvalue 0.019 kg m^2), and $G(q)$ equals the slope of the potential energy to within 5e-9 N m.
% * *Against Simscape* (|simscapeDynamicsCheck|): the Simscape arm is run over the full cycle with friction off, logging the torque it receives and its motion; |rne| is then evaluated on that same motion. The two agree to within 0.024 percent of peak torque for every payload, about 100 times inside the 2 percent target (table below, Figure 2). The group model file is never modified by this test.
%
% Benedict also compared $M(q)$ and $G(q)$ with a calculation built directly
% from the CAD joint frames at 16 poses (largest differences 1.1e-5 kg m^2
% and 5e-6 N m), which rules out a frame error that tests of the code
% against itself could not catch.

pct = reshape([D.res.pct], 3, []).';
dynamicsCheck = table([D.res.payload]', round(pct, 3), ...
    round(reshape([D.res.peakPlan], 3, []).', 2), ...
    'VariableNames', {'Payload_kg', 'RMSdiff_pctOfPeak', 'PeakTorque_Nm'});
tableFig(dynamicsCheck, 40);

figure('Position', [100 100 900 600]);
image(imread(fullfile(resDir, 'charifa_torque_comparison.png')));  axis image off

%%
% *Figure 2.* Joint torques from Newton-Euler against Simscape over one
% cycle, 1.0 kg payload: the curves overlap.

%% 6. Motor torque limits
% A motor limit should come from what the task needs. |simscapeDynamicsCheck|
% evaluates |rne| along the *planned* cycle, without friction, for each
% payload. This gives the torque the motors must deliver to follow the path,
% independent of how the controllers are tuned. The peak torque of each
% joint (N m, waist / shoulder / elbow) is:
%
% * 0 kg: 0.539 / 10.578 / 2.409
% * 0.5 kg: 0.717 / 12.710 / 3.926
% * 1.0 kg: 0.894 / 14.842 / 5.444
%
% The limits are sized on the heaviest case, 1.0 kg:
%
% * *Normal limit* = 120 percent of peak, rounded up to 0.1 N m: [1.1, 17.9, 6.6] N m. The 20 percent margin leaves room for the feedback corrections of the controller and for model error. With the PID loop in Simscape the elbow already needed 6.57 N m, against 5.44 N m planned.
% * *Tight limit* = 80 percent of peak, rounded down: [0.7, 11.8, 4.3] N m. It is deliberately below what the cycle needs, so the controllers must saturate; it is used for the saturation test (Section 10.3).
%
% *What the numbers show.* The shoulder needs by far the most torque, because
% it holds both links and the payload against gravity. Its RMS torque is
% 84 percent of its peak: the load is an almost constant gravity load, so a
% real shoulder motor must be sized on its continuous torque, not only its
% peak. The waist needs less than 1 N m because its axis is vertical: it
% only accelerates the arm and never carries weight. Each extra 0.5 kg of
% payload adds about 2.1 N m at the shoulder and 1.5 N m at the elbow.

motorLimits = table(["Waist"; "Shoulder"; "Elbow"], round(D.peak(:), 3), round(D.rmsT(:), 3), ...
    round(D.topSpeed(:), 3), D.limNormal(:), D.limTight(:), ...
    'VariableNames', {'Joint', 'Peak_Nm', 'RMS_Nm', 'TopSpeed_rads', 'Normal_Nm', 'Tight_Nm'});
tableFig(motorLimits, 40);

%% 7. Controller design
% *Independent-joint PID.* Each joint is treated as a single inertia,
% $J\ddot{q} = \tau$, with $J$ taken from the diagonal of $M(q)$ at a pose in
% the middle of the cycle (above A, 0.5 kg): $J = [0.32, 0.41, 0.13]$
% kg m^2. The gains give each joint a critically damped response:
%
% $$K_p = J\omega_n^2, \qquad K_d = 2\zeta\omega_n J, \qquad K_i = J\omega_n^3/10, \qquad \zeta = 1$$
%
% $K_i$ is 20 times below the stability limit $2J\omega_n^3$ but still
% removes gravity sag in well under a second. The control law
% (|pid_ctrl.m|) uses the measured speed for damping, and clamping
% anti-windup stops the integral while the torque is at its limit:
%
% $$\tau = K_p e + K_i \int e\,dt + K_d(\dot{q}_d - \dot{q})$$
%
% *Computed-torque control.* CTC uses the full model to choose the torque
% that gives the joints a chosen error response:
%
% $$\tau = M(q)\left(\ddot{q}_d + K_v\dot{e} + K_p e\right) + C(q,\dot{q})\dot{q} + G(q), \qquad K_p = \omega_n^2, \ K_v = 2\omega_n$$
%
% computed in one call to the Newton-Euler model (|ctc_torque.m|), with
% the payload fixed at 0.5 kg and no friction.
%
% *Choosing* $\omega_n$. On the full cycle (PID, 0.5 kg, no friction) the
% tip error falls roughly as $1/\omega_n^2$, while the peak torque does not
% change, so the motor limit does not restrict $\omega_n$; encoder noise in
% the torque does. $\omega_n = 30$ rad/s was chosen for both controllers.

wnSweep = table([20; 25; 30], [2.34; 1.31; 0.81], [4.79; 2.59; 1.56], [0.65; 0.30; 0.15], ...
    'VariableNames', {'wn_rads', 'TipRMS_mm', 'TipMax_mm', 'TipAtA_mm'});
tableFig(wnSweep, 40);
pidGains = table(["Waist"; "Shoulder"; "Elbow"], ctrl.J, round(ctrl.Kp, 1), round(ctrl.Kd, 1), round(ctrl.Ki, 0), ...
    'VariableNames', {'Joint', 'J_kgm2', 'Kp_Nm_per_rad', 'Kd_Nms_per_rad', 'Ki_Nm_per_rads'});
tableFig(pidGains, 40);

%%
% *Step tests* ($\omega_n$ = 20 rad/s, 10 degree step on one joint): overshoot
% 13 to 18 percent, settling 0.25 to 0.71 s, no final error. The overshoot
% comes from the zero that error-based damping adds, and helps PID follow a
% moving target. A fast shoulder step pulls the elbow 2.65 degrees off
% target: the coupling that independent-joint PID ignores. Clamping
% anti-windup settled 23 percent faster than none in a saturated step.
%
% *Fairness rules.* Both controllers get the same trajectory, the same
% $\omega_n$, the same torque limits and the same sensors. Both were tuned
% on the nominal case (0.5 kg, no friction) and the gains were then frozen
% for every test.

%% 8. Test plan
% |runCampaign.m| runs one full cycle for every combination of:
%
% * controller: PID, CTC;
% * payload carried: 0, 0.5 or 1.0 kg (CTC always assumes 0.5 kg);
% * joint friction: none, low, high (CTC always assumes none).
%
% That is 18 runs, repeated three times: perfect sensors with the normal
% limit (main result), the 4096-count encoder with the normal limit, and
% perfect sensors with the tight limit. Each run starts with a 2 s hold at
% home, so the PID integral can take up gravity, and errors are measured
% after it. For each run the script logs the RMS and largest tip error, the
% tip error at the end of the pauses at A and B, the joint errors, the peak
% torque and the time spent at the torque limit. The tip error is the
% distance between the measured gripper position and the forward
% kinematics of the desired joint angles.
%
% *What "model mismatch" means.* CTC's model is exact in everything except
% two quantities the tests change on purpose:

mismatch = table(["Link masses, inertias, lengths"; "Payload at the gripper"; "Joint friction"], ...
    ["CAD data (Newton-Euler)"; "0.5 kg"; "none"], ...
    ["same CAD data in Simscape"; "0, 0.5 or 1.0 kg"; "none, low or high"], ...
    ["exact (within 0.024 percent)"; "mismatch at 0 and 1.0 kg"; "mismatch when on"], ...
    'VariableNames', {'PartOfModel', 'CTC_assumes', 'Arm_has', 'Match'});
tableFig(mismatch, 30);

%%
% "Model correct" therefore means 0.5 kg with no friction: the one condition
% in nine where CTC knows everything about the arm. The others stand in for
% a real robot carrying an object of unknown weight, or with gearbox
% friction that changes with wear and temperature. PID has no model, so it
% cannot be mismatched in this sense; its integral builds up whatever torque
% is missing.

%% 9. Results
% Table: tip error with perfect sensors and the normal limit (mm). "Station"
% is the mean of the errors at A and B at the end of the pauses.

resultsPerfect = campaignTable(P.T);
tableFig(resultsPerfect);

barsByFriction(P.T, {'TipRMS_mm'}, 'Tip RMS error (mm)', ...
    'Perfect sensors, normal limit: RMS tip error over the cycle', colPID, colCTC);

%%
% *Figure 3.* RMS tip error for all 18 runs, log scale. CTC is far better
% only at 0.5 kg with no friction.

barsByFriction(P.T, {'TipA_mm', 'TipB_mm'}, 'Tip error at A and B (mm)', ...
    'Perfect sensors, normal limit: error at the end of the pauses', colPID, colCTC);

%%
% *Figure 4.* Tip error at the stations at the end of each pause, log scale.

plotTimeCases(P, colPID, colCTC, {0.5, "none", 'Model correct: 0.5 kg, no friction'; ...
                                  1.0, "high", 'Model mismatch: 1.0 kg, high friction'});

%%
% *Figure 5.* Tip error over one cycle in the best and the worst condition.
%
% *Findings.*
%
% # *CTC wins only when its model is exactly right:* 0.02 mm against PID's 0.81 mm, about 50 times better. In the other 8 conditions PID is more accurate, by 1.7 to 4.6 times.
% # *The direction of the payload error does not matter:* 0.5 kg too light or too heavy gives CTC the same 3.2 to 3.3 mm.
% # *PID barely notices the payload* (0.71 to 0.97 mm from 0 to 1.0 kg); friction affects it more.
% # *Friction costs CTC far more than PID:* at 0.5 kg, 0.02 to 4.57 mm for CTC against 0.81 to 1.43 mm for PID.
% # At 0.5 kg with low friction CTC is slightly better at the stations but worse over the cycle.
%
% *With the encoder.* The ranking is unchanged, but both controllers stop
% near 0.4 mm at the stations, the encoder's resolution, so in the nominal
% case CTC is 2 times better instead of 50:

resultsEncoder = campaignTable(E.T);
tableFig(resultsEncoder);

%%
% The encoder also adds a torque ripple of about 3 N m while the joints move
% (each count step is seen in the speed estimate). It does not change the
% accuracy and affects both controllers equally.

%% 10. Failure analysis
% Each loss of accuracy was predicted from the dynamics model at station A
% and compared with the simulation.
%
% *10.1 Payload mismatch.* At standstill CTC's feedback has to supply the
% gravity torque its model gets wrong, which needs an error:
%
% $$M(q)\,K_p\,e = G_{actual}(q) - G_{model}(q) \quad\Rightarrow\quad e = \left(K_p M(q)\right)^{-1}\Delta G(q)$$

qA = traj.qWay(:,3);
Kp = ctrl.wn^2;
[M5, ~, G5] = dynamicsTerms(qA, zeros(3,1), 0.5, rob);
Jtip = tipJacobian(qA, geom);
pay = [0; 1.0];  dG = zeros(2,3);  eDeg = zeros(2,3);  predTip = zeros(2,1);  measTip = zeros(2,1);
for k = 1:2
    [~, ~, Gm] = dynamicsTerms(qA, zeros(3,1), pay(k), rob);
    e = (Kp * M5) \ (Gm - G5);
    dG(k,:) = (Gm - G5)';  eDeg(k,:) = rad2deg(e)';
    predTip(k) = 1000 * norm(Jtip * e);
    measTip(k) = mean([pickT(P.T, "CTC", pay(k), "none", 'TipA_mm'), pickT(P.T, "CTC", pay(k), "none", 'TipB_mm')]);
end
payloadMismatch = table(pay, round(dG, 2), round(eDeg, 3), round(predTip, 2), round(measTip, 2), ...
    'VariableNames', {'Payload_kg', 'DeltaG_Nm', 'PredictedJointError_deg', 'PredictedTip_mm', 'MeasuredTip_mm'});
tableFig(payloadMismatch, 40);

%%
% The prediction matches the simulation to within 0.02 mm, so the payload
% mismatch explains all of CTC's offset. It does not shrink during the
% pause, because CTC has no integral term; raising $\omega_n$ would shrink it
% as $1/\omega_n^2$, at the cost of more encoder noise in the torque.
%
% *10.2 Joint friction.* Near standstill a joint only moves again when the
% controller's push $M K_p e$ exceeds $F_c$, so it can stop anywhere inside a
% band around the target. The band edge is $e = (K_p M)^{-1} F_c$, with each
% joint's sign set by the direction it arrives from:

lev = ["low"; "high"];  bandLo = zeros(2,1);  bandHi = zeros(2,1);  measF = zeros(2,1);
for k = 1:2
    Fc = frictionLevel(char(lev(k)), friction);
    r = [];
    for s2 = [-1 1]
        for s3 = [-1 1]
            r(end+1) = 1000 * norm(Jtip * ((Kp * M5) \ (Fc(:) .* [0; s2; s3]))); %#ok<AGROW>
        end
    end
    bandLo(k) = min(r);  bandHi(k) = max(r);
    measF(k) = mean([pickT(P.T, "CTC", 0.5, lev(k), 'TipA_mm'), pickT(P.T, "CTC", 0.5, lev(k), 'TipB_mm')]);
end
frictionBand = table(lev, round([bandLo bandHi], 2), round(measF, 2), ...
    'VariableNames', {'Friction', 'PredictedBandEdge_mm', 'MeasuredCTC_mm'});
tableFig(frictionBand, 40);

%%
% Both measurements lie inside the band, below its edge: the tanh in the
% friction model acts near zero speed as a very strong damper rather than a
% true lock, so the joint keeps creeping towards the target during the
% pause. PID's integral does overcome friction, but needs about as long as
% the 0.5 s pause to build up the extra torque, so it still ends about 1.6
% mm short at the stations under high friction.
%
% *10.3 Torque limit below the holding torque.* With the tight limit both
% controllers fail. The cycle is slow, so almost all of the shoulder torque
% holds up weight, and the tight limit is below the torque needed just to
% hold the arm still (values in bold exceed it):

poses = ["Home, elbow"; "Above A, shoulder"; "Station A, shoulder"];
qPose = traj.qWay(:, [1 2 3]);  jointOf = [3 2 2];
hold_ = zeros(3,3);
for i = 1:3
    for k = 1:3
        [~, ~, G] = dynamicsTerms(qPose(:,i), zeros(3,1), (k-1)*0.5, rob);
        hold_(i,k) = abs(G(jointOf(i)));
    end
end
holdingTorque = table(poses, round(hold_, 1), tauMax.tight(jointOf(:)), ...
    'VariableNames', {'Pose', 'Holding torque N m (0 / 0.5 / 1.0 kg)', 'TightLimit_Nm'});
tableFig(holdingTorque, 40);

plotTimeCases(Tt, colPID, colCTC, {0.5, "none", 'Tight limit: 0.5 kg, no friction'; ...
                                   1.0, "high", 'Tight limit: 1.0 kg, high friction'});

%%
% *Figure 6.* Tip error over one cycle with the tight limit. With 0.5 kg,
% PID loses hold at A and at B but recovers each time the arm lifts; CTC
% never recovers.

plotTightJoints(Tt, colPID, colCTC);

%%
% *Figure 7.* Shoulder and elbow errors with the tight limit, 0.5 kg, no
% friction. Under PID only the shoulder sags; under CTC the shoulder and
% elbow are driven apart.
%
% The difference comes from the coupling in CTC's torque. The mass matrix
% links the shoulder to the elbow; once the shoulder falls behind, the term
% $M_{32} K_p e_2$ alone demands far more elbow torque than the limit allows:

couplingElbowTorque_Nm = round(M5(3,2) * Kp * deg2rad(8), 1)   % for an 8 degree shoulder error at A

%%
% The elbow saturates and is pushed off its own target, the folded arm then
% needs even more torque, and the error feeds itself. PID's loops are
% independent, so a shoulder error never reaches the elbow's command.
% Coupling that helps CTC when torque is available becomes its failure path
% when it is not. No controller can make torque the motor does not have:
% motors for this task must be sized on the holding torque at the stations,
% plus friction, plus a margin.
%
% *10.4 What limits PID.* Its integral removes payload and friction errors
% given time. What remains is lag behind the moving target (0.8 mm RMS at
% $\omega_n$ = 30 rad/s), too little pause time for the integral under high
% friction, the encoder's resolution (about 0.4 mm), and the coupling and
% changing inertia it ignores (the waist inertia varies about five times over
% the cycle and payloads).

%% 11. Conclusions and further work
% * CTC is the better controller only when its model is complete: payload known and friction compensated. Then it is about 50 times more accurate than PID with perfect sensors, and 2 times with a realistic encoder.
% * A 0.5 kg payload error, or friction of 5 to 15 percent of peak torque, is enough to make it 2 to 5 times worse than PID, because it has no integral action.
% * Under motor saturation CTC's joint coupling makes it fail worse than PID, which recovers once torque is available again.
% * The errors were predicted from the model to within 0.02 mm (payload) and inside the predicted band (friction), so the explanation is quantitative, not only qualitative.
%
% *Further work:* add an integral term or a friction-compensation term to
% CTC and repeat the campaign; estimate the payload online; size the motors
% on holding torque and re-run the saturation test.

%% 12. Risk assessment

risks = table( ...
    ["Source model files saved in a newer MATLAB release"; ...
     "Different angle conventions (CAD, Simscape, DH)"; ...
     "Stale parameters or cached model data"; ...
     "Team members on different MATLAB releases"; ...
     "Late hand-offs between members"; ...
     "Tight limit makes the arm uncontrollable"], ...
    ["Could not open the author's .slx files"; ...
     "Tip error up to 0.98 m between fk.m and the CAD"; ...
     "Tests silently use old values"; ...
     "Charifa (R2023a) cannot open R2024b models"; ...
     "Campaign slips into the last day"; ...
     "Saturation test shows collapse, not a controller comparison"], ...
    ["Rebuilt the model from CAD with smimport"; ...
     "sim2dh/dh2sim conversion, checked by test_fk to 0.004 mm"; ...
     "setup_sim before every run; clear robotModel"; ...
     "Model exported to R2023a after each change"; ...
     "Daily check-ins; Benedict covered friction levels"; ...
     "Analysed with holding torques; reported as a failure case"], ...
    'VariableNames', {'Risk', 'Consequence', 'Mitigation'});
tableFig(risks, 30);

%% 13. Individual contributions
%
% * *Benedict Amoako:* control loop, PID and CTC, test campaign, failure analysis, integration, report assembly
% * *Arnold Kimkpe:* frames, kinematics, trajectory, friction and encoder models (Sections 3 and 4), and the Jacobian and statics check. I wrote the DH frames and |fk.m| / |ik.m|, the trajectory generator (|buildTrajectory.m|, |evalTrajectory.m|), the friction model (|frictionTorque.m|) and the encoder model (|encoderStep.m|), each as a plain function with a thin Simulink block wrapper around it so there is only one place the maths can go wrong. Benedict found, during his review, that my DH angles were not Simscape's own joint angles and wrote the conversion (|sim2dh.m|, |dh2sim.m|) that the rest of my files now use. I also derived the 3x3 geometric Jacobian (|jacobian.m|), checked it against finite differences of my own forward kinematics, confirmed the planned cycle stays well clear of singular poses, and cross-checked the Jacobian-transpose holding torques against Charifa's Newton-Euler model to within 6e-6 N m. My own machine has no Simscape licence, so the checks that need the real |robot_arm.slx| model - matching |fk.m| against it, and the friction spin-up test above - were run on a machine that has one; I wrote both test scripts and checked the results against my own formulas. I kept the engineering notebook entries for all of this, dated 16 to 20 December.
% * *Charifa Bance:* arm dynamics and motor sizing (Sections 5 and 6). I moved the CAD link data into the DH frames (|linkParamsDH.m|), wrote the recursive Newton-Euler model and its helpers (|rne.m|, |rneCore.m|, |robotModel.m|, |dynamicsTerms.m|) used by the computed-torque controller, and wrote the tests that check it by hand, against Lagrange and against the Simscape arm (|test_linkParamsDH|, |test_rne|, |lagrangeCheck|, |simscapeDynamicsCheck|). I found and fixed the numerical-Jacobian error in the Lagrange check, computed the peak and RMS torques of the cycle and set the normal and tight motor limits used in the campaign. I ran my tests on the lab PC in MATLAB R2023a and recorded the work in the engineering notebook (16 and 17 December).
%
% *Use of AI tools.* We wrote our own functions, Simulink models and tests,
% and ran the simulations ourselves - the files, the algorithms and the
% numbers in this report are our own work. An AI assistant (Claude Code)
% was used alongside that, mainly to go back over code already written and
% catch what we had missed: a wrong sign, a missing edge case, a function
% that compiled but gave the wrong answer in a block it had not been
% tested in. A few small functions that were missing or broken were
% corrected with its help once the underlying method had already been
% worked out by hand. It was not used to design the kinematics, dynamics
% or control laws themselves, or to decide what the results meant.

%% References
% # RE5121 Foundations of Robotics lecture notes, Units 1 to 8, Academic City University, 2026.
% # abdelhalimbmd1-cpu, "3dof-robot-arm-ctc", GitHub repository, MIT licence: CAD, robot_arm.xml and data file of the arm.
%
% *Reproducing the results.* The code is at
% <https://github.com/amoakobenedict/RE5121_GroupB_Mini-Project>. In MATLAB
% R2024b run |startup|, then |runAll| (all tests and the three campaigns,
% about 20 minutes). The engineering notebook |docs/notebook.md| records
% every decision, test and fix by date.

%% Local functions (used above)

function v = pickT(T, c, m, f, field)
% value of one column for one controller / payload / friction
row = T.Controller == c & abs(T.Payload_kg - m) < 1e-9 & T.Friction == f;
v = T.(field)(row, :);
end

function R = campaignTable(T)
% one row per payload and friction, PID and CTC side by side (mm)
fr = repelem(["none"; "low"; "high"], 3);
pl = repmat([0; 0.5; 1.0], 3, 1);
v = zeros(9, 4);
for k = 1:9
    v(k,1) = pickT(T, "PID", pl(k), fr(k), 'TipRMS_mm');
    v(k,2) = pickT(T, "CTC", pl(k), fr(k), 'TipRMS_mm');
    v(k,3) = mean([pickT(T, "PID", pl(k), fr(k), 'TipA_mm'), pickT(T, "PID", pl(k), fr(k), 'TipB_mm')]);
    v(k,4) = mean([pickT(T, "CTC", pl(k), fr(k), 'TipA_mm'), pickT(T, "CTC", pl(k), fr(k), 'TipB_mm')]);
end
R = table(fr, pl, round(v(:,1), 2), round(v(:,2), 2), round(v(:,3), 2), round(v(:,4), 2), ...
    'VariableNames', {'Friction', 'Payload_kg', 'PID_RMS', 'CTC_RMS', 'PID_station', 'CTC_station'});
end

function barsByFriction(T, fields, ylab, ttl, colPID, colCTC)
% grouped bars, one panel per friction level, log scale, values on the bars
fr = ["none", "low", "high"];  pl = [0 0.5 1.0];
fig = figure('Position', [100 100 1100 380]);
tl = tiledlayout(fig, 1, 3, 'TileSpacing', 'compact');
for i = 1:3
    nexttile(tl);
    Y = zeros(3, 2);
    for j = 1:3
        Y(j,1) = mean(cellfun(@(f) pickT(T, "PID", pl(j), fr(i), f), fields));
        Y(j,2) = mean(cellfun(@(f) pickT(T, "CTC", pl(j), fr(i), f), fields));
    end
    b = bar(Y, 'grouped');
    b(1).FaceColor = colPID;  b(2).FaceColor = colCTC;
    set(gca, 'YScale', 'log');  ylim([0.002 20]);  b(1).BaseValue = 0.002;
    for s = 1:2
        text(b(s).XEndPoints, b(s).YEndPoints, compose('%.2f', b(s).YData), ...
             'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontSize', 8);
    end
    xticklabels({'0 kg', '0.5 kg (model)', '1.0 kg'});
    title(fr(i) + " friction");  grid on
    if i == 1, ylabel(ylab);  legend('PID', 'CTC', 'Location', 'northwest'); end
end
title(tl, ttl);
end

function plotTimeCases(S, colPID, colCTC, cases)
% tip error over the cycle for PID and CTC, one panel per case
fig = figure('Position', [100 100 900 520]);
tl = tiledlayout(fig, size(cases, 1), 1, 'TileSpacing', 'compact');
for s = 1:size(cases, 1)
    nexttile(tl);  hold on
    for c = ["PID", "CTC"]
        idx = find(S.T.Controller == c & abs(S.T.Payload_kg - cases{s,1}) < 1e-9 & S.T.Friction == cases{s,2});
        col = colPID;  if c == "CTC", col = colCTC; end
        plot(S.runs{idx}.t, S.runs{idx}.etip, 'Color', col, 'LineWidth', 1.2);
    end
    hold off;  grid on;  title(cases{s,3});  ylabel('tip error (mm)');
    legend('PID', 'CTC', 'Location', 'northeast');
end
xlabel('time in cycle (s)');
end

function plotTightJoints(S, colPID, colCTC)
% shoulder and elbow errors, tight limit, 0.5 kg, no friction
fig = figure('Position', [100 100 900 420]);
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact');
names = {'Shoulder', 'Elbow'};
for j = 1:2
    nexttile(tl);  hold on
    for c = ["PID", "CTC"]
        idx = find(S.T.Controller == c & abs(S.T.Payload_kg - 0.5) < 1e-9 & S.T.Friction == "none");
        col = colPID;  if c == "CTC", col = colCTC; end
        plot(S.runs{idx}.t, S.runs{idx}.eq(:, j+1), 'Color', col, 'LineWidth', 1.2);
    end
    hold off;  grid on;  title([names{j} ' error']);  xlabel('time in cycle (s)');
    if j == 1, ylabel('joint error (deg)');  legend('PID', 'CTC', 'Location', 'best'); end
end
title(tl, 'Tight limit, 0.5 kg, no friction');
end

function J = tipJacobian(q, geom)
% numerical Jacobian of the tip position (m) with respect to the Simscape joint angles
J = zeros(3);  h = 1e-7;
for k = 1:3
    dq = zeros(3,1);  dq(k) = h;
    pPlus  = fk(sim2dh(q + dq, geom), geom);
    pMinus = fk(sim2dh(q - dq, geom), geom);
    J(:,k) = (pPlus.p(:) - pMinus.p(:)) / (2*h);
end
end

function tableFig(T, maxChars)
% Draws table T as a figure, so the PDF export never cuts off columns.
% Long text is wrapped at maxChars characters per line.
if nargin < 2, maxChars = 40; end
names = strrep(T.Properties.VariableNames, '_', ' ');
nR = height(T);  nC = numel(names);
cells = cell(nR + 1, nC);
for c = 1:nC
    cells{1, c} = wrapText(names{c}, maxChars);
    col = T.(c);
    for r = 1:nR
        cells{r + 1, c} = wrapText(cellText(col(r, :)), maxChars);
    end
end
charW = 7.4;  pad = 14;  lineH = 19;
colW = zeros(1, nC);
for c = 1:nC
    colW(c) = max(cellfun(@(x) max(strlength(string(x))), cells(:, c))) * charW + 2 * pad;
end
rowH = max(cellfun(@numel, cells), [], 2) * lineH + 12;
W = sum(colW);  H = sum(rowH) + 2;
fig = figure('Color', 'w', 'Position', [100 100 W H]);
ax = axes(fig, 'Units', 'pixels', 'Position', [1 1 W H], 'XLim', [0 W], 'YLim', [0 H], ...
          'YDir', 'reverse', 'Visible', 'off');
hold(ax, 'on');
x0 = [0 cumsum(colW)];  y0 = [0; cumsum(rowH)];
patch(ax, [0 W W 0], [0 0 rowH(1) rowH(1)], [0.93 0.92 0.89], 'EdgeColor', 'none');
for r = 1:nR + 1
    for c = 1:nC
        wt = 'normal';  if r == 1, wt = 'bold'; end
        text(ax, x0(c) + pad, (y0(r) + y0(r + 1)) / 2, cells{r, c}, 'FontSize', 10, ...
             'FontWeight', wt, 'Interpreter', 'none', 'VerticalAlignment', 'middle');
    end
    lc = [0.78 0.77 0.74];  lw = 0.5;
    if r == 1, lc = [0.08 0.13 0.24];  lw = 1.5; end
    plot(ax, [0 W], [y0(r + 1) y0(r + 1)], '-', 'Color', lc, 'LineWidth', lw);
end
end

function s = cellText(v)
% one table cell as text; numeric rows become "a / b / c"
if iscell(v), v = v{1}; end
if isnumeric(v) || islogical(v)
    s = strjoin(arrayfun(@(x) num2str(x), v, 'UniformOutput', false), ' / ');
else
    s = char(strjoin(string(v), ' '));
end
end

function lines = wrapText(s, n)
% splits text into lines of at most n characters, at spaces
words = strsplit(char(s), ' ');
lines = {};  cur = '';
for k = 1:numel(words)
    if isempty(cur)
        cur = words{k};
    elseif numel(cur) + 1 + numel(words{k}) <= n
        cur = [cur ' ' words{k}]; %#ok<AGROW>
    else
        lines{end + 1} = cur; %#ok<AGROW>
        cur = words{k};
    end
end
lines{end + 1} = cur;
end