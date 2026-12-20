# RE5121 Group B – Engineering notebook

Dated entries, newest at the bottom. Add to the end; never rewrite old entries.
Each entry: what was done, settings used, result, problems and fixes, next step.

---

## 2026-12-15 – Benedict – Software set-up

- **MATLAB release:** R2024b
- **Products used:** Simulink, Simscape, Simscape Multibody
- **Also installed:** Peter Corke's Robotics Toolbox (for cross-checking our own code only)
- **Full product list** (`ver`, 18 Dec): MATLAB 24.2 (R2024b), Simulink 24.2, Simscape 24.2, Simscape Multibody 24.2, Robotics System Toolbox 24.2, Symbolic Math Toolbox 24.2, Robotics Toolbox for MATLAB 10.4 (Peter Corke). Charifa runs R2023a.
- **Repository:** https://github.com/amoakobenedict/RE5121_GroupB_Mini-Project; folders model/, params/, kinematics/, dynamics/, control/, tests/, results/, docs/; one branch per member
- **Path set-up:** `startup.m` at the top of the repo runs `addpath(genpath(pwd))`, so every member's MATLAB finds the model, STEP files and params.m

---

## 2026-12-15 – Benedict – Importing the arm

- **Source:** abdelhalimbmd1-cpu/3dof-robot-arm-ctc (MIT licence). Only the plant files were taken: the four STEP files, `robot_arm.xml` and `robot_arm_DataFile.m`. None of the author's controllers or scripts are used.
- **Did:** built a fresh model with `smimport('robot_arm.xml')` → `model/robot_arm.slx`. The author's own .slx files were saved in R2025a and cannot be opened in R2024b, so they were not used.
- **Model structure:** World → Transform → base (fixed); waist joint (smimport name Revolute2) → base_joint; shoulder joint (Revolute1) → Link1; elbow joint (Revolute) → Link2.

**Problem 1: the joints kept spinning.**
- Cause A: the model already had a Mechanism Configuration block, named `MechanismConfiguration` and placed off-screen. Adding a second one gave the error "Mechanism Configuration ... conflicts with ...". Fixed by deleting the duplicate.
- Cause B: the CAD treats Y as up, so gravity was not along the arm's vertical axis.
- Fix: Transform block after World set to rotation +X 90°, translation `[0 0 0]`; gravity in Mechanism Configuration set to `[0 0 -9.80665]` m/s². The world origin is now on the floor directly below the waist axis, with z up.
- What is left: with no friction and no torque, the shoulder and elbow swing like a double pendulum and never stop, and the waist is pushed by their reaction. This is correct physics for a frictionless arm. Check: with gravity `[0 0 0]` the arm stays still; with temporary joint damping of 0.05 N·m/(rad/s) it settles hanging down. Damping set back to 0 afterwards, so the friction block will be the only friction in the model.

**Problem 2: "Geometry/File Name is a file that does not exist" for all four Solid blocks.**
- Cause: the model stores only the STEP file names, and MATLAB could not see the folder they were in.
- Fix: STEP files kept in model/, and the folder added to the path (see startup.m above).

**Recommended clean-ups:**
- **Done:** joints renamed Waist, Shoulder, Elbow, to match q = [waist; shoulder; elbow] (confirmed in the KinematicsSolver joint table, 17 Dec).
- **Not done, and not needed:** the waist joint keeps smimport's original wiring (B on base_joint, F on base). The angle conversion added on 17 Dec accounts for its sign; test_fk.m confirmed this wiring.

---

## 2026-12-15 – Benedict – Joint actuation, sensing and gripper frame

- **Joints (all three):** Torque provided by input, motion automatically computed. Sensing on: position, velocity, actuator torque.
- **Inputs for now:** zero torque, from a Constant 0 through a Simulink-PS Converter (N·m). The controllers replace these later.
- **Outputs:** through PS-Simulink Converters (rad, rad/s, N·m) to scopes / To Workspace.
- **Tip frame:** inside Link2_1_RIGID, a new Rigid Transform from the Solid's R frame, translation `[0 0 -360]` mm, no rotation, leading to a new connection port "Tip". This is the gripper point: the point we control and measure. Elbow axis to tip = 0.360 m.
- **Transform Sensor:** B on the World line, F on Tip; measures tip position (and orientation) in the world frame.
- **Warning seen:** "Rigid Transform ... has an unconnected F port". Cause: the Tip port was not yet connected at the top level. Gone once Tip was connected to the Transform Sensor.

---

## 2026-12-15 – Benedict – Payload

- **Block:** Brick Solid named "Payload", connected directly to Tip (rigidly attached for the whole cycle; no contact model).
- **Settings:** inertia type Point Mass, mass `m_payload` kg; size `[60 60 60]` mm (looks only).
- **Use:** the test script sets `m_payload` (0, 0.5 or 1.0 kg) before each run. The computed-torque controller always assumes `m_payload_model = 0.5` kg.

---

## 2026-12-15 – Benedict – params.m

- **File:** params/params.m. Called by the model's InitFcn, so it runs every time the model starts. It loads `robot_arm_DataFile.m`, so masses and inertias always match the Simscape model.
- **Geometry (from the CAD joint frames):**
  - waist joint frame 0.150 m above the floor
  - shoulder axis 0.32151 m above the floor, 0.01266 m off the waist axis
  - shoulder to elbow L1 = 0.31687 m
  - elbow to tip L2 = 0.360 m
  - the tip and both link centres of mass lie in the vertical plane through the waist axis
- **Moving-link masses (data file):** base_joint 1.638 kg, Link1 3.256 kg, Link2 2.275 kg.
- **Differences from the source repository's README, for the report:**
  - The README lists masses of 0.852, 0.231 and 0.187 kg. The data file the model uses gives the values above, about four times heavier. We use the data file.
  - The README gives L1 ≈ 0.280 m; the CAD joint frames give 0.317 m. Arnold to confirm with the Transform Sensor.
  - The README's joint ranges (waist ±180°, shoulder ±90°, elbow ±120°) use the README's own zero angles. Marked "to confirm" until Arnold fixes the DH convention.
- **Still empty, for others to fill:** friction levels (Arnold), torque limits (Charifa), controller ωn (Benedict).

---

## 2026-12-15 – Team – Stations and timing agreed

**Positions** (world frame, m):

| Point | x | y | z |
| --- | --- | --- | --- |
| Home | 0.30 | 0 | 0.45 |
| Station A | 0.28 | −0.28 | 0.10 |
| Station B | 0.28 | 0.28 | 0.10 |
| Approach points | above A and B | | + 0.10 |

**Why:** every point is 0.15–0.48 m from the shoulder (reach is 0.07–0.57 m), at least 0.25 m from the waist axis, and above the floor. This keeps the arm away from singular poses.

**Joint angles in Simscape's convention** (elbow-up, reaching towards the point; original waist wiring):

| Point | Waist | Shoulder | Elbow |
| --- | --- | --- | --- |
| Home | 0° | −108.19° | 58.99° |
| Above A | 45° | −60.16° | 34.28° |
| Station A | 45° | −43.09° | 21.51° |
| Above B | −45° | −60.16° | 34.28° |
| Station B | −45° | −43.09° | 21.51° |

If the waist joint lines were swapped, the waist angles change sign.

**Cycle timing** (one quintic move per segment): home → above A 2.0 s, down 1.0 s, pause 0.5 s, up 1.0 s, above A → above B 2.0 s, down 1.0 s, pause 0.5 s, up 1.0 s, above B → home 2.0 s. **Total 11 s.** The final position error is measured at the end of each pause.

**Visual check:** marker spheres (radius 15 mm) fixed to the world at each station. With the joints' position targets set to the angles above, Update Diagram (Ctrl+D) shows the tip inside each marker. **Transform Sensor reading** (measured 18 Dec with home option B and L2 = 0.36 m; PID, 0.5 kg, no friction, end of each pause): A [280.1, −280.1, 100.1] mm, 0.15 mm from the target; B [280.1, 280.1, 100.1] mm, 0.14 mm from the target.

---

## 2026-12-16/17 – Benedict – Control loop skeleton

**Loop layout** (top level of robot_arm.slx):

Trajectory → Controller → Saturation (torque limit) → Sum (+ friction) → Arm → Sensors → back to Controller

| Subsystem | What it does now | Who fills it in |
| --- | --- | --- |
| Trajectory | Outputs qd = q_home, dqd = 0, ddqd = 0 (hold home) | Arnold: quintic trajectory |
| Controller | Runs every 1 ms (atomic subsystem, sample time Ts). Discrete PID block (vector gains) and computed-torque MATLAB Function block (calls ctc_torque.m). A Multiport Switch picks one with `ctrl.mode` (1 = PID, 2 = CTC) | Benedict: tuning; Charifa: rne for CTC |
| Saturation | Limits torque to ±`tauMax.active` | Charifa: real limits |
| Friction | MATLAB Function calling friction_torque.m: τf = −(b·dq + Fc·tanh(dq/vs)), using the arm's true speed | Arnold: friction levels |
| Arm | Simscape arm. Input tau (3); outputs q, dq, tip | — |
| Sensors | Two Multiport Switches pick perfect or encoder path with `sensor.mode`; encoder path is a pass-through for now | Arnold: encoder model |

- Every run starts at home: each joint's State Targets → Position = q_home (rad, priority High).
- Logged signals: qd, q, tau_cmd, tau_lim, tau_f, tip (all 3 channels each; tip = x, y, z).

**Solver settings** (model_settings.m): variable-step **daessc**, RelTol 1e-4, AbsTol 1e-5, MaxStep 1e-3 s, stop time 11 s (one cycle), signal logging on. Controller fixed at 1 kHz (Ts = 1e-3 s).

**Placeholder values** (params.m section 8, replaced later):
- PD gains: Kp = [150; 300; 40] N·m/rad, Kd = [15; 30; 5] N·m·s/rad, Ki = 0. Rough guesses from estimated inertias of about 0.5, 0.75 and 0.1 kg·m² and ωn ≈ 20 rad/s; only for checking the wiring.
- Computed-torque gains: ωn = 20 rad/s → KpCT = 400, KvCT = 40 (all joints).
- Torque limit: 50 N·m per joint.
- Friction: zero.

**Problems and fixes**
1. *"Unable to map parameter 'friction' in 'Friction' to a run-time parameter."* MATLAB Function blocks only accept plain numbers/arrays as parameters, not structures (and `friction` held a text field). Fix: params.m now creates plain variables (fric_b, fric_Fc, fric_vs, KpCT, KvCT), and the blocks use those. The same change was made to the computed-torque block.
2. *Values changed for a test were silently reset.* The model's InitFcn ran params.m at the start of every simulation, overwriting anything set in the workspace (e.g. ctrl.mode = 2 went back to 1). Fix: InitFcn cleared. Routine now: run `params`, change the value under test, then simulate.
3. *"Unable to convert signal 'Trajectory:1' to frames."* Wrong option chosen in the Data Inspector for a 3-value signal. Fix: choose "channels", not "frames"; also named the unnamed qd line.
4. *Only tau_lim appeared in the Data Inspector.* The other lines were not marked for logging. Fix: Log Selected Signals on each and named them.

**Tests**

| Test | Setting | Result |
| --- | --- | --- |
| Hold home | ctrl.mode = 1 | Arm sags slightly, then holds steady just below home (expected: PD only, no integral) |
| Elbow step | qd = q_home + [0; 0; 10°] | Arm moves from home slowly down to 10 degrees |
| Torque limit | tauMax.active = [5;5;5] | Arms oscillates constantly between +- 5Nm |
| Controller switch | ctrl.mode = 2 | Arm falls because CTC gives zero torque until rne exists |
| Sensor switch | sensor.mode = 2 | Same reaction as mode 1 |
| Logging | — | All six signals present are present |

---

## 2026-12-16 – Arnold – Frames and forward kinematics (Day 1)

- **DH table** (classic DH, frame 0 = world, floor under the waist axis, z up, matching the team convention):

  | i | a_i | alpha_i | d_i | theta_i |
  | --- | --- | --- | --- | --- |
  | 1 | geom.a1 | +90 deg | geom.d1 | q1 (waist) |
  | 2 | geom.L1 | 0 | 0 | q2 (shoulder) |
  | 3 | geom.L2 | 0 | 0 | q3 (elbow) |

  theta = 0 on every joint means the arm is stretched out flat. Frame 1's z-axis is the shoulder axis, twisted 90 deg off the waist axis so joints 2 and 3 are horizontal and parallel, which matches how the arm actually moves (waist turns the whole arm, shoulder and elbow swing it up and down in that plane).
- **Wrote:** `kinematics/fk.m`, takes q = [waist; shoulder; elbow] in radians, returns the tip position, rotation matrix, ZYX Euler angles and a quaternion. Reads link lengths from params.m so there is one source of truth for the geometry.
- **Wrote:** `tests/test_fk.m` - compares fk(q) with the model's Transform Sensor at 100 random poses using `simscape.multibody.KinematicsSolver`, no need to run the dynamics for this, just the geometry.
- **Not run yet:** tests/test_fk.m still needs to be run against the actual model before fk.m can be trusted.
- **What this means:** fk.m is a first pass. The sign of q(2) and q(3), and the shoulder/elbow zero angle, are my best guess at Simscape's convention, not yet checked against it. I ran fk.m by hand against the Home/A/B angles already in this notebook (all approximate, "looks right next to the marker sphere" values, not exact IK) and the errors were a few cm, which fits with those angles being rough rather than fk.m being wrong - but this is not a substitute for the real check.
- **Next:** run tests/test_fk.m and fix any sign/offset it finds. Flag this as a known limitation if it is still open when the report is due.

---

## 2026-12-16 – Arnold – Inverse kinematics (Day 2 morning)

- **Wrote:** `kinematics/ik.m`. Waist from atan2(y,x), with a second "reach over the top" solution at waist+pi; shoulder and elbow from the standard two-link planar solution (law of cosines on the reach and height measured from the shoulder axis). Returns every reachable, in-limits combination and picks the one closest to the given current pose.
- **Check (task target: IK then FK agree to within 1e-6 m):** `tests/test_ik.m`, 200 random reachable poses, worst round-trip error 3.3e-16 m. PASS. This only checks ik.m against fk.m (both mine, same convention), not against Simscape - see the Day 1 entry above for that blocker.
- **Found while checking against the agreed stations:** ran ik.m on station.A and station.B. Waist came out at -45 deg and +45 deg - the opposite sign of the 45 deg / -45 deg already written down for A and B earlier in this notebook. Same thing I flagged in fk.m: my q(1) and Simscape's q(1) are probably negatives of each other. Shoulder and elbow did not match the earlier numbers either (not just a sign flip), which fits with fk.m's shoulder/elbow zero angle being a guess. None of this changes ik.m or fk.m - it is more evidence for what the Simscape check will need to fix.
- **Found while checking Home:** ik.m could not place the arm at the agreed Home point (0.30, 0, 0.45) within `q_limits_readme_deg`. The geometric solution is fine (two branches, elbow about 125 deg or shoulder about 93.6 deg), just outside the current +-120 deg / +-90 deg placeholders by a few degrees. Since those limits are already marked "TO CONFIRM" in params.m, I changed ik.m to fall back to the closest geometrically valid solution with a warning instead of a hard error, rather than silently failing on a point the team already agreed on. Real limits still need confirming - flagging for the team.

---

## 2026-12-16 – Arnold – Trajectory (Day 2, by midday)

- **Waypoints:** home, above A, A, above A, above B, B, above B, home, as agreed. The two "pauses" (at A and at B) are just a move from a point to itself, same quintic formula, comes out as a flat hold - no special case needed.
- **Wrote:** `kinematics/buildTrajectory.m` - runs ik.m at every waypoint (each one seeded from the last, so the arm keeps the same elbow-up/down branch all the way round) and fits one quintic per joint per move with `quinticCoeffs` (zero speed and acceleration at both ends, the standard closed-form coefficients). `kinematics/evalTrajectory.m` then gives the desired angle, speed and acceleration at any time t.
- **First seed matters:** the very first ik.m call has no "current pose" to stay close to, so I seeded it with a simple "facing the first point, elbow bent up" guess in fk.m's own convention. Using the CAD pose (q_cad) as that seed does not work - q_cad is a Simscape-convention reading (see the Day 1 entry), and in fk.m's convention it is nowhere near Home, so ik.m picked a bizarre reach-over-the-top solution for the first waypoint only. Fixed by seeding with a guess in the right convention instead.
- **Check:** `tests/test_trajectory.m` - every waypoint is hit exactly (largest error 6e-15 rad), speed and acceleration are zero at every waypoint, and there is no position jump across a segment boundary. Total cycle time comes out at 11 s, matching seg.T. PASS.
- **Simulink block:** `kinematics/trajectory_block.slx` - inputs coeffs, tBounds, t; outputs q_des, qd_des, qdd_des. It is a thin wrapper around evalTrajectory.m (one function, called from both the plain script and the block, so there is only one place the maths can go wrong). `tests/traj_harness.slx` drives it with a Clock and two Constants over the full 11 s cycle and `tests/test_trajectory_block.m` checks every logged sample against evalTrajectory.m directly - 51 samples, exact match. PASS.
- **For Benedict:** before simulating, set `trajCoeffs = traj.coeffs` and `trajTBounds = traj.tBounds` in the base workspace (`traj = buildTrajectory()`, run once), then wire a Clock into the block's `t` input. Still carries the same first-pass fk/ik convention noted above, not yet checked against Simscape.
- **Still open:** the Home/AboveA pose needs the elbow placeholder limit confirmed (see the IK entry above) before this is final.

---

## 2026-12-17 – Arnold – Friction model (Day 2 afternoon)

- **Wrote:** `kinematics/frictionTorque.m` - `tauF = b.*qd + Fc.*tanh(qd/vs)`, exactly the formula in the task doc. Checked it is zero at zero speed, odd (same torque magnitude either direction), and settles to the Coulomb value once speed is well past `vs` (`tests/test_friction.m`, PASS).
- **b and Fc are still placeholders.** params.m has them empty - those come from Charifa's peak torques, due Day 3 morning. Tested the formula itself with made-up numbers for now; the real friction levels (none/low/high) still need setting once the torques arrive.
- **Simulink block:** `kinematics/friction_block.slx` - one input (qd_meas), one output (tau_friction); reads b, Fc, vs itself from the workspace (frictionB, frictionFc, frictionVs). Wraps frictionTorque.m, same reasoning as the trajectory block - one place for the maths. Checked against a made-up speed signal over 5 s in `tests/test_friction_block.m` - exact match, PASS.
- **Where it goes in the loop:** after the motor torque limit, added to the joint - friction belongs to the arm, not something the motor saturation should hide.

---

## 2026-12-17 – Arnold – Encoder model (Day 2 afternoon)

- **Wrote:** `kinematics/encoderStep.m` - rounds the angle to the nearest of 4096 counts per turn, then estimates speed with a backward difference through a first-order low-pass filter (a plain difference on its own would turn every +-half-count quantization step into a speed spike). Call `resetEncoder()` before a fresh run to clear its internal state (it remembers the last sample between calls, same as a real encoder reading would).
- **Filter time constant:** picked 10 ms as a first value - fast enough to follow the test motion (0.3-0.7 Hz) but slow enough to smooth out the quantization noise. Not from the task doc, just a reasonable starting point; can be retuned once real joint speeds are known.
- **Check:** `tests/test_encoder.m` - quantized angle never off by more than half a count, and the filtered speed stays within 5% RMS of the true speed once the filter has settled (first 0.2 s skipped). PASS.
- **Simulink block:** `kinematics/encoder_block.slx` - inputs qTrue, qdTrue (the plant's own perfect sensors); outputs q_sensed, qd_sensed. `encoderOn` (workspace variable, 1 or 0) switches between the encoder model and a straight pass-through of the true signal, as asked for. Ran into two MATLAB-Function-block-specific issues getting this far:
  - a persistent variable sized from `size(qEnc)` at runtime would not compile in the block - fixed by sizing it as a fixed 3x1 instead (three joints, known in advance), which is the same value anyway.
  - the block's filtering only makes sense with a fixed time step between calls, so `encoder_block.slx` (and its test harness) use a fixed-step 1 ms solver, matching the 1 kHz the task doc asks for.
- **Check:** `tests/test_encoder_block.m` - with encoderOn=1, matches encoderStep.m exactly over a 3 s run; with encoderOn=0, output equals the true signal exactly. PASS both ways.

---

## 2026-12-17 – Benedict – Corrections to earlier entries

These entries are left as written; the points below supersede them.

- **World Transform offset** (Importing the arm, 15 Dec): the entry says the Transform after World was set to translation `[0 0 0]`. It was not: it still held smimport's offset `[251.53, −12.169, 316.86]` mm until 17 Dec, when test_fk.m found it (see below). Now set to `[0 0 0]`.
- **params.m loading** (params.m entry, 15 Dec): the model's InitFcn no longer runs params.m (see Control loop skeleton). Run `setup_sim` before simulating.
- **Link 2 length:** elbow axis to tip is **0.360 m** (tip frame `[0 0 -360]` mm in Link2's CAD frame); params.m: `geom.L2 = 0.36`, `geom.tipOffset = [0 0 -0.360]`. The station joint angles in the 15 Dec table were worked out for 0.250 m and are replaced by the table below.
- **L1 confirmed:** test_fk.m passing confirms L1 = 0.31687 m from the CAD (the README's 0.280 m is wrong for this model).
- **Friction in the loop** (Control loop skeleton): my `friction_torque.m` is deleted; the loop now uses Arnold's `frictionTorque.m` (see merge entry).

---

## 2026-12-17 – Benedict – Review and merge of Arnold's kinematics, trajectory, friction and encoder

**Main finding: Arnold's DH angles are not Simscape's joint angles.** With the same angles, fk.m and the CAD put the tip up to 0.98 m apart. The link lengths were right; the joint zeros and directions differ.

- **Conversion** (found by matching the DH chain to the CAD joint frames at 60 random poses; agreement 0.004 mm):

  q_dh = dhSign .* q_sim + dhOffset,  q_sim = dhSign .* (q_dh − dhOffset)

  `geom.dhSign = [-1; -1; -1]`, `geom.dhOffset = deg2rad([0; -41.1104; -48.8895])`. New files `kinematics/sim2dh.m` and `kinematics/dh2sim.m`. Speeds and accelerations convert with the sign only.
- **`geom.a1` is negative** (`-0.01266` m): the shoulder axis sits 12.7 mm *behind* the waist axis, on the opposite side from where the arm reaches. With the positive value, IK placed the shoulder on the wrong side and chose odd poses.
- **In this DH convention** a positive shoulder angle lifts the arm and elbow-up poses have a **negative** elbow angle.

**Changes to Arnold's files** (he reviews and commits them as his own):
- `fk.m`, `ik.m`: same maths; now take `geom` as an input instead of loading params.m on every call (faster in loops, and needed inside MATLAB Function blocks). `ik.m` takes the joint limits as an input too.
- `buildTrajectory.m`: converts the waypoints to **Simscape angles** before fitting the quintics, so the trajectory block outputs angles the controllers use directly. First IK guess changed to elbow-up (`[atan2(y,x); pi/4; -pi/2]`). Warns if the first waypoint is not `q_home`. Also returns `traj.qWayDH`.
- `test_ik.m`: also checks the stations against the agreed joint angles. `test_trajectory.m`: also checks the start equals `q_home` and the tip passes through A and B. Both pass in a check run in Octave with the CAD values. **MATLAB rerun, 18 Dec:** test_trajectory PASS (start 0.002° from `q_home`, waypoint error 1e-15 rad, tip at A and B 6e-17 m, cycle 11.00 s); test_ik round trip PASS (200 poses, 3.6e-16 m); its station check first reported FAIL because it still compared against the 15 Dec angles (worked out for L2 = 0.250 m and the old home). The angles ik.m returned match the 17 Dec table exactly, so the test's expected values were updated: home now comes from `q_home`, A and B from the 17 Dec table. **Rerun after the update: PASS** (all three stations within 0.005° of the table).
- `test_fk.m`: converts angles with sim2dh, finds the joints and the World/tip blocks by name (inside the Arm subsystem), handles the solver's deg units, tries the other waist sign, and calls `setup_sim`.
- `frictionTorque.m`: unchanged maths; note added that it returns the **resisting** torque (positive with positive speed), so it is subtracted.

**Merged into robot_arm.slx**
- **Trajectory:** Arnold's TrajectoryGen block replaces the three Constants inside the Trajectory subsystem. Inputs: Clock → `t`, Constant `traj.coeffs` → `coeffs`, Constant `traj.tBounds` → `tBounds`. Outputs mapped by meaning: his `q` → `qd`, his `qd` → `dqd`, his `qdd` → `ddqd` (in his files `qd` means speed; in the loop it means desired angle). After 11 s it holds the last point (home).
- **Friction:** the Friction block now calls `frictionTorque(dq(:), fric_b(:), fric_Fc(:), fric_vs)` on the **true** joint speed; the Sum before the Arm changed from `++` to `+-`. **Confirmed 18 Dec:** the Sum block's signs are `|+-`, so friction is subtracted.
- **Encoder:** Arnold's EncoderModel block (with Constants `encoderCounts`, `encoderTs`, `encoderTauFilt`) inside Sensors → Encoder; `q` → `qTrue`, `qEnc` → `q_enc`, `qdEnc` → `dq_enc`; the `dq` input ends in a Terminator. **Sample time set to `encoderTs`**, because the model is variable-step (his harness was fixed-step 1 ms). His `encoderOn` switches are not used; `sensor.mode` picks perfect vs encoder. **Confirmed 18 Dec:** compiled sample time 0.001 s for both the Encoder subsystem and the EncoderModel block.
- **Arnold's standalone models** (`trajectory_block.slx`, `friction_block.slx`, `encoder_block.slx`) stay in kinematics/ for his own tests; the maths lives only in the .m files, which both his models and the loop call.

**New and changed shared files**
- `setup_sim.m` (repo root): runs `params` then `traj = buildTrajectory()`. Run it before any simulation and at the top of any script that clears the workspace and then uses the model. (buildTrajectory cannot be called from params.m, since it runs params itself.)
- `.gitignore`: `slprj/`, `*.slxc`, `*.asv`.
- params.m: `geom.a1 = -0.01266`; `geom.dhSign`, `geom.dhOffset`; encoder variables `encoderCounts = 4096`, `encoderTs = Ts`, `encoderTauFilt = 0.01`, `encoderOn = 1`.

---

## 2026-12-17 – Benedict – Station angles for the 0.36 m link

With L2 = 0.36 m, the original home point needs the elbow at about −120.5° in DH angles, just past the ±120° placeholder limit, so ik.m warned on the first and last waypoint and the trajectory no longer started at the old `q_home`. Two options:
- **A:** keep home `[0.30 0 0.45]`, widen the elbow placeholder limit to ±130°.
- **B:** move home to `[0.35 0 0.45]` (elbow about −111° in DH angles).

**Chosen: B**, home `[0.35 0 0.45]`. params.m: `station.home = [0.35 0 0.45]`, `q_home = deg2rad([0; -121.45; 62.17])`. Every test since 17 Dec uses this home.

**Joint angles, Simscape convention** (from ik.m + dh2sim; L2 = 0.36 m; original waist wiring):

| Point | Waist | Shoulder | Elbow |
| --- | --- | --- | --- |
| Home, option A `[0.30 0 0.45]` | 0° | −130.05° | 71.60° |
| Home, option B `[0.35 0 0.45]` | 0° | −121.45° | 62.17° |
| Above A | 45° | −80.17° | 53.32° |
| Station A | 45° | −63.28° | 44.62° |
| Above B | −45° | −80.17° | 53.32° |
| Station B | −45° | −63.28° | 44.62° |

Reach from the shoulder is now 0.04–0.68 m; the farthest point (A or B) is 0.47 m away. The payload now sits 0.36 m from the elbow: Charifa to use this for torques and motor limits.

---

## 2026-12-17 – Benedict – test_fk.m against the real model

**Result: PASS.** 100 random poses; largest tip error **0.0040 mm**, mean 0.0034 mm (the small residual comes from rounding the lengths in params.m). Solver joint table: Waist, Shoulder, Elbow, units deg. The waist wiring is the original import, so `geom.dhSign(1) = -1` stays.

**Problems on the way, and fixes**
1. *`Unrecognized field name "dhSign"`* when running setup_sim. params.m had not yet been given the new lines. Fix: added `geom.a1 = -0.01266`, `dhSign`, `dhOffset` and the encoder variables; checked only one params.m is on the path (`which params -all`).
2. *ik.m "no solution fits the joint limits" (twice) and "first waypoint differs from q_home".* Cause: L2 is now 0.36 m (see above). Fix: station angles and `q_home` recomputed.
3. *KinematicsSolver: "Unable to resolve the name 'traj.coeffs'".* test_fk.m cleared the workspace and only ran params, but the solver loads the whole model, Trajectory block included. Fix: test_fk.m calls `setup_sim`.
4. *Friction block: "Output Port 1 of 'robot_arm/Friction/dq' has 3 elements ... does not accept the dimensions".* The block's `dq` input kept an old fixed size. Fix: `dq` and `tau_f` sizes set to −1 (inherited) and the code uses `dq(:)` etc.
5. *addFrameVariables: "The base path must specify the full path to a frame port".* The Simscape blocks now live inside the Arm subsystem, so `robot_arm/World/W` no longer exists. Fix: test_fk.m finds the blocks by name: `robot_arm/Arm/World/W` and `robot_arm/Arm/Link2_1_RIGID/Rigid Transform/F`.
6. *First real run: error 404.74 mm, the same at every pose.* A constant error means the whole arm is shifted, not wrong angles. It equalled the length of the smimport offset still in the World Transform, `[251.53, −12.169, 316.86]` mm. Fix: offset set to `[0 0 0]`. Without this, the gripper could never reach the station markers.

---

## 2026-12-17 – Benedict – Independent-joint PID: design, tuning and checks

**Effective inertia per joint.** Diagonal of the mass matrix M(q), worked out from the CAD mass data (the same joint frames that matched Simscape to 0.004 mm), L2 = 0.36 m:

| Pose | Payload | Waist | Shoulder | Elbow |
| --- | --- | --- | --- | --- |
| Home (option B) | 0.5 kg | 0.144 | 0.371 | 0.126 |
| Above A | 0.5 kg | **0.316** | **0.415** | **0.126** |
| Station A | 0.5 kg | 0.374 | 0.459 | 0.126 |
| Home (option B) | 0 kg | 0.083 | 0.297 | 0.061 |
| Station A | 1.0 kg | 0.452 | 0.567 | 0.191 |

Values in kg·m². Design value J = [0.32; 0.41; 0.13] (above A, 0.5 kg, the middle of the cycle). The waist inertia changes about 5× over the cycle and payloads, so one fixed set of PID gains cannot give the same response everywhere. Computed-torque control is meant to fix this (point for the report).

Gravity torque to hold the arm (0.5 kg): shoulder about 5–12 N·m, elbow 1.5–4 N·m, waist 0.

**Gain formulas** (Unit 5 method; each joint treated as J·q″ = τ):
- Kp = J·ωn², Kd = 2ζωn·J with ζ = 1
- Ki = J·ωn³/10. The stability limit is 2J·ωn³, so this is 20× below it, while still removing gravity sag in well under a second.
- Clamping anti-windup: the integral stops while the torque is at its limit and the error pushes further into it.

**Test scripts** (tests/): `step_test.m` (10° near-step on one joint, 0.1 s smooth move), `cycle_test.m` (full pick-and-place cycle, joint and tip errors), helpers `getSig.m` and `withSettle.m`.

**Problems with the first test runs, and fixes**
1. *The same "other joints moved" numbers (shoulder 1.57°, elbow 3.37°) in every step test, and a 28 mm maximum tip error in the cycle.* This was start-up sag: every run starts with the integral at zero, so gravity pulls the arm down until the integral catches up. Fix: both tests hold at home for 2 s first (`withSettle.m` adds a hold segment to the trajectory) and measure only after it.
2. *The anti-windup test gave identical results with and without clamping; time at limit 0.* The script's `setup_sim` reset `tauMax.active`, so the tight limit never applied. Fix: a `tauLimitOverride` option inside step_test.m, applied after setup_sim.

**Step tests** (ωn = 20 rad/s, normal limit 50 N·m, after the fixes; sag left before the step 0.02° / 0.08°):

| Joint | Overshoot | Rise 10–90% | Settling (2%) | Final error | Largest pull on another joint |
| --- | --- | --- | --- | --- | --- |
| Waist | 12.6% | 0.042 s | 0.25 s | 0 | elbow 0.37° |
| Shoulder | 18.0% | 0.047 s | 0.60 s | 0 | elbow 2.65° |
| Elbow | 16.1% | 0.049 s | 0.71 s | 0 | shoulder 0.61° |

- Overshoot despite ζ = 1 is expected: the damping term acts on the error, so it also reacts to the target moving, which adds a zero to the response (about 13–20% on a near-step). On the smooth trajectory this helps the PID keep up. Kept on purpose.
- A fast shoulder move kicks the elbow by 2.6°: the joints are coupled and independent-joint PID ignores it.

**Anti-windup check** (shoulder 10° step, tight limit [10; 15; 5] N·m):

| Anti-windup | Overshoot | Settling | Time at limit (shoulder) |
| --- | --- | --- | --- |
| Clamping | 95.1% | 1.24 s | 0.25 s |
| None | 97.7% | 1.61 s | 0.27 s |

Clamping settles 23% faster. The very large overshoot is not windup: a 10° move in 0.1 s with 15 N·m, about 10 N·m of which holds gravity, leaves too little torque to brake. The torque was at its limit for only 0.25 s, so the integral wound up little. _Optional for the report: repeat with stepDeg = 30 for a clearer difference._

**Choosing ωn: full cycle** (PID, perfect sensors, 0.5 kg, no friction, after the 2 s settle):

| ωn (rad/s) | Tip RMS | Tip max | At A / B | Joint RMS (deg) | Peak torque |
| --- | --- | --- | --- | --- | --- |
| 20 | 2.34 mm | 4.79 mm | 0.65 / 0.56 mm | 0.10 / 0.39 / 0.36 | 12.8 N·m |
| 25 | 1.31 mm | 2.59 mm | 0.30 / 0.28 mm | 0.06 / 0.21 / 0.19 | 12.8 N·m |
| 30 | 0.81 mm | 1.56 mm | 0.15 / 0.15 mm | 0.04 / 0.13 / 0.11 | 12.8 N·m |

- Error falls roughly with 1/ωn² (the PID's lag behind a moving target).
- Peak torque does not change: on this smooth path the torque is almost all what the motion itself needs, so the torque limit does not restrict ωn; sensor noise does.

**Checks at ωn = 30**

| Case | Tip RMS | Tip max | At A / B | Peak torque | Time at limit |
| --- | --- | --- | --- | --- | --- |
| 1.0 kg, perfect sensors | 0.97 mm | 1.80 mm | 0.21 / 0.21 mm | [0.91 14.9 5.44] N·m | 0 |
| 0.5 kg, encoder (Simulink PID block) | 0.83 mm | 1.60 mm | 0.49 / 0.49 mm | [3.25 16.2 5.06] N·m | 0 |

- With the encoder on, the torque showed fast jagged chatter. Cause: the PID block works out speed by differencing the rounded angle; each count (0.088°) is a speed spike.

**Change: our own PID function, `control/pid_ctrl.m`**, replacing the Simulink Discrete PID block:
- τ = Kp·e + Ki·∫e dt + Kd·(dqd − dq_meas), limited to ±tauMax, with clamping anti-windup.
- The damping uses the **measured speed** from the Sensors block (the encoder's filtered speed when it is on). This is the same way computed-torque control uses speed (its Kv·ė term), so both controllers use the sensors identically.
- Block: MATLAB Function `PID` in the Controller subsystem; parameters `pidKp`, `pidKi`, `pidKd`, `Ts`; `tauMax` comes from a Constant `tauMax.active`, so test overrides reach it.
- Checked in Octave on one joint with gravity: reaches the target exactly, and the integral ends up holding the gravity torque.

**After the change** (ωn = 30, 1.0 kg):

| Sensors | Tip RMS | Tip max | At A / B | Peak torque | Time at limit |
| --- | --- | --- | --- | --- | --- |
| Perfect | 0.97 mm | 1.80 mm | 0.21 / 0.21 mm | [0.91 14.9 5.44] N·m | 0 |
| Encoder | 0.85 mm | 1.72 mm | 0.36 / 0.36 mm | [3.47 18.1 6.73] N·m | 0 |

- Tracking is the same with the new function. The chatter (about ±3 N·m ripple) remains, and appears only **while a joint moves** (a still joint never crosses an encoder count). Arnold's 10 ms speed filter smooths exactly as much as the PID block's filter did (N = 100), so the switch did not reduce it.
- The error at A and B with the encoder (0.36 mm, against 0.21 mm) is the encoder's resolution: one count is about 0.8 mm at the gripper, so no tuning can beat it.

**Decisions**
- **ωn = 30 rad/s** for both controllers (fairness rule). Gains: Kp = [288; 369; 117] N·m/rad, Kd = [19.2; 24.6; 7.8] N·m·s/rad, Ki = [864; 1107; 351] N·m/(rad·s).
- **Encoder chatter accepted for now:** realistic for a 4096-count encoder, both controllers suffer it equally, and it does not harm accuracy. Revisit when Charifa's torque limits arrive: if the encoder case shows time at the limit, ask Arnold to raise `encoderTauFilt` to 0.02 s (and recheck one step test), or justify a finer encoder (e.g. 65536 counts, encoder on the motor side of the gearbox).

**Files:** params.m section 8 (ωn, J, gains, `pidKp/Ki/Kd`), `control/pid_ctrl.m`, `tests/step_test.m`, `tests/cycle_test.m`, `tests/withSettle.m`, `tests/getSig.m`.

**Next:** computed-torque control as soon as Charifa's `rne` arrives (one line in `ctc_torque.m`: `tau = rne(q, dq, v, m_payload_model)`), then the 18-run campaign.

---

## 2026-12-16 – Charifa – Link data in DH frames (step 1)

- **Wrote:** `dynamics/linkParamsDH.m`. It takes `link` from params.m (mass, centre of mass and inertia in each link's CAD frame) and returns them in DH frames, which is what Newton–Euler needs. The payload is added to link 3 as a point mass at the tip (frame 3 origin), using the parallel-axis theorem.
- **How the DH frames sit in the CAD frames:** worked out from the joint frames in `robot_arm_DataFile.m`.
  - Frame 1 (base_joint): origin on the shoulder axis; x1 = −x_cad, y1 = +y_cad (up), z1 = −z_cad.
  - Frame 2 (Link1): origin on the elbow axis; z2 = +x_cad; x2 from the shoulder axis to the elbow axis.
  - Frame 3 (Link2): origin at the tip; x3 = −z_cad, y3 = −y_cad, z3 = −x_cad.
- **Geometry check:** the same joint frames give |a1| = 0.012663 m, d1 = 0.321512 m, L1 = 0.316870 m and L2 = 0.360000 m, the values in params.m. The waist and shoulder axes are at 90°, and the shoulder and elbow axes are parallel, as the DH table assumes.
- **Results (no payload):**

  | Link | Mass (kg) | CoM in its DH frame (m) |
  | --- | --- | --- |
  | 1 base_joint | 1.638 | [−0.0083, −0.0773, 0] |
  | 2 Link1 | 3.256 | [−0.2214, −0.0152, 0] |
  | 3 Link2 | 2.275 | [−0.2343, 0.0001, 0] |

  So the upper-arm CoM is 0.095 m from the shoulder axis and the forearm CoM is 0.126 m from the elbow axis, both close to the link line.
- **Test:** `tests/test_linkParamsDH.m` checks the values above, that every inertia is symmetric and positive definite, that mass and inertia trace do not change with the frame, and that the payload adds up correctly. **Result (lab PC, MATLAB R2023a, main branch): OVERALL PASS.**
- **Angle convention:** my frames use a1 = +0.01266 m with θ1 = π − q1, θ2 = q2 − 138.890°, θ3 = q3 + 48.890° (q = Simscape joint angle). The team convention in params.m (a1 = −0.01266 m, `dhSign = [−1;−1;−1]`, `dhOffset = [0; −41.11; −48.89]°`, sim2dh.m) is an equivalent frame choice: both give the same tip position for every q (largest difference 4 µm over 1000 random poses). `robotModel.m` uses `abs(geom.a1)`, so the dynamics work with the team's params.m unchanged.

---

## 2026-12-16 – Charifa – Newton–Euler dynamics (step 2)

- **Wrote:** `dynamics/rne.m`, `tau = rne(q, qd, qdd, m_payload)`, the recursive Newton–Euler method from the lectures (Unit 4), with classic DH frames:
  - **Outward pass** (base → tip): angular velocity, angular acceleration and linear acceleration of each frame, then of each centre of mass. Gravity is included by giving the base an upward acceleration of g = 9.80665 m/s².
  - **Inward pass** (tip → base): Newton (F = m·a) and Euler (N = I·ω̇ + ω × Iω) for each link, then the force and moment each link passes to the one below. The joint torque is the moment about the joint axis.
- **Inputs and outputs use the Simscape convention** (q measured by the Simscape joints, torque sent to the Simscape joint inputs), so no sim2dh/dh2sim conversion is needed in the loop.
- **Also wrote:** `dynamics/robotModel.m` (loads params.m once and keeps the DH table, angle mapping and link data in memory; after changing params.m run `clear robotModel`) and `dynamics/rneCore.m` (the calculation itself, safe for a MATLAB Function block).
- **No friction in rne**, on purpose: the computed-torque controller must not know about it.
- **How M, C and G come out of rne without being written down:**
  - G(q) = rne(q, 0, 0)
  - C(q, q̇)q̇ = rne(q, q̇, 0) − G(q)
  - column k of M(q) = rne(q, 0, e_k) − G(q)
- **Checks before MATLAB** (independent Python copy of the same method): against Lagrange at 20 random states with 0, 0.5 and 1.0 kg; arm stretched horizontally (shoulder 12.923 N·m, elbow 2.804 N·m, exactly weight × lever arm by hand); M(q) symmetric and positive definite.
- **Test:** `tests/test_rne.m` repeats these checks in MATLAB (hand check, reference values, G against the slope of the potential energy, M symmetric and positive definite, time per call). **Result (lab PC, MATLAB R2023a): OVERALL PASS.**

---

## 2026-12-17 – Charifa – Lagrange check, dynamics block, Simscape check, peak torques and motor limits (steps 3 to 8)

Run on the lab PC, MATLAB R2023a, `main` branch with Benedict's `model/robot_arm_23a.slx`.

### Lagrange cross-check (step 4) and sanity checks (step 5)
- **Wrote:** `tests/lagrangeCheck.m`. It builds M(q) from the kinetic energy (exact CoM and angular velocity Jacobians) and G(q) from the potential energy, using only the DH chain, and compares them with Newton–Euler. No Symbolic Math Toolbox needed.
- **First run: check C failed** (largest difference 1.5e-3 N·m, threshold 1e-3). Cause: the test differentiated the Jacobian numerically inside the numerical derivative dM/dq, which amplified rounding error. **Fix:** exact geometric Jacobian Jv = s_k · z_{k-1} × (p_c − o_{k-1}). The difference then dropped to about 1e-9 N·m.
- **Result (1.0 kg payload):**

  | Check | Largest difference | Result |
  | --- | --- | --- |
  | A. M(q), 50 poses | 1.2e-08 kg·m² (largest entry 1.013) | PASS |
  | B. G(q), 50 poses | 6.5e-09 N·m (largest entry 19.212) | PASS |
  | C. Full torque, 20 random states | ~1e-9 N·m after the fix | PASS |
  | D. M(q) symmetric, positive definite, 200 poses | asymmetry 6.0e-15, smallest eigenvalue 0.0188 kg·m² | PASS |

  OVERALL: PASS.

### Dynamics block for the controller (step 7)
- **Wrote:** `dynamics/dynamicsTerms.m`: `[M, Cqd, G] = dynamicsTerms(q, qd, m_payload, rob)`, built from Newton–Euler, so it always agrees with rne.
- **For Benedict:** in `control/ctc_torque.m` (MATLAB Function block) use `tau = rneCore(q, dq, v, m_model, rob)` with `rob` as a block parameter, and add `rob = robotModel();` to `setup_sim.m`. Plain `rne(q, dq, v, m_model)` works in scripts but not inside a block (it runs params.m).

### Check against Simscape (step 6)
- **Wrote:** `tests/simscapeDynamicsCheck.m`. It uses Benedict's closed-loop model **unchanged**: it switches on signal logging in memory for the torque going into the Arm block and the joint angles and speeds coming out, runs one 11 s cycle per payload (PID, no friction), then closes the model **without saving**.
- Simscape does forward dynamics (torque in, motion out), so for a correct model the logged torque must equal `rne(q, dq, qdd)`. qdd is the derivative of the logged dq; both sides are averaged over a 4 ms window to remove numerical noise.
- **Result:**

  | Payload | RMS of (Simscape − rne), waist / shoulder / elbow | As % of peak | Result |
  | --- | --- | --- | --- |
  | 0 kg | 0.0001 / 0.0010 / 0.0006 N·m | 0.018 / 0.010 / 0.021 % | PASS |
  | 0.5 kg | 0.0001 / 0.0009 / 0.0005 N·m | 0.019 / 0.007 / 0.011 % | PASS |
  | 1.0 kg | 0.0002 / 0.0012 / 0.0007 N·m | 0.019 / 0.008 / 0.012 % | PASS |

  Target was below 2 %: the Newton–Euler model matches Simscape about 100 times better than required. The curves overlap completely (`results/charifa_torque_comparison.png`).
- For information, PID tracking with the placeholder gains (largest angle error, waist / shoulder / elbow): 0 kg 0.20 / 2.00 / 3.28°; 0.5 kg 0.26 / 2.38 / 5.19°; 1.0 kg 0.32 / 2.76 / 6.99°. The error grows with payload, which computed-torque control should improve.

### Peak torques (step 3) and motor limits (step 8)
- Computed with rne along the **planned** cycle (what the motors must deliver to follow it, independent of the PID tuning):

  | Payload | Peak torque waist / shoulder / elbow (N·m) | RMS torque (N·m) |
  | --- | --- | --- |
  | 0 kg | 0.539 / 10.578 / 2.409 | 0.186 / 8.558 / 1.434 |
  | 0.5 kg | 0.717 / 12.710 / 3.926 | 0.251 / 10.507 / 2.334 |
  | 1.0 kg | 0.894 / 14.842 / 5.444 | 0.317 / 12.465 / 3.233 |

  Top joint speeds: 1.473 / 0.675 / 0.285 rad/s. The shoulder carries most of the load (gravity on both links and the payload).
- **Motor limits (1.0 kg):** normal = 120 % of peak, rounded up; tight = 80 % of peak, rounded down (the controllers will hit it, for the saturation test). **Now in params.m, section 7:**

  | Joint | Peak (N·m) | Normal limit (N·m) | Tight limit (N·m) |
  | --- | --- | --- | --- |
  | Waist | 0.894 | 1.1 | 0.7 |
  | Shoulder | 14.842 | 17.9 | 11.8 |
  | Elbow | 5.444 | 6.6 | 4.3 |

### Notes
- Loading `robot_arm_23a.slx` on another PC prints a warning that the model workspace data source points to Benedict's own path for `robot_arm_DataFile.m`. Harmless (params.m loads the same data), but Benedict could clear that data source.

---

## 2026-12-18 – Benedict – Review and integration of Charifa's dynamics

**Files received from Charifa:** `rne.m`, `rneCore.m`, `robotModel.m`, `dynamicsTerms.m`, `linkParamsDH.m` (into dynamics/) and `test_linkParamsDH.m`, `test_rne.m`, `lagrangeCheck.m`, `simscapeDynamicsCheck.m` (into tests/).

**Her tests, rerun on my PC (MATLAB R2024b): all PASS.** `test_linkParamsDH`, `test_rne` and `lagrangeCheck` give the results in her 16–17 Dec entries above. I also ran them in Octave during the review, with the same outcome.

**Independent check.** I compared her M(q) and G(q) with my own calculation built straight from the CAD joint frames (the chain that matched Simscape to 0.004 mm), at 16 poses (the stations plus random poses, 0.5 and 1.0 kg). Largest differences: M 1.1e-5 kg·m², G 5e-6 N·m. This rules out a frame mistake that her own tests could not catch, because those compare her code with itself.

**Angle convention (for the report).** `robotModel.m` uses its own DH choice: a1 = +0.01266 m, qSign = [−1; 1; 1], qOffset = [π; −(π/2 + β); β] with β = 48.890°. Arnold's uses a1 = −0.01266 m with dhSign/dhOffset. The two are different but equivalent, and both match the CAD, so they were left as they are. Both take Simscape joint angles as input.

**Changes made to connect it to the loop**
- `control/ctc_torque.m`: the placeholder replaced with `tau = rne(q, dq, v, m_model)`, where v = ddqd + Kv·ė + Kp·e.
- CTC MATLAB Function block: calls `ctc_torque` through `coder.extrinsic`. This avoids passing Charifa's `rob` structure into the block as a parameter (the same "unable to map parameter" problem as before).
- `setup_sim.m`: now also runs `clear robotModel` and `rob = robotModel()`. robotModel keeps its data in memory, so without the clear it would keep stale values after a change to params.m.
- `tests/simscapeDynamicsCheck.m`: model name is now a setting (`robot_arm` here, `robot_arm_23a` for Charifa, who uses R2023a); friction is forced to zero, and PID with perfect sensors is forced, so the comparison is clean. It saves `results/charifa_dynamics_check.mat` (peak torque, RMS torque, top speed, both limits).

**simscapeDynamicsCheck result: OVERALL PASS** (target: RMS difference below 2% of peak torque). Rerun on the final model in R2024b, after the edits above; Charifa's own R2023a run (her 17 Dec entry) agrees to within 0.003% of peak. Her rne torques against the torques Simscape needed along the planned cycle:

| Payload | Peak torque, rne (N·m) | RMS difference, % of peak (waist / shoulder / elbow) |
| --- | --- | --- |
| 0 kg | [0.539 10.58 2.41] | 0.019 / 0.009 / 0.024 |
| 0.5 kg | [0.717 12.71 3.93] | 0.019 / 0.007 / 0.013 |
| 1.0 kg | [0.894 14.84 5.44] | 0.020 / 0.008 / 0.013 |

The largest difference is 0.024% of peak, about 100 times inside the target, so Charifa's dynamics match the Simscape model. The Simscape run was driven by the PID loop, so its peaks include the PID's corrections and run slightly higher (elbow 6.57 against 5.44 N·m at 1.0 kg).

**Torque limits** (pasted into params.m section 7):

| Limit | Waist | Shoulder | Elbow | Basis |
| --- | --- | --- | --- | --- |
| Normal | 1.1 | 17.9 | 6.6 | 120% of the 1.0 kg peak |
| Tight | 0.7 | 11.8 | 4.3 | 80% of the 1.0 kg peak |

Values in N·m. On the 1.0 kg cycle, no friction: peak [0.894 14.842 5.444] N·m, RMS [0.317 12.465 3.233] N·m, top speed [1.473 0.675 0.285] rad/s.

**Check before trusting it in Simulink.** A closed-loop simulation in Octave, with Charifa's dynamics as the arm and ctc_torque as the controller (home → above A in 1 s, ωn = 30): largest joint error 0.003° with the right payload; with the payload wrong by 0.5 kg either way, the arm settles about 0.26° off at the shoulder and 0.2° at the elbow. The offset comes from the missing integral term and is in the right direction in both cases.

**For Charifa:** after any change to robot_arm.slx, re-export it for R2023a (Save As → Export model to previous version) as `robot_arm_23a.slx`.

---

## 2026-12-18 – Benedict – Friction levels agreed (for Arnold)

Agreed on Arnold's behalf, using Charifa's peak torques. Recorded in params.m; `kinematics/frictionLevel.m` reads them.

- **Rule:** Coulomb Fc = share × each joint's peak torque on the 1.0 kg cycle. Peak torque rather than holding torque, because the waist carries no gravity load. Viscous b is set so that b × top speed = Fc.
- **params.m:** `friction.share.none = 0`, `friction.share.low = 0.05`, `friction.share.high = 0.15`.
- **Use:** `[fric_Fc, fric_b] = frictionLevel('high');` after `setup_sim`. params.m itself keeps friction at zero, so every test turns it on deliberately.

| Level | Fc (N·m) | b (N·m·s/rad) |
| --- | --- | --- |
| None | 0 | 0 |
| Low (5%) | [0.045 0.742 0.272] | [0.030 1.099 0.956] |
| High (15%) | [0.134 2.226 0.817] | [0.091 3.296 2.867] |

Top joint speeds on the cycle: about 1.47, 0.68 and 0.28 rad/s.

- **Note for the report:** at top speed the viscous and Coulomb parts add up, so "high" friction there is about 30% of peak torque (4.5 N·m at the shoulder), not 15%.
- **Still open:** Arnold's "Check friction" task (spin one joint at constant speed in Simscape; the torque should be within 5% of the set value).

---

## 2026-12-18 – Benedict – Computed-torque control: first tests

`cycle_test` with ctrl.mode = 2, ωn = 30 (KpCT = 900, KvCT = 60), perfect sensors; PID shown for comparison:

| Controller | Payload | Friction | Tip RMS | Tip max | At A / B | Peak torque (N·m) | Time at limit (s) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| CTC | 0.5 kg | none | 0.02 mm | 0.03 mm | 0.00 / 0.00 mm | [0.72 12.7 3.93] | 0 |
| CTC | 1.0 kg | none | 3.22 mm | 4.98 mm | 2.33 / 2.33 mm | [0.89 14.8 5.40] | 0 |
| CTC | 0.5 kg | high | 4.57 mm | 7.23 mm | 2.72 / 2.72 mm | [0.92 16.1 4.67] | 0 |
| CTC | 1.0 kg | high | 5.71 mm | 10.44 mm | 3.78 / 3.78 mm | [1.10 17.9 6.06] | [0.10 0.89 0] |
| PID | 0.5 kg | high | 1.43 mm | 2.43 mm | 1.58 / 1.54 mm | [0.92 16.2 4.79] | 0 |
| PID | 1.0 kg | high | 1.99 mm | 6.73 mm | 1.64 / 1.60 mm | [1.09 17.9 6.24] | [0.08 0.89 0] |

- With the right model, CTC is about 40 times more accurate than PID (0.02 mm against 0.81 mm).
- With 1.0 kg the arm sags 0.25° at the shoulder and 0.30° at the elbow (RMS): CTC supplies gravity torque for 0.5 kg and has no integral term to make up the rest. The Octave check predicted 0.26° at the shoulder, so the Simulink block behaves as the maths says.
- Friction acts the same way: CTC's model has none, and the feedback only pushes in proportion to the error, so the joints stop short of the target.
- At 1.0 kg with high friction both controllers reach the shoulder's normal limit (17.9 N·m) for about 0.9 s. The limit was sized without friction. It is the same for both controllers, so the comparison stays fair.
- PID stops about 1.6 mm short at A and B under high friction. Its integral needs roughly half a second to build up the extra torque to overcome friction, and the pause at A and B is only 0.5 s. A longer pause would let it get closer.

---

## 2026-12-18 – Benedict – Test campaign

**Scripts:** `runCampaign.m` (repo root) runs 2 controllers × 3 payloads (0, 0.5, 1.0 kg) × 3 friction levels (none, low, high) = 18 cycles. `tests/cycleMetrics.m` does the same calculations as cycle_test and returns them as a struct. Both controllers use the same trajectory, ωn = 30, torque limits and sensors; the gains stay frozen; the controller's model always assumes 0.5 kg and no friction. Each run starts with a 2 s hold at home, and errors are measured after it.

**Settings at the top of runCampaign.m:** `sensor.mode` (1 perfect, 2 encoder) and `limitName` ('normal' or 'tight'). Each campaign saves under its own name in results/: `campaign_<sensors>_<limit>.mat` and `.csv`, plus `_tipRMS.png`, `_station.png` and `_time.png`.

**Problem and fix:** the first version saved every campaign to the same `campaign.*` files, so the encoder campaign overwrote the perfect-sensor one. Fixed by adding the `<sensors>_<limit>` tag to every file name, and all three campaigns were rerun.

### Campaign 1: perfect sensors, normal limit (main result; 4.1 min)

Tip error in mm; B is within 0.04 mm of A in every run.

| Friction | Payload | PID RMS | CTC RMS | PID at A | CTC at A |
| --- | --- | --- | --- | --- | --- |
| None | 0 kg | 0.71 | 3.27 | 0.08 | 2.37 |
| None | 0.5 kg (model) | 0.81 | **0.02** | 0.15 | **0.00** |
| None | 1.0 kg | 0.97 | 3.22 | 0.21 | 2.33 |
| Low | 0 kg | 0.81 | 3.63 | 0.47 | 2.31 |
| Low | 0.5 kg | 0.90 | 1.53 | 0.55 | 0.48 |
| Low | 1.0 kg | 1.05 | 3.54 | 0.65 | 2.47 |
| High | 0 kg | 1.40 | 5.64 | 1.53 | 3.36 |
| High | 0.5 kg | 1.43 | 4.57 | 1.58 | 2.72 |
| High | 1.0 kg | 1.99 | 5.71 | 1.64 | 3.78 |

### Campaign 2: encoder, normal limit (4.8 min)

| Friction | Payload | PID RMS | CTC RMS | PID at A | CTC at A |
| --- | --- | --- | --- | --- | --- |
| None | 0 kg | 0.64 | 3.29 | 0.41 | 2.60 |
| None | 0.5 kg (model) | 0.74 | **0.36** | 0.41 | 0.40 |
| None | 1.0 kg | 0.94 | 3.15 | 0.37 | 2.42 |
| Low | 0 kg | 0.73 | 3.58 | 0.64 | 2.24 |
| Low | 0.5 kg | 0.83 | 1.36 | 0.64 | 0.57 |
| Low | 1.0 kg | 1.02 | 3.48 | 0.70 | 2.51 |
| High | 0 kg | 1.34 | 5.66 | 1.70 | 3.22 |
| High | 0.5 kg | 1.40 | 4.46 | 1.69 | 2.60 |
| High | 1.0 kg | 2.37 | 5.78 | 1.71 | 3.72 |

### Campaign 3: perfect sensors, tight limit (3.8 min)

The 0 kg runs with no or low friction gave the same results as campaign 1. Every other run failed: tip RMS 100–350 mm, and up to 400 mm at the stations.

**Cause:** the tight limit is below the torque needed just to hold the arm still. Holding torques from Charifa's model (N·m), against the tight limits of 11.8 (shoulder) and 4.3 (elbow):

| Pose | 0 kg | 0.5 kg | 1.0 kg |
| --- | --- | --- | --- |
| Home, elbow | 2.4 | 3.9 | **5.4** |
| Above A, shoulder | 8.8 | 10.8 | **12.8** |
| A, shoulder | 10.1 | **12.1** | **14.1** |

- With 1.0 kg the arm cannot be held even at home, so it sags before the cycle starts. With 0.5 kg the shoulder cannot hold it at A.
- At 0.5 kg with low friction, PID ends only 2 mm off at A: the shoulder's 0.74 N·m of Coulomb friction covers the 0.3 N·m shortfall, like a brake.
- With 0 kg and high friction, the arm falls behind during the moves (the motor also has to overcome friction) and catches up during the pauses (about 1.5 mm at A and B).
- **Decision:** the tight limit is not used as a main figure. It is one point in the failure analysis: this cycle is slow, so the shoulder torque is almost all gravity (peak 14.8 N·m against 14.1 N·m to hold still at A). A motor sized below the holding torque fails whichever controller is used.

### Findings

1. **CTC wins only when its model is exactly right:** 0.02 mm against PID's 0.81 mm, about 50 times better. In the other 8 conditions PID is more accurate, usually by 2–4 times.
2. **The direction of the payload error does not matter:** 0.5 kg too light or too heavy gives the same 3.2–3.3 mm for CTC.
3. **PID barely notices the payload** (0.71 to 0.97 mm from 0 to 1.0 kg): its integral term takes up the change in weight. Friction affects PID more than payload does.
4. **Friction hurts CTC more than PID** (0.02 → 4.57 mm against 0.81 → 1.43 mm at 0.5 kg), because friction is not in CTC's model and CTC has no integral term.
5. **The encoder narrows the gap but does not change the ranking.** In the nominal case CTC drops from 0.02 to 0.36 mm against PID's 0.74 mm (2 times better instead of 50). Both stop near 0.4 mm at the stations, which is the encoder's resolution.
6. **One exception:** at 0.5 kg with low friction, CTC is slightly better at the stations (0.48 against 0.55 mm) but worse over the cycle (1.53 against 0.90 mm).

**Figures:** `results/campaign_perfect_normal_tipRMS.png` (main figure), `_station.png`, `_time.png`; the same for `encoder_normal`; `campaign_perfect_tight_time.png` for the failure analysis. These are bar charts (one panel per friction level) rather than the line chart in the plan; they show the same comparison.

---

## 2026-12-18 – Benedict – Failure analysis: checking each cause against the model

Each cause of lost accuracy was predicted from Charifa's dynamics at station A (Octave, Kp = ωn² = 900, model payload 0.5 kg) and compared with the campaign.

**1. Wrong payload in CTC's model.** At standstill CTC's feedback must make up the gravity torque its model gets wrong: M·Kp·e = G_actual − G_model, so e = (Kp·M)⁻¹·ΔG.

| Actual payload | ΔG at A (N·m) | Predicted joint error | Predicted tip error | Measured at A |
| --- | --- | --- | --- | --- |
| 0 kg | [0, +2.00, +0.57] | shoulder 0.27°, elbow 0.04° | 2.35 mm | 2.37 mm |
| 1.0 kg | [0, −2.00, −0.57] | shoulder −0.27°, elbow −0.04° | 2.35 mm | 2.33 mm |

The prediction matches to within 0.02 mm, so this error is fully explained by the gravity mismatch. It does not shrink with time, because CTC has no integral term. Raising Kp would shrink it (e ∝ 1/ωn²), at the cost of more encoder noise in the torque.

**2. Coulomb friction (model correct, 0.5 kg).** Near standstill the controller's push M·Kp·e must exceed the friction Fc before the joint moves again, so the joint can stop anywhere inside a band around the target. Edge of that band at A, depending on the direction each joint arrives from:

| Friction | Band edge (tip) | Measured at A |
| --- | --- | --- |
| Low | 1.0–1.3 mm | 0.48 mm |
| High | 3.0–3.9 mm | 2.72 mm |

Both measurements sit inside the band. They are below its edge because the tanh in the friction model (vs = 0.01 rad/s) does not truly stick: near zero speed it acts as a very strong damper (Fc/vs ≈ 220 N·m·s/rad at the shoulder, high friction), so the joint keeps creeping towards the target during the 0.5 s pause. With payload and friction errors together, the band edge reaches 5.3 mm; measured 3.36 mm (0 kg) and 3.78 mm (1.0 kg).

**3. Torque limit below the holding torque.** See the Test campaign entry, campaign 3: with the tight limit, the shoulder cannot hold 0.5 kg at A (12.1 N·m needed, 11.8 available) and the elbow cannot hold 1.0 kg at home (5.4 against 4.3). No controller can fix that.

**4. What limits PID.** Its integral term removes payload and friction errors given time. Three things remain:
- lag behind the moving target during the moves (0.8 mm RMS at ωn = 30, falling as 1/ωn²)
- too little time in the 0.5 s pause for the integral to overcome high friction (1.6 mm left at A)
- the encoder's resolution (about 0.4 mm at the stations)

---

## 2026-12-20 – Benedict – Tight limit: why CTC does not recover

Checked the joint errors in `results/campaign_perfect_tight.mat` (runs 3 and 4: 0.5 kg, no friction, tight limit). With the tight limit PID recovers after each station, but CTC never does.

| Controller | Largest shoulder error | Largest elbow error | Time at limit, waist / shoulder / elbow |
| --- | --- | --- | --- |
| PID | 32.7° | 0.6° | 0.52 / 4.06 / 0 s |
| CTC | 135.4° | 167.1° | 1.63 / 8.47 / 7.20 s |

- **PID:** only the shoulder sags (it cannot hold 0.5 kg at A: 12.1 N·m needed, 11.8 available). The elbow stays on target, and the shoulder recovers as soon as the arm lifts.
- **CTC:** the shoulder and elbow move apart in opposite directions and the elbow sits at its limit for 7.2 s, although the elbow alone has enough torque to hold its pose.
- **Cause, checked with Charifa's model:** CTC's torque uses the full mass matrix, and at A M(3,2) = 0.117 kg·m². An 8° shoulder error alone makes CTC ask the elbow for 0.117 × 900 × 0.14 rad ≈ 14.7 N·m, more than three times its 4.3 N·m limit. The elbow saturates, is pushed off its target, and the folded arm needs even more torque, so the error grows. PID's loops are independent, so a shoulder error never reaches the elbow.
- **Wording:** "model wrong" in figures and notes means a **model mismatch**: CTC assumes 0.5 kg and no friction, while the arm has 0, 0.5 or 1.0 kg and none, low or high friction. Everything else in CTC's model is exact (rne matches Simscape to within 0.024% of peak). The time plot's lower panel title in `runCampaign.m` is changed from "Model wrong" to "Model mismatch"; rerun the campaigns to update the saved figures.
- **Report:** both points are in the failure-analysis draft (Claude doc "RE5121 Group B: Failure analysis"), with the tight-limit time plot and tip RMS chart as Figures 1 and 2.

---

## 2026-12-20 – Benedict – README, startup.m and runAll.m

- **Found while reviewing the `benedict` branch:** `startup.m` was never committed (the 15 Dec entry relies on it), so a fresh clone could not find the model, the STEP files or params.m. Added it at the top level.
- **`README.md`** (top level): aim, main result, requirements, quick start, the variables that set the test conditions, how to reproduce every result, folder layout, credits. Written for the lecturer.
- **`runAll.m`:** runs all 12 tests, then the three campaigns (perfect/normal, encoder/normal, perfect/tight), about 20 min. Each step runs in the base workspace; its output goes to `results/runAll_log.txt`, and a PASS / FAIL / done / ERROR summary is printed at the end. `runAll('tests')` runs the tests only. _First run: result_
- **`runCampaign.m`:** takes `campaignSensorMode` and `campaignLimit` from runAll when they are set; the lower time-plot title now reads "Model mismatch".
- **Report:** `docs/report.m`, written in MATLAB publishing markup. Open it as a live script, save as `report.mlx`, hide the code and export to PDF. Its figures and most tables are computed from `results/*.mat` and Charifa's dynamics model, so they always match the saved campaigns; sections 3–6 (Arnold, Charifa), 12 and 13 hold the facts from this notebook with [notes] for the authors to complete.
- **Clean-up to do:** `model/robot_arm.slxc` is in the repository although `.gitignore` excludes it (it was added before the rule). Remove it from tracking with `git rm --cached model/robot_arm.slxc`.

---

## 2026-12-20 – Arnold – Jacobian and statics (Day 3 afternoon)

- **Wrote:** `kinematics/jacobian.m` - 3x3 geometric Jacobian (tip linear velocity), walking the same DH chain as fk.m, so it can't disagree with it.
- **Check:** `tests/test_jacobian.m`. Against finite differences of fk.m, both in DH angles directly (worst error 1e-10) and in Simscape angles through sim2dh (worst error 1e-10). The second one matters: J w.r.t. q_dh is not J w.r.t. q_sim, since dhSign flips the derivative too (same point as the "speeds and accelerations convert with the sign only" note on the trajectory) - so `J_sim = J_dh*diag(dhSign)`.
- **Singularities:** det(J) along the whole planned cycle. Closest the arm gets to elbow-straight is 68.9 deg, closest the tip gets to the waist axis is 350 mm - nowhere near either singularity, which just confirms the Day 1 station choice was already a good one.
- **Statics:** tau = J'*F for the payload's weight alone at Home, Above A and Station A. F = [0;0;m*g], not -m*g (G(q) = dP/dq with P = m*g*p_z) - caught myself on the first run, where it came out exactly backwards in sign.
- **Cross-check with Charifa's dynamics:** the payload-only torque from the Jacobian matches rne's own 0 -> 1.0 kg torque change to 6e-6 N*m at every pose, and rne itself reproduces her holding-torque table (elbow at Home 2.41/3.93/5.44, shoulder at Above A 8.82/10.82/12.82, shoulder at A 10.08/12.09/14.09 N*m, 0/0.5/1.0 kg) - two independent derivations (Jacobian-transpose statics, Newton-Euler) agreeing is a good sign neither has a hidden mistake.
- **Result:** PASS on all four checks.

---

## 2026-12-20 – Arnold – Check friction (Day 3 morning)

- **Wrote:** `tests/test_friction_simscape.m` - spins the waist joint at a constant 0.5 rad/s in the real `robot_arm.slx` (shoulder and elbow held at home), by handing the model a one-segment trajectory that's just a ramp (a quintic with only a0 and a1 set, rest zero). The waist carries no gravity load at any angle and M(1,1) doesn't depend on q1, so at a truly constant speed the only torque left in its equation is friction - nothing to subtract out by hand to get the comparison number.
- Compares the logged `tau_f` against `frictionTorque.m` at the measured steady speed (from a linear fit to the logged `q`); pass is within 5%, matching the task doc.
- **Not run yet:** this machine has no Simscape / Simscape Multibody licensed (`ver` shows MATLAB and Simulink only), so I can't simulate `robot_arm.slx` here. Checked everything that doesn't need Simscape by hand (the ramp trajectory evaluates correctly, `frictionTorque` gives 0.1797 N*m at 0.5 rad/s for the high level) - just the actual Simscape run is still outstanding. Needs running on a PC with the full toolchain (mine, Benedict's or Charifa's) before this can be marked PASS or FAIL.

## Next

- Benedict: write the failure-analysis section of the report from the entry above; assemble the report, slides and demo; runAll.m. Clear the model workspace's data source that points to my own path for `robot_arm_DataFile.m` (Charifa's 17 Dec note), then re-export `robot_arm_23a.slx`. Update the header comment in params.m, which still says the InitFcn calls it.
- Arnold: run `tests/test_friction_simscape.m` on a machine with Simscape and record the result.
- Charifa: report sections on dynamics and torque limits.
