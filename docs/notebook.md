# RE5121 Group B – Engineering notebook

Dated entries, newest at the bottom. Add to the end; never rewrite old entries.
Each entry: what was done, settings used, result, problems and fixes, next step.

---

## 2026-12-15 – Benedict – Software set-up

- **MATLAB release:** R2024b
- **Products used:** Simulink, Simscape, Simscape Multibody
- **Also installed:** Peter Corke's Robotics Toolbox (for cross-checking our own code only)
- **Full product list:** _paste the output of `ver` here_
- **Repository:** _add the GitHub URL here_; folders model/, params/, kinematics/, dynamics/, control/, tests/, results/, docs/; one branch per member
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

**Visual check:** marker spheres (radius 15 mm) fixed to the world at each station. With the joints' position targets set to the angles above, Update Diagram (Ctrl+D) shows the tip inside each marker. _Note the Transform Sensor reading at A and B here._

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
- `test_ik.m`: also checks the stations against the agreed joint angles. `test_trajectory.m`: also checks the start equals `q_home` and the tip passes through A and B. Both pass in a check run in Octave with the CAD values. _Rerun in MATLAB: result_
- `test_fk.m`: converts angles with sim2dh, finds the joints and the World/tip blocks by name (inside the Arm subsystem), handles the solver's deg units, tries the other waist sign, and calls `setup_sim`.
- `frictionTorque.m`: unchanged maths; note added that it returns the **resisting** torque (positive with positive speed), so it is subtracted.

**Merged into robot_arm.slx**
- **Trajectory:** Arnold's TrajectoryGen block replaces the three Constants inside the Trajectory subsystem. Inputs: Clock → `t`, Constant `traj.coeffs` → `coeffs`, Constant `traj.tBounds` → `tBounds`. Outputs mapped by meaning: his `q` → `qd`, his `qd` → `dqd`, his `qdd` → `ddqd` (in his files `qd` means speed; in the loop it means desired angle). After 11 s it holds the last point (home).
- **Friction:** the Friction block now calls `frictionTorque(dq(:), fric_b(:), fric_Fc(:), fric_vs)` on the **true** joint speed; the Sum before the Arm changed from `++` to `+-`. _Confirm Sum signs set to +-_
- **Encoder:** Arnold's EncoderModel block (with Constants `encoderCounts`, `encoderTs`, `encoderTauFilt`) inside Sensors → Encoder; `q` → `qTrue`, `qEnc` → `q_enc`, `qdEnc` → `dq_enc`; the `dq` input ends in a Terminator. **Sample time set to `encoderTs`**, because the model is variable-step (his harness was fixed-step 1 ms). His `encoderOn` switches are not used; `sensor.mode` picks perfect vs encoder. _Confirm done_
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

**Chosen:** _A or B_; `q_home` in params.m updated to match.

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

## Next

- Benedict: computed-torque control as soon as Charifa's `rne` arrives (one line in `ctc_torque.m`: `tau = rne(q, dq, v, m_payload_model)`), then the 18-run campaign.
- Arnold: review and commit the corrected kinematics files; set the friction levels once Charifa's peak torques arrive.
- Charifa: link data in DH frames; Newton–Euler in Simscape joint angles (or convert with sim2dh); payload now 0.36 m from the elbow; peak torques to Arnold, dynamics block to Benedict.