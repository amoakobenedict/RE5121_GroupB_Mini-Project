# RE5121 Group B: PID against computed-torque control on a 3-joint arm

RE5121 Foundations of Robotics, Academic City University. Lecturer: Dr. Amin A. M. Fadlalla.
Group B: Benedict Kweku Amoako, Arnold Kimkpe, Charifa Bance.

A simulated 3-joint arm (waist, shoulder, elbow) carries a payload from station A to station B and back to home. Two controllers follow the same path: independent-joint PID and computed-torque control (CTC). CTC's built-in model of the arm always assumes a 0.5 kg payload and no joint friction, while the simulated arm carries 0, 0.5 or 1.0 kg and has no, low or high friction.

## Main result

**CTC is about 50 times more accurate than PID when its model matches the arm, and 2 to 5 times less accurate as soon as the payload or the friction differs from what it assumes.**

Tip error over one 11 s cycle (RMS, mm), perfect sensors, normal torque limits:

| Friction | Payload | PID | CTC |
| --- | --- | --- | --- |
| None | 0 kg | 0.71 | 3.27 |
| None | 0.5 kg (matches CTC's model) | 0.81 | **0.02** |
| None | 1.0 kg | 0.97 | 3.22 |
| Low | 0.5 kg | 0.90 | 1.53 |
| High | 0.5 kg | 1.43 | 4.57 |
| High | 1.0 kg | 1.99 | 5.71 |

- CTC has no integral term, so it cannot make up gravity torque or friction its model leaves out. The offset this causes at the stations (2.35 mm predicted from the model, 2.33–2.37 mm measured) is fully explained by the payload mismatch.
- PID's integral term builds up whatever torque is missing, so payload hardly affects it. Its error comes from lagging the moving target and from friction slowing the integral.
- With a realistic 4096-count encoder, the ranking stays the same, and in the matched case CTC is 2 times better instead of 50.
- With motor limits below the torque needed to hold the arm still, both controllers fail. With 0.5 kg, PID recovers after each station while CTC does not: CTC's coupled torque command drives the elbow into its limit as soon as the shoulder falls behind.

Full tables: `results/campaign_*.csv`.

## Report and documentation

| File | Contents |
| --- | --- |
| `docs/report.pdf` | The final report |
| `docs/report.mlx`, `docs/report.m` | The report as a live script, and its plain-text source; every figure and most tables are computed from `results/` |
| `docs/notebook.md` | Engineering notebook: every decision, test and fix, by date and author |
| `docs/project_overview.md` | One-page summary of the project |
| `robot_arm.mp4` | Recording of one pick-and-place cycle in Mechanics Explorer (PID, 0.5 kg, 13 s) |

## Requirements

- MATLAB **R2024b** with Simulink, Simscape, Simscape Multibody and Robotics System Toolbox (used by `fk.m` for Euler angles and quaternions).
- `model/robot_arm_23a.slx` is the same model saved for R2023a.

## Quick start

1. Clone the repository and open MATLAB in its top folder.
2. Type `startup` to add every project folder to the path (MATLAB does this by itself if it starts in this folder).
3. Type `setup_sim`. **Run it before every simulation**: it loads `params/params.m`, builds the trajectory and loads the dynamics model.
4. Open `model/robot_arm.slx` and press Run to see one cycle with PID. The arm moves in Mechanics Explorer, as in `robot_arm.mp4`.

To choose the test conditions, set these after `setup_sim` and before running:

| Variable | Values | Meaning |
| --- | --- | --- |
| `ctrl.mode` | 1 or 2 | 1 = PID, 2 = computed-torque control |
| `sensor.mode` | 1 or 2 | 1 = perfect sensors, 2 = 4096-count encoder model |
| `m_payload` | 0, 0.5, 1.0 | Payload actually carried (kg); CTC always assumes 0.5 kg |
| `[fric_Fc, fric_b] = frictionLevel('high')` | 'none', 'low', 'high' | Joint friction |
| `tauMax.active = tauMax.tight` | `tauMax.normal`, `tauMax.tight` | Motor torque limits |

Or run `cycle_test` (in `tests/`), which runs one cycle with the settings at its top and prints the errors.

## Reproduce every result

```matlab
runAll            % all tests, then the three campaigns (about 20 min)
runAll('tests')   % the tests only (a few minutes)
```

`runAll` prints PASS, FAIL or done for each step and saves the full output to `results/runAll_log.txt`. The campaigns rewrite the tables and figures in `results/`. In the last full run (20 December 2026, MATLAB R2024b) every test passed; `test_jacobian` and `test_friction_simscape` were added to `runAll` afterwards and pass on their own.

| Step | What it checks | Owner |
| --- | --- | --- |
| `test_fk` | Forward kinematics against the Simscape model, 100 random poses (largest error 0.004 mm) | Arnold |
| `test_ik` | Inverse then forward kinematics, 200 poses; station joint angles | Arnold |
| `test_trajectory`, `test_trajectory_block` | Quintic trajectory hits every waypoint with zero speed; Simulink block matches | Arnold |
| `test_friction`, `test_friction_block` | Friction model and its Simulink block | Arnold |
| `test_encoder`, `test_encoder_block` | Encoder quantisation, speed estimate, on/off switch | Arnold |
| `test_jacobian` | Jacobian against finite differences (within 1e-10); distance from singular poses; holding torques from J'F against Newton–Euler (within 6e-6 N·m) | Arnold |
| `test_friction_simscape` | Friction torque in the Simscape model with the waist at constant speed (0.00% error, target 5%) | Arnold |
| `test_linkParamsDH` | Link mass data moved into DH frames | Charifa |
| `test_rne`, `lagrangeCheck` | Newton–Euler against a hand calculation and against Lagrange | Charifa |
| `simscapeDynamicsCheck` | Newton–Euler torques against Simscape (within 0.024% of peak); prints the torque limits | Charifa |
| `runCampaign` | 18 runs: 2 controllers × 3 payloads × 3 friction levels | Benedict |

## Repository layout

| Folder | Contents |
| --- | --- |
| `model/` | Simscape model `robot_arm.slx` (and the R2023a copy), CAD (STEP), solver settings |
| `params/` | `params.m`: every number the project uses (geometry, masses, stations, gains, limits, friction levels) |
| `kinematics/` | Forward and inverse kinematics, Jacobian, angle conversions, trajectory, friction and encoder models |
| `dynamics/` | Newton–Euler dynamics (`rne.m`), mass matrix, Coriolis and gravity terms |
| `control/` | `pid_ctrl.m` (PID with anti-windup) and `ctc_torque.m` (computed-torque control) |
| `tests/` | Every test above, plus `cycle_test.m` and `step_test.m` used for tuning |
| `results/` | Campaign tables (`.csv`, `.mat`) and figures (`.png`) |
| `docs/` | The report (PDF, live script and source), the engineering notebook and the project overview |
| top level | `startup.m`, `setup_sim.m`, `runCampaign.m`, `runAll.m`, and the demo recording `robot_arm.mp4` |

## How the simulation is built

Trajectory → Controller (PID or CTC, 1 kHz) → torque limit → minus joint friction → Simscape arm → sensors (perfect or encoder) → back to the controller.

- **Arm:** imported from CAD with `smimport`; masses and inertias from the CAD data file. Elbow to gripper 0.360 m.
- **Path:** home (0.35, 0, 0.45) m → above A → A (0.28, −0.28, 0.10) m → above A → above B → B (0.28, 0.28, 0.10) m → above B → home, with a quintic move per segment and 0.5 s pauses at A and B; 11 s in total.
- **Controllers:** both tuned to the same natural frequency, ωn = 30 rad/s. PID gains come from one design inertia per joint; CTC uses the full Newton–Euler model with Kp = ωn², Kv = 2ωn.
- **Angles:** all signals in the loop use Simscape joint angles. `sim2dh.m` and `dh2sim.m` convert to and from the DH angles used by `fk.m` and `ik.m`.
- **Units:** SI throughout; joint order q = [waist; shoulder; elbow].

## Branches

`main` holds the final, merged project. `arnold`, `charifa` and `benedict` are each member's working branch.

## Credits

The arm's CAD, `robot_arm.xml` and `robot_arm_DataFile.m` come from [abdelhalimbmd1-cpu/3dof-robot-arm-ctc](https://github.com/abdelhalimbmd1-cpu/3dof-robot-arm-ctc) (MIT licence). All other code was written by Group B, with the help of an AI assistant as declared in the report (Section 13).