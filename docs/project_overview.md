# RE5121 Group B: Project overview

Summary of the project for quick reference, cross-checked against `README.md`, `docs/notebook.md` and the presentation deck.

## What the project is

A simulated 3-joint robot arm (waist → shoulder → elbow, built from open-source CAD via Simscape Multibody) does a pick-and-place cycle: **home → Station A → home → Station B → home**, 11 seconds total, carrying a payload at the gripper. Two different joint controllers are each made to drive the same arm through the same cycle, and the project measures how well each one tracks the path.

## What we wanted to achieve

Answer one question: **"How much of computed-torque control's (CTC) precision survives a wrong payload and joint friction?"**

- **PID** (independent-joint): no model of the arm at all - treats each joint as a fixed inertia and corrects error as it appears, using an integral term to mop up whatever torque it's missing (gravity, friction, etc.).
- **CTC**: computes the exact torque needed using a full dynamics model (mass matrix M, Coriolis C, gravity G from Newton-Euler), but that model is frozen to assume **0.5 kg payload and zero friction** - so it's only "right" in 1 of the 9 test conditions.

The hypothesis to test: CTC should crush PID when its model matches reality, but has no safety net (no integral term) when the real arm diverges from what the model assumes.

## How we achieved it (methods)

1. **Kinematics** - DH-convention forward/inverse kinematics, matched against Simscape's own geometry.
2. **Trajectory** - one quintic polynomial per joint per segment, zero speed/acceleration at every waypoint, stitched into the full 11 s cycle.
3. **Dynamics** - recursive Newton-Euler (outward velocity/acceleration pass, inward force/torque pass) to get M(q), C(q,q̇), G(q); cross-checked against a Lagrange (energy-based) derivation.
4. **Jacobian & statics** - geometric Jacobian for tip velocity, singularity margins, and tau = J'*F for holding-torque cross-checks.
5. **Friction & encoder models** - a Coulomb+viscous friction law (tanh-smoothed), and a 4096-count encoder with a filtered speed estimate, both as drop-in Simulink blocks.
6. **Controllers** - PID (Kp = J*wn^2, Kd = 2*zeta*wn*J, Ki = J*wn^3/10) and CTC (tau = M(qdd_d + Kv*ed + Kp*e) + C*qd + G), both tuned to the same wn = 30 rad/s for fairness.
7. **Campaign** - 2 controllers x 3 payloads (0/0.5/1.0 kg) x 3 friction levels (none/low/high) = 18 runs, repeated across 3 scenarios (perfect sensors/normal limits, encoder/normal limits, perfect sensors/tight torque limits) = 54 runs total.
8. Every subsystem was verified independently *before* trusting the campaign numbers (verification table in README / slide 6).

## What we achieved (results)

- **CTC is ~50x more accurate than PID when its model is exactly right** (0.02 mm vs. 0.81 mm RMS tip error), but **2-5x worse than PID in every one of the other 8 conditions** - because it has no integral term to absorb a wrong payload or unmodeled friction.
- Every error was *predicted analytically from the dynamics model first*, then matched to within hundredths of a millimeter against the simulation - e.g. the payload-mismatch offset formula e = (Kp*M)^-1 * Delta-G predicted 2.35 mm, measured 2.33-2.37 mm.
- Under a torque limit below the holding torque, PID sags and recovers; CTC's joint coupling makes the error cascade until the arm folds (shoulder lag forces the elbow to demand 3x its torque limit).
- Conclusion: CTC needs a complete model to win; PID just needs time (its integral) and is far more robust to the unknown.

## What Arnold did specifically

Per the notebook and README's test-ownership table:

- **Forward kinematics** (`fk.m`) - verified against Simscape to 0.004 mm, after finding and fixing the DH-vs-Simscape angle convention mismatch (`sim2dh.m` / `dh2sim.m`).
- **Inverse kinematics** (`ik.m`) - round-trip with FK to 3e-16 m.
- **Trajectory generation** (`buildTrajectory.m` / `evalTrajectory.m`) - quintic-per-segment, exact waypoint hits, matching Simulink block.
- **Friction model** (`frictionTorque.m`, Coulomb + viscous + tanh) and its Simulink block - plus the Day-3 Simscape spin-up test, confirming the real block delivers friction torque within 0.00% of the formula at 0.5 rad/s.
- **Encoder model** (`encoderStep.m`) - 4096-count quantization + filtered speed estimate, verified against a straight pass-through and against the standalone block.
- **Jacobian and statics** (`jacobian.m`) - verified against finite differences of own FK (both in DH and Simscape angles), confirmed the planned cycle stays well clear of singular poses (68.9 deg from elbow-straight, 350 mm from the waist axis), and cross-checked tau = J'*F against Charifa's independent Newton-Euler holding torques to 6e-6 N*m.

Arnold's slice of the project was essentially **everything "geometric"** - where the arm's tip is for a given joint configuration and vice versa, how it moves smoothly between waypoints, what friction and sensor imperfections look like, and how joint torques relate to tip forces/velocities - while Charifa owned the dynamics/torque-limit side and Benedict owned the control loop, integration, and the campaign/report assembly.
