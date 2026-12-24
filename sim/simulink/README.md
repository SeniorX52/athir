# Pegasus open-loop Simulink model (13 Nov 2026)

The course's "model + open-loop simulation" deliverable: the quad with **no controller**, in Simulink, with plots of
the inputs and the outputs. The report that uses it is [`../../report/ATHIR-Final-Report.pdf`](../../report/ATHIR-Final-Report.pdf).

| File | What it is |
|---|---|
| `pegasus_openloop.slx` | The Simulink model: thrust commands → thrust limits → **Motors** (first-order lag) → **Mixer** → **Quadcopter dynamics** (MATLAB Function block calling `quad_eom.m`, plus an integrator for the 12 states). Scopes *Inputs* and *Outputs*; `To Workspace` logging. |
| `quad_eom.m` | The equations of motion (the report's eqs. 1–3): the standard 6-DOF rigid body. NED position and velocity, ZYX Euler angles, body rates p q r, Euler's equations, and the Euler-angle kinematics. |
| `quad_eom_simple.m` | The proposal's near-hover shortcut (angle rates = body rates), kept only for the comparison. |
| `verify_models.m` | Checks the model (13 Nov): Simulink vs ode45 (0.003°), vs MathWorks' Aerospace Blockset **6DOF (Euler Angles)** block with the same motors and mixer (agrees to 1e-14°), and vs the near-hover shortcut (off by 22° and 27° in the two large-angle tests). Writes `verify_*.png`. |
| `openloop_scenarios.m` | The test inputs, shared by `run_openloop.m` and `verify_models.m`. |
| `pegasus_openloop_params.m` | The parameters (11 Nov data sheet: m 1.51 kg, I 0.0131/0.0145/0.0209, d 0.159 m, kT 1.39e-5, kQ 2.0e-7, Tmax 8 N, τ 0.05 s). |
| `build_pegasus_openloop.m` | Rebuilds the `.slx` from scratch (run it after changing the model's structure). |
| `run_openloop.m` | Runs the four tests and writes the figures to `../../report/figures/` and the numbers to `openloop_results.txt`. |

## Run it

In MATLAB, from this folder:

```matlab
run_openloop          % all tests, plots and the block-diagram pictures (about 1 min)
```

Or open `pegasus_openloop.slx` and press **Run**. With an empty workspace it starts in hover and gives motor 2
1 % more thrust at 1 s; double-click the **Inputs** and **Outputs** scopes. To try your own input, set
`Tcmd = [t T1 T2 T3 T4]` rows in the workspace (each row holds until the next), e.g.

```matlab
P = pegasus_openloop_params();
Tcmd = [0, P.Th*[1 1 1 1]; 1, P.Th*[1.05 1.05 1.05 1.05]];   % +5 % on all motors from 1 s
```

## Tests (all start in hover, motors at T_h = 3.70 N)

| Test | Input | Result |
|---|---|---|
| hover | all motors at T_h | no motion: hover is an equilibrium |
| equal | all +2 % from 1 s | climbs 2.4 m in 5 s, 0.97 m/s and rising; angles 0 |
| motor2 | motor 2 (front right) +1 % from 1 s | tilt passes 30° after 1.4 s; at 3 s roll −58°, pitch +39°, yaw −18° |
| yawroll | yaw turn from 0.5 s (motors 2, 3 +3 %, 1, 4 −3 %), roll pulse 2.0–2.2 s | pitch −14° at 4 s with no pitch moment (0° without the yaw turn): −25° from the kinematics, +10° from the (Iz − Ix) p r term |

(Before 13 Nov evening the model used the near-hover shortcut and gave −49°/+44° and +12° for these two; the
verification showed that was wrong at these large angles.)

Note: SITL (`../model/pegasus_quad.json`) still uses the older 3 Nov estimates (1.35 kg, I 0.009/0.009/0.017).

# Closed-loop model: our controller (22 Nov 2026)

`pegasus_closedloop.slx` flies the same quad with **our controller, the C code the drone runs**
(`quad/control/pegasus_control.c`). It is compiled into the S-function `pegasus_sfun.c`, which serves three blocks
at 400 Hz:
- **Position controller** (`pg_pos_step`, Lee's SE(3) law)
- **Attitude controller** (`pg_att_step`, geometric + L1)
- **Mixer** (`pg_mix`)

The plant is the open-loop model's: the motors (with a per-motor efficiency), the rotor forces and `quad_eom.m`.
`quad_eom_dist.m` adds a **kick** input: a push as a body acceleration and a spin as an angular acceleration, the
same as SITL's `SIM_SHOVE`/`SIM_TWIST`. The moment the clipped motors really make goes back to the attitude block
one step late, as on the drone.

| File | What it is |
|---|---|
| `build_pegasus_closedloop.m` | Compiles the S-function (MSVC is set up here) and builds the `.slx`, laid out as the block diagram |
| `pegasus_sfun.c` | The S-function: parameter 1 picks the block (1 position, 2 attitude, 3 mixer) |
| `pegasus_closedloop_params.m` | `P`, the plant (the data sheet plus `P.eff`), and `Pc`, what the controller believes (`Pc.model`), its step `Pc.Ts` and options (`Pc.att(1)=0`: L1 off) |
| `run_closedloop.m` | The four tests, the guide's figures (`../../control/guide/figures/cl_*.pdf`, `sl_*.png`) and `closedloop_results.txt` |

```matlab
build_pegasus_closedloop     % once, and after changing pegasus_control.c or pegasus_sfun.c
run_closedloop               % about 1 min
```

Results (`closedloop_results.txt`):

| Test | With L1 | Without L1 |
|---|---|---|
| Path (2 m north, 1 m up, 90° turn) | reaches the target to within 1 mm, worst tilt 9.6° | |
| Flick (40 rad/s² roll for 0.1 s) | 6.8° worst error, 2 cm drift | 8.6°, 6 cm |
| Hard spin (150 rad/s²) | 37.7° | 38.9° (beyond what the motors and L1's 0.6 N m limit can answer) |
| Wrong model (inertia +40 %, motor 2 at 85 %) | 0.10° steady error, 3 cm drift; flick 9.5° | 3.87°, 0.16–0.24 m; flick 14.9° |
| Let go at 150° roll and 20° pitch | under 5° after 1.07 s | |

In the plain-law run (Lee's Lyapunov function V), V falls from 4.13 J to 2e-5 J and never rises by more than 1e-7 J
in one step.

Limits:
- Our test mixer clips each motor on its own; the firmware's mixer on the drone keeps the moment first.
- The kicks here are spins only. With a push, the error is measured against an attitude target that the position
  law moves at once, with no smoothing; the firmware's Loiter mode smooths it.

# Feedback-linearization model: Milestone 2 (27 Nov 2026)

The course's "controller design + closed-loop simulation" deliverable: input-output feedback linearization of the
height and the three angles, a PID tuned at hover for comparison, and the flight phases as a Stateflow chart. The
report is [`../../report/ATHIR-Final-Report.pdf`](../../report/ATHIR-Final-Report.pdf).
`pegasus_closedloop.slx`, `pegasus_sfun.c` and `../../control/` (our geometric +
L1 C controller) are separate and unchanged.

| File | What it is |
|---|---|
| `pegasus_fl.slx` | Built by `build_pegasus_fl.m`. The open-loop plant (thrust limits, Motors lag, Mixer, Quadcopter dynamics) + a disturbance input, and in front of it: References (every 5 ms) → **Controller** (MATLAB Function, 5 ms, state through a zero-order hold) → one-sample **Link delay**. The height integral is a Unit Delay state. The Stateflow chart **Flight phases** (DISARMED, POWERED = {ARMED, TAKEOFF, HOVER, LAND}, FAILSAFE) sets the wanted height and switches the motors when `C.fsa = 1`. |
| `fl_derivation.m` | MATLAB Symbolic: Lie derivatives L_g h, L_f h, L_g L_f h of y = [z φ θ ψ], relative degree 2 each (total 8 = order of the subsystem), det β = −cos φ/(m Ix Iy Iz); checks α, β against `quad_eom.m` (3e-10). Writes `fl_derivation.txt`. |
| `fl_terms.m` | α(x) and β(x) of ÿ = α + β u. |
| `fl_controller.m` | The law u = β⁻¹(v − α), v = ÿ_d − k_d ė − k_p e (− k_I ∫e on the height). |
| `pid_controller.m` | Same gains with α, β frozen at hover and gyro rates for the derivative. |
| `position_loop.m` | Outer PD loop on x, y (simulation only) → wanted roll and pitch. |
| `fl_params.m` | Gains from the poles (height (s+2)²(s+1), roll/pitch −6 double, yaw −2 double), Ts 5 ms, flight-phase settings. |
| `run_fl.m` | Builds the model, runs every test, writes `../../report/figures/fl_*.pdf/png`, `simulink_fl.png`, `stateflow_fsa.png` and `fl_results.txt`. |

Run: `run_fl` in MATLAB from this folder (about 1.5 min), or `matlab -batch "cd('<this folder>'); run_fl"`.
Open `pegasus_fl.slx` and press Run for a height step (defaults set by its InitFcn).

Results (fl_results.txt): height step settles in 3.0 s, no overshoot (FL = PID while level); roll 10° in 0.52 s
rise, height loss 1 mm (PID 15 mm; at 30° 10 vs 153 mm); yaw 90° in 3.0 s; roll during a 1.5 rad/s yaw turn:
pitch 0.08° (PID 3.8°); 20 % heavier: error 0 with the integral, 0.245 m without (= 0.2 g/kp); moment pulse: 6.8°
peak, back within 1° in 0.62 s; point hold within 5 cm in 6 s; flight phases HOVER at 2.88 s, DISARMED at
11.14 s, push → FAILSAFE at 6.11 s. Sampled-loop poles (5 ms, lag, one-sample delay): |z| ≤ 0.994.

# Sliding mode control in pegasus_fl.slx (16 Dec 2026, final report)

`C.type = 3` selects `smc_controller.m`: the same α/β cancellation as the FL, with s = ė + λe and
v = ÿ_d − λė − k s − K sat(s/Φ) per output (gains `C.lam`, `C.ksmc`, `C.eta` = the course's K, `C.phi` in
`fl_params.m`). `run_smc.m` runs FL vs SMC (roll step, yaw-turn coupling, steady 0.05 N m push, 20 % heavier
drone, SMC with sgn) and writes `../../report/figures/smc_compare.*` and `smc_results.txt`.
Results: steady roll 6.07° (FL) vs 2.28° (SMC) vs 0.57° with sgn but 0.72 N RMS chattering; 20 % heavier:
24.5 cm (FL, no integral) vs 6.8 cm (SMC), 0 with the FL integral.
