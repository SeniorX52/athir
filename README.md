<p align="center">
  <img src="docs/img/athir_hall.jpg" alt="ATHIR quadcopter in the hall, a 3D render of the design" width="100%">
</p>

<h1 align="center">ATHIR · أثير</h1>

<p align="center">
  <b>Nonlinear control of a quadcopter.</b><br>
  Feedback linearization, sliding mode and adaptive control, designed in Simulink<br>
  and written in C and C++ for an STM32H743 flight controller.
</p>

<p align="center">
  <img alt="Nonlinear control" src="https://img.shields.io/badge/control-FL%20%C2%B7%20SMC%20%C2%B7%20adaptive-0b7285">
  <img alt="MATLAB and Simulink" src="https://img.shields.io/badge/MATLAB%20%2B%20Simulink-R2026a-e8590c">
  <img alt="C and C++" src="https://img.shields.io/badge/code-C%20%C2%B7%20C%2B%2B-495057">
  <img alt="STM32H743" src="https://img.shields.io/badge/STM32-H743-1864ab">
  <img alt="Status" src="https://img.shields.io/badge/status-tested%20in%20simulation-2b8a3e">
</p>

---

ATHIR (أثير, Arabic for *the ether*) is Team 2's project for **MCTR903 Advanced Mechatronics** at the German
University in Cairo, Winter 2026. It is a 450 mm, 1.55 kg quadcopter. We model it, control its height and attitude with
nonlinear methods from the course, and compile those controllers for the real flight controller, where they run
at 400 Hz.

> **This repository holds the control work only:** the model, the controllers, their simulations and the final report.
> ATHIR's hardware design is private. The SOLIDWORKS model, the CAD files, the wiring and the build documents are
> not published, and neither is the software of its companion computer and ground station.

| | |
|---|---|
| **Model** | Newton–Euler rigid body, first-order motor lag, motor mixer; checked against MathWorks' 6-DOF block to 10⁻¹⁰ |
| **Control** | Input-output feedback linearization (FL) and sliding mode control (SMC) on height, roll, pitch and yaw; an adaptive geometric controller on attitude |
| **Flight phases** | A Stateflow chart: DISARMED → ARMED → TAKE-OFF → HOVER → LAND, with FAILSAFE from any armed state |
| **Flight controller** | An STM32H743 board with our controllers compiled into its firmware, 400 Hz |

## The controllers

Both laws control the same four outputs, $y = [z,\ \phi,\ \theta,\ \psi]$, and share one idea: the model's nonlinear
terms $\alpha(x)$ and $\beta(x)$ are cancelled, which leaves four independent double integrators.

**Feedback linearization.** Every output has relative degree 2, so there are no internal dynamics left. Each axis then
gets a linear error law:

```math
u = \beta(x)^{-1}\big(v - \alpha(x)\big), \qquad v = \ddot y_d - k_d\,\dot e - k_p\,e
```

**Sliding mode control.** It keeps the same cancellation and adds a switching term. That term makes it robust to model
errors such as a wrong mass, a wrong inertia or the motor lag. A boundary layer $\Phi$ replaces the sign function, so
the motors do not chatter:

```math
s = \dot e + \lambda e, \qquad v = \ddot y_d - \lambda\,\dot e - k\,s - K\,\mathrm{sat}(s/\Phi)
```

The firmware holds four laws, picked with one parameter (`CC3_LAW`): our adaptive geometric controller with
L₁ augmentation, feedback linearization and sliding mode. The fourth is the stock PID that comes with the board's
firmware, and one switch hands control back to it.

## Results

### In Simulink (5 ms controller, one-sample delay, 50 ms motor lag)

| Test | PID | Feedback linearization | Sliding mode |
|---|:---:|:---:|:---:|
| Pitch upset from a 10° roll during a yaw turn | 3.8° | **0.08°** | **0.08°** |
| Roll error under a steady 0.05 N·m push | – | 6.1° | **2.3°** |
| Height error when the drone is 20 % heavier than the model | – | 24.5 cm *(no integral)* | **6.8 cm** |
| 10° roll step: rise / settle | – | 0.52 s / 1.03 s | **0.42 s / 0.82 s** |

<p align="center">
  <img src="docs/img/smc_compare.png" alt="FL against SMC in Simulink: a steady roll push, motor 1 input, and a 20 % heavier drone" width="720">
</p>

A pure sign function cuts the push error to 0.6°, but it makes the motor commands chatter by ±1.4 N. The boundary
layer gives that up for smooth motors.

### On the flight firmware, in software-in-the-loop simulation

The real firmware runs on a PC in software-in-the-loop with a model of ATHIR (1.55 kg, CAD inertia, 50 ms motors) and
the real drone's parameter file. All four controllers take the same kicks while hovering:

| Peak attitude error (°, lower is better) | Push | Flick | Hard kick | Heading still off after an arm-tip kick |
|---|:---:|:---:|:---:|:---:|
| Stock PID | 3.2 | 5.7 | 25.2 | 25.7 |
| Adaptive (geometric + L₁) | 1.6 | **4.6** | **21.5** | 10.7 |
| Feedback linearization | 1.1 | 9.9 | 41.8 | −1.3 |
| Sliding mode | **1.0** | 7.5 | 36.2 | **−0.9** |

<p align="center">
  <img src="docs/img/sitl_kicks.png" alt="The four controllers kicked in software-in-the-loop simulation" width="560">
</p>

## Status

The firmware with all four laws is on the flight controller. So far our laws have flown only in simulation. Flight
tests come next, one law at a time, repeating the kick tests in flight.

## Repository map

| Folder | What is inside |
|---|---|
| [`sim/simulink/`](sim/simulink) | The Simulink models: open loop (`pegasus_openloop.slx`); FL, SMC and PID with the Stateflow flight phases (`pegasus_fl.slx`); and the closed loop running our C controller as an S-function (`pegasus_closedloop.slx`) |
| [`firmware/`](firmware) | `AC_CustomControl_Pegasus`: all four laws in C++ as they run on the flight controller, and the patch that registers them |
| [`control/`](control) | Our adaptive attitude controller in plain C (geometric on SO(3) + L₁) and its unit test |
| [`sim/`](sim) | The model data, the kick tests that run in software-in-the-loop simulation and a MATLAB plant for it |
| [`report/`](report) | The final report |

## Running it

**Simulink** (MATLAB with Simulink and Stateflow):

```matlab
cd sim/simulink
run_openloop    % open-loop tests of the model
run_fl          % feedback linearization against PID, and the Stateflow flight phases
run_smc         % sliding mode against feedback linearization
run_closedloop  % our C controller inside the Simulink loop
```

**The C controller's unit test** (Linux or WSL):

```bash
cd control/test && gcc -std=c99 -Wall -Wextra -O2 -I.. test_pegasus_control.c ../pegasus_control.c -lm -o t && ./t
```

> **Safety:** this is control code for a real aircraft. Bench-test with the propellers off. Fly only where you are
> allowed to, with the permits your country requires.

## Report

[Final report](report/ATHIR-Final-Report.pdf): the model and its open-loop simulation, feedback linearization, sliding
mode control, the flight phases, and the implementation on the drone.

## Team

**Team 2, MCTR903 Advanced Mechatronics, German University in Cairo**

- **Mostafa Noaman:** firmware and controller code, hardware and CAD
- **Youssef Hani:** control design and simulation

## Credits

- Flight firmware: our controllers plug into the custom-controller interface of the board's open-source flight
  firmware (GPLv3). Our code in `firmware/controller/` is GPLv3 as well.
- Propeller model: APC Propellers' published performance and geometry data for the 10x4.5MR, see
  [`sim/model/prop_data/`](sim/model/prop_data).
