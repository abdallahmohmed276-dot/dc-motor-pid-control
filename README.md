# DC Motor PID Control

Speed control of a DC motor with a PID controller, modelled in MATLAB/Simulink: a 100 rad/s step reference is tracked with a second-order motor model and no overshoot.

![DC motor speed control block diagram](dc-motor-block-diagram.png)

## Overview

- **Reference:** step from 0 to 100 rad/s at t = 0
- **Controller:** PID with P = 18, I = 30, D = 1.5
- **Plant:** DC motor transfer function 0.01 / (0.005s² + 0.06s + 0.1001), built from J = 0.01, b = 0.1, K = 0.01, R = 1, L = 0.5
- **Logging:** motor speed to the scope and to `speed_data` in the workspace
- **Simulation:** 5 s with the ode45 solver

The plant coefficients come straight from the motor parameters: the denominator is `[J*L, J*R + L*b, b*R + K^2]`, so the electrical and mechanical time constants are both in the model.

## Model structure

| Block | Type | Role |
| --- | --- | --- |
| `Desired Speed` | Step | 0 before t = 0, 100 after |
| `Sum` | Sum (+-) | Reference minus measured speed |
| `PID Controller` | PID Controller | P = 18, I = 30, D = 1.5 |
| `DC Motor` | Transfer Fcn | 0.01 / (0.005s² + 0.06s + 0.1001) |
| `Scope` | Scope | Live trace during the simulation |
| `To Workspace` | To Workspace | Logs the speed as `speed_data` |

Signal path: `Desired Speed -> Sum -> PID Controller -> DC Motor -> Sum`, with the motor speed branched to the scope and to `speed_data`.

Sign convention: the reference enters the `Sum` block's + port and the measured speed its - port, so the error is reference minus measured speed. A speed below target gives a positive error, the controller drives the motor harder, and the loop settles with zero steady-state error thanks to the integral term.

## Parameters

| Parameter | Value |
| --- | --- |
| Motor inertia (J) | 0.01 |
| Damping (b) | 0.1 |
| Motor constant (K) | 0.01 |
| Armature resistance (R) | 1 |
| Armature inductance (L) | 0.5 |
| Plant transfer function | 0.01 / (0.005s² + 0.06s + 0.1001) |
| Proportional gain (P) | 18 |
| Integral gain (I) | 30 |
| Derivative gain (D) | 1.5 |
| Reference step | 100 rad/s |
| Stop time | 5 s |
| Solver | ode45 |

## Results

![DC motor speed response](dc-motor-response.png)

*Response reproduced from the model's own parameters and controller gains. It is a re-plot of the simulated behaviour, not a screenshot taken inside MATLAB; running `dc_motor_pid_control.m` produces the real MATLAB figure from the model.*

The motor accelerates smoothly from rest, reaches the 100 rad/s reference in about 1.3 s, and holds it with no overshoot.

## Files

| File | Description |
| --- | --- |
| `DC_Motor_PID_Control.slx` | Simulink model |
| `dc_motor_pid_control.m` | Script that rebuilds the model, simulates it and plots the response |
| `dc-motor-block-diagram.png` | Block diagram of the model |
| `dc-motor-response.png` | Response figure |

GitHub cannot preview Simulink files, which is why the block diagram is included as an image.

## How to run

Requires MATLAB with Simulink (base Simulink only, no extra toolboxes).

**Option 1, open the model:** open `DC_Motor_PID_Control.slx` in Simulink and press Run. The speed trace appears in `Scope` and is logged as `speed_data`.

**Option 2, rebuild from script:** put the folder on the MATLAB path and run `dc_motor_pid_control.m`. The script computes the motor transfer function from J, b, K, R and L, builds the model, simulates it and plots the speed against the reference. Note that it deletes and recreates `DC_Motor_PID_Control.slx` as part of the build.
