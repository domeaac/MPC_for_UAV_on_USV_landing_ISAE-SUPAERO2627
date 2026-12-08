# MPC for UAV landing on a USV

Model Predictive Control of a quadrotor landing autonomously on a moving USV (unmanned surface vehicle) whose deck is excited by waves, simulated in MATLAB/Simulink.

Research project carried out with the DCAS department at ISAE-SUPAERO, as part of my Diplôme d'ingénieur coursework.

## Overview

- **Plant:** 6-DOF quaternion rigid-body model of the drone, with the mass and inertia of an **Xcell 500** quadrotor. Each rotor has its own speed, and the model includes the thrust/torque mixing from the four rotor speeds and first-order rotor dynamics. A second rigid body models the USV, with a wave-torque model on the boat and a spring-damper contact force for the landing deck.
- **Controller:** linear MPC built on a hover linearisation of the drone. The current model uses **relative** position and velocity (drone with respect to the USV) and **absolute** attitudes.
- **Gain scheduling:** four MPCs share the same plant and use different weights and constraints for each phase: `APPROACH → CLOSEUP → LANDING → FLARE`. A Stateflow chart switches between them based on the drone-USV distance.
- **Custom MPC (WIP):** `myLMPC.m` is a from-scratch linear MPC that will replace the MPC Toolbox blocks.
- **Post-processing:** `postprocessResults.m` runs (or reloads) a simulation and computes plots and metrics for each phase.
- **Embedded test:** code generated from the scheduled MPC has been run processor-in-the-loop (PIL) on an ESP32 (see [Embedded timing](#embedded-timing-pil-on-esp32)).

## Quick start

1. Open MATLAB (R2026b) in the repository root.
2. Run `main.m`.

`main.m` adds `src/` to the path, runs every setup script, builds the four scheduled MPC objects (`mpcAPPROACH`, `mpcCLOSEUP`, `mpcLANDING`, `mpcFLARE`) and simulates the model named in `model` for `StopTime` seconds (250 s by default). The results are returned in `out`.

The default scenario starts the drone at rest at `[15 15 15]` m (`src/init/setupDrone.m`). The USV starts at `[2 3 5]` m and moves on a circle of radius 5 m at 0.2 rad/s, with its heading turning at the same rate (`src/init/setupTargetTrajectory.m`).

To run a different model, change `model` in `main.m`. To use the single (unscheduled) linear MPC or the nonlinear MPC instead, uncomment `setupLinearController` or `setupController` in the same file.

## Simulink models

| Model | Description |
|---|---|
| `model_LMPC_yawVarReallyRelative2.slx` | **Current main model.** Scheduled linear MPC with relative drone-USV position and velocity, absolute attitudes, rotor allocation and actuator dynamics, a USV with waves and a spring-damper landing platform. |
| `model_custom_LMPC.slx` | Copy of the main model used to integrate the custom MPC (`myLMPC.m`). It still uses the toolbox MPC blocks for now. |
| `models/model_LMPC_yawVarFakeRelative.slx`, `models/model_LMPC_yawVarArtificiallyRelative.slx` | Earlier relative-frame versions, superseded by `...ReallyRelative2`. |
| `models/model_NLMPC_LMPCyaw0.slx` | NLMPC and linear MPC on the inertial quaternion drone model, linearised in hover. |
| `models/model_NLMPC_LMPCyawVar.slx` | Same as above, with the linearisation continuously corrected for yaw. |
| `boatModels.slx` | USV models used for robustness tests (run from `boatMain.m`). |

The models are saved in R2026b. `model_LMPC_yawVarReallyRelative2.slx.r2024b` and `src/libraries/utils.slx.r2024b` are the last R2024b versions, kept as backups. They do not include the recent changes.

## Phase scheduling

The `Drone Controller/Chart` Stateflow chart enables exactly one of the four `Enabled MPC` subsystems at a time. The switching radii are set in `src/init/setupScheduler.m`, with hysteresis to avoid chattering between phases:

| Phase | Entered when distance | Falls back when distance |
|---|---|---|
| APPROACH | > 20.1 m | — |
| CLOSEUP | < 20 m | > 20.1 m → APPROACH |
| LANDING | < 5 m | > 6.5 m → CLOSEUP |
| FLARE | < 1 m | never (irreversible) |

The chart only falls back to an earlier phase when its `returnPossible` input is set. It also has a shadow-mode state (`settings.shadowModeTimer`) and an `onlyFlare` input.

All four MPCs run at `Ts = 0.025 s` (40 Hz) with prediction and control horizons `P = M = 10` steps (`src/nlmpc/setupMPCconfigs.m`).

Constraints tighten as the drone gets closer to the deck (`src/lmpc/scheduledLimitsConfig.m`):

| Phase | Roll/pitch torque | Max tilt | Max \|v\| (x, y, z) | Max body rate | Position box (relative) |
|---|---|---|---|---|---|
| APPROACH | ±0.2 N·m | 20° | 2, 2, 2 m/s | 60 °/s | free |
| CLOSEUP | ±0.5 N·m | 15° | 2, 2, 1.5 m/s | 45 °/s | x, y ±25 m; z 4…25 m |
| LANDING | ±0.5 N·m | 10° | 1.5, 1.5, 0.8 m/s | 30 °/s | x, y ±6 m; z 0.5…6 m |
| FLARE | ±0.5 N·m | 5° | 0.5, 0.5, 0.4 m/s | 30 °/s | x −1…2 m, y −1…2 m, z 0…2 m |

The inputs are hard-limited in every phase: thrust deviation ±3 N, yaw torque ±0.06 N·m, and roll/pitch torque as in the table. The output constraints are soft, with ECR values set for each group: position 1, velocity 0.2, tilt 0.01, rate 0.2.

The weights are in `src/lmpc/scheduledWeightsConfig.m`. Position and velocity are tracked in every phase (position at 0.3 during APPROACH, velocity at 2 during LANDING and FLARE). Attitude is weighted only in LANDING (0.1) and FLARE (0.5), and body rates only in FLARE (1). The input-rate weights decrease from 0.2 (APPROACH) to 0.05 (FLARE).

The toolbox's built-in state estimator is bypassed (`setEstimator(..., 'custom')`, no output-disturbance integrators). The MPC blocks receive the 12 plant states directly through their `x[k|k]` inport.

## Post-processing (`postprocessResults.m`)

Analyses one closed-loop run of the scheduled MPC model: phase sequence, tracking, soft-constraint violations and actuator use. Set the options in the `USER SETTINGS` block at the top of the script:

- `runSim = true` uses the same setup as `main.m`, turns on signal logging in memory only (the `.slx` is not modified), runs the model and analyses the result.
- `runSim = false` reloads a `signals.mat` from an earlier run (`signalsFile`) and only recomputes the metrics and figures.

All plots and tables are shown in one window, selected from a drop-down menu. With `saveOutputs = true` the script writes `results/postproc_<yyyymmdd_HHMMSS>/`, which contains `viewer.fig`, one PNG per plot, `metrics_per_phase.csv`, `config_per_phase.csv` (the limits and weights actually used), `summary.txt` and `signals.mat`. `results/`, `*.png` and `*.fig` are git-ignored.

Needs R2023a or later (`xregion`).

## Embedded timing (PIL on ESP32)

Code generated from the scheduled MPC was run processor-in-the-loop on an ESP32. The worst case over all phases allows a 41 Hz loop, just above the 40 Hz controller rate:

| Phase | Constraints | Mean solve time | Worst case | QP iterations (mean / max) |
|---|---|---|---|---|
| APPROACH | 240 | 5.8 ms (174 Hz) | 8.8 ms (114 Hz) | 11 / 18 |
| CLOSEUP | 300 | 16.6 ms (60 Hz) | 24.2 ms (41 Hz) | 39 / 63 |
| LANDING | 300 | 4.1 ms (245 Hz) | 18.3 ms (55 Hz) | 7 / 37 |
| FLARE | 300 | 1.0 ms (1040 Hz) | 2.2 ms (457 Hz) | 0.4 / 3 |

CLOSEUP is the bottleneck.

## Custom linear MPC (`myLMPC.m`)

> **In progress:** the signature is being changed to `myLMPC(model, state, reference, tP, costfuncWeights, t, Ts, ERC)`, so that it takes toolbox-style weights, the sample time and ECR values instead of a cost-function handle. The file does not run in its current state (the cost-function line is unfinished). The description below is of the previous working version. `myLMPC2.m` is an empty placeholder.

```matlab
u = myLMPC(model, state, reference, tP, costfunc)
```

This is an implementation of the augmented-state (Δu) MPC from S. H. Żak, *An Introduction to Model-based Predictive Control (MPC)*, pp. 4–8:

1. Discretises `ss(model.A, model.B, model.C, 0)` with sample time `model.Ts`.
2. Builds the augmented model `xa = [Δx; y]` and the prediction matrices `Y = W·xa + Z·ΔU` over `tP` steps.
3. Minimises `costfunc(Y, dU, Rp)` over `ΔU` with `fminunc`, then applies only the first move: `u = state.u_prev + ΔU(1:m)`.

Inputs:

- `state` has the fields `x`, `x_prev` and `u_prev`.
- `reference` is either one `p×1` output target, which is held over the horizon, or a full stacked `p·tP×1` trajectory.
- `costfunc` is a user-supplied handle, for example:

```matlab
costfunc = @(Y, dU, Rp) (Rp - Y)' * (Rp - Y) + 0.1 * (dU' * dU);
```

Status: the function works on its own but is not yet connected to `model_custom_LMPC.slx`. It is unconstrained because `fminunc` does not handle input or output limits. The control horizon is equal to the prediction horizon.

## Repository layout

```
main.m                       entry point (scheduled linear MPC)
postprocessResults.m         plots and metrics for each phase of one run
scheduled_main.m             older copy of main.m (100 s run)
myLMPC.m, myLMPC2.m          custom linear MPC (WIP)
boatMain.m                   boat-only test script
devNotes.txt, README.txt     working notes
src/
  init/                      setupDrone (Xcell 500 + rotor/actuator data), setupEnvironment,
                             setupPlane (deck spring-damper), setupScheduler,
                             setupSettings, setupTargetTrajectory
  boat/                      setupBoat
  lmpc/                      setupLinearController, setupScheduledLinearControllers,
                             scheduledWeightsConfig, scheduledLimitsConfig
  nlmpc/                     setupController (nlmpc), quadDynamics (state function),
                             setupMPCconfigs (Ts, horizons, base weights and limits)
  subsystems/equations/      Dynamics, Kinematics (referenced subsystems)
  subsystems/utils/          DCM2quat and other attitude utilities
  libraries/utils.slx        library containing the BOAT BOUNCING FORCE block
```

`src/subsystems/` also contains spacecraft-attitude blocks (orbit, magnetorquer, reaction wheel, SRP, etc.) that the landing models do not use.

## Requirements

MATLAB/Simulink R2026b with:
- Model Predictive Control Toolbox
- Optimization Toolbox (needed by `nlmpc` and by `fminunc` in `myLMPC`)
- Control System Toolbox
- Stateflow (phase scheduler)
- Aerospace Blockset (DCM ↔ quaternion blocks)
- UAV Toolbox (UAV Animation block and 3D attitude plots)

## Conventions

- Quaternions are **scalar-last**: `[qx qy qz qw]`. Aerospace Blockset blocks use scalar-first, so the models convert through the DCM before using them.
- The linear MPC state is `[x y z vx vy vz qx qy qz p q r]`. Only the vector part of the quaternion is used, which is valid near hover.
- The MPC inputs are `[ΔT τx τy τz]`, where ΔT is the thrust deviation from hover (`m·g` is added as feedforward). In the plant they are converted into four rotor speeds through the mixing matrix `drone.actuators.B`, with limits of 150–1000 rad/s, and rotor time constants of 12.5 ms (spin-up) and 25 ms (spin-down).
- The landing deck contact force is a spring-damper with `k = 100 N/m` and `c = 2·ζ·m·√(k/m)`, using `ζ = 0.9` and `m = 0.7 kg` (`src/init/setupPlane.m`).

## Author

Domenico Raffaele Acierno, Politecnico di Milano / ISAE-SUPAERO
