# Coupled six-axis arm

[Quick start](README.md) · [中文说明](README.zh-CN.md) · [Single-axis bench](BENCH.md)

The example uses one fixed-base 5 kg class arm with 912 mm reach. J1–J3 use eRob110T V4 actuators with a 121:1 reduction and J4–J6 use eRob70T V4 actuators with a 101:1 reduction. The USD carries the six links' masses, centers of mass, inertia tensors and joint frames. The actuator package supplies the six installed servo configurations and the compliant structure.

## Test whether motion propagates between axes

Run `python check_arm.py` in the environment from the [installation instructions](README.md#quick-start). The check uses just the arm model and commands generated in memory. It saves both Newton and actuator state, then starts three 150 ms trials from the same checkpoint.

| Trial | What changes | Observed response relative to the hold |
|---|---|---|
| Hold | All targets fixed | Baseline for both comparisons |
| External disturbance | Apply +2 N·m at J2 for 10 ms, after the actuator calculation | J3 moves by up to 1.819 encoder counts and its current changes by up to 0.132 A |
| Command | Give J2 a smooth 1° excursion and return, hold J1 and J3–J6 targets | J3 moves by up to 60.82 encoder counts and its current changes by up to 2.525 A |

Motion here means the difference in continuous output angle expressed in counts. The perturbation reaches Newton first. At the first 50 µs step, the change in J3 speed is −6.105586 × 10⁻⁵ rad/s. Solving `M(q) Δv = Δτ Δt` independently from the CAD mass matrix gives −6.105580 × 10⁻⁵ rad/s. Both branches still have identical encoder and current samples at that instant. Subsequent calls feed the changed Newton state into the servo.

The check also compares the imported arm with the CAD calculations at three poses. The largest entrywise discrepancies were 1.54 × 10⁻⁶ kg·m² in inertia, 6.13 × 10⁻⁶ N·m in gravity plus velocity bias and 1.60 × 10⁻⁷ m in link origins. Repeating the hold after restoring the checkpoint reproduces the recorded arrays exactly. The six drives reset as a group. The last line starts with **PASS** when these checks succeed.

## Exercise all six axes

The two recorded drawing commands span less than 0.005° at J6. Run [check_wrist.py](check_wrist.py) to exercise larger wrist movements. It takes only the first Mecha target, generates 1,921 synchronous groups over 2.4 s and compares the two simulations. For each axis the local command is the initial angle plus `A sin³(2π n t / 2.4)`, rounded to encoder counts. The script checks the excursion of each individual output and the same integration limits as the recorded commands.

| Axis | Signed A (°) | Cycles n | Simulated output span (°) |
|---|---:|---:|---:|
| J1 | 4 | 1 | 8.021 |
| J2 | −5 | 1 | 10.055 |
| J3 | 6 | 2 | 12.097 |
| J4 | −8 | 1 | 16.045 |
| J5 | 10 | 2 | 20.119 |
| J6 | −12 | 2 | 24.140 |

RMS differences from standalone replay were 0.09725 count for load position, 0.00871 A for current and 0.000835 mm for the 3D TCP. The maximum load encoder difference was 1 count. This synthetic test has no corresponding hardware recording.

## How a step works

1. [arm.usda](assets/arm.usda) declares six `NewtonActuator` prims with `ZeroErrERobSixV4API`. The installed `newton.actuators` entry point lets Newton discover the package. Newton groups the drives into one stateful [ERobSixV4 control](src/zeroerr_erob_oem/six.py).
2. [run_arm.py](run_arm.py) reads synchronous integer CSP counts at 800 Hz, interpolates and filters the commands with the board model, and provides a position and a velocity feedforward for each 50 µs step. Initialization holds the first target at rest for one second. Each command group covers 25 servo ticks, including the last group.
3. [CoupledTick](src/zeroerr_erob_oem/coupled.py) takes all six joint positions and velocities from Newton. It evaluates the coupled mass matrix and bias forces and advances the six servo models. Two 25 µs mechanical substeps resolve 6 rotor coordinates, 6 joint outputs and 22 structural coordinates for link and flange compliance. Rotor inertia, friction, transmission dynamics and feedback filters live in the actuator model. The generic joint armature and drive gains in the scene are zero.
4. The actuator returns an equivalent six-component effort through `control.joint_f`. Newton's `SolverFeatherstone` advances the output joints. The next actuator call uses the resulting positions and velocities. To apply an additional disturbance, add it to the effort between `act.step` and `solver.step`, as in [check_arm.py](check_arm.py).

The pinned actuator initialization interface provides the drive parameters without the host model. The package therefore builds a six-link rigid model from the same CAD tables as the USD. It maps the coupled solve's average output acceleration over one tick to the effort that produces that acceleration in the Newton articulation.

```text
tau_host = M6(q) @ a_out + c6(q, v) + g6(q)
```

Newton applies the rigid-body bias forces in its integration. This projection accounts for them once. For gearbox load analysis use the physical transmission torque in `signals[3]`. The equivalent host effort also accounts for the difference between the flexible dynamics and the rigid articulation. An added external disturbance acts on the rigid articulation for the current tick. Its effect reaches the internal flexible model via output feedback on the next tick.

## Frames and returned data

An output revolution is 524,288 counts. The module-local to CAD signs are `[-1, -1, +1, +1, +1, +1]`. `csp_inputs` accepts an integer array of shape `(groups, 6)` ordered J1 to J6 in local counts. Its outputs are absolute CAD positions in radians and feedforward speeds in rad/s. `Arm.step` accepts these values directly.

Newton stores angles relative to the installation pose to resolve small movements in its single-precision arrays. [prepare_arm.py](prepare_arm.py) encodes that pose in each joint frame and `erob:originCount`. When using the Newton buffers directly, subtract `act.control.origin` from absolute CAD angle targets. Add it back to read absolute positions. Velocities require no offset.

`Arm.step` returns the input pose and velocity for that tick and the actuator telemetry. `Arm.output()` returns the integrated pose and velocity. The state stores the 22 structural deflections in `flex`. The columns of `signals` run from J1 to J6.

| Row | Signal | Unit |
|---:|---|---|
| 0 | Load encoder, module-local | rad |
| 1 | Motor encoder, rotor side | rad |
| 2 | q-axis current | A |
| 3 | Physical transmission torque | N·m |
| 4 | Peak absolute transmission torque over both mechanical substeps | N·m |
| 5 | Filtered motor feedback referred to the output | rad/s |

## Repeat the two trajectory comparisons

Run these commands from the repository root with the virtual environment active. Matplotlib is needed only for the last step.

```powershell
python run_arm.py --case 1 --verify --out mecha.npz
python run_arm.py --case 2 --verify --out wave.npz
python -m pip install matplotlib
python plot_arm.py mecha.npz wave.npz arm_replay.png
```

The saved arrays `q` (CAD rad) and `xyz` (flexible TCP in m) use 800 Hz. `load`, `speed` and `current` use 20 kHz and the units in the table. `shaft_peak` stores the six peak magnitudes in N·m. The reported command duration is the time between the first and last group.

[score_arm.py](score_arm.py) makes two comparisons after simulation.

- **Integration.** It runs the original standalone [reference](reference) with `spatial_stride=1` and the same commands. It checks every 800 Hz group. The numerical regression limits for these examples are 1 count pooled load RMS, 0.05 A pooled current RMS and 0.01 mm RMS of the three-dimensional TCP difference. A short run such as `python run_arm.py --case 1 --seconds 2 --verify` performs this comparison on a prefix.
- **Recorded hardware.** Complete runs use each axis's original timestamps. Predictions are interpolated to these times and errors pooled over individual axis samples. `complete` includes transfers. `strokes` selects the samples with active stroke IDs. The recordings are read only during scoring. The [results](README.md#how-well-does-the-newton-simulation-match-hardware) describe encoder and drive feedback. The logs do not contain an external measurement of the TCP.

In the Windows CPU test, replay took 103.8 s for Mecha and 95.7 s for Wave, excluding initialization, the initial hold and comparative scoring. The current control supports one such arm in J1–J6 order on the CPU. A new configuration requires matching CAD tables, installed drive parameters and USD. The validation covers free motion and the specified joint disturbance. Contact dynamics and other payloads require separate tests.
