# eRob actuators for Newton

[中文说明](README.zh-CN.md) · [Six-axis integration](ARM.md) · [Single-axis bench](BENCH.md)

Run an eRob actuator from a USD scene and compare the simulation with recorded hardware. The same Python package exposes a **single eRob110I V6** and a **coupled six-axis arm** through Newton's proposed OEM actuator interface. The examples run offline on the CPU.

This repository tests [Newton PR #6139](https://github.com/newton-physics/newton/pull/6139) at [f01a974](https://github.com/jvonmuralt/newton/tree/f01a974f1d2b51250c6bf0dbae9ceb9456c75ee1). It includes the development wheel built from that revision. Use the pinned environment below. Compatibility with other Newton builds depends on the actuator interface they expose.

## Quick start

[Download the source and wheels](https://github.com/peter3396/eRob-Newton-Actuator/archive/refs/heads/main.zip) or clone the repository. In its root, use a fresh environment. Tested on Windows x64 with CPython 3.14.3. Pip obtains the remaining dependencies from the Python package index. First use compiles CPU kernels and can take several minutes.

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe run_scene.py assets/loaded.usda
.\.venv\Scripts\python.exe check_arm.py
```

The loaded bench makes a 2° move and returns. The arm check prints **PASS** after checking three postures, the response to a J2 torque pulse, an isolated J2 command, checkpoint recovery and reset. Both use Newton's own Featherstone solver to advance the physical output joints.

For a short test that moves every joint, run `python check_wrist.py` in the activated environment. The [2.4 s reversal](ARM.md#exercise-all-six-axes) covers a 24° commanded sweep of J6 and checks the result against the standalone model.

## Reproduce both arm trajectories

```powershell
.\.venv\Scripts\python.exe run_arm.py --case 1 --verify
.\.venv\Scripts\python.exe run_arm.py --case 2 --verify
```

For a short run, use `python run_arm.py --case 1 --seconds 2` in the activated environment. The full `--verify` run first simulates the commands, then runs the standalone reference and scores the recorded drive signals. No hardware connection, Isaac Sim installation or external eRob checkout is needed.

### How much does the integration change the simulation?

Both paths use the same six installed actuator parameter sets, input groups, 20 kHz servo and 40 kHz mechanics. The entries are RMS differences over every 800 Hz command group. TCP is the three-dimensional position from the flexible arm kinematics.

| Trajectory | Duration | Groups | Load encoder (count) | Current (A) | 3D TCP (mm) |
|---|---:|---:|---:|---:|---:|
| 1 · Mecha | 29.985 s | 23,989 | 0.2174 | 0.01330 | 0.001378 |
| 2 · Wave | 28.000 s | 22,401 | 0.2519 | 0.01460 | 0.002085 |

### How well does the Newton simulation match hardware?

These RMS differences use all six drives and the full recordings from 8 December 2026, including transitions. Each axis is sampled at its own recorded times. The position channel uses 524,288 counts per output revolution. Speed is filtered motor feedback referred to the output. The hardware files contain encoder and electrical signals. The TCP values in the previous table are a simulation-to-simulation comparison.

| Trajectory | Axis samples | Load encoder (count) | Speed (°/s) | Current (A) |
|---|---:|---:|---:|---:|
| 1 · Mecha | 11,245 | 7.459 | 0.192 | 0.551 |
| 2 · Wave | 11,200 | 9.623 | 0.205 | 0.642 |

![The two arm paths and J2 load tracking and current for the simulation and physical arm](arm_replay.png)

## Explore the implementation

- [Coupled arm](ARM.md). The J2-only test, 34-coordinate dynamics, coordinate frames, equivalent effort and telemetry.
- [Loaded bench](BENCH.md). The articulated SimReady asset, a 99.9 N·m peak gravity load, three measured speed regimes and a reflected-inertia check.
- [Plugin source](src/zeroerr_erob_oem). Newton discovers both controls through the `newton.actuators` entry point. [run_arm.py](run_arm.py) shows the state, command and torque exchange.
- [Reference](reference). The selected public engine, CAD tables, parameters and bench data. [examples](examples) holds input commands, target paths and recordings for both arm trajectories.

The arm scene reproduces the supplied fixed-base assembly. It imports inertial links without rendering meshes. Changing its geometry, tool, joint order or payload requires a consistent update to the assembly and its USD. The example covers prescribed motion in free space. Contact-rich tasks, additional mechanisms, GPU execution and real-time performance remain outside this validation.

## Rebuild the plugin

The installed wheel contains both controls and the selected eRob model. From an activated environment you can rebuild the wheel after editing the source.

```powershell
python -m pip install uv_build==0.14.0
python build_wheel.py wheels
python -m pip install --force-reinstall --no-deps wheels/zeroerr_erob_oem-0.2.0-py3-none-any.whl
```

## Credits

**ZeroErr Control — eRob Digital Twin** supplies the [published engine, assembly, parameter sets and recordings](https://github.com/ZeroErrControl/eRob_Digital_Twin/tree/f67b32d). See [LICENSE](LICENSE) and [NOTICE](NOTICE). The builder gives the embedded engine package-relative imports and lets the host manage its caches.

The original [SimReady articulated eRob110I V6 asset](https://huggingface.co/datasets/zeroerr/simready-erob/tree/1e4a71dfe69e616565cc35d309d5a5657013d998/erob110i_v6_brake_joint) is supplied by ZeroErr Control under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). Separate USD layers add the fixture and actuator overrides. The bundled [Newton development wheel](https://github.com/jvonmuralt/newton/tree/f01a974f1d2b51250c6bf0dbae9ceb9456c75ee1) retains its own license and notices.
