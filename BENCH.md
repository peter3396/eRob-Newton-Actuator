# Single-axis eRob110I V6 bench

[Install the two examples](README.md#quick-start) and run the commands here from the repository root.

```powershell
.\.venv\Scripts\python.exe run_scene.py assets/bare.usda
.\.venv\Scripts\python.exe run_scene.py assets/loaded.usda
```

Both scenes command a 2° move and return. [run_scene.py](run_scene.py) imports Newton, Warp and NumPy. Newton discovers the installed actuator package through its `newton.actuators` entry point.

## How the actuator connects

1. [prepare_scene.py](prepare_scene.py) references the articulated [SimReady eRob110I V6](https://huggingface.co/datasets/zeroerr/simready-erob/tree/1e4a71dfe69e616565cc35d309d5a5657013d998/erob110i_v6_brake_joint), selects the released brake, fixes the housing, and optionally welds a pendulum to the output flange.
2. A stronger USD layer zeros the generic drive gains and both armature attributes. The original USD stays intact. Its output body contributes 0.000717286 kg·m² about the joint. The 25.382 kg fixture adds 4.49234 kg·m². Newton retains the 150°/s velocity metadata and the 217 N·m effort limit. The actuator uses Newton's explicit maximum-effort clamp.
3. The draft control initializer receives no simulation model. During scene preparation, two static evaluations of Newton inverse dynamics at 0 and π/2 yield constant projected inertia J and gravity coefficients C and S. The layer stores these values on a NewtonActuator targeting the revolute joint. For this one-axis rig the gravity term is G(q) = C cos(q) + S sin(q). Regenerate the layer whenever the mount, payload or gravity changes.
4. Every 50 µs, Newton supplies q and q̇ to the eRob actuator. A 20 kHz servo model with two 25 µs mechanical substeps predicts the velocity change. The effort passed back to Newton is J Δq̇/Δt + G(q). This restores the gravity term before Newton applies gravity once. The internal load predictor uses the entire projected inertia in place of its default output inertia. Newton integrates the output and any additional external effort. The next call uses that updated state. The first relative position and velocity are zero.
5. The detailed model represents the rotor explicitly. The existing USD armature is 4.55904 kg·m². The model's own rotor parameters would correspond to 0.0002471025 × 121² = 3.617828 kg·m² in a rigid reduction. Only the physical output body and attached load belong in the mechanical projection for this example.

The fixture reproduces axial inertia and the first mass moment. Its transverse inertia is an equivalent value for this single degree of freedom. The [six-axis example](ARM.md) recomputes the articulated inertia and bias forces during motion.

## Reproduce the checks

Use the same environment. The commands below assume its interpreter is active. The bundled reference is used by default. Set `EROB_TWIN_ROOT` only to run against another checkout of the [eRob Digital Twin](https://github.com/ZeroErrControl/eRob_Digital_Twin/tree/f67b32d).

```powershell
.\.venv\Scripts\Activate.ps1
$asset = "assets/erob110i_v6_brake_joint.usdc"
python check_adapter.py $asset
python replay.py --asset $asset --smoke
python replay.py --asset $asset --case 1 --out real1.npy
python replay.py --asset $asset --case 2 --out real2.npy
python replay.py --asset $asset --case 3 --out real3.npy
python replay.py --asset $asset --case 3 --double --out dup3.npy
```

The smoke test holds the target fixed and adds 8 N·m for 40 ms only to Newton. The first change in speed is 0.00008903 rad/s, matching 8 Δt/J. The peak change in predicted current is 0.4124 A. The longer check covers both drive directions, checkpoint restore, masked reset, solver graph capture and a pulse during motion. The moving-target pulse produces a different current response from the stationary hold.

In the extracted demo on the test laptop's CPU, the 15.37 s third run took about 28 s after initialization. This version is intended for offline simulation.

To regenerate a loaded layer at a different starting angle, run `python prepare_scene.py $asset assets/tilted.usda --loaded --phase-deg 10`. The optional `--sign -1` reverses the motor convention. For a compact geometry-free pendulum, omit `--asset` from the replay command. The numbers below use the articulated asset.

## Loaded bench results

The [public recording](https://github.com/ZeroErrControl/eRob_Digital_Twin/tree/f67b32d/isaac_sim_extension/validation) contains eRob110H120I-BHM-18ET measurements from 10 December 2026. EtherCAT recorded position, speed and q-axis current at 500 Hz. Peak gravity torque was 99.90 N·m. The first run supplies the vertical zero estimate shared by all runs. Profile Position references use the recorded segment triggers and the original 6 ms latency assumption. The reference and the adapter share this reconstruction and initial angle. Measured motion is used for scoring after initialization. The comparison starts at 0.10 s and interpolates predictions to the hardware timestamps.

Every table entry is an RMS of pointwise differences. The two rightmost columns compare the Newton scene with the standalone twin.

| Speed and excursion | Samples | Newton vs hardware, ° | Newton vs hardware, A | Newton vs standalone, ° | Newton vs standalone, A |
|---|---:|---:|---:|---:|---:|
| 10°/s, 180° arc | 28,963 | 0.007525 | 0.37738 | 0.000401 | 0.01617 |
| 20°/s, ±60° | 12,442 | 0.012620 | 0.31972 | 0.000137 | 0.00634 |
| 30°/s, ±45° | 7,634 | 0.019844 | 0.41323 | 0.000071 | 0.00447 |

In the 30°/s run, retaining the USD armature in addition to the explicit rotor increased the current difference from the standalone twin from 0.00447 to 0.29056 A. Position RMS against hardware changed from 0.01984° to 0.01917°. This example shows why position RMS alone cannot establish which component represents the rotor. The reconstructed position error also shows a direction-dependent mismatch between both simulations and hardware. The torque balance checks numerical coupling. The recordings contain no synchronized dynamic torque channel.

![Bench replay and armature comparison](alignment.png)

To regenerate the figure, install Matplotlib and run `python plot_alignment.py . alignment.png` after both case 3 runs. The NPY columns are relative position in rad, velocity in rad/s, q-axis current in A and actuator effort in N·m at 20 kHz.

## Credits

**ZeroErr Control — eRob Digital Twin**. The bundled [reference engine](https://github.com/ZeroErrControl/eRob_Digital_Twin/tree/f67b32d) and the vendor wheel use parameter set v16 for erob110_120_v6. See LICENSE and NOTICE. The vendor wheel includes the model under a private package namespace. The [articulated asset](https://huggingface.co/datasets/zeroerr/simready-erob/tree/1e4a71dfe69e616565cc35d309d5a5657013d998/erob110i_v6_brake_joint) is provided by ZeroErr Control under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). The USDC is unchanged. The two added USDA scenes supply the bench fixtures and drive overrides. The [Newton development build](https://github.com/jvonmuralt/newton/tree/f01a974f1d2b51250c6bf0dbae9ceb9456c75ee1) retains its license and notices in the wheel.
