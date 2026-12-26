"""Check a completed arm simulation against the standalone release and hardware at their own sample times."""

from pathlib import Path
import sys

import numpy as np

RPC = 2 * np.pi / 524288
FS = 20000


def rms(x):
    return float(np.sqrt(np.mean(x * x)))


def compare_reference(counts, result):
    """Compare the two solvers over all 800 Hz command groups, including transitions."""
    # Use a separate copy of the original engine. Nothing in this directory is
    # needed to construct the motion recorded by the actuator wheel.
    sys.path.insert(0, str(Path(__file__).resolve().parent / "reference"))
    try:
        from engine import arm

        print("Running the standalone reference with 20 kHz spatial updates...", flush=True)
        ref = arm.replay(counts, spatial_stride=1)
    finally:
        sys.path.pop(0)
    delta = result["load"][::25] / RPC - ref["load"]
    amps = result["current"][::25] - ref["current"]
    tcp = np.linalg.norm(result["xyz"] - ref["xyz"], axis=1) * 1000
    print(f"OEM vs standalone, all {len(delta)} groups at 800 Hz")
    print("  load RMS [count] by joint", np.round(np.sqrt(np.mean(delta**2, axis=0)), 5))
    print(f"  pooled load RMS {rms(delta):.5f} count, max {abs(delta).max():.4f} count")
    print(f"  pooled Iq RMS {rms(amps):.6f} A")
    print(f"  3D TCP RMS {rms(tcp):.7f} mm, max {tcp.max():.7f} mm")
    # Integration regression limits for this pinned CPU example.
    if rms(delta) > 1.0 or rms(amps) > 0.05 or rms(tcp) > 0.01:
        raise AssertionError("Six-axis integration regression. Check the release, scene and solver step.")


def samples(folder, data):
    """Interpolate predictions to each drive's timestamps. Motion is already complete."""
    ticks = np.arange(len(data["load"]))
    with np.load(folder / "real_measurement.npz") as hw, np.load(folder / "target.npz") as target:
        ink = (target["stroke_id"] >= 0).astype(float)
        for j in range(6):
            key = f"J{j + 1}_"
            t = hw[key + "time_s"]
            k = t * FS
            if k[0] < 0 or k[-1] > ticks[-1]:
                raise ValueError("The prediction must cover the entire recording")
            draw = np.interp(t, target["time_s"], ink) >= 0.5
            prediction = np.column_stack(
                [np.interp(k, ticks, data[field][:, j]) for field in ("load", "speed", "current")]
            )
            prediction[:, 0] /= RPC
            prediction[:, 1] = np.rad2deg(prediction[:, 1])
            observation = np.column_stack(
                [
                    hw[key + "load_local_cnt"],
                    np.rad2deg(hw[key + "vel_local_rad_s"]),
                    hw[key + "current_local_A"],
                ]
            )
            yield j, t, draw, prediction, observation, hw[key + "ref_local_cnt"]


def compare_hardware(folder, data):
    """Pool individual, timestamped drive samples. The 20 Hz snapshots are a separate channel."""
    errors = []
    ink = []
    print("OEM vs recordings, load [count] / motor feedback referred to output [deg/s] / Iq [A]")
    for j, _, draw, pred, measured, _ in samples(folder, data):
        error = pred - measured
        print(f"  J{j + 1}  n={len(draw)}", np.round(np.sqrt(np.mean(error**2, axis=0)), 5))
        errors.append(error)
        ink.append(error[draw])
    for label, e in [("complete", np.vstack(errors)), ("strokes", np.vstack(ink))]:
        scores = np.sqrt(np.mean(e**2, axis=0))
        print(f"  {label}  n={len(e)}  RMS", np.round(scores, 6))
        if not np.all(np.isfinite(scores)):
            raise ArithmeticError("Nonfinite comparison")
