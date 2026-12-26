"""Run the coupled eRob arm with Newton's OEM actuator and native Featherstone solver."""

import argparse
from pathlib import Path
import time

import newton
import numpy as np
import warp as wp

ROOT = Path(__file__).resolve().parent
ARM = ROOT / "assets/arm.usda"
DT = 1.0 / 20_000


def load_arm(scene=ARM):
    builder = newton.ModelBuilder(gravity=(0.0, 0.0, -9.80665))
    builder.add_usd(
        Path(scene).resolve().as_posix(),
        load_visual_shapes=False,
        skip_mesh_approximation=True,
        enable_self_collisions=False,
    )
    model = builder.finalize(device="cpu")
    if model.joint_dof_count != 6 or model.actuator_count != 6 or len(model.actuators) != 1:
        raise ValueError("Expected the six drives grouped into one OEM control")
    if any(
        np.any(a.numpy())
        for a in (model.joint_armature, model.joint_target_ke, model.joint_target_kd, model.joint_friction)
    ):
        raise ValueError("The eRob model already includes its rotor, drive and friction")
    return model


class Arm:
    """A fixed-base six-axis scene. Both joint inputs use CAD +axis signs in SI units."""

    def __init__(self, model, initial, capture=True):
        self.model = model
        (self.act,) = model.actuators
        self.solver = newton.solvers.SolverFeatherstone(model, angular_damping=0.0)
        self.s = [model.state(), model.state()]
        self.a = [self.act.state(), self.act.state()]
        self.c = model.control()
        self.q = [s.joint_q.numpy() for s in self.s]
        self.v = [s.joint_qd.numpy() for s in self.s]
        self.origin = self.act.control.origin
        self.q[0][:] = initial - self.origin
        newton.eval_fk(model, self.s[0].joint_q, self.s[0].joint_qd, self.s[0])
        self.pos = self.c.joint_target_q.numpy()
        self.vel = self.c.joint_target_qd.numpy()
        self.torque = self.c.joint_f.numpy()
        self.graphs = [None, None]
        self.capture = capture
        self.tick = 0

    def step(self, position, velocity, disturbance=None):
        i = self.tick & 1
        j = 1 - i
        self.pos[:] = position - self.origin
        self.vel[:] = velocity
        self.torque.fill(0.0)
        self.act.step(self.s[i], self.c, self.a[i], self.a[j], dt=DT)
        if disturbance is not None:
            self.torque += disturbance
        if self.capture and self.tick >= 6:
            if self.graphs[i] is None:
                with wp.ScopedCapture(device="cpu") as cap:
                    self.solver.step(self.s[i], self.s[j], self.c, None, DT)
                self.graphs[i] = cap.graph
            wp.capture_launch(self.graphs[i])
        else:
            self.solver.step(self.s[i], self.s[j], self.c, None, DT)
        self.tick += 1
        return self.q[i] + self.origin, self.v[i], self.a[j].control_state

    def output(self):
        i = self.tick & 1
        return self.q[i] + self.origin, self.v[i]


def simulate(model, ref, ff, *, capture=True):
    """Start at rest, hold one second, record the 20 kHz signals and the 800 Hz flexible TCP."""
    scene = Arm(model, ref[0], capture=capture)
    n = len(ref)
    groups = len(range(0, n, 25))
    q = np.empty((groups, 6))
    flex = np.empty((groups, 22))
    channels = np.empty((n, 3, 6))
    shaft_peak = np.zeros(6)
    zero = np.zeros(6)
    for _ in range(20000):
        scene.step(ref[0], zero)
    start = time.perf_counter()
    for k in range(n):
        position, _, state = scene.step(ref[k], ff[k])
        np.maximum(shaft_peak, state.signals[4], out=shaft_peak)
        channels[k, 0] = state.signals[0]
        channels[k, 1] = state.signals[5]
        channels[k, 2] = state.signals[2]
        if k % 25 == 0:
            q[k // 25] = position
            flex[k // 25] = state.flex
        if (k + 1) % 100000 == 0:
            print(f"  simulated {(k + 1) * DT:.0f} s of {n * DT:.3f} s", flush=True)
    plant = scene.act.control.plant
    xyz = plant.arm.poses(q, flex)[0]
    if not all(np.isfinite(v).all() for v in (channels, xyz, shaft_peak)):
        raise ArithmeticError("Nonfinite motion")
    print(f"Motion replay excluding initialization and hold: {time.perf_counter() - start:.1f} s")
    print("Peak absolute transmission torque [N m]", np.round(shaft_peak, 5))
    return dict(
        q=q, xyz=xyz, load=channels[:, 0], speed=channels[:, 1], current=channels[:, 2], shaft_peak=shaft_peak
    )


def run(case, *, verify=False, seconds=None, capture=True):
    wp.set_device("cpu")
    model = load_arm()
    # Loading the USD has already discovered the actuators through newton.actuators.
    from zeroerr_erob_oem.coupled import csp_inputs

    folder = ROOT / "examples" / f"pattern_{case}"
    counts = np.load(folder / "command.npz")["counts_local"]
    if seconds is not None:
        if not np.isfinite(seconds) or seconds <= 0.0:
            raise ValueError("Use a positive duration")
        counts = counts[: max(2, round(seconds * 800) + 1)]
    ref, ff = csp_inputs(counts)
    print(
        f"Pattern {case}, {len(counts)} groups, {(len(counts) - 1) / 800:.3f} s between first and last commands"
    )
    print("OEM control", type(model.actuators[0].control), flush=True)
    result = simulate(model, ref, ff, capture=capture)
    if verify:
        from score_arm import compare_reference, compare_hardware

        compare_reference(counts, result)
        if seconds is None:
            compare_hardware(folder, result)
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", type=int, default=1, choices=(1, 2))
    parser.add_argument(
        "--seconds", type=float, help="Run only a prefix. Hardware scoring requires a complete run."
    )
    parser.add_argument("--eager", action="store_true", help="Launch the solver without the Warp CPU graph")
    parser.add_argument(
        "--verify", action="store_true", help="Run the standalone twin and compare with prior recordings"
    )
    parser.add_argument("--out", type=Path, help="Optional NPZ for plot_arm.py")
    args = parser.parse_args()
    data = run(args.case, verify=args.verify, seconds=args.seconds, capture=not args.eager)
    if args.out:
        np.savez(args.out, case=args.case, **data)
