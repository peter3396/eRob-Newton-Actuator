"""Load a prepared USD bench and run a two-degree return move using only public Newton calls."""
import argparse
from pathlib import Path

import newton
import numpy as np
import warp as wp


def run(path):
    dt = 50e-6
    builder = newton.ModelBuilder(gravity=(0., 0., -9.81))
    builder.add_usd(Path(path).resolve().as_posix(), load_visual_shapes=False, enable_self_collisions=False,
                    skip_mesh_approximation=True)
    model = builder.finalize(device="cpu")
    actuator, = model.actuators
    solver = newton.solvers.SolverFeatherstone(model, angular_damping=0.)
    state, next_state = model.state(), model.state()
    live, pending = actuator.state(), actuator.state()
    newton.eval_fk(model, model.joint_q, model.joint_qd, state)
    control = model.control()
    targets = control.joint_target_q.numpy()
    t = np.arange(14000)*dt
    ref = np.deg2rad(2.) * np.sin(np.pi * np.clip((t - .10)/.5, 0., 1.))**2
    q = np.empty_like(ref)
    effort = np.empty_like(ref)
    for i, target in enumerate(ref):
        q[i] = state.joint_q.numpy()[0]
        targets[0] = target
        control.joint_f.zero_()
        actuator.step(state, control, live, pending, dt=dt)
        effort[i] = control.joint_f.numpy()[0]
        solver.step(state, next_state, control, None, dt)
        state, next_state = next_state, state
        live, pending = pending, live
    print("Position [deg]: maximum %.6f, final %.6f" % tuple(np.rad2deg([q.max(), q[-1]])))
    print("Peak absolute effort [N m]: %.6f" % np.max(np.abs(effort)))
    if not (np.all(np.isfinite(effort)) and 1.9 < np.rad2deg(q.max()) < 2.1 and abs(np.rad2deg(q[-1])) < .05):
        raise RuntimeError("The two-degree demo did not reach the target and return")
    return t, q, effort


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", type=Path)
    args = parser.parse_args()
    wp.init()
    wp.set_device("cpu")
    run(args.scene)
