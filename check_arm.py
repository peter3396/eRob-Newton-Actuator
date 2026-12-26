"""Exercise coupling, state restoration and load feedback on the six-link USD, without hardware files."""

import numpy as np
import newton
import warp as wp

from run_arm import Arm, DT, load_arm

RPC = 2 * np.pi / 524288
ZERO = np.zeros(6)


def geometry(model, robot, origin):
    """Independently compare the imported inertia, passive torque and link transforms with CAD."""
    s = model.state()
    mass = wp.zeros((1, 6, 6), dtype=float, device="cpu")
    gravity = wp.zeros(6, dtype=float, device="cpu")
    velocity = wp.zeros(6, dtype=float, device="cpu")
    worst = np.zeros(3)
    for dq in (ZERO, [0.22, 0.29, -0.48, 0.2, -0.04, 0.1], [-0.3, -0.15, 0.17, 0.3, -0.1, -0.32]):
        s.joint_q.numpy()[:] = dq
        s.joint_qd.numpy()[:] = [0.27, -0.4, 0.8, -0.3, 0.01, 0.22]
        q = origin + s.joint_q.numpy()
        v = s.joint_qd.numpy().astype(float)
        newton.eval_fk(model, s.joint_q, s.joint_qd, s)
        newton.eval_inverse_dynamics_passive(
            model, s, mass_matrix=mass, gravity_force=gravity, coriolis_force=velocity
        )
        xyz = robot.kinematics(q)[0]
        err = np.array(
            [
                np.max(abs(mass.numpy()[0] - robot.mass_matrix(q))),
                np.max(abs(gravity.numpy() + velocity.numpy() - robot.inverse_dynamics(q, v, ZERO))),
                np.max(abs(s.body_q.numpy()[:, :3] - xyz)),
            ]
        )
        worst = np.maximum(err, worst)
    print("Maximum CAD errors over three postures [kg m^2, N m, m]", worst, flush=True)
    assert np.all(worst < [8.0e-6, 1.0e-4, 2.0e-6])


def branch(scene, ref, ticks, pulse=None, excursion=0.0):
    """Collect post-step motion, sampled current and pre-disturbance actuator effort."""
    samples = np.empty((ticks, 4, 6))
    for k in range(ticks):
        command, speed = ref, ZERO
        if excursion:
            # A smooth J2-only excursion. All other targets remain constant.
            phase = min(k / (ticks - 1), 1.0) * np.pi
            command, speed = ref.copy(), ZERO.copy()
            command[1] += excursion * np.sin(phase) ** 2
            speed[1] = excursion * np.sin(2 * phase) * np.pi / ((ticks - 1) * DT)
        delta = pulse if k < 200 else None
        _, _, a = scene.step(command, speed, delta)
        samples[k, 0], samples[k, 1] = scene.output()
        samples[k, 2] = a.signals[2]
        samples[k, 3] = a.signals[0]
    assert np.all(np.isfinite(samples))
    return samples


def check(capture=True):
    model = load_arm()
    (act,) = model.actuators
    print("Newton control:", type(act.control), "drives:", model.actuator_count)
    assert type(act.control).__module__ == "zeroerr_erob_oem.six"
    origin = act.control.origin
    scene = Arm(model, origin, capture)
    start = branch(scene, origin, 20)
    robot = act.control.plant.arm.robot
    geometry(model, robot, origin)
    # Cross a noise-block boundary on every branch.
    for _ in range(32700 - scene.tick):
        scene.step(origin, ZERO)
    i = scene.tick & 1
    body = model.state()
    body.assign(scene.s[i])
    saved = act.state()
    saved.assign(scene.a[i])
    saved_tick = scene.tick
    q_before = scene.output()[0].copy()

    def restore():
        scene.tick = saved_tick
        scene.s[i].assign(body)
        scene.a[i].assign(saved)

    duration = 3000
    base = branch(scene, origin, duration)
    restore()
    pulse = np.array([0.0, 2.0, 0.0, 0.0, 0.0, 0.0])
    hit = branch(scene, origin, duration, pulse=pulse)
    diff = hit - base
    # The external increment is applied after the OEM control, only to the host solver.
    predicted = np.linalg.solve(robot.mass_matrix(q_before), pulse * DT)
    print("J2 +2 N m for 10 ms. First delta-v [rad/s], CAD and observed", predicted, diff[0, 1], flush=True)
    np.testing.assert_array_equal(diff[0, 2:], 0.0)
    np.testing.assert_allclose(diff[0, 1], predicted, rtol=0.005, atol=2.0e-8)
    assert abs(diff[0, 1, 2]) > 1.0e-6
    pos_peak = abs(diff[:, 0]).max(axis=0) / RPC
    current_peak = abs(diff[:, 2]).max(axis=0)
    print("Max motion difference [count]", pos_peak, "max current difference [A]", current_peak, flush=True)
    assert pos_peak[2] > 0.2 and current_peak[2] > 0.01
    restore()
    np.testing.assert_array_equal(branch(scene, origin, duration), base)
    restore()
    moved = branch(scene, origin, duration, excursion=np.deg2rad(1.0)) - base
    print(
        "J2-only 1 deg move. J3 max position change [count], J3 max current change [A]",
        abs(moved[:, 0, 2]).max() / RPC,
        abs(moved[:, 2, 2]).max(),
        flush=True,
    )
    assert abs(moved[:, 0, 2]).max() / RPC > 0.2 and abs(moved[:, 2, 2]).max() > 0.01
    scene.a[i].reset(wp.array([False] * 6, dtype=wp.bool, device="cpu"))
    assert scene.a[i].control_state.tick > saved_tick
    scene.a[i].reset(wp.array([True] * 6, dtype=wp.bool, device="cpu"))
    scene.tick = 0
    scene.s[0].assign(model.state())
    scene.s[0].joint_q.zero_()
    scene.s[0].joint_qd.zero_()
    newton.eval_fk(model, scene.s[0].joint_q, scene.s[0].joint_qd, scene.s[0])
    np.testing.assert_array_equal(branch(scene, origin, len(start)), start)
    print("PASS  six-axis CAD, external torque, J2 command, checkpoint and reset")


if __name__ == "__main__":
    wp.set_device("cpu")
    check()
