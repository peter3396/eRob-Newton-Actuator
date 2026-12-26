"""Check a prepared bench using the installed entry point, Newton state copies and feedback."""
from pathlib import Path
import argparse
import sys

import numpy as np
from pxr import Usd
import newton
import warp as wp
from prepare_scene import axis_terms, load_model, make_scene
from replay import DT, move


def checkpoint(model):
    act, = model.actuators
    solver = newton.solvers.SolverFeatherstone(model, angular_damping=0.)
    s0, s1 = model.state(), model.state()
    a0, a1 = act.state(), act.state()
    newton.eval_fk(model, model.joint_q, model.joint_qd, s0)
    u = model.control()

    def run(first, n):
        nonlocal s0, s1, a0, a1
        data = np.empty((n, 4))
        for i in range(n):
            u.joint_f.zero_()
            u.joint_target_q.numpy()[0] = 0.015 * np.sin(8 * DT * (first + i))
            act.step(s0, u, a0, a1, dt=DT)
            solver.step(s0, s1, u, None, DT)
            s0, s1, a0, a1 = s1, s0, a1, a0
            data[i] = s0.joint_q.numpy()[0], s0.joint_qd.numpy()[0], a0.control_state.iq, u.joint_f.numpy()[0]
        return data

    start = run(0, 32750)
    saved_state, saved_act = model.state(), act.state()
    saved_state.assign(s0)
    saved_act.assign(a0)
    trial = run(32750, 200)
    s0.assign(saved_state)
    a0.assign(saved_act)
    a0.reset(wp.array([False], dtype=wp.bool, device="cpu"))
    np.testing.assert_array_equal(trial, run(32750, 200))
    a0.reset(wp.array([True], dtype=wp.bool, device="cpu"))
    s0.joint_q.assign(model.joint_q)
    s0.joint_qd.assign(model.joint_qd)
    newton.eval_fk(model, s0.joint_q, s0.joint_qd, s0)
    np.testing.assert_array_equal(start[:512], run(0, 512))
    print("PASS  checkpoint across a noise block, masked reset and restart")


def main(asset):
    raw = Usd.Stage.Open(asset.resolve().as_posix())
    path = str(raw.GetDefaultPrim().GetPath()) + "/joints/revolute_joint"
    joint = raw.GetPrimAtPath(path)
    assert abs(joint.GetAttribute("newton:armature").Get()-4.55904) < 1e-6
    assert "zeroerr_erob_oem" not in sys.modules
    model = load_model(make_scene(asset))
    act, = model.actuators
    assert type(act.control).__module__ == "zeroerr_erob_oem.servo"
    np.testing.assert_allclose(axis_terms(model), [0.000717286,0.,0.], atol=2e-9)
    assert model.joint_armature.numpy()[0] == 0.
    assert model.joint_effort_limit.numpy()[0] == 217.
    assert abs(model.joint_velocity_limit.numpy()[0]-np.deg2rad(150.)) < 1e-6
    assert abs(joint.GetAttribute("newton:armature").Get()-4.55904) < 1e-6
    print("PASS  discovery, original USD unchanged, bare hub, zero PD and armature, limits")
    checkpoint(model)

    rig = (25.382, 4.49234, 99.90, -0.15)
    x = .02 * np.sin(np.arange(6000) * (DT * 7.))**2
    from zeroerr_erob_oem.engine.runtime.angle_torque import AngleTorqueSource
    for sign in (1., -1.):
        loaded = load_model(make_scene(asset, rig, sign))
        j, c, s = axis_terms(loaded)
        np.testing.assert_allclose([j,c,s],[rig[1]+.000717286,rig[2]*np.sin(rig[3]),rig[2]*np.cos(rig[3])],
                                   rtol=1.e-6, atol=5.e-6)
        direct = move(loaded, x, 0, False)
        np.testing.assert_array_equal(direct, move(loaded, x, 0, True))
        t = np.arange(len(x)) * DT
        tw = loaded.actuators[0].control
        # Independent load evolution in motor coordinates for both mounting directions.
        gravity = AngleTorqueSource(0., rig[2], sign*rig[3])
        out = tw.rt.run(sign*x, t, rng=np.random.default_rng(0), tau_ext_l=gravity)
        q_error = np.rad2deg(direct[:,0] - sign*out.histories["theta_l"])
        assert np.max(abs(q_error)) < 0.001, np.max(abs(q_error))
        v = direct[:,1]
        g = c*np.cos(direct[:-1,0]) + s*np.sin(direct[:-1,0])
        balance = j*np.diff(v)/DT + g - direct[:-1,3]
        assert np.max(abs(balance)) < .01, np.max(abs(balance))
        print("PASS  drive sign", sign, "eager vs solver capture, peak angle difference [deg]",
              abs(q_error).max(), "peak balance error [N m]", abs(balance).max())

    model = load_model(make_scene(asset, (25.382,4.49234,99.90,0.)))
    base = move(model, x, 0)
    pulse = move(model, x, 0, kick=True)
    delta = pulse - base
    np.testing.assert_array_equal(delta[:2001], 0.)
    step = 8.*DT/model.actuators[0].control.j
    np.testing.assert_allclose(delta[2001,1], step, atol=1e-7)
    assert abs(delta[2002:,2]).max() > .01
    print("PASS  pulse on Newton only, first delta speed [rad/s]", delta[2001,1],
          "peak delta current [A]", abs(delta[:,2]).max())


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("asset", type=Path)
    args = p.parse_args()
    wp.init()
    wp.set_device("cpu")
    main(args.asset)
