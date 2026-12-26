"""One 20 kHz V4 servo tick with two coupled 25 us mechanical substeps.

Newton advances the six output coordinates. The motor shafts, structural
coordinates, filters and gear histories reside in the actuator state.
"""

import json

import numpy as np
import warp as wp
import newton

from .engine import csp_replay_kernel as stepper
from .engine.arm import ASSEMBLY, AXES, RPC, FS, FullServoBank, FlexibleArmSpatial, _board_reference
from .engine.newton_dynamics_cache import CachedNewtonDynamics
from .engine.runtime import two_inertia as servo


def registers():
    cfg = json.loads(AXES.read_text(encoding="utf-8-sig"))["joints"]
    return {name: axis["csp_servo"] for name, axis in cfg.items()}


def csp_inputs(counts):
    """Map synchronous 800 Hz module-local counts to 20 kHz CAD-frame position and speed targets."""
    counts = np.asarray(counts)
    if (
        counts.ndim != 2
        or counts.shape[1] != 6
        or len(counts) < 2
        or not np.issubdtype(counts.dtype, np.integer)
    ):
        raise ValueError("Expected at least two six-axis integer CSP groups")
    mapping = json.loads((ASSEMBLY / "controller_mapping.json").read_text(encoding="utf-8-sig"))
    ref, ff = _board_reference(counts, mapping, registers())
    sign = FlexibleArmSpatial(0.0, arm_calibration=AXES).sign
    return ref * sign, ff * sign


class Carrier:
    """Rigid six-link dynamics in CAD coordinates, evaluated with public Newton operators."""

    def __init__(self, robot):
        # The draft component constructor receives the axis indices, with no scene handle.
        # Reconstruct the six nominal links from the same published CAD table as arm.usda.
        b = newton.ModelBuilder(gravity=(0.0, 0.0, -9.80665))
        joints = []
        for j in range(6):
            body = b.add_link(
                mass=float(robot.m[j]),
                com=wp.vec3(*robot.c[j]),
                inertia=wp.mat33(*robot.I[j].ravel()),
                lock_inertia=True,
                label=f"Link{j + 1}",
            )
            joints.append(
                b.add_joint_revolute(
                    j - 1,
                    body,
                    axis=wp.vec3(*robot.axes[j]),
                    parent_xform=wp.transform(wp.vec3(*robot.offset[j]), wp.quat_identity()),
                    target_ke=0.0,
                    target_kd=0.0,
                    damping=0.0,
                    armature=0.0,
                    limit_ke=0.0,
                    limit_kd=0.0,
                    label=f"J{j + 1}",
                )
            )
        b.add_articulation(joints, label="CAD")
        self.model = b.finalize(device="cpu")
        state = self.model.state()
        self.q = state.joint_q.numpy()
        self.v = state.joint_qd.numpy()
        mass = wp.zeros((1, 6, 6), dtype=wp.float32, device="cpu")
        g = wp.zeros(6, dtype=wp.float32, device="cpu")
        c = wp.zeros(6, dtype=wp.float32, device="cpu")
        self.dyn = CachedNewtonDynamics(
            self.model, state, mass_matrix=mass, gravity_force=g, coriolis_force=c
        )
        self.mass, self.g, self.c = mass.numpy()[0], g.numpy(), c.numpy()

    def effort(self, q, v, acceleration):
        self.q[:] = q
        self.v[:] = v
        self.dyn.step()
        return self.mass @ acceleration + self.g + self.c


class CoupledTick:
    """Run the same 34-coordinate mechanics and six installed servos as the standalone model."""

    def __init__(self, initial):
        a = self.arm = FlexibleArmSpatial(0.0, arm_calibration=AXES)
        self.sign = a.sign
        q0 = self.sign * initial
        bank = self.bank = FullServoBank(
            q0, mode=1, seed=1, arm_calibration=AXES, external_velocity_ff=True, board_gains=registers()
        )
        nf = len(a.flex_names)
        self.x = a.gravity_equilibrium(q0)
        self.u = np.zeros(nf)
        self.carrier = Carrier(a.robot)
        self.target = np.zeros((1, 12))
        self.scratch = stepper.make_compact_coupled_scratch(6, nf)
        self.K = stepper.pack_sparse_stiffness(a.stiffness)
        self.bias = np.zeros((9, 12 + nf))
        self.use_hm, hm_specs = bank.harmonic_mechanics
        fp = self.fp = bank._fast_pack
        if fp is None or not stepper.is_v4_std_pack(fp):
            raise ValueError("Expected the published V4 servo model")
        self.p, self.hm_table = stepper._pack_v4_fast_tables(fp, hm_specs, bank.ratios)
        self.hm = np.zeros((6, stepper.HARMONIC_MECH_STATE_DIM))
        self.hm_output = np.zeros((6, 2))
        self.memory = bank.transmission_memory if np.any(bank.transmission_memory[:, 0]) else None
        self.history = tuple(np.empty((1, n)) for n in (6, 6, 6, 6, nf, nf))
        self.sample = tuple(np.empty((1, 6)) for _ in range(13))
        self.residual = np.zeros(12 + nf)
        self.args_a = (0, 1, 0, FS, 2, self.sign, bank.kt, bank.current_limits, self.target)
        self.args_b = (
            self.p,
            fp[9],
            fp[4],
            fp[5],
            fp[6],
            fp[10],
            fp[11],
            fp[12],
            fp[13],
            self.scratch,
            bank.ports,
            bank.voltage_saturated,
        )
        self.args_c = (
            self.bias,
            0,
            0.0,
            self.x,
            self.u,
            a.stiffness,
            *self.K,
            np.zeros(nf),
            np.empty((6, 10)),
            np.empty((6, 16)),
            np.empty((2, 6)),
            np.empty((6, 3)),
            self.history,
            self.sample,
            np.empty((1, 6), dtype=np.uint16),
            np.zeros(6),
            np.zeros(6),
            self.residual,
            -1,
            np.zeros((3, 6)),
            np.zeros((2, nf)),
            False,
            None,
            self.memory,
            float(a.damping_time_s),
            self.use_hm,
            self.hm_table,
            self.hm,
            self.hm_output,
            True,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
        )
        self.dynamic = (
            self.x,
            self.u,
            self.hm,
            fp[6],
            fp[12],
            fp[13],
            bank.ports,
            bank.transmission_memory,
            *stepper._solver_state_views(self.scratch).values(),
        )
        self.block = -1
        self.rng = np.random.default_rng(1)

    def noise(self, tick):
        block, row = divmod(tick, 32768)
        if block < self.block:
            self.block = -1
            self.rng = np.random.default_rng(1)
        while self.block < block:
            self.random = self.rng.standard_normal((32768, 6, 2))
            self.block += 1
        return self.random[row : row + 1]

    def advance(self, q, v, qref, vref, state):
        b, a = self.bank, self.arm
        z, s = self.bias, self.scratch
        if state.memory is not None:
            for dest, src in zip(self.dynamic, state.memory):
                dest[:] = src
        # Both board channels are integer-valued before conversion to SI.
        self.target[0, :6] = np.rint(qref.astype(float) / RPC) * RPC * self.sign
        self.target[0, 6:] = np.rint(vref.astype(float) / RPC) * RPC * self.sign
        b.beta[:] = self.sign * q
        b.vl[:] = self.sign * v
        values = self.fp[12]
        values[:, servo.S_TRANSMISSION_DEFLECTION_L] = b.alpha * self.p[:, 11] - b.beta
        values[:, servo.S_TRANSMISSION_DEFLECTION_RATE_L] = b.vm * self.p[:, 11] - b.vl
        mass, c, g = a.newton_terms(b.beta, b.vm, b.vl, self.x, self.u)
        z[0] = c + g
        z[2] = g
        stepper._condense_into_extrap(
            mass,
            z[0],
            z[1],
            12,
            a.stiffness,
            0.5 / FS,
            a.damping_time_s,
            s[7],
            s[8],
            s[9],
            s[10],
            s[2],
            s[11],
            s[12],
            False,
        )
        if state.tick == 0:
            stepper._init_fast_servo(self.fp, b.ports, self.target, z, 0)
        # Observe the actual velocity-loop channel. Its measurement is the
        # filtered rotor speed, referred to the output via the gear ratio.
        filt = self.fp[9][:, 0]
        last_motor = values[:, servo.S_THETA_M_MEAS_PREV].copy()
        filtered = filt[:, 6] * values[:, servo.S_XFB0] + filt[:, 7] * values[:, servo.S_XFB1]
        stepper.advance_ticks_v4_fast(*self.args_a, self.noise(state.tick), *self.args_b, mass, *self.args_c)
        motor_speed = (self.sample[8][0] - last_motor) * self.p[:, 1] if state.tick else 0.0
        self.speed = (filtered + filt[:, 8] * motor_speed + self.p[:, 21]) / b.ratios
        # Project the mean load acceleration onto the six-link carrier. The arm and
        # gearbox reactions are already present in the implicit solve. Only this
        # equivalent effort is sent to the host. The physical shaft torque is sample[0].
        self.acceleration = self.sign * z[6, 6:12]
        return self.carrier.effort(q, v, self.acceleration)
